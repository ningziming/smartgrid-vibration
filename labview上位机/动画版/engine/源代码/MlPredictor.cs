using System;
using System.Collections.Generic;
using System.IO;
using System.Globalization;

namespace SmartGridAnimation
{
    internal enum MlRegime
    {
        Stationary = 0,
        MicroVibration = 1,
        Galloping = 2,
        TransientImpact = 3,
        AttitudeTilt = 4
    }

    internal enum MlAlertLevel
    {
        Normal = 0,
        Attention = 1,
        Warning = 2,
        Critical = 3
    }

    internal sealed class MlPrediction
    {
        public double TimeSeconds;
        public MlRegime Regime;
        public string RegimeLabelZh = "等待就绪";
        public double Confidence;
        public double[] Probabilities = new double[5];
        public double AnomalyScore;
        public double MahalanobisDistance;
        public double CurrentTotalRmsG;
        public double ForecastRms5sG;
        public double RmsTrendSlopeGps;
        public MlAlertLevel AlertLevel;
        public string AlertLabelZh = "待命";
        public string WarningMessage = "等待有效数据";
        public bool IsPredictiveEarlyWarning;
        public bool GatedByHardware;

        public MlPrediction Clone()
        {
            var copy = (MlPrediction)MemberwiseClone();
            if (Probabilities != null)
            {
                copy.Probabilities = (double[])Probabilities.Clone();
            }
            return copy;
        }
    }

    internal sealed class MlStatePredictor
    {
        private const int InputDim = 16;
        private const int HiddenDim = 24;
        private const int NumClasses = 5;
        private const int WaveWindowSize = 20;
        private const int TrendWindowSize = 6;

        private static readonly string[] RegimeLabelsZh = new string[]
        {
            "静止本底",
            "微风微振",
            "大幅舞动",
            "瞬态冲击",
            "姿态异常"
        };

        private static readonly string[] AlertLabelsZh = new string[]
        {
            "正常",
            "关注",
            "预警",
            "告警"
        };

        private readonly MlModel model;
        internal readonly string ModelSource;

        public MlStatePredictor() : this(DefaultModelPath()) { }

        internal MlStatePredictor(string path)
        {
            model = MlModel.Load(path, out ModelSource);
        }

        private static string DefaultModelPath()
        {
            string directory = AppDomain.CurrentDomain.BaseDirectory;
            string standalone = Path.Combine(directory, MlModel.FileName);
            if (File.Exists(standalone)) return standalone;
            return Path.GetFullPath(Path.Combine(directory, "..", "..", "..", "ml", "models", MlModel.FileName));
        }

        private readonly object sync = new object();
        private readonly List<Sample> waveBuffer = new List<Sample>();
        private readonly List<double> rmsTimes = new List<double>();
        private readonly List<double> rmsValues = new List<double>();

        private bool hasRefAttitude;
        private double refRollDeg;
        private double refPitchDeg;
        private int refAttitudeCount;

        private bool trackerInitialized;
        private readonly double[] posterior = new double[] { 1.0, 0.0, 0.0, 0.0, 0.0 };

        private double previousRmsTime = double.NaN;
        private double previousRms, riseSeconds;
        private bool holtInitialized;
        private double holtLevel;
        private double holtTrend;
        private double holtLastTimeS;

        private long lastEvaluatedFeatureSeq = -2;
        private long lastEvaluatedWaveSeq = -2;
        private double lastLegacyEvalTimeS = -10.0;
        private MlPrediction cachedPrediction = new MlPrediction();

        public void Reset()
        {
            lock (sync)
            {
                waveBuffer.Clear();
                rmsTimes.Clear();
                rmsValues.Clear();
                hasRefAttitude = false;
                refRollDeg = 0.0;
                refPitchDeg = 0.0;
                refAttitudeCount = 0;
                trackerInitialized = false;
                posterior[0] = 1.0;
                for (int i = 1; i < NumClasses; i++) posterior[i] = 0.0;
                previousRmsTime = double.NaN;
                riseSeconds = 0;
                holtInitialized = false;
                holtLevel = 0.0;
                holtTrend = 0.0;
                holtLastTimeS = 0.0;
                lastEvaluatedFeatureSeq = -2;
                lastEvaluatedWaveSeq = -2;
                lastLegacyEvalTimeS = -10.0;
                cachedPrediction = new MlPrediction();
            }
        }

        public void AddWaveSample(Sample sample)
        {
            if (sample == null || !sample.Valid) return;
            lock (sync)
            {
                waveBuffer.Add(sample);
                while (waveBuffer.Count > WaveWindowSize)
                {
                    waveBuffer.RemoveAt(0);
                }
            }
        }

        public MlPrediction Evaluate(
            MotionState state,
            McuHealthState health,
            bool dataAvailable,
            bool algorithmReady,
            double currentDataTime)
        {
            lock (sync)
            {
                if (state == null || !dataAvailable || !state.PacketValid)
                {
                    return CreateGatedPrediction(state != null ? state.SourceTimeSeconds : 0.0,
                        state != null ? state.TotalRms : 0.0, "等待有效数据");
                }

                bool sensorOk = true;
                int saturation = 0;
                if (health != null)
                {
                    sensorOk = health.SensorState == 1 && health.Error == 0 && (currentDataTime - health.TimeSeconds) <= 3.0;
                    saturation = health.Saturation;
                }

                bool calibrated = !state.FormalProtocol || (state.Calibrated && !state.CalibrationFailed);
                bool attitudeValid = !state.FormalProtocol || state.AttitudeValid;

                if (!algorithmReady || !sensorOk || !calibrated || !attitudeValid)
                {
                    string reason = !sensorOk ? "传感器/健康状态未就绪" :
                        (!calibrated ? "标定未完成" : (!attitudeValid ? "姿态无效" : "等待分析窗口"));
                    return CreateGatedPrediction(state.SourceTimeSeconds, state.TotalRms, "数据门控：" + reason);
                }

                bool shouldStepState = false;
                double evalTime = state.SourceTimeSeconds;
                if (state.FormalProtocol)
                {
                    if (state.FeatureSequence >= 0)
                    {
                        if (state.FeatureSequence != lastEvaluatedFeatureSeq)
                        {
                            lastEvaluatedFeatureSeq = state.FeatureSequence;
                            evalTime = state.FeatureTimeSeconds >= 0 ? state.FeatureTimeSeconds : state.SourceTimeSeconds;
                            shouldStepState = true;
                        }
                    }
                    else if (state.Sequence != lastEvaluatedWaveSeq)
                    {
                        lastEvaluatedWaveSeq = state.Sequence;
                        shouldStepState = true;
                    }
                }
                else
                {
                    if (state.Sequence != lastEvaluatedWaveSeq &&
                        (lastLegacyEvalTimeS < 0 || evalTime < lastLegacyEvalTimeS || (evalTime - lastLegacyEvalTimeS) >= 0.45))
                    {
                        lastEvaluatedWaveSeq = state.Sequence;
                        lastLegacyEvalTimeS = evalTime;
                        shouldStepState = true;
                    }
                }

                if (!shouldStepState && cachedPrediction != null && !cachedPrediction.GatedByHardware && cachedPrediction.Confidence > 0.0)
                {
                    return cachedPrediction.Clone();
                }

                double[] vec = BuildFeatureVector(state, evalTime);
                cachedPrediction = PredictFromVectorInternal(evalTime, vec, calibrated, attitudeValid, sensorOk, saturation);
                return cachedPrediction.Clone();
            }
        }

        public MlPrediction PredictFromVector(
            double timeSeconds,
            double[] vec,
            bool calibrated,
            bool attitudeValid,
            bool sensorOk,
            int saturation)
        {
            if (vec == null || vec.Length != InputDim)
            {
                throw new ArgumentException("Feature vector must contain 16 elements.", "vec");
            }
            lock (sync)
            {
                return PredictFromVectorInternal(timeSeconds, vec, calibrated, attitudeValid, sensorOk, saturation);
            }
        }

        private double[] BuildFeatureVector(MotionState state, double evalTime)
        {
            double rmsX = Math.Max(0.0, state.RmsX);
            double rmsY = Math.Max(0.0, state.RmsY);
            double rmsZ = Math.Max(0.0, state.RmsZ);
            double totalRms = Math.Sqrt(rmsX * rmsX + rmsY * rmsY + rmsZ * rmsZ);
            double peakX = Math.Max(0.0, state.PeakX);
            double peakY = Math.Max(0.0, state.PeakY);
            double peakZ = Math.Max(0.0, state.PeakZ);
            double maxPeak = Math.Max(peakX, Math.Max(peakY, peakZ));

            if (state.FormalProtocol && state.Calibrated && !state.CalibrationFailed && state.AttitudeValid)
            {
                if (!hasRefAttitude || (refAttitudeCount < 15 && totalRms < 0.008))
                {
                    if (!hasRefAttitude)
                    {
                        refRollDeg = state.RollDeg;
                        refPitchDeg = state.PitchDeg;
                        refAttitudeCount = 1;
                        hasRefAttitude = true;
                    }
                    else
                    {
                        double alpha = 1.0 / (refAttitudeCount + 1);
                        refRollDeg = (1.0 - alpha) * refRollDeg + alpha * state.RollDeg;
                        refPitchDeg = (1.0 - alpha) * refPitchDeg + alpha * state.PitchDeg;
                        refAttitudeCount++;
                    }
                }
            }

            double cx = peakX / Math.Max(rmsX, 0.0005);
            double cy = peakY / Math.Max(rmsY, 0.0005);
            double cz = peakZ / Math.Max(rmsZ, 0.0005);
            double crestFactorMax = Math.Min(20.0, Math.Max(cx, Math.Max(cy, cz)));

            double waveKurtosisYz = ComputeWaveKurtosisYz();
            double mainFreq = state.FrequencyValid ? state.MainFrequencyHz : 0.0;
            int validFlags = (state.FrequencyValid ? 1 : 0) +
                             (state.FrequencyXValid ? 1 : 0) +
                             (state.FrequencyYValid ? 1 : 0) +
                             (state.FrequencyZValid ? 1 : 0);
            double freqValidRatio = validFlags / 4.0;
            double yzEnergyBalance = rmsY / (rmsY + rmsZ + 0.0005);
            double yzPlanarCoupling = (2.0 * rmsY * rmsZ) / (rmsY * rmsY + rmsZ * rmsZ + 1e-6);

            double attitudeTilt = 0.0;
            if (state.FormalProtocol)
            {
                double dRoll = state.RollDeg - (hasRefAttitude ? refRollDeg : 0.0);
                double dPitch = state.PitchDeg - (hasRefAttitude ? refPitchDeg : 0.0);
                attitudeTilt = Math.Sqrt(dRoll * dRoll + dPitch * dPitch);
            }

            double rmsTrendSlope = UpdateAndComputeRmsSlope(evalTime, totalRms);

            return new double[]
            {
                rmsX,
                rmsY,
                rmsZ,
                totalRms,
                peakX,
                peakY,
                peakZ,
                maxPeak,
                crestFactorMax,
                waveKurtosisYz,
                mainFreq,
                freqValidRatio,
                yzEnergyBalance,
                yzPlanarCoupling,
                attitudeTilt,
                rmsTrendSlope
            };
        }

        private double ComputeWaveKurtosisYz()
        {
            int n = waveBuffer.Count;
            if (n < 6) return 1.5;
            double[] vals = new double[n];
            bool hasDynamic = waveBuffer[n - 1].HasVibration;
            if (hasDynamic)
            {
                for (int i = 0; i < n; i++)
                {
                    Sample w = waveBuffer[i];
                    vals[i] = Math.Sqrt(w.VibrationAy * w.VibrationAy + w.VibrationAz * w.VibrationAz);
                }
            }
            else
            {
                double meanY = 0.0, meanZ = 0.0;
                for (int i = 0; i < n; i++)
                {
                    meanY += waveBuffer[i].Ay;
                    meanZ += waveBuffer[i].Az;
                }
                meanY /= n;
                meanZ /= n;
                for (int i = 0; i < n; i++)
                {
                    double dy = waveBuffer[i].Ay - meanY;
                    double dz = waveBuffer[i].Az - meanZ;
                    vals[i] = Math.Sqrt(dy * dy + dz * dz);
                }
            }

            double meanV = 0.0;
            for (int i = 0; i < n; i++) meanV += vals[i];
            meanV /= n;

            double m2 = 0.0, m4 = 0.0;
            for (int i = 0; i < n; i++)
            {
                double c = vals[i] - meanV;
                double c2 = c * c;
                m2 += c2;
                m4 += c2 * c2;
            }
            m2 /= n;
            if (m2 < 1e-10) return 1.5;
            m4 /= n;
            double kurt = m4 / (m2 * m2);
            return Math.Max(1.0, Math.Min(15.0, kurt));
        }

        private double UpdateAndComputeRmsSlope(double timeSeconds, double totalRms)
        {
            if (rmsTimes.Count > 0 && timeSeconds < rmsTimes[rmsTimes.Count - 1])
            {
                rmsTimes.Clear();
                rmsValues.Clear();
            }
            if (rmsTimes.Count == 0 || (timeSeconds - rmsTimes[rmsTimes.Count - 1]) >= 0.4)
            {
                rmsTimes.Add(timeSeconds);
                rmsValues.Add(totalRms);
                while (rmsTimes.Count > TrendWindowSize)
                {
                    rmsTimes.RemoveAt(0);
                    rmsValues.RemoveAt(0);
                }
            }
            int n = rmsTimes.Count;
            if (n < 2) return 0.0;
            double t0 = rmsTimes[0];
            double span = rmsTimes[n - 1] - t0;
            if (span < 0.2) return 0.0;

            double meanT = 0.0, meanY = 0.0;
            for (int i = 0; i < n; i++)
            {
                meanT += (rmsTimes[i] - t0);
                meanY += rmsValues[i];
            }
            meanT /= n;
            meanY /= n;

            double num = 0.0, den = 0.0;
            for (int i = 0; i < n; i++)
            {
                double dt = (rmsTimes[i] - t0) - meanT;
                double dy = rmsValues[i] - meanY;
                num += dt * dy;
                den += dt * dt;
            }
            if (den < 1e-9) return 0.0;
            double slope = num / den;
            return Math.Max(-0.5, Math.Min(0.5, slope));
        }

        private MlPrediction PredictFromVectorInternal(
            double timeSeconds,
            double[] vec,
            bool calibrated,
            bool attitudeValid,
            bool sensorOk,
            int saturation)
        {
            double totalRms = vec[3];
            double maxPeak = vec[7];
            double crest = vec[8];
            double tiltDeg = vec[14];

            if (!sensorOk || !calibrated || !attitudeValid)
            {
                string reason = !sensorOk ? "传感器/健康状态未就绪" :
                    (!calibrated ? "标定未完成" : "姿态无效");
                return CreateGatedPrediction(timeSeconds, totalRms, "数据门控：" + reason);
            }

            double dist;
            double anomScore;
            ScoreMahalanobis(vec, out dist, out anomScore);

            double[] rawProbs = ForwardMlp(vec);
            double[] smoothProbs = UpdateMarkovTracker(rawProbs);

            int regimeIdx = 0;
            double bestP = smoothProbs[0];
            for (int k = 1; k < NumClasses; k++)
            {
                if (smoothProbs[k] > bestP)
                {
                    bestP = smoothProbs[k];
                    regimeIdx = k;
                }
            }

            if (crest >= 3.8 && maxPeak >= 0.08)
            {
                regimeIdx = 3; // TransientImpact
                bestP = Math.Max(bestP, 0.88);
            }
            else if (tiltDeg >= 8.0 && totalRms < 0.06)
            {
                regimeIdx = 4; // AttitudeTilt
                bestP = Math.Max(bestP, 0.85);
            }
            else if (totalRms < 0.0065 && maxPeak < 0.024 && tiltDeg < 3.5)
            {
                regimeIdx = 0; // Stationary
                bestP = Math.Max(bestP, 0.92);
            }

            string regimeZh = RegimeLabelsZh[regimeIdx];
            double forecastRms;
            double holtSlope;
            UpdateHoltForecaster(timeSeconds, totalRms, out forecastRms, out holtSlope);
            double dt = timeSeconds - previousRmsTime;
            if (dt > 0 && dt <= 1.6 && totalRms - previousRms >= 0.0022 * dt && saturation == 0)
                riseSeconds += dt;
            else riseSeconds = 0;
            previousRmsTime = saturation == 0 ? timeSeconds : double.NaN;
            previousRms = totalRms;
            double effectiveSlope = 0.5 * vec[15] + 0.5 * holtSlope;

            int alertIdx = 0;
            bool predictiveFlag = false;
            string msg = string.Format(CultureInfo.InvariantCulture,
                "正常：{0} ({1}%)", regimeZh, (int)Math.Round(bestP * 100.0));

            if (saturation != 0)
            {
                alertIdx = 3;
                msg = "告警：传感器接近量程饱和";
            }
            else if (regimeIdx == 3 && (maxPeak >= 0.15 || totalRms >= 0.05))
            {
                alertIdx = 3;
                msg = string.Format(CultureInfo.InvariantCulture, "告警：强瞬态冲击 (Peak={0:F3}g)", maxPeak);
            }
            else if (regimeIdx == 3)
            {
                alertIdx = 2;
                msg = string.Format(CultureInfo.InvariantCulture, "预警：瞬态冲击 (Peak/RMS={0:F1})", crest);
            }
            else if (regimeIdx == 4 && tiltDeg >= 12.0)
            {
                alertIdx = 3;
                msg = string.Format(CultureInfo.InvariantCulture, "告警：姿态大幅偏移 ({0:F1}°)", tiltDeg);
            }
            else if (regimeIdx == 4)
            {
                alertIdx = 2;
                msg = string.Format(CultureInfo.InvariantCulture, "预警：姿态倾斜异常 ({0:F1}°)", tiltDeg);
            }
            else if (regimeIdx == 2 && (totalRms >= 0.08 || anomScore >= 0.85))
            {
                alertIdx = 3;
                msg = string.Format(CultureInfo.InvariantCulture, "告警：剧烈舞动 (RMS={0:F3}g)", totalRms);
            }
            else if (regimeIdx == 2 || totalRms >= 0.045)
            {
                alertIdx = 2;
                msg = string.Format(CultureInfo.InvariantCulture, "预警：大幅舞动 (RMS={0:F3}g)", totalRms);
            }
            else if (totalRms < 0.045 && riseSeconds >= 2.0 && forecastRms >= 0.030 && effectiveSlope >= 0.0022 && anomScore >= 0.20)
            {
                alertIdx = forecastRms >= 0.046 ? 2 : 1;
                predictiveFlag = true;
                string prefix = alertIdx == 2 ? "预警" : "关注";
                msg = string.Format(CultureInfo.InvariantCulture, "{0}：能量上升·5s预估 {1:F3}g", prefix, forecastRms);
            }
            else if ((regimeIdx == 1 && totalRms >= 0.0085) || anomScore >= 0.22)
            {
                alertIdx = 1;
                msg = string.Format(CultureInfo.InvariantCulture, "关注：微风微振 (RMS={0:F3}g)", totalRms);
            }

            var result = new MlPrediction();
            result.TimeSeconds = timeSeconds;
            result.Regime = (MlRegime)regimeIdx;
            result.RegimeLabelZh = regimeZh;
            result.Confidence = bestP;
            result.Probabilities = smoothProbs;
            result.AnomalyScore = anomScore;
            result.MahalanobisDistance = dist;
            result.CurrentTotalRmsG = totalRms;
            result.ForecastRms5sG = forecastRms;
            result.RmsTrendSlopeGps = effectiveSlope;
            result.AlertLevel = (MlAlertLevel)alertIdx;
            result.AlertLabelZh = AlertLabelsZh[alertIdx];
            result.WarningMessage = msg;
            result.IsPredictiveEarlyWarning = predictiveFlag;
            result.GatedByHardware = false;
            return result;
        }

        private MlPrediction CreateGatedPrediction(double timeSeconds, double totalRms, string message)
        {
            previousRmsTime = double.NaN;
            riseSeconds = 0;
            cachedPrediction = null;
            var result = new MlPrediction();
            result.TimeSeconds = timeSeconds;
            result.Regime = MlRegime.Stationary;
            result.RegimeLabelZh = "等待就绪";
            result.Confidence = 0.0;
            result.Probabilities = new double[] { 1.0, 0.0, 0.0, 0.0, 0.0 };
            result.AnomalyScore = 0.0;
            result.MahalanobisDistance = 0.0;
            result.CurrentTotalRmsG = totalRms;
            result.ForecastRms5sG = totalRms;
            result.RmsTrendSlopeGps = 0.0;
            result.AlertLevel = MlAlertLevel.Normal;
            result.AlertLabelZh = "待命";
            result.WarningMessage = message;
            result.IsPredictiveEarlyWarning = false;
            result.GatedByHardware = true;
            return result;
        }

        private void ScoreMahalanobis(double[] features, out double distance, out double anomalyScore)
        {
            double sqSum = 0.0;
            int count = model.anomaly_detector.active_indices.Length;
            for (int k = 0; k < count; k++)
            {
                int idx = model.anomaly_detector.active_indices[k];
                double diff = Math.Max(0.0, features[idx] - model.anomaly_detector.mean[k]);
                double z = diff / Math.Max(1e-6, model.anomaly_detector.scale[k]);
                sqSum += z * z;
            }
            distance = Math.Sqrt(sqSum / count);
            double excess = Math.Max(0.0, distance - model.anomaly_detector.deadzone_d);
            double raw = 1.0 - Math.Exp(-(excess * excess) / (2.0 * model.anomaly_detector.sigma_d * model.anomaly_detector.sigma_d));
            anomalyScore = Math.Max(0.0, Math.Min(1.0, raw));
        }

        private double[] ForwardMlp(double[] features)
        {
            double[] xNorm = new double[InputDim];
            for (int j = 0; j < InputDim; j++)
            {
                double z = (features[j] - model.mlp_classifier.feature_mean[j]) / model.mlp_classifier.feature_std[j];
                xNorm[j] = Math.Max(-8.0, Math.Min(8.0, z));
            }

            double[] h = new double[HiddenDim];
            for (int i = 0; i < HiddenDim; i++)
            {
                double sum = model.mlp_classifier.b1[i];
                for (int j = 0; j < InputDim; j++)
                {
                    sum += model.mlp_classifier.w1[i][j] * xNorm[j];
                }
                h[i] = sum > 0.0 ? sum : 0.0;
            }

            double[] logits = new double[NumClasses];
            double maxLogit = double.NegativeInfinity;
            for (int k = 0; k < NumClasses; k++)
            {
                double sum = model.mlp_classifier.b2[k];
                for (int i = 0; i < HiddenDim; i++)
                {
                    sum += model.mlp_classifier.w2[k][i] * h[i];
                }
                logits[k] = sum;
                if (sum > maxLogit) maxLogit = sum;
            }

            double[] probs = new double[NumClasses];
            double expSum = 0.0;
            for (int k = 0; k < NumClasses; k++)
            {
                double clipped = Math.Max(-40.0, Math.Min(40.0, logits[k] - maxLogit));
                double e = Math.Exp(clipped);
                probs[k] = e;
                expSum += e;
            }
            for (int k = 0; k < NumClasses; k++)
            {
                probs[k] /= expSum;
            }
            return probs;
        }

        private double[] UpdateMarkovTracker(double[] likelihood)
        {
            if (!trackerInitialized)
            {
                for (int k = 0; k < NumClasses; k++) posterior[k] = likelihood[k];
                trackerInitialized = true;
                return (double[])posterior.Clone();
            }

            double[] prior = new double[NumClasses];
            for (int j = 0; j < NumClasses; j++)
            {
                double s = 0.0;
                for (int i = 0; i < NumClasses; i++)
                {
                    s += posterior[i] * model.markov_transition[i][j];
                }
                prior[j] = s;
            }

            double total = 0.0;
            for (int j = 0; j < NumClasses; j++)
            {
                posterior[j] = Math.Max(1e-6, likelihood[j]) * (0.35 + 0.65 * prior[j]);
                total += posterior[j];
            }
            for (int j = 0; j < NumClasses; j++)
            {
                posterior[j] /= total;
            }
            return (double[])posterior.Clone();
        }

        private void UpdateHoltForecaster(double timeSeconds, double value, out double forecastAtHorizon, out double trendPerSecond)
        {
            if (!holtInitialized || timeSeconds <= holtLastTimeS || (timeSeconds - holtLastTimeS) > 10.0)
            {
                holtLevel = value;
                holtTrend = 0.0;
                holtLastTimeS = timeSeconds;
                holtInitialized = true;
                forecastAtHorizon = Math.Max(0.0, value);
                trendPerSecond = 0.0;
                return;
            }

            double dt = Math.Max(0.05, timeSeconds - holtLastTimeS);
            holtLastTimeS = timeSeconds;

            double prevLevel = holtLevel;
            double expected = prevLevel + holtTrend * dt;
            holtLevel = model.forecaster.alpha * value + (1.0 - model.forecaster.alpha) * expected;
            double instantSlope = (holtLevel - prevLevel) / dt;
            holtTrend = model.forecaster.beta * instantSlope + (1.0 - model.forecaster.beta) * holtTrend;
            holtTrend = Math.Max(-0.25, Math.Min(0.25, holtTrend));

            forecastAtHorizon = Math.Max(0.0, Math.Min(1.5, holtLevel + holtTrend * model.forecaster.horizon_s));
            trendPerSecond = holtTrend;
        }
    }
}
