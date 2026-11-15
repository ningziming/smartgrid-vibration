using System;
using System.Collections.Generic;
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

        // Mahalanobis baseline anomaly detector parameters fitted on real stationary windows
        private static readonly int[] AnomalyActiveIndices = new int[] { 0, 1, 2, 3, 7, 14 };
        private static readonly double[] AnomalyMean = new double[]
        {
            0.001419, 0.001443, 0.001919, 0.002795, 0.005399, 0.307109
        };
        private static readonly double[] AnomalyScale = new double[]
        {
            0.0006, 0.0006, 0.0008, 0.001, 0.002, 0.5
        };
        private const double AnomalyDeadzoneD = 2.2;
        private const double AnomalySigmaD = 8.5;

        // Z-score normalizer for 16-D feature vector
        private static readonly double[] FeatureMean = new double[]
        {
            0.032284, 0.045632, 0.04735, 0.078125, 0.104248, 0.152202, 0.14306, 0.19272,
            3.240933, 3.19368, 2.279284, 0.410518, 0.459806, 0.775015, 5.350879, 0.012854
        };

        private static readonly double[] FeatureStd = new double[]
        {
            0.045716, 0.057086, 0.062296, 0.092153, 0.175527, 0.218257, 0.20898, 0.262575,
            1.707379, 2.238158, 4.123943, 0.427513, 0.175814, 0.20749, 7.555272, 0.034459
        };

        // 2-Layer Neural Network (MLP: 16 -> 24 ReLU -> 5 Softmax) trained weights
        private static readonly double[,] W1 = new double[24, 16]
        {
            { 0.416809, 0.412778, 0.325293, 0.448892, 0.188425, -0.067017, 0.345366, 0.472757, -0.756217, -0.274721, 0.376848, 0.983624, 0.326598, -0.008836, -0.15289, -0.8467 },
            { 0.587157, 0.73351, 0.382795, 0.266011, 0.098047, -0.384355, -0.034981, 0.272639, -2.217496, 0.529598, 0.510433, 0.348763, 0.305012, 0.486921, 0.518213, -0.585596 },
            { -0.982678, -0.763423, -0.774855, -0.620515, -0.544099, -0.880562, -0.892339, -1.179566, -0.306976, 0.054591, -0.006035, -0.222126, 0.172992, 0.170484, -0.110621, 0.213909 },
            { -0.503491, -0.293095, -0.663832, -0.427555, -0.28375, -0.060051, -1.095501, -0.733367, 0.236881, -0.3085, -0.15009, 0.288493, 1.058309, 0.93011, -1.544229, 0.010169 },
            { 0.307321, -0.144553, -0.179963, 0.072794, 0.337454, 0.198734, 0.381768, 0.488454, 0.739013, -0.210844, -0.085023, -0.045263, -0.383107, -1.629585, 0.089467, 0.33182 },
            { -0.142062, 0.017963, -0.116769, 0.006334, 0.034058, 0.172103, 0.397531, 0.20425, 0.678439, -0.093858, 0.38821, 0.492895, -0.026126, -0.442722, 0.158701, -0.213351 },
            { 0.076393, -0.017443, 0.483289, 0.013689, 0.604518, 0.249852, -0.069513, -0.226546, 1.645878, -0.297219, 0.610809, -0.068441, -0.393517, -0.177766, -0.48184, -0.127107 },
            { 0.257797, 0.244944, 0.263276, 0.015328, -0.252565, 0.249203, -0.395126, -0.161705, 0.057072, -0.778572, 0.10546, -1.06906, 1.390101, 1.456508, 1.114707, 2.036484 },
            { -0.103977, -0.458328, -0.086059, 0.120714, 0.555691, 0.149129, 0.51793, 0.300787, 4.552724, 0.162015, -0.057929, 0.410775, 0.405394, 0.584718, -0.258224, 1.041794 },
            { -1.016322, -0.71194, -1.13101, -1.003516, -0.625342, -0.359584, -0.471411, -0.719834, -0.342381, 0.537586, 0.245298, -0.03234, -0.221054, 0.013816, -1.32057, -0.242728 },
            { -0.036778, -0.290832, -0.07506, 0.371924, 0.22344, -0.065331, -0.10023, 0.178083, 1.826541, -0.180061, 0.854501, -0.419102, -0.72634, -0.407059, -0.060702, -0.228159 },
            { -0.323442, -0.270206, -0.306933, -0.246065, -0.460149, -0.130126, -0.169085, -0.098138, -0.087296, 0.840968, 0.157679, -0.179721, -0.774627, -0.824106, 0.387794, 0.705741 },
            { 0.248236, 0.621795, -0.196461, 0.317756, 0.198366, 0.533496, 0.214316, 0.323265, 0.371235, -0.013787, -0.058105, -0.125604, 0.713792, 0.169205, 0.519842, 1.144795 },
            { -0.578405, 0.376084, -0.049715, 0.188972, -0.362326, -0.13414, -0.174004, -0.288377, -0.76691, -1.803355, -0.050012, 0.728876, 0.97279, -0.421128, -0.464637, -0.346115 },
            { -0.154854, -0.010439, -0.019127, -0.007038, -0.064217, 0.025738, -0.05432, -0.093201, 0.051065, -0.593765, -0.022676, 0.663757, 0.302355, -0.633107, -0.007217, -0.314448 },
            { -0.225519, -0.478872, -0.481443, -0.304588, 0.329637, -0.119137, -0.498535, -0.38308, 0.734612, -0.430232, -0.081376, 0.362863, 0.117293, -0.364775, 2.113578, -0.023992 },
            { 0.252793, 0.22213, 0.222888, 0.629442, 0.101846, 0.026753, 0.033935, 0.4161, -1.35709, -1.792056, -1.266264, -1.921945, -0.186286, -0.488835, 0.713857, -0.85047 },
            { -0.624023, -0.541813, -0.56336, -0.579781, -0.392836, -0.347825, -0.493462, -0.510373, -0.504002, 0.122279, -0.061224, -0.276264, 0.100206, 0.057913, 0.263167, -0.313516 },
            { 0.099302, 0.316448, 0.820501, 0.215749, -0.351343, -0.532121, -0.078455, -0.164337, -2.842188, 0.630909, 0.24887, 1.096951, 0.426819, 0.179367, 0.516917, -0.128289 },
            { 0.185905, -0.343379, -0.534088, -0.0722, 0.185844, -0.248784, -0.076333, 0.000927, 0.432776, 0.385482, -0.070764, -0.321912, -0.504946, -0.185283, 0.704858, 0.889677 },
            { -0.451935, -0.722192, -0.688941, -0.78121, -0.180003, -0.491442, -0.611348, -0.386667, -0.816887, -0.330347, 0.049732, -0.479027, 0.345007, -0.07875, 1.298116, -0.789899 },
            { 0.486164, 0.728035, -0.012339, 0.230867, -0.198182, -0.110633, 0.26841, 0.290396, -1.228046, 0.580583, 0.6671, -0.698295, 0.159867, -0.329417, 1.345036, 0.467967 },
            { 0.06139, 0.04113, 0.250035, 0.17404, 0.590744, 0.467265, 0.525582, 0.424404, 1.375786, -0.06981, -0.527855, 0.157998, -0.236478, -0.373333, 0.726418, 1.028996 },
            { 0.58344, 0.570794, -0.203254, -0.06435, -0.591001, -0.132478, -0.300065, -0.004748, -3.215055, -0.416804, -0.880113, 0.807945, -1.174578, -0.708876, -0.024742, 1.016474 }
        };

        private static readonly double[] B1 = new double[]
        {
            0.764344, -0.253748, -0.748075, -1.156092, 0.144736, 0.514405, -0.708028, 1.092421,
            0.097603, -1.465333, -0.178535, -0.729662, 1.129245, -0.879743, -0.206093, 0.266138,
            -0.446301, -0.880369, 0.224556, 0.074925, -0.723065, 0.956772, 0.805307, 1.38144
        };

        private static readonly double[,] W2 = new double[5, 24]
        {
            { -1.175978, -1.32548, 0.919307, 1.174278, 0.212332, -0.773334, 0.188456, -2.56941, -1.680734, 1.157821, 0.442888, -0.49317, -0.20347, -0.375495, -0.548947, -1.313995, 1.348041, 0.418666, -0.73015, -0.71983, 0.189225, -0.215953, -0.030136, -0.748187 },
            { -0.80299, 0.487268, 0.443028, -0.389636, -1.364923, 0.229978, 0.406862, -0.398454, 1.269222, 0.43495, -0.063509, 0.270047, -1.31703, 1.497217, 0.365311, 0.199473, -2.230221, 0.081361, 0.099583, -0.13233, -0.145029, -1.988037, -1.268456, 1.296795 },
            { 0.763675, 0.984864, -1.298122, 0.817602, 0.127481, 0.288532, -0.93942, 0.966453, -1.694623, -1.865106, -0.95438, -0.998597, 0.367211, -0.037444, 0.211653, -0.606645, 0.679892, -1.213212, 1.228692, 0.028897, -1.847959, 0.46853, 0.102357, 1.264221 },
            { 0.485954, -0.461187, -1.078981, -1.22408, 0.642581, 0.477391, 0.164541, 0.229823, 0.742903, -0.159347, 0.420559, 0.853203, 0.530601, -1.029741, 0.35112, 0.547738, -0.400984, -0.371121, -1.021476, 0.725771, -0.035487, 0.065212, 0.865306, -1.813676 },
            { -0.659745, 0.200395, 0.227724, -0.653814, -0.132199, -0.401611, -0.010286, 0.318885, -0.561403, -1.359757, -0.034302, 0.176815, -0.567555, -0.29346, -0.509679, 0.921766, 0.301933, 0.527507, -0.130197, 0.055485, 1.305671, 0.337359, -0.774072, -0.085467 }
        };

        private static readonly double[] B2 = new double[]
        {
            -0.791666, -0.357686, 1.042981, 0.208301, -0.703054
        };

        private static readonly double[,] MarkovTransition = new double[5, 5]
        {
            { 0.82, 0.10, 0.02, 0.04, 0.02 },
            { 0.10, 0.76, 0.08, 0.04, 0.02 },
            { 0.03, 0.11, 0.80, 0.04, 0.02 },
            { 0.18, 0.22, 0.15, 0.40, 0.05 },
            { 0.08, 0.07, 0.05, 0.05, 0.75 }
        };

        private const double HoltAlpha = 0.45;
        private const double HoltBeta = 0.25;
        private const double HoltHorizonS = 5.0;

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
            else if (totalRms < 0.045 && forecastRms >= 0.030 && effectiveSlope >= 0.0022 && anomScore >= 0.20)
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

        private static MlPrediction CreateGatedPrediction(double timeSeconds, double totalRms, string message)
        {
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

        private static void ScoreMahalanobis(double[] features, out double distance, out double anomalyScore)
        {
            double sqSum = 0.0;
            int count = AnomalyActiveIndices.Length;
            for (int k = 0; k < count; k++)
            {
                int idx = AnomalyActiveIndices[k];
                double diff = Math.Max(0.0, features[idx] - AnomalyMean[k]);
                double z = diff / Math.Max(1e-6, AnomalyScale[k]);
                sqSum += z * z;
            }
            distance = Math.Sqrt(sqSum / count);
            double excess = Math.Max(0.0, distance - AnomalyDeadzoneD);
            double raw = 1.0 - Math.Exp(-(excess * excess) / (2.0 * AnomalySigmaD * AnomalySigmaD));
            anomalyScore = Math.Max(0.0, Math.Min(1.0, raw));
        }

        private static double[] ForwardMlp(double[] features)
        {
            double[] xNorm = new double[InputDim];
            for (int j = 0; j < InputDim; j++)
            {
                double z = (features[j] - FeatureMean[j]) / FeatureStd[j];
                xNorm[j] = Math.Max(-8.0, Math.Min(8.0, z));
            }

            double[] h = new double[HiddenDim];
            for (int i = 0; i < HiddenDim; i++)
            {
                double sum = B1[i];
                for (int j = 0; j < InputDim; j++)
                {
                    sum += W1[i, j] * xNorm[j];
                }
                h[i] = sum > 0.0 ? sum : 0.0;
            }

            double[] logits = new double[NumClasses];
            double maxLogit = double.NegativeInfinity;
            for (int k = 0; k < NumClasses; k++)
            {
                double sum = B2[k];
                for (int i = 0; i < HiddenDim; i++)
                {
                    sum += W2[k, i] * h[i];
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
                    s += posterior[i] * MarkovTransition[i, j];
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
            holtLevel = HoltAlpha * value + (1.0 - HoltAlpha) * expected;
            double instantSlope = (holtLevel - prevLevel) / dt;
            holtTrend = HoltBeta * instantSlope + (1.0 - HoltBeta) * holtTrend;
            holtTrend = Math.Max(-0.25, Math.Min(0.25, holtTrend));

            forecastAtHorizon = Math.Max(0.0, Math.Min(1.5, holtLevel + holtTrend * HoltHorizonS));
            trendPerSecond = holtTrend;
        }
    }
}
