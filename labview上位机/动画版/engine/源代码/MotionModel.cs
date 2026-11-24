using System;
using System.Collections.Generic;

namespace SmartGridAnimation
{
    internal enum SourceMode
    {
        Serial,
        CsvReplay
    }

    internal sealed class SerialStatistics
    {
        public long ReceivedBytes;
        public long ValidFrames;
        public long DiscardedBytes;
        public bool Aligned;
        public double FramesPerSecond;
        public string PortName = string.Empty;
        public string ProtocolName = "-";
        public long WaveformFrames;
        public long FeatureFrames;
        public long CrcErrors;
        public long WaveformLoss;
        public long FeatureLoss;
    }

    internal sealed class Sample
    {
        public double TimeSeconds;
        public double Ax;
        public double Ay;
        public double Az;
        public long Sequence;
        public bool Valid;
        public int WireSequence = -1;
        public double VibrationAx;
        public double VibrationAy;
        public double VibrationAz;
        public bool HasVibration;
        public bool FormalProtocol;
    }

    internal sealed class McuFeatureState
    {
        public double PeakX;
        public double PeakY;
        public double PeakZ;
        public double RmsX;
        public double RmsY;
        public double RmsZ;
        public double FrequencyXHz;
        public double FrequencyYHz;
        public double FrequencyZHz;
        public double MainFrequencyHz;
        public double RollDeg;
        public double PitchDeg;
        public int DominantAxis = -1;
        public bool Calibrated;
        public bool CalibrationFailed;
        public bool AttitudeValid;
        public bool MotionActive;
        public bool MainFrequencyValid;
        public bool FrequencyXValid;
        public bool FrequencyYValid;
        public bool FrequencyZValid;
        public long Sequence;
        public DateTime TimestampUtc;
        public bool Valid;
        public double TimeSeconds;

        public McuFeatureState Clone()
        {
            return (McuFeatureState)MemberwiseClone();
        }
    }

    internal sealed class MotionState
    {
        public string Source = "-";
        public DateTime TimestampUtc;
        public long Sequence;

        public double SourceTimeSeconds;
        public double FeatureTimeSeconds = -1;
        public long FeatureSequence = -1;

        public double Ax;
        public double Ay;
        public double Az;
        public double VibrationAx;
        public double VibrationAy;
        public double VibrationAz;

        public double PeakX;
        public double PeakY;
        public double PeakZ;
        public double RmsX;
        public double RmsY;
        public double RmsZ;
        public double TotalRms;

        public double LowFrequencyHz;
        public double MainFrequencyHz;
        public double FrequencyXHz;
        public double FrequencyYHz;
        public double FrequencyZHz;
        public string DominantAxis = "-";
        public bool MotionActive;
        public bool FrequencyValid;
        public bool FrequencyXValid;
        public bool FrequencyYValid;
        public bool FrequencyZValid;

        public double RollDeg;
        public double PitchDeg;

        public bool PacketValid;
        public long PacketLossCount;
        public bool FormalProtocol;
        public bool Calibrated;
        public bool CalibrationFailed;
        public bool AttitudeValid;
        public DateTime FeatureTimestampUtc;

        public MotionState Clone()
        {
            return (MotionState)MemberwiseClone();
        }
    }

    internal sealed class HistorySnapshot
    {
        public double[] Time = new double[0];
        public double[] X = new double[0];
        public double[] Y = new double[0];
        public double[] Z = new double[0];
    }


    internal sealed class SignalProcessor
    {
        private const int FeatureWindow = 10;
        private const int FftWindow = 32;
        private const int MaxHistory = 300;

        private readonly object sync = new object();
        private readonly List<Sample> samples = new List<Sample>();
        private MotionState latest = new MotionState();
        private const int LowWindow = 128;
        private const int MaxMissedLowWindow = 4;
        private int consecutiveWaves, lowUpdateCount;
        private double lowFrequency;
        private int samplesSinceFft;
        private double cachedFrequencyX;
        private double cachedFrequencyY;
        private double cachedFrequencyZ;
        private bool cachedFrequencyXValid;
        private bool cachedFrequencyYValid;
        private bool cachedFrequencyZValid;
        private McuFeatureState mcuFeatures = new McuFeatureState();

        public MotionState AddSample(Sample sample, string source, long packetLossCount,
                                     bool healthReady = true)
        {
            lock (sync)
            {
                Sample previous = samples.Count == 0 ? null : samples[samples.Count - 1];
                samples.Add(sample);
                while (samples.Count > MaxHistory)
                {
                    samples.RemoveAt(0);
                }

                if (sample.FormalProtocol)
                {
                    latest = new MotionState();
                    latest.Source = source;
                    latest.TimestampUtc = DateTime.UtcNow;
                    latest.Sequence = sample.Sequence;
                    latest.SourceTimeSeconds = sample.TimeSeconds;
                    latest.Ax = sample.Ax;
                    latest.Ay = sample.Ay;
                    latest.Az = sample.Az;
                    latest.VibrationAx = sample.HasVibration ? sample.VibrationAx : 0.0;
                    latest.VibrationAy = sample.HasVibration ? sample.VibrationAy : 0.0;
                    latest.VibrationAz = sample.HasVibration ? sample.VibrationAz : 0.0;
                    latest.PacketValid = sample.Valid;
                    latest.PacketLossCount = packetLossCount;
                    latest.FormalProtocol = true;
                    ApplyMcuFeaturesToState(latest, mcuFeatures);
                    if (healthReady && sample.Valid && sample.HasVibration &&
                        latest.Calibrated && latest.AttitudeValid && !latest.CalibrationFailed &&
                        sample.TimeSeconds - latest.FeatureTimeSeconds <= 3.0)
                    {
                        int seqDelta = (previous != null && previous.FormalProtocol &&
                                        previous.WireSequence >= 0 && sample.WireSequence >= 0)
                            ? ((sample.WireSequence - previous.WireSequence) & 255) : 0;
                        if (previous == null || sample.TimeSeconds <= previous.TimeSeconds ||
                            sample.TimeSeconds - previous.TimeSeconds > 0.25 ||
                            (seqDelta != 1 && seqDelta != 2))
                            ResetLowFrequency();
                        consecutiveWaves = Math.Min(LowWindow, consecutiveWaves + 1);
                        if (consecutiveWaves == LowWindow && ++lowUpdateCount % 10 == 1)
                            lowFrequency = EstimateLowFrequency();
                    }
                    else ResetLowFrequency();
                    latest.LowFrequencyHz = lowFrequency;
                    return latest.Clone();
                }

                int count = Math.Min(FeatureWindow, samples.Count);
                int start = samples.Count - count;
                double meanX = Mean(start, count, 0);
                double meanY = Mean(start, count, 1);
                double meanZ = Mean(start, count, 2);

                double peakX;
                double peakY;
                double peakZ;
                double rmsX;
                double rmsY;
                double rmsZ;
                CalculateFeatureWindow(start, count, meanX, meanY, meanZ,
                    out peakX, out peakY, out peakZ, out rmsX, out rmsY, out rmsZ);

                string dominantAxis = "X";
                double dominantRms = rmsX;
                if (rmsY > dominantRms)
                {
                    dominantRms = rmsY;
                    dominantAxis = "Y";
                }
                if (rmsZ > dominantRms)
                {
                    dominantRms = rmsZ;
                    dominantAxis = "Z";
                }

                double totalRms = Math.Sqrt(rmsX * rmsX + rmsY * rmsY + rmsZ * rmsZ);
                samplesSinceFft++;
                if (samples.Count >= FftWindow && samplesSinceFft >= FeatureWindow)
                {
                    samplesSinceFft = 0;
                    CalculateFrequency("X", rmsX, out cachedFrequencyX, out cachedFrequencyXValid);
                    CalculateFrequency("Y", rmsY, out cachedFrequencyY, out cachedFrequencyYValid);
                    CalculateFrequency("Z", rmsZ, out cachedFrequencyZ, out cachedFrequencyZValid);
                }

                double mainFrequency = dominantAxis == "X" ? cachedFrequencyX :
                                       (dominantAxis == "Y" ? cachedFrequencyY : cachedFrequencyZ);
                bool mainFrequencyValid = dominantAxis == "X" ? cachedFrequencyXValid :
                                          (dominantAxis == "Y" ? cachedFrequencyYValid : cachedFrequencyZValid);

                latest = new MotionState();
                latest.Source = source;
                latest.TimestampUtc = DateTime.UtcNow;
                latest.Sequence = sample.Sequence;
                latest.SourceTimeSeconds = sample.TimeSeconds;
                latest.Ax = sample.Ax;
                latest.Ay = sample.Ay;
                latest.Az = sample.Az;
                latest.VibrationAx = sample.Ax - meanX;
                latest.VibrationAy = sample.Ay - meanY;
                latest.VibrationAz = sample.Az - meanZ;
                latest.PeakX = peakX;
                latest.PeakY = peakY;
                latest.PeakZ = peakZ;
                latest.RmsX = rmsX;
                latest.RmsY = rmsY;
                latest.RmsZ = rmsZ;
                latest.TotalRms = totalRms;
                latest.MainFrequencyHz = mainFrequency;
                latest.FrequencyXHz = cachedFrequencyX;
                latest.FrequencyYHz = cachedFrequencyY;
                latest.FrequencyZHz = cachedFrequencyZ;
                latest.DominantAxis = dominantAxis;
                latest.MotionActive = totalRms >= 0.006;
                latest.FrequencyValid = mainFrequencyValid;
                latest.FrequencyXValid = cachedFrequencyXValid;
                latest.FrequencyYValid = cachedFrequencyYValid;
                latest.FrequencyZValid = cachedFrequencyZValid;
                latest.RollDeg = 0.0;
                latest.PitchDeg = 0.0;
                latest.PacketValid = sample.Valid;
                latest.PacketLossCount = packetLossCount;
                latest.FormalProtocol = false;
                latest.Calibrated = true;
                latest.AttitudeValid = false;
                return latest.Clone();
            }
        }

        public void ApplyMcuFeatures(McuFeatureState features, long packetLossCount)
        {
            if (features == null)
            {
                return;
            }

            lock (sync)
            {
                if (!features.Valid || !features.Calibrated || !features.AttitudeValid || features.CalibrationFailed)
                    ResetLowFrequency();
                mcuFeatures = features.Clone();
                latest.PacketLossCount = packetLossCount;
                latest.FormalProtocol = true;
                ApplyMcuFeaturesToState(latest, mcuFeatures);
            }
        }

        private static void ApplyMcuFeaturesToState(MotionState state,
                                                    McuFeatureState features)
        {
            if ((features == null) || !features.Valid)
            {
                state.Calibrated = false;
                state.CalibrationFailed = false;
                state.AttitudeValid = false;
                state.MotionActive = false;
                state.FrequencyValid = false;
                state.FrequencyXValid = false;
                state.FrequencyYValid = false;
                state.FrequencyZValid = false;
                return;
            }

            state.PeakX = features.PeakX;
            state.PeakY = features.PeakY;
            state.PeakZ = features.PeakZ;
            state.RmsX = features.RmsX;
            state.RmsY = features.RmsY;
            state.RmsZ = features.RmsZ;
            state.TotalRms = Math.Sqrt(features.RmsX * features.RmsX +
                                       features.RmsY * features.RmsY +
                                       features.RmsZ * features.RmsZ);
            state.FrequencyXHz = features.FrequencyXHz;
            state.FrequencyYHz = features.FrequencyYHz;
            state.FrequencyZHz = features.FrequencyZHz;
            state.MainFrequencyHz = features.MainFrequencyHz;
            state.DominantAxis = features.DominantAxis == 0 ? "X" :
                                 (features.DominantAxis == 1 ? "Y" :
                                  (features.DominantAxis == 2 ? "Z" : "-"));
            state.MotionActive = features.MotionActive;
            state.FrequencyValid = features.MainFrequencyValid;
            state.FrequencyXValid = features.FrequencyXValid;
            state.FrequencyYValid = features.FrequencyYValid;
            state.FrequencyZValid = features.FrequencyZValid;
            state.RollDeg = features.RollDeg;
            state.PitchDeg = features.PitchDeg;
            state.Calibrated = features.Calibrated;
            state.CalibrationFailed = features.CalibrationFailed;
            state.AttitudeValid = features.AttitudeValid;
            state.FeatureTimestampUtc = features.TimestampUtc;
            state.FeatureTimeSeconds = features.TimeSeconds;
            state.FeatureSequence = features.Sequence;
        }

        public MotionState GetLatest()
        {
            lock (sync)
            {
                return latest.Clone();
            }
        }

        public HistorySnapshot GetHistory(int maximumPoints)
        {
            lock (sync)
            {
                int count = Math.Min(maximumPoints, samples.Count);
                int start = samples.Count - count;
                var result = new HistorySnapshot();
                result.Time = new double[count];
                result.X = new double[count];
                result.Y = new double[count];
                result.Z = new double[count];
                for (int i = 0; i < count; i++)
                {
                    Sample sample = samples[start + i];
                    result.Time[i] = sample.TimeSeconds;
                    result.X[i] = sample.Ax;
                    result.Y[i] = sample.Ay;
                    result.Z[i] = sample.Az;
                }
                return result;
            }
        }

        public void Reset()
        {
            lock (sync)
            {
                samples.Clear();
                ResetLowFrequency();
                latest = new MotionState();
                samplesSinceFft = 0;
                cachedFrequencyX = 0.0;
                cachedFrequencyY = 0.0;
                cachedFrequencyZ = 0.0;
                cachedFrequencyXValid = false;
                cachedFrequencyYValid = false;
                cachedFrequencyZValid = false;
                mcuFeatures = new McuFeatureState();
            }
        }

        private double Mean(int start, int count, int axis)
        {
            double sum = 0.0;
            for (int i = 0; i < count; i++)
            {
                Sample sample = samples[start + i];
                sum += axis == 0 ? sample.Ax : (axis == 1 ? sample.Ay : sample.Az);
            }
            return count == 0 ? 0.0 : sum / count;
        }

        private void CalculateFeatureWindow(
            int start,
            int count,
            double meanX,
            double meanY,
            double meanZ,
            out double peakX,
            out double peakY,
            out double peakZ,
            out double rmsX,
            out double rmsY,
            out double rmsZ)
        {
            peakX = peakY = peakZ = 0.0;
            double sumX = 0.0;
            double sumY = 0.0;
            double sumZ = 0.0;
            for (int i = 0; i < count; i++)
            {
                Sample sample = samples[start + i];
                double x = sample.Ax - meanX;
                double y = sample.Ay - meanY;
                double z = sample.Az - meanZ;
                peakX = Math.Max(peakX, Math.Abs(x));
                peakY = Math.Max(peakY, Math.Abs(y));
                peakZ = Math.Max(peakZ, Math.Abs(z));
                sumX += x * x;
                sumY += y * y;
                sumZ += z * z;
            }

            if (count == 0)
            {
                rmsX = rmsY = rmsZ = 0.0;
            }
            else
            {
                rmsX = Math.Sqrt(sumX / count);
                rmsY = Math.Sqrt(sumY / count);
                rmsZ = Math.Sqrt(sumZ / count);
            }
        }

        private void ResetLowFrequency()
        {
            consecutiveWaves = lowUpdateCount = 0;
            lowFrequency = 0;
            latest.LowFrequencyHz = 0;
        }

        // Hann-windowed vector spectrum. Search the entire observable band so a
        // high-frequency tone cannot qualify solely through its low-band leakage.
        private double EstimateLowFrequency()
        {
            int start = samples.Count - LowWindow;
            int missed = 0;
            for (int i = 1; i < LowWindow; i++)
            {
                int delta = (samples[start + i].WireSequence - samples[start + i - 1].WireSequence) & 255;
                if (delta < 1 || delta > 2) return 0;
                missed += delta - 1;
            }
            if (missed > MaxMissedLowWindow) return 0;
            double t0 = samples[start].TimeSeconds;
            double span = samples[samples.Count - 1].TimeSeconds - t0;
            double duration = span * LowWindow / (LowWindow - 1);
            if (span <= 0 || duration < 11.5 || duration > 14.2) return 0;
            double[] times = new double[LowWindow], weights = new double[LowWindow];
            double[,] wave = new double[3, LowWindow];
            double[] mean = new double[3];
            double sumWeights = 0;
            for (int i = 0; i < LowWindow; i++)
            {
                Sample s = samples[start + i];
                times[i] = s.TimeSeconds - t0;
                weights[i] = 0.5 - 0.5 * Math.Cos(2 * Math.PI * times[i] / span);
                sumWeights += weights[i];
                wave[0, i] = s.VibrationAx;
                wave[1, i] = s.VibrationAy;
                wave[2, i] = s.VibrationAz;
                for (int a = 0; a < 3; a++) mean[a] += weights[i] * wave[a, i];
            }
            double energy = 0;
            for (int a = 0; a < 3; a++)
                for (int i = 0; i < LowWindow; i++)
                {
                    double centered = wave[a, i] - mean[a] / sumWeights;
                    energy += weights[i] * centered * centered;
                    wave[a, i] = weights[i] * centered;
                }
            if (energy < sumWeights * 0.0015 * 0.0015) return 0;

            double[] power = new double[LowWindow / 2 + 1];
            int peak = 1;
            for (int k = 1; k < power.Length; k++)
            {
                double[] re = new double[3], im = new double[3];
                for (int i = 0; i < LowWindow; i++)
                {
                    double phase = 2 * Math.PI * k * times[i] / duration;
                    double cos = Math.Cos(phase), sin = Math.Sin(phase);
                    for (int a = 0; a < 3; a++)
                    {
                        re[a] += wave[a, i] * cos;
                        im[a] += wave[a, i] * sin;
                    }
                }
                for (int a = 0; a < 3; a++) power[k] += re[a] * re[a] + im[a] * im[a];
                if (power[k] > power[peak]) peak = k;
            }
            if (peak < 2 || peak >= power.Length - 1 ||
                2 * power[peak] < 0.5 * sumWeights * energy) return 0;
            double left = Math.Log(Math.Max(1e-30, power[peak - 1]));
            double mid = Math.Log(power[peak]);
            double right = Math.Log(Math.Max(1e-30, power[peak + 1]));
            double curvature = left + right - 2 * mid;
            double offset = curvature < -1e-9 ? (left - right) / (2 * curvature) : 0;
            double frequency = (peak + Math.Max(-0.5, Math.Min(0.5, offset))) / duration;
            return frequency >= 0.145 && frequency <= 1.01 ? frequency : 0;
        }

        private void CalculateFrequency(string axis, double axisRms, out double frequency, out bool valid)
        {
            const double sampleRate = 10.0;
            int start = samples.Count - FftWindow;
            var values = new double[FftWindow];
            double mean = 0.0;
            for (int i = 0; i < FftWindow; i++)
            {
                Sample sample = samples[start + i];
                double value = axis == "X" ? sample.Ax : (axis == "Y" ? sample.Ay : sample.Az);
                values[i] = value;
                mean += value;
            }
            mean /= FftWindow;

            double maxAbs = 0.0;
            double sumSquares = 0.0;
            for (int i = 0; i < FftWindow; i++)
            {
                values[i] -= mean;
                maxAbs = Math.Max(maxAbs, Math.Abs(values[i]));
                sumSquares += values[i] * values[i];
                double hann = 0.5 - 0.5 * Math.Cos(2.0 * Math.PI * i / (FftWindow - 1));
                values[i] *= hann;
            }

            double rms = Math.Sqrt(sumSquares / FftWindow);
            double crestFactor = rms > 1e-9 ? maxAbs / rms : 0.0;
            int firstBin = (int)Math.Ceiling(0.5 * FftWindow / sampleRate);
            int lastBin = (int)Math.Floor(4.0 * FftWindow / sampleRate);
            double bestMagnitude = 0.0;
            int bestBin = 0;

            for (int bin = firstBin; bin <= lastBin; bin++)
            {
                double real = 0.0;
                double imaginary = 0.0;
                for (int n = 0; n < FftWindow; n++)
                {
                    double angle = -2.0 * Math.PI * bin * n / FftWindow;
                    real += values[n] * Math.Cos(angle);
                    imaginary += values[n] * Math.Sin(angle);
                }
                double magnitude = Math.Sqrt(real * real + imaginary * imaginary);
                if (magnitude > bestMagnitude)
                {
                    bestMagnitude = magnitude;
                    bestBin = bin;
                }
            }

            frequency = bestBin * sampleRate / FftWindow;
            valid = axisRms >= 0.004 && bestMagnitude / FftWindow >= 0.0007 && crestFactor < 4.2;
            if (!valid)
            {
                frequency = 0.0;
            }
        }
    }
}
