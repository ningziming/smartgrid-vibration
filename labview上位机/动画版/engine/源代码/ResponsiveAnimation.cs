using System;
using System.IO;
using System.Linq;
using System.Collections.Generic;
using System.Xml.Serialization;

namespace SmartGridAnimation
{
    public sealed class DisplaySettings
    {
        public double GainY = 1.0;
        public double GainZ = 1.0;
        public double NoiseY = 0.003;
        public double NoiseZ = 0.003;
        public int SmoothingYMs = 60;
        public int SmoothingZMs = 60;

        public void ApplyLaboratoryProfile()
        {
            GainY = GainZ = 0.20;
            SmoothingYMs = SmoothingZMs = 60;
            // Preserve the existing noise thresholds for comparable experiments.
        }

        public void Validate()
        {
            ValidateRange(GainY, 0.01, 20.0);
            ValidateRange(GainZ, 0.01, 20.0);
            ValidateRange(NoiseY, 0.0001, 0.2);
            ValidateRange(NoiseZ, 0.0001, 0.2);
            if (!ValidSmoothing(SmoothingYMs) || !ValidSmoothing(SmoothingZMs))
                throw new InvalidDataException("Smoothing must be 40, 60 or 80 ms.");
        }

        private static bool ValidSmoothing(int value) { return value == 40 || value == 60 || value == 80; }
        private static void ValidateRange(double value, double min, double max)
        {
            if (double.IsNaN(value) || double.IsInfinity(value) || value < min || value > max)
                throw new InvalidDataException("Display setting is outside its supported range.");
        }

        public void Save(string path)
        {
            Validate();
            using (var writer = new StreamWriter(path, false))
                new XmlSerializer(typeof(DisplaySettings)).Serialize(writer, this);
        }

        public static DisplaySettings Load(string path)
        {
            if (!File.Exists(path)) return new DisplaySettings();
            using (var reader = new StreamReader(path))
            {
                var result = (DisplaySettings)new XmlSerializer(typeof(DisplaySettings)).Deserialize(reader);
                result.Validate();
                return result;
            }
        }
    }

    // This is a dimensionless response indicator, not an accelerometer position integrator.
    internal sealed class AxisResponse
    {
        public const double MaximumDisplay = 0.25;
        public const double FullScaleG = 0.10;
        private double quietSince = -1;
        private double target;
        public bool Active { get; private set; }
        public bool Clipped { get; private set; }
        public double Output { get; private set; }

        public void Feed(double accelerationG, double time, double noiseOn, double gain)
        {
            if (double.IsNaN(accelerationG) || double.IsInfinity(accelerationG)) { Reset(); return; }
            double magnitude = Math.Abs(accelerationG);
            if (magnitude >= noiseOn) { Active = true; quietSince = -1; }
            else if (magnitude < noiseOn * 0.6)
            {
                if (quietSince < 0) quietSince = time;
                if (time - quietSince >= 0.25) Active = false;
            }
            else quietSince = -1;

            // One fixed polarity for all frequencies and FFT-validity states.
            double requested = Active ? -accelerationG * MaximumDisplay * gain / FullScaleG : 0.0;
            Clipped = Math.Abs(requested) > MaximumDisplay;
            target = Math.Max(-MaximumDisplay, Math.Min(MaximumDisplay, requested));
        }

        public void Advance(double dt, int smoothingMs)
        {
            double alpha = 1.0 - Math.Exp(-Math.Max(0.0, dt) / (smoothingMs / 1000.0));
            Output += alpha * (target - Output);
        }

        public void Reset()
        {
            Active = false; Clipped = false; quietSince = -1; target = 0; Output = 0;
        }
    }

    internal sealed class ResponsiveAnimation
    {
        public readonly AxisResponse Y = new AxisResponse();
        public readonly AxisResponse Z = new AxisResponse();
        private long sequence = -1;
        private double lastInputTime = -1;

        public void Update(MotionState state, bool dataAvailable, bool ready,
                           bool paused, double dt, double sourceTime, DisplaySettings settings)
        {
            if (paused) return;
            if (!dataAvailable) { sequence = -1; return; } // Freeze and grey until data returns.
            if (!ready || !state.PacketValid) { Reset(); return; }
            if (sequence != state.Sequence)
            {
                if (lastInputTime >= 0 && (sourceTime < lastInputTime || sourceTime - lastInputTime > 0.5))
                { Y.Reset(); Z.Reset(); }
                Y.Feed(state.VibrationAy, sourceTime, settings.NoiseY, settings.GainY);
                Z.Feed(state.VibrationAz, sourceTime, settings.NoiseZ, settings.GainZ);
                sequence = state.Sequence;
                lastInputTime = sourceTime;
            }
            Y.Advance(dt, settings.SmoothingYMs);
            Z.Advance(dt, settings.SmoothingZMs);
        }

        public void Reset() { Y.Reset(); Z.Reset(); sequence = -1; lastInputTime = -1; }
    }

    internal static class DisplayFitting
    {
        public static DisplaySettings Fit(List<ReplayEvent> events, DisplaySettings current, string mode)
        {
            var samples = new List<Sample>();
            McuFeatureState feature = null;
            McuHealthState health = null, firstHealth = null;
            ReplayEvent first = events.FirstOrDefault();
            foreach (ReplayEvent e in events)
            {
                if (e.CrcErrors > first.CrcErrors || e.WaveLoss > first.WaveLoss || e.FeatureLoss > first.FeatureLoss)
                    throw new InvalidDataException("记录中存在CRC错误或丢包，请重录后拟合。");
                if (e.Features != null) feature = e.Features;
                if (e.Health != null)
                {
                    health = e.Health;
                    if (firstHealth == null) firstHealth = health;
                    if (health.ReadErrors != firstHealth.ReadErrors || health.Gaps != firstHealth.Gaps ||
                        health.Saturation != 0)
                        throw new InvalidDataException("记录含传感器读错、采样间断或饱和，不能用于拟合。");
                }
                if (e.Sample == null || !e.Sample.FormalProtocol || !e.Sample.HasVibration || !e.Sample.Valid) continue;
                if (feature == null || !feature.Valid || !feature.Calibrated || feature.CalibrationFailed ||
                    !feature.AttitudeValid || e.Time - feature.TimeSeconds > 3) continue;
                if (health != null && !health.Ready(e.Time)) continue;
                if (samples.Count > 0 && e.Sample.TimeSeconds - samples[samples.Count - 1].TimeSeconds > 0.3)
                    throw new InvalidDataException("有效数据间隔超过0.3秒，请先检查连续性。");
                samples.Add(e.Sample);
            }
            bool noise = mode == "静止噪声";
            double minimum = noise ? 55 : 15;
            if (samples.Count < minimum * 9 || samples[samples.Count - 1].TimeSeconds - samples[0].TimeSeconds < minimum)
                throw new InvalidDataException(noise ? "需要标定完成后约60秒连续正式协议静止记录。" : "需要至少15秒连续正式协议运动记录。");
            var result = new DisplaySettings { GainY = current.GainY, GainZ = current.GainZ,
                NoiseY = current.NoiseY, NoiseZ = current.NoiseZ,
                SmoothingYMs = current.SmoothingYMs, SmoothingZMs = current.SmoothingZMs };
            double[] y = samples.Select(s => Math.Abs(s.VibrationAy)).ToArray();
            double[] z = samples.Select(s => Math.Abs(s.VibrationAz)).ToArray();
            if (noise)
            {
                if (Percentile(y, 0.995) > 0.02 || Percentile(z, 0.995) > 0.02)
                    throw new InvalidDataException("静止记录波动超过0.02g；请先检查移动、姿态或重力泄漏，不扩大死区掩盖问题。");
                result.NoiseY = Math.Max(0.0002, Percentile(y, 0.995) * 1.5);
                result.NoiseZ = Math.Max(0.0002, Percentile(z, 0.995) * 1.5);
            }
            else
            {
                bool isY = mode == "Y轴增益";
                double floor = isY ? current.NoiseY : current.NoiseZ;
                double[] active = (isY ? y : z).Where(v => v >= floor).ToArray();
                if (active.Length < 30) throw new InvalidDataException("有效运动样本不足，不能拟合增益。");
                double gain = 0.70 * AxisResponse.FullScaleG / Percentile(active, 0.95);
                if (isY) result.GainY = gain; else result.GainZ = gain;
            }
            result.Validate();
            return result;
        }

        private static double Percentile(double[] values, double fraction)
        {
            double[] sorted = (double[])values.Clone(); Array.Sort(sorted);
            return sorted[(int)Math.Ceiling((sorted.Length - 1) * fraction)];
        }
    }
}
