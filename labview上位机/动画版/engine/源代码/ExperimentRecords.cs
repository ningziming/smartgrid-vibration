using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

namespace SmartGridAnimation
{
    internal sealed class ReplayEvent
    {
        public double Time;
        public Sample Sample;
        public McuFeatureState Features;
        public McuHealthState Health;
        public long Loss;
        public long CrcErrors;
        public long WaveLoss;
        public long FeatureLoss;
    }

    internal static class ExperimentCsv
    {
        public const string PreviousHeader = "time_s,kind,sequence,wire_sequence,sample_time_s,formal,valid,has_dynamic,ax_g,ay_g,az_g,dynamic_x_g,dynamic_y_g,dynamic_z_g,peak_x_g,peak_y_g,peak_z_g,rms_x_g,rms_y_g,rms_z_g,freq_x_hz,freq_y_hz,freq_z_hz,main_freq_hz,roll_deg,pitch_deg,dominant_axis,flags,loss_count,crc_errors,wave_loss,feature_loss";
        public const string Header = PreviousHeader + ",sensor_state,sensor_error,read_errors,sampling_gaps,fft_sequence,fft_age_ms,quality,saturation";
        private static readonly string[] columns = Header.Split(',');
        public static string Number(double value) { return value.ToString("R", CultureInfo.InvariantCulture); }
        public static int Flags(McuFeatureState f)
        {
            return (f.Calibrated ? 1 : 0) | (f.AttitudeValid ? 2 : 0) | (f.MotionActive ? 4 : 0) |
                   (f.MainFrequencyValid ? 8 : 0) | (f.FrequencyXValid ? 16 : 0) |
                   (f.FrequencyYValid ? 32 : 0) | (f.FrequencyZValid ? 64 : 0) | (f.CalibrationFailed ? 128 : 0);
        }

        public static string Format(ReplayEvent e)
        {
            var v = new Dictionary<string, string>();
            v["time_s"] = Number(e.Time);
            v["kind"] = e.Sample != null ? "wave" : (e.Health != null ? "health" : "feature");
            v["loss_count"] = e.Loss.ToString(CultureInfo.InvariantCulture);
            v["crc_errors"] = e.CrcErrors.ToString(CultureInfo.InvariantCulture);
            v["wave_loss"] = e.WaveLoss.ToString(CultureInfo.InvariantCulture);
            v["feature_loss"] = e.FeatureLoss.ToString(CultureInfo.InvariantCulture);
            if (e.Sample != null)
            {
                Sample s = e.Sample;
                v["sequence"] = s.Sequence.ToString(CultureInfo.InvariantCulture);
                v["wire_sequence"] = s.WireSequence.ToString(CultureInfo.InvariantCulture);
                v["sample_time_s"] = Number(s.TimeSeconds);
                v["formal"] = s.FormalProtocol ? "1" : "0";
                v["valid"] = s.Valid ? "1" : "0";
                v["has_dynamic"] = s.HasVibration ? "1" : "0";
                Put(v, "ax_g,ay_g,az_g,dynamic_x_g,dynamic_y_g,dynamic_z_g",
                    s.Ax, s.Ay, s.Az, s.VibrationAx, s.VibrationAy, s.VibrationAz);
            }
            else if (e.Health != null)
            {
                McuHealthState h = e.Health;
                v["sequence"] = h.Sequence.ToString(CultureInfo.InvariantCulture);
                Put(v, "sensor_state,sensor_error,read_errors,sampling_gaps,fft_sequence,fft_age_ms,quality,saturation",
                    h.SensorState, h.Error, h.ReadErrors, h.Gaps, h.FftSequence, h.FftAgeMs, h.Quality, h.Saturation);
            }
            else
            {
                McuFeatureState f = e.Features;
                v["sequence"] = f.Sequence.ToString(CultureInfo.InvariantCulture);
                v["wire_sequence"] = v["sequence"];
                v["formal"] = "1"; v["valid"] = f.Valid ? "1" : "0";
                Put(v, "peak_x_g,peak_y_g,peak_z_g,rms_x_g,rms_y_g,rms_z_g,freq_x_hz,freq_y_hz,freq_z_hz,main_freq_hz,roll_deg,pitch_deg",
                    f.PeakX, f.PeakY, f.PeakZ, f.RmsX, f.RmsY, f.RmsZ,
                    f.FrequencyXHz, f.FrequencyYHz, f.FrequencyZHz, f.MainFrequencyHz, f.RollDeg, f.PitchDeg);
                v["dominant_axis"] = f.DominantAxis.ToString(CultureInfo.InvariantCulture);
                v["flags"] = Flags(f).ToString(CultureInfo.InvariantCulture);
            }
            return string.Join(",", columns.Select(c => v.ContainsKey(c) ? v[c] : "").ToArray());
        }

        private static void Put(Dictionary<string, string> v, string names, params double[] numbers)
        {
            string[] keys = names.Split(',');
            for (int i = 0; i < keys.Length; i++) v[keys[i]] = Number(numbers[i]);
        }

        public static List<ReplayEvent> Load(string path)
        {
            using (var reader = new StreamReader(path, Encoding.UTF8))
            {
                string header = reader.ReadLine();
                if (header != Header && header != PreviousHeader)
                {
                    return CsvFiles.Load(path).Select(s => new ReplayEvent { Time = s.TimeSeconds, Sample = s }).ToList();
                }
                var result = new List<ReplayEvent>();
                string[] inputColumns = header.Split(',');
                string line;
                double previous = -1;
                while ((line = reader.ReadLine()) != null)
                {
                    if (string.IsNullOrWhiteSpace(line)) continue;
                    string[] values = line.Split(',');
                    if (values.Length != inputColumns.Length) throw new InvalidDataException("Truncated experiment CSV row.");
                    var v = inputColumns.Select((c, i) => new { c, i }).ToDictionary(x => x.c, x => values[x.i]);
                    var e = new ReplayEvent { Time = D(v, "time_s"), Loss = L(v, "loss_count"),
                        CrcErrors = L(v, "crc_errors"), WaveLoss = L(v, "wave_loss"), FeatureLoss = L(v, "feature_loss") };
                    if (e.Time < 0 || e.Time < previous) throw new InvalidDataException("CSV timestamps must be monotonic.");
                    previous = e.Time;
                    if (v["kind"] == "wave")
                    {
                        e.Sample = new Sample { TimeSeconds = D(v, "sample_time_s"), Sequence = L(v, "sequence"),
                            WireSequence = (int)L(v, "wire_sequence"), FormalProtocol = B(v, "formal"),
                            Valid = B(v, "valid"), HasVibration = B(v, "has_dynamic"),
                            Ax = D(v, "ax_g"), Ay = D(v, "ay_g"), Az = D(v, "az_g"),
                            VibrationAx = D(v, "dynamic_x_g"), VibrationAy = D(v, "dynamic_y_g"), VibrationAz = D(v, "dynamic_z_g") };
                    }
                    else if (v["kind"] == "feature")
                    {
                        int flags = (int)L(v, "flags");
                        e.Features = new McuFeatureState { Sequence = L(v, "sequence"), TimeSeconds = e.Time,
                            PeakX = D(v, "peak_x_g"), PeakY = D(v, "peak_y_g"), PeakZ = D(v, "peak_z_g"),
                            RmsX = D(v, "rms_x_g"), RmsY = D(v, "rms_y_g"), RmsZ = D(v, "rms_z_g"),
                            FrequencyXHz = D(v, "freq_x_hz"), FrequencyYHz = D(v, "freq_y_hz"), FrequencyZHz = D(v, "freq_z_hz"),
                            MainFrequencyHz = D(v, "main_freq_hz"), RollDeg = D(v, "roll_deg"), PitchDeg = D(v, "pitch_deg"),
                            DominantAxis = (int)L(v, "dominant_axis"), Valid = B(v, "valid"),
                            Calibrated = (flags & 1) != 0, AttitudeValid = (flags & 2) != 0, MotionActive = (flags & 4) != 0,
                            MainFrequencyValid = (flags & 8) != 0, FrequencyXValid = (flags & 16) != 0,
                            FrequencyYValid = (flags & 32) != 0, FrequencyZValid = (flags & 64) != 0, CalibrationFailed = (flags & 128) != 0 };
                    }
                    else if (v["kind"] == "health")
                    {
                        e.Health = new McuHealthState { TimeSeconds = e.Time, Sequence = (int)L(v, "sequence"),
                            SensorState = (int)L(v, "sensor_state"), Error = (int)L(v, "sensor_error"),
                            ReadErrors = (int)L(v, "read_errors"), Gaps = (int)L(v, "sampling_gaps"),
                            FftSequence = (int)L(v, "fft_sequence"), FftAgeMs = (int)L(v, "fft_age_ms"),
                            Quality = (int)L(v, "quality"), Saturation = (int)L(v, "saturation") };
                    }
                    else throw new InvalidDataException("Unknown experiment event kind.");
                    result.Add(e);
                }
                if (result.Count == 0) throw new InvalidDataException("Experiment contains no events.");
                return result;
            }
        }

        private static bool B(Dictionary<string, string> v, string key)
        {
            if (v[key] != "0" && v[key] != "1") throw new InvalidDataException("Invalid boolean field: " + key);
            return v[key] == "1";
        }
        private static long L(Dictionary<string, string> v, string key) { return long.Parse(v[key], CultureInfo.InvariantCulture); }
        private static double D(Dictionary<string, string> v, string key)
        {
            double n = double.Parse(v[key], CultureInfo.InvariantCulture);
            if (double.IsNaN(n) || double.IsInfinity(n)) throw new InvalidDataException("Non-finite CSV value.");
            return n;
        }
    }

    // The existing serial owner records both packet types; no second COM-port consumer.
    internal sealed class ExperimentRecorder : IDisposable
    {
        private readonly object sync = new object();
        private StreamWriter telemetry;
        private StreamWriter animation;
        private StreamWriter chunks;
        private FileStream raw;
        private double lastFlush;
        public string DirectoryPath { get; private set; }
        public string Error { get; private set; }

        public ExperimentRecorder(string root, string label, DisplaySettings settings)
        {
            foreach (char c in Path.GetInvalidFileNameChars()) label = label.Replace(c, '_');
            label = label.Trim().TrimEnd('.');
            if (label.Length > 40) label = label.Substring(0, 40);
            DirectoryPath = Path.Combine(root, DateTime.Now.ToString("yyyyMMdd_HHmmss_fff") + "_" + label + "_" + Guid.NewGuid().ToString("N").Substring(0, 6));
            Directory.CreateDirectory(DirectoryPath);
            try
            {
                settings.Save(Path.Combine(DirectoryPath, "display_settings.xml"));
                File.WriteAllText(Path.Combine(DirectoryPath, "software_version.txt"),
                    "AnimationEngine=R1-20260921\r\nProtocol=V1-W20-F34-H20\r\n" +
                    "DeviceFirmware=not_verified_by_wire; record flashed build manifest separately\r\n");
                telemetry = Writer("telemetry.csv"); telemetry.WriteLine(ExperimentCsv.Header);
                animation = Writer("animation.csv");
                animation.WriteLine("time_s,wave_sequence,feature_sequence,feature_age_s,available,ready,y_active,z_active,y_output,z_output,y_clipped,z_clipped,gain_y,gain_z,noise_y_g,noise_z_g,smoothing_y_ms,smoothing_z_ms");
                chunks = Writer("serial_chunks.csv"); chunks.WriteLine("time_s,offset,length");
                raw = new FileStream(Path.Combine(DirectoryPath, "serial.bin"), FileMode.CreateNew, FileAccess.Write);
            }
            catch { Dispose(); throw; }
        }
        private StreamWriter Writer(string name) { return new StreamWriter(Path.Combine(DirectoryPath, name), false, new UTF8Encoding(true)); }
        private void WriteSafely(Action action, double time)
        {
            lock (sync)
            {
                if (telemetry == null || Error != null) return;
                try
                {
                    action();
                    if (time - lastFlush >= 1) { telemetry.Flush(); animation.Flush(); chunks.Flush(); raw.Flush(); lastFlush = time; }
                }
                catch (IOException ex) { Error = ex.Message; }
                catch (UnauthorizedAccessException ex) { Error = ex.Message; }
            }
        }
        public void Record(ReplayEvent e) { WriteSafely(() => telemetry.WriteLine(ExperimentCsv.Format(e)), e.Time); }
        public void RecordBytes(byte[] bytes, int count, double time)
        {
            WriteSafely(() => { chunks.WriteLine(ExperimentCsv.Number(time) + "," + raw.Position + "," + count); raw.Write(bytes, 0, count); }, time);
        }
        public void RecordAnimation(double time, MotionState s, bool available, bool ready, ResponsiveAnimation response, DisplaySettings settings)
        {
            WriteSafely(() => animation.WriteLine(string.Join(",", new double[] {
                time, s.Sequence, s.FeatureSequence, s.FeatureTimeSeconds < 0 ? -1 : time - s.FeatureTimeSeconds,
                available ? 1 : 0, ready ? 1 : 0, response.Y.Active ? 1 : 0, response.Z.Active ? 1 : 0,
                response.Y.Output, response.Z.Output, response.Y.Clipped ? 1 : 0, response.Z.Clipped ? 1 : 0,
                settings.GainY, settings.GainZ, settings.NoiseY, settings.NoiseZ, settings.SmoothingYMs, settings.SmoothingZMs
            }.Select(ExperimentCsv.Number).ToArray())), time);
        }
        public void Dispose()
        {
            lock (sync)
            {
                foreach (IDisposable stream in new IDisposable[] { telemetry, animation, chunks, raw })
                {
                    if (stream == null) continue;
                    try { stream.Dispose(); } catch (IOException ex) { Error = ex.Message; }
                }
                telemetry = null; animation = null; chunks = null; raw = null;
            }
        }
    }
}
