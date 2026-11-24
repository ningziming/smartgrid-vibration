using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Drawing;
using System.Threading;
using System.Windows.Forms;

namespace SmartGridAnimation
{
    internal static class SelfTests
    {
        private static readonly List<string> results = new List<string>();
        private static int failures;

        public static int Run(string workingDirectory)
        {
            results.Clear();
            failures = 0;

            TestStatic();
            TestFrequency(1.0);
            TestFrequency(2.0);
            TestFrequency(3.0);
            TestAmplitudeIndependence();
            TestDominantAxes();
            TestAxisSpecificFrequency();
            ResponseTests.Run(Check, workingDirectory);
            TestImpactInvalidatesFrequency();
            TestLegacyPacketDecoder();
            TestLegacyStreamAlignment();
            TestFormalProtocolDecode();
            TestLowFrequency();
            TestFourGProtocol();
            TestFormalStreamRecoveryAndSequence();
            TestReliability(workingDirectory);
            TestSerialUiIsDefault();
            TestThirtyMinuteFastForward();
            TestCsvDeterminism(workingDirectory);
            TestMachineLearningPredictor();

            results.Add("SUMMARY failures=" + failures);
            string report = string.Join(Environment.NewLine, results.ToArray());
            Console.WriteLine(report);
            File.WriteAllText(Path.Combine(workingDirectory, "self_test_report.txt"), report);
            return failures == 0 ? 0 : 1;
        }

        private static void TestLowFrequency()
        {
            foreach (double f in new double[] { 0, 0.15, 0.2, 0.5, 0.8, 1.0, 2.0 })
            {
                SignalProcessor processor = new SignalProcessor();
                MotionState state = null;
                for (int i = 0; i < 150; i++)
                {
                    double t = i * 0.1 + 0.004 * Math.Sin(i);
                    if (i % 10 == 0)
                        processor.ApplyMcuFeatures(new McuFeatureState { Valid = true, Calibrated = true,
                            AttitudeValid = true, TimeSeconds = t, MainFrequencyHz = 3, MainFrequencyValid = true }, 0);
                    state = processor.AddSample(new Sample { TimeSeconds = t, WireSequence = i & 255,
                        FormalProtocol = true, HasVibration = true, Valid = true,
                        VibrationAy = 0.03 * Math.Sin(2 * Math.PI * f * t) }, "sweep", 0);
                }
                bool inBand = f >= 0.15 && f <= 1.0;
                Check("low_band_" + f.ToString(CultureInfo.InvariantCulture),
                    (inBand ? Math.Abs(state.LowFrequencyHz - f) < 0.025 : state.LowFrequencyHz == 0)
                    && state.MainFrequencyHz == 3, "low=" + state.LowFrequencyHz);
                state = processor.AddSample(new Sample { TimeSeconds = 15.2, WireSequence = 152,
                    FormalProtocol = true, Valid = true, HasVibration = true }, "gap", 2);
                Check("low_band_gap_" + f, state.LowFrequencyHz == 0, "incomplete window");
            }

            // Isolated single-frame drops (<= 4 in 128-sample window) should not wipe out the 12.8s buffer.
            SignalProcessor dropProcessor = new SignalProcessor();
            MotionState dropState = null;
            for (int i = 0; i < 155; i++)
            {
                if (i == 40 || i == 95) continue;
                double t = i * 0.1 + 0.004 * Math.Sin(i);
                if (i % 10 == 0)
                    dropProcessor.ApplyMcuFeatures(new McuFeatureState { Valid = true, Calibrated = true,
                        AttitudeValid = true, TimeSeconds = t }, 0);
                dropState = dropProcessor.AddSample(new Sample { TimeSeconds = t, WireSequence = i & 255,
                    FormalProtocol = true, HasVibration = true, Valid = true,
                    VibrationAy = 0.03 * Math.Sin(2 * Math.PI * 0.30 * t) }, "single-drop", 0);
            }
            Check("low_band_single_drop_tolerated",
                dropState != null && Math.Abs(dropState.LowFrequencyHz - 0.30) < 0.025,
                "low=" + (dropState != null ? dropState.LowFrequencyHz.ToString(CultureInfo.InvariantCulture) : "null"));

            // Exceeding the missed-frame budget inside the window must still invalidate the estimate.
            SignalProcessor heavyDrop = new SignalProcessor();
            MotionState heavyState = null;
            for (int i = 0; i < 155; i++)
            {
                if (i == 35 || i == 55 || i == 75 || i == 95 || i == 115) continue;
                double t = i * 0.1;
                if (i % 10 == 0)
                    heavyDrop.ApplyMcuFeatures(new McuFeatureState { Valid = true, Calibrated = true,
                        AttitudeValid = true, TimeSeconds = t }, 0);
                heavyState = heavyDrop.AddSample(new Sample { TimeSeconds = t, WireSequence = i & 255,
                    FormalProtocol = true, HasVibration = true, Valid = true,
                    VibrationAy = 0.03 * Math.Sin(2 * Math.PI * 0.30 * t) }, "heavy-drop", 0);
            }
            Check("low_band_excessive_drops_rejected",
                heavyState != null && heavyState.LowFrequencyHz == 0,
                "low=" + (heavyState != null ? heavyState.LowFrequencyHz.ToString(CultureInfo.InvariantCulture) : "null"));
        }

        private static void TestFourGProtocol()
        {
            byte[] wave = new byte[12];
            WriteInt16(wave, 0, -24576);
            WriteInt16(wave, 6, 24576);
            byte[] features = new byte[26];
            WriteUInt16(features, 0, 24576);
            WriteUInt16(features, 6, 8192);
            var parser = new FormalStreamParser();
            long sequence = 0;
            foreach (byte type in new byte[] { TelemetryProtocol.WaveformType, TelemetryProtocol.FeatureType })
            {
                byte[] data = CreateFormalFrame(type, 1, type == TelemetryProtocol.WaveformType ? wave : features);
                data[2] = TelemetryProtocol.FourGVersion;
                WriteUInt16(data, data.Length - 2, TelemetryProtocol.Crc16Ccitt(data, 0, data.Length - 2));
                parser.Append(data, data.Length);
                FormalTelemetryFrame frame;
                bool ok = parser.TryReadFrame(out frame);
                ParsedTelemetry p = ok ? TelemetryPacketDecoder.Decode(frame, 1, ref sequence) : null;
                Check("four_g_frame_" + type, ok && (p.Sample != null ?
                    p.Sample.Ax == 3.0 && p.Sample.VibrationAx == -3.0 :
                    p.Features.PeakX == 3.0 && p.Features.RmsX == 1.0), "8192 counts/g");
            }
        }

        // Test harness: one invariant-culture vector per line, preserving stream state.
        internal static int TestModelVectors(string path)
        {
            var predictor = new MlStatePredictor(path);
            Console.Error.WriteLine(predictor.ModelSource);
            string line;
            while ((line = Console.ReadLine()) != null)
            {
                double[] row = Array.ConvertAll(line.Split(','), x => double.Parse(x, CultureInfo.InvariantCulture));
                double[] vec = new double[16];
                Array.Copy(row, 1, vec, 0, 16);
                MlPrediction p = predictor.PredictFromVector(row[0], vec, true, true, true, 0);
                double[] result = { (int)p.Regime, (int)p.AlertLevel, p.IsPredictiveEarlyWarning ? 1 : 0,
                    p.AnomalyScore, p.ForecastRms5sG, p.Probabilities[0], p.Probabilities[1],
                    p.Probabilities[2], p.Probabilities[3], p.Probabilities[4] };
                Console.WriteLine(string.Join(",", Array.ConvertAll(result, x => x.ToString("R", CultureInfo.InvariantCulture))));
            }
            return 0;
        }

        private static void TestStatic()
        {
            MotionState state = RunScenario(0.0, 0.0, "Y", false);
            Check("static_rms_green", state.TotalRms < 0.02,
                "totalRms=" + state.TotalRms.ToString("F6", CultureInfo.InvariantCulture));
            Check("static_frequency_invalid", !state.FrequencyValid,
                "frequencyValid=" + state.FrequencyValid);
        }

        private static void TestFrequency(double requestedFrequency)
        {
            MotionState state = RunScenario(requestedFrequency, 0.04, "Y", false);
            double error = Math.Abs(state.MainFrequencyHz - requestedFrequency);
            Check("frequency_" + requestedFrequency.ToString("F0") + "Hz",
                state.FrequencyValid && error <= 0.3125 + 1e-9,
                string.Format(CultureInfo.InvariantCulture,
                    "estimated={0:F4}Hz error={1:F4}Hz valid={2}",
                    state.MainFrequencyHz, error, state.FrequencyValid));
        }

        private static void TestAmplitudeIndependence()
        {
            MotionState low = RunScenario(2.0, 0.02, "Y", false);
            MotionState high = RunScenario(2.0, 0.08, "Y", false);
            bool frequencyStable = Math.Abs(low.MainFrequencyHz - high.MainFrequencyHz) < 1e-9;
            bool amplitudeChanged = high.RmsY > low.RmsY * 2.5 && high.PeakY > low.PeakY * 2.5;
            Check("amplitude_changes_peak_rms_not_frequency", frequencyStable && amplitudeChanged,
                string.Format(CultureInfo.InvariantCulture,
                    "fLow={0:F3} fHigh={1:F3} rmsLow={2:F4} rmsHigh={3:F4}",
                    low.MainFrequencyHz, high.MainFrequencyHz, low.RmsY, high.RmsY));
        }

        private static void TestDominantAxes()
        {
            MotionState y = RunScenario(1.0, 0.05, "Y", false);
            MotionState z = RunScenario(1.0, 0.05, "Z", false);
            Check("dominant_axis_y", y.DominantAxis == "Y", "axis=" + y.DominantAxis);
            Check("dominant_axis_z", z.DominantAxis == "Z", "axis=" + z.DominantAxis);
        }

        private static void TestAxisSpecificFrequency()
        {
            MotionState y = RunScenario(2.0, 0.05, "Y", false);
            MotionState z = RunScenario(1.0, 0.05, "Z", false);
            bool passed = y.FrequencyYValid && Math.Abs(y.FrequencyYHz - 2.0) <= 0.3125 &&
                          !y.FrequencyXValid && !y.FrequencyZValid &&
                          z.FrequencyZValid && Math.Abs(z.FrequencyZHz - 1.0) <= 0.3125 &&
                          !z.FrequencyXValid && !z.FrequencyYValid;
            Check("axis_specific_frequency", passed,
                string.Format(CultureInfo.InvariantCulture,
                    "Y={0:F3}/{1} Z={2:F3}/{3}",
                    y.FrequencyYHz, y.FrequencyYValid,
                    z.FrequencyZHz, z.FrequencyZValid));
        }


        private static void TestImpactInvalidatesFrequency()
        {
            var processor = new SignalProcessor();
            MotionState state = new MotionState();
            double maximumPeak = 0.0;
            for (int i = 0; i < 160; i++)
            {
                var sample = new Sample();
                sample.TimeSeconds = i / 10.0;
                sample.Ax = 0.0;
                sample.Ay = i == 145 ? 0.4 : 0.0;
                sample.Az = 1.0;
                sample.Sequence = i;
                sample.Valid = true;
                state = processor.AddSample(sample, "SelfTest", 0);
                maximumPeak = Math.Max(maximumPeak, state.PeakY);
            }
            Check("impact_peak_and_frequency_invalid", maximumPeak > 0.2 && !state.FrequencyValid,
                string.Format(CultureInfo.InvariantCulture,
                    "frequency={0:F3} valid={1} maxPeakY={2:F3}",
                    state.MainFrequencyHz, state.FrequencyValid, maximumPeak));
        }

        private static void TestCsvDeterminism(string workingDirectory)
        {
            string directory = Path.Combine(workingDirectory, "test_csv");
            CsvFiles.GenerateExamples(directory);
            string path = Path.Combine(directory, "周期摆动_2Hz.csv");
            List<Sample> first = CsvFiles.Load(path);
            List<Sample> second = CsvFiles.Load(path);
            bool identical = first.Count == second.Count;
            if (identical)
            {
                for (int i = 0; i < first.Count; i++)
                {
                    if (first[i].TimeSeconds != second[i].TimeSeconds ||
                        first[i].Ax != second[i].Ax ||
                        first[i].Ay != second[i].Ay ||
                        first[i].Az != second[i].Az)
                    {
                        identical = false;
                        break;
                    }
                }
            }
            Check("csv_replay_deterministic", identical, "rows=" + first.Count);
        }

        private static void TestLegacyPacketDecoder()
        {
            byte[] frame = { 0x40, 0x00, 0xE0, 0x00, 0x00, 0x00, 25, 50 };
            Sample sample = LegacyPacketDecoder.Decode(frame, 1.2, 7);
            bool passed = Math.Abs(sample.Ax - 1.0) < 1e-12 &&
                          Math.Abs(sample.Ay + 0.5) < 1e-12 &&
                          Math.Abs(sample.Az) < 1e-12 &&
                          sample.Sequence == 7;
            Check("legacy_8byte_decode", passed,
                string.Format(CultureInfo.InvariantCulture,
                    "ax={0:F3} ay={1:F3} az={2:F3} seq={3}",
                    sample.Ax, sample.Ay, sample.Az, sample.Sequence));
        }

        private static void TestLegacyStreamAlignment()
        {
            var parser = new LegacyStreamParser();
            var bytes = new List<byte>();
            bytes.Add(0x99);
            bytes.Add(0x88);
            bytes.Add(0x77);
            for (int i = 0; i < 5; i++)
            {
                bytes.AddRange(CreateLegacyFrame((short)(1000 + i), (short)(-500 - i), 120, 31, 25));
            }
            byte[] stream = bytes.ToArray();
            parser.Append(stream, stream.Length);

            int decoded = 0;
            byte[] frame;
            short firstAx = 0;
            while (parser.TryReadFrame(out frame))
            {
                if (decoded == 0)
                {
                    firstAx = (short)((frame[0] << 8) | frame[1]);
                }
                decoded++;
            }

            bool passed = parser.Aligned && decoded == 5 && parser.ValidFrameCount == 5 &&
                          parser.DiscardedBytes == 3 && firstAx == 1000;
            Check("legacy_stream_auto_alignment", passed,
                string.Format(CultureInfo.InvariantCulture,
                    "aligned={0} decoded={1} discarded={2} firstAx={3}",
                    parser.Aligned, decoded, parser.DiscardedBytes, firstAx));
        }

        private static void TestFormalProtocolDecode()
        {
            byte[] wavePayload = new byte[TelemetryProtocol.WaveformPayloadLength];
            WriteInt16(wavePayload, 0, 1638);
            WriteInt16(wavePayload, 2, -819);
            WriteInt16(wavePayload, 4, 4096);
            WriteInt16(wavePayload, 6, 100);
            WriteInt16(wavePayload, 8, -200);
            WriteInt16(wavePayload, 10, 16384);
            byte[] wave = CreateFormalFrame(TelemetryProtocol.WaveformType, 7, wavePayload);

            byte[] featurePayload = new byte[TelemetryProtocol.FeaturePayloadLength];
            WriteUInt16(featurePayload, 0, 1000);
            WriteUInt16(featurePayload, 2, 2000);
            WriteUInt16(featurePayload, 4, 3000);
            WriteUInt16(featurePayload, 6, 400);
            WriteUInt16(featurePayload, 8, 500);
            WriteUInt16(featurePayload, 10, 600);
            WriteUInt16(featurePayload, 12, 125);
            WriteUInt16(featurePayload, 14, 250);
            WriteUInt16(featurePayload, 16, 375);
            WriteUInt16(featurePayload, 18, 250);
            WriteInt16(featurePayload, 20, 1234);
            WriteInt16(featurePayload, 22, -567);
            featurePayload[24] = 1;
            featurePayload[25] = 0x7F;
            byte[] feature = CreateFormalFrame(TelemetryProtocol.FeatureType, 9, featurePayload);

            var parser = new HybridStreamParser();
            parser.Append(wave, wave.Length);
            parser.Append(feature, feature.Length);
            long outputSequence = 0;
            ParsedTelemetry first;
            ParsedTelemetry second;
            bool firstOk = parser.TryRead(out first, 1.0, ref outputSequence);
            bool secondOk = parser.TryRead(out second, 1.1, ref outputSequence);
            featurePayload[25] = 0x80;
            byte[] failedFeatureBytes = CreateFormalFrame(
                TelemetryProtocol.FeatureType, 10, featurePayload);
            var failedFrame = new FormalTelemetryFrame();
            failedFrame.Type = TelemetryProtocol.FeatureType;
            failedFrame.Sequence = 10;
            failedFrame.Bytes = failedFeatureBytes;
            ParsedTelemetry failedCalibration = TelemetryPacketDecoder.Decode(
                failedFrame, 1.2, ref outputSequence);
            bool passed = firstOk && secondOk && parser.Mode == SerialProtocolMode.Formal &&
                          first.Sample != null && first.Sample.FormalProtocol &&
                          Math.Abs(first.Sample.VibrationAx - 1638.0 / 16384.0) < 1e-12 &&
                          Math.Abs(first.Sample.Az - 1.0) < 1e-12 &&
                          second.Features != null && second.Features.Calibrated &&
                          !second.Features.CalibrationFailed &&
                          second.Features.AttitudeValid && second.Features.MainFrequencyValid &&
                          second.Features.DominantAxis == 1 &&
                          Math.Abs(second.Features.FrequencyYHz - 2.5) < 1e-12 &&
                          Math.Abs(second.Features.RollDeg - 12.34) < 1e-12 &&
                          Math.Abs(second.Features.PitchDeg + 5.67) < 1e-12 &&
                          failedCalibration.Features.CalibrationFailed &&
                          !failedCalibration.Features.Calibrated;
            Check("formal_wave_and_feature_decode", passed,
                string.Format(CultureInfo.InvariantCulture,
                    "mode={0} wave={1} feature={2} fy={3:F2} roll={4:F2}",
                    parser.Mode,
                    first != null && first.Sample != null,
                    second != null && second.Features != null,
                    second != null && second.Features != null ? second.Features.FrequencyYHz : -1.0,
                    second != null && second.Features != null ? second.Features.RollDeg : -1.0));
        }

        private static void TestFormalStreamRecoveryAndSequence()
        {
            byte[] payload = new byte[TelemetryProtocol.WaveformPayloadLength];
            byte[] bad = CreateFormalFrame(TelemetryProtocol.WaveformType, 20, payload);
            bad[10] ^= 0x40;
            byte[] seq254 = CreateFormalFrame(TelemetryProtocol.WaveformType, 254, payload);
            byte[] seq255 = CreateFormalFrame(TelemetryProtocol.WaveformType, 255, payload);
            byte[] seq0 = CreateFormalFrame(TelemetryProtocol.WaveformType, 0, payload);
            byte[] seq2 = CreateFormalFrame(TelemetryProtocol.WaveformType, 2, payload);

            var parser = new FormalStreamParser();
            parser.Append(new byte[] { 0x13, 0xAA, 0x10, 0x20 }, 4);
            parser.Append(bad, bad.Length);
            parser.Append(seq254, 7);
            FormalTelemetryFrame frame;
            bool truncatedWaits = !parser.TryReadFrame(out frame);
            parser.Append(SubArray(seq254, 7, seq254.Length - 7), seq254.Length - 7);
            parser.Append(seq255, seq255.Length);
            parser.Append(seq0, seq0.Length);
            parser.Append(seq2, seq2.Length);

            int decoded = 0;
            while (parser.TryReadFrame(out frame))
            {
                decoded++;
            }

            bool passed = truncatedWaits && decoded == 4 && parser.CrcErrors == 1 &&
                          parser.WaveformFrames == 4 && parser.WaveformLoss == 1 &&
                          parser.DiscardedBytes >= 4;
            Check("formal_crc_truncation_resync_multiframe_wrap", passed,
                string.Format(CultureInfo.InvariantCulture,
                    "decoded={0} crc={1} loss={2} discarded={3}",
                    decoded, parser.CrcErrors, parser.WaveformLoss, parser.DiscardedBytes));
        }

        private static void TestReliability(string directory)
        {
            var parser = new HybridStreamParser();
            byte[] noise = new byte[128];
            parser.Append(noise, noise.Length);
            ParsedTelemetry parsed;
            long sequence = 0;
            Check("formal_never_falls_back_on_noise", !parser.TryRead(out parsed, 0, ref sequence) &&
                parser.Mode == SerialProtocolMode.Formal && !parser.Aligned, "No plausible fake legacy samples.");
            byte[] payload = new byte[] {1, 0, 0, 3, 0, 2, 0, 9, 7, 208, 7, 0};
            byte[] health = CreateFormalFrame(3, 255, payload, TelemetryProtocol.FourGVersion);
            Check("c_encoder_csharp_crc_agree", BitConverter.ToString(health).Replace("-", "") ==
                "AA550203FF0C010000030002000907D007003987", "Golden frame emitted by compiled telemetry.c.");
            parser.Append(health, 9);
            Check("health_truncation_waits", !parser.TryRead(out parsed, 10, ref sequence), "Wait for complete CRC.");
            byte[] remaining = SubArray(health, 9, health.Length - 9);
            parser.Append(remaining, remaining.Length);
            bool received = parser.TryRead(out parsed, 10, ref sequence);
            McuHealthState h = received ? parsed.Health : new McuHealthState();
            Check("health_decode_and_age", received && h.ReadErrors == 3 && h.Gaps == 2 &&
                h.FftSequence == 9 && h.FftAgeMs == 2000 && h.Ready(10.5) &&
                h.FftFresh(10.5) && !h.FftFresh(11.1) && !h.Ready(13.1), "FFT age grows between packets.");
            h.SensorState = 2;
            Check("sensor_fault_blocks_animation", !h.Ready(10.1), "No invalid zero motion presented as normal.");
            string path = Path.Combine(directory, "health_roundtrip.csv");
            File.WriteAllLines(path, new string[] { ExperimentCsv.Header,
                ExperimentCsv.Format(new ReplayEvent { Time = 10, Health = h }) });
            McuHealthState replay = ExperimentCsv.Load(path)[0].Health;
            Check("health_record_replay", replay.SensorState == 2 && replay.ReadErrors == 3 &&
                replay.FftAgeMs == 2000 && replay.Sequence == 255, "Quality fields survive CSV replay.");
            var binding = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
            using (var form = new MainForm())
            {
                form.ShowInTaskbar = false;
                form.StartPosition = FormStartPosition.Manual;
                form.Location = new Point(-20000, -20000);
                form.Show();
                var engine = (DataEngine)typeof(MainForm).GetField("engine", binding).GetValue(form);
                engine.LoadCsv(path);
                ((ComboBox)typeof(MainForm).GetField("sourceCombo", binding).GetValue(form)).SelectedIndex = 1;
                typeof(MainForm).GetField("loadedCsvPath", binding).SetValue(form, path);
                ((Button)typeof(MainForm).GetField("startButton", binding).GetValue(form)).PerformClick();
                var watch = System.Diagnostics.Stopwatch.StartNew();
                while (watch.ElapsedMilliseconds < 400) { Application.DoEvents(); Thread.Sleep(5); }
                string status = ((Label)typeof(MainForm).GetField("statusBadge", binding).GetValue(form)).Text;
                var top = (ConductorViewControl)typeof(MainForm).GetField("topView", binding).GetValue(form);
                Check("health_only_fault_reaches_ui", status == "传感器故障·重试中" && !top.DataAvailable,
                    "No waveform required to distinguish sensor failure from calibration.");
                string detail = ((Label)typeof(MainForm).GetField("statusDetail", binding).GetValue(form)).Text;
                Check("health_status_does_not_accumulate", detail.Split('\n').Length <= 3,
                    "Repeated UI ticks replace status rather than appending forever.");
                using (var bitmap = new Bitmap(form.Width, form.Height))
                {
                    form.DrawToBitmap(bitmap, new Rectangle(Point.Empty, form.Size));
                    bitmap.Save(Path.Combine(directory, "ui_sensor_fault.png"));
                }
                form.Close();
            }
            var formal = new FormalStreamParser();
            foreach (byte seq in new byte[] {255, 0, 2})
            {
                byte[] f = CreateFormalFrame(3, seq, payload);
                formal.Append(f, f.Length);
                FormalTelemetryFrame output;
                formal.TryReadFrame(out output);
            }
            Check("health_sequence_independent_wrap", formal.HealthLoss == 1 && formal.FeatureLoss == 0 &&
                formal.WaveformLoss == 0, "Health does not increment waveform/feature loss.");
            parser.RequestedMode = SerialProtocolMode.Legacy8Byte;
            parser.Reset();
            Check("legacy_requires_explicit_choice", parser.Mode == SerialProtocolMode.Legacy8Byte,
                "Legacy compatibility remains selectable.");
            string oldPath = Path.Combine(directory, "previous_record.csv");
            string row = ExperimentCsv.Format(new ReplayEvent { Time = 0,
                Sample = new Sample { TimeSeconds = 0, Ax = 0.125, Valid = true } });
            string[] cells = row.Split(',');
            File.WriteAllLines(oldPath, new string[] { ExperimentCsv.PreviousHeader,
                string.Join(",", cells, 0, ExperimentCsv.PreviousHeader.Split(',').Length) });
            Check("previous_csv_schema_preserved", ExperimentCsv.Load(oldPath)[0].Sample.Ax == 0.125,
                "Old experiment records still load without health fields.");
        }

        private static byte[] CreateFormalFrame(byte type, byte sequence, byte[] payload, byte version = TelemetryProtocol.Version)
        {
            byte[] frame = new byte[6 + payload.Length + 2];
            frame[0] = TelemetryProtocol.Header0;
            frame[1] = TelemetryProtocol.Header1;
            frame[2] = version;
            frame[3] = type;
            frame[4] = sequence;
            frame[5] = (byte)payload.Length;
            Buffer.BlockCopy(payload, 0, frame, 6, payload.Length);
            ushort crc = TelemetryProtocol.Crc16Ccitt(frame, 0, frame.Length - 2);
            frame[frame.Length - 2] = (byte)(crc >> 8);
            frame[frame.Length - 1] = (byte)crc;
            return frame;
        }

        private static byte[] SubArray(byte[] source, int offset, int count)
        {
            byte[] result = new byte[count];
            Buffer.BlockCopy(source, offset, result, 0, count);
            return result;
        }

        private static void WriteInt16(byte[] target, int offset, short value)
        {
            WriteUInt16(target, offset, unchecked((ushort)value));
        }

        private static void WriteUInt16(byte[] target, int offset, ushort value)
        {
            target[offset] = (byte)(value >> 8);
            target[offset + 1] = (byte)value;
        }

        private static byte[] CreateLegacyFrame(short ax, short ay, short az, byte temperature, byte fraction)
        {
            return new byte[]
            {
                (byte)((ushort)ax >> 8), (byte)ax,
                (byte)((ushort)ay >> 8), (byte)ay,
                (byte)((ushort)az >> 8), (byte)az,
                temperature, fraction
            };
        }

        private static void TestSerialUiIsDefault()
        {
            using (var form = new MainForm())
            {
                bool passed = form.SelectedSourceName == "串口实时" &&
                              !form.ContainsSimulationSource &&
                              form.SerialControlsVisible;
                Check("serial_ui_default_no_simulation", passed,
                    string.Format("source={0} containsSimulation={1} serialVisible={2}",
                        form.SelectedSourceName,
                        form.ContainsSimulationSource,
                        form.SerialControlsVisible));
            }
        }

        private static void TestThirtyMinuteFastForward()
        {
            var processor = new SignalProcessor();
            MotionState state = new MotionState();
            for (int i = 0; i < 18000; i++)
            {
                double time = i / 10.0;
                var sample = new Sample();
                sample.TimeSeconds = time;
                sample.Ax = 0.005 * Math.Sin(2.0 * Math.PI * time);
                sample.Ay = 0.035 * Math.Sin(2.0 * Math.PI * time + Math.PI / 5.0);
                sample.Az = 1.0 + 0.020 * Math.Sin(2.0 * Math.PI * time);
                sample.Sequence = i;
                sample.Valid = true;
                state = processor.AddSample(sample, "LongRun", 0);
            }
            HistorySnapshot history = processor.GetHistory(100);
            bool passed = state.Sequence == 17999 && history.X.Length == 100 && state.FrequencyValid;
            Check("thirty_minute_fast_forward", passed,
                string.Format(CultureInfo.InvariantCulture,
                    "sequence={0} history={1} frequency={2:F3}",
                    state.Sequence, history.X.Length, state.MainFrequencyHz));
        }

        private static void TestMachineLearningPredictor()
        {
            var predictor = new MlStatePredictor();
            double[] stillVec = new double[]
            {
                0.0014, 0.0014, 0.0019, 0.0027, 0.0038, 0.0038, 0.0052, 0.0052,
                2.5, 1.8, 0.0, 0.0, 0.42, 0.96, 0.2, 0.0
            };
            MlPrediction stillPred = predictor.PredictFromVector(1.0, stillVec, true, true, true, 0);
            Check("ml_stationary_normal",
                stillPred.Regime == MlRegime.Stationary &&
                stillPred.AlertLevel == MlAlertLevel.Normal &&
                stillPred.AnomalyScore < 0.05 &&
                !stillPred.GatedByHardware,
                string.Format(CultureInfo.InvariantCulture,
                    "regime={0} alert={1} anom={2:F4}",
                    stillPred.Regime, stillPred.AlertLevel, stillPred.AnomalyScore));

            predictor.Reset();
            double[] gallopVec = new double[]
            {
                0.035, 0.110, 0.095, 0.149, 0.080, 0.240, 0.210, 0.240,
                2.2, 1.9, 1.8, 0.75, 0.53, 0.99, 1.5, 0.02
            };
            MlPrediction gallopPred = predictor.PredictFromVector(2.0, gallopVec, true, true, true, 0);
            Check("ml_galloping_warning_or_critical",
                gallopPred.Regime == MlRegime.Galloping &&
                (gallopPred.AlertLevel == MlAlertLevel.Warning || gallopPred.AlertLevel == MlAlertLevel.Critical) &&
                gallopPred.AnomalyScore > 0.75,
                string.Format(CultureInfo.InvariantCulture,
                    "regime={0} alert={1} anom={2:F4}",
                    gallopPred.Regime, gallopPred.AlertLevel, gallopPred.AnomalyScore));

            predictor.Reset();
            double[] impactVec = new double[]
            {
                0.030, 0.045, 0.040, 0.067, 0.090, 0.280, 0.180, 0.280,
                6.2, 7.5, 0.0, 0.0, 0.53, 0.99, 1.2, 0.06
            };
            MlPrediction impactPred = predictor.PredictFromVector(3.0, impactVec, true, true, true, 0);
            Check("ml_transient_impact_critical",
                impactPred.Regime == MlRegime.TransientImpact &&
                impactPred.AlertLevel == MlAlertLevel.Critical,
                string.Format(CultureInfo.InvariantCulture,
                    "regime={0} alert={1} anom={2:F4}",
                    impactPred.Regime, impactPred.AlertLevel, impactPred.AnomalyScore));

            predictor.Reset();
            bool sawPredictiveEarlyWarning = false;
            for (int step = 0; step < 15; step++)
            {
                double t = step * 1.0;
                double ry = step < 3 ? 0.0015 : (0.0015 + (step - 2) * 0.0040);
                double rz = step < 3 ? 0.0018 : (0.0018 + (step - 2) * 0.0022);
                double rx = 0.25 * ry;
                double trms = Math.Sqrt(rx * rx + ry * ry + rz * rz);
                double[] rampVec = new double[]
                {
                    rx, ry, rz, trms, rx * 1.45, ry * 1.45, rz * 1.45, Math.Max(ry, rz) * 1.45,
                    1.45, 1.6, step >= 4 ? 1.5 : 0.0, step >= 4 ? 0.75 : 0.0,
                    ry / (ry + rz + 0.0005), (2.0 * ry * rz) / (ry * ry + rz * rz + 1e-6),
                    0.3, step < 3 ? 0.0 : 0.0046
                };
                MlPrediction p = predictor.PredictFromVector(t, rampVec, true, true, true, 0);
                if (trms < 0.045 && p.IsPredictiveEarlyWarning && p.ForecastRms5sG > trms)
                {
                    sawPredictiveEarlyWarning = true;
                }
            }
            Check("ml_predictive_5s_early_warning", sawPredictiveEarlyWarning,
                "5s Holt forecast triggers predictive warning before static 0.045g threshold.");

            MlPrediction gatedPred = predictor.PredictFromVector(10.0, gallopVec, false, true, false, 0);
            Check("ml_hardware_gate_blocks_false_inference",
                gatedPred.GatedByHardware && gatedPred.Confidence == 0.0,
                "Uncalibrated/faulted state is gated.");
        }

        private static MotionState RunScenario(double frequency, double amplitude, string axis, bool impact)
        {
            var processor = new SignalProcessor();
            MotionState state = new MotionState();
            for (int i = 0; i < 160; i++)
            {
                double time = i / 10.0;
                double wave = frequency > 0.0 ? Math.Sin(2.0 * Math.PI * frequency * time) : 0.0;
                var sample = new Sample();
                sample.TimeSeconds = time;
                sample.Ax = axis == "X" ? amplitude * wave : 0.0;
                sample.Ay = axis == "Y" ? amplitude * wave : 0.0;
                sample.Az = 1.0 + (axis == "Z" ? amplitude * wave : 0.0);
                if (impact && i == 145)
                {
                    sample.Ay += 0.4;
                }
                sample.Sequence = i;
                sample.Valid = true;
                state = processor.AddSample(sample, "SelfTest", 0);
            }
            return state;
        }

        private static void Check(string name, bool passed, string detail)
        {
            results.Add((passed ? "PASS " : "FAIL ") + name + " | " + detail);
            if (!passed)
            {
                failures++;
            }
        }
    }
}
