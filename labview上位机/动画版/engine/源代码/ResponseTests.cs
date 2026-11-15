using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading;
using System.Windows.Forms;

namespace SmartGridAnimation
{
    internal static class ResponseTests
    {
        public static void Run(Action<string, bool, string> check, string directory)
        {
            var settings = new DisplaySettings();
            var laboratory = new DisplaySettings { GainY = 2, GainZ = 3,
                NoiseY = 0.0011, NoiseZ = 0.0022, SmoothingYMs = 80 };
            laboratory.ApplyLaboratoryProfile();
            check("laboratory_profile_preserves_noise", laboratory.GainY == 0.2 && laboratory.GainZ == 0.2 &&
                laboratory.NoiseY == 0.0011 && laboratory.NoiseZ == 0.0022 &&
                laboratory.SmoothingYMs == 60 && laboratory.SmoothingZMs == 60,
                "Fixed 0.20 gains / 60ms smoothing, no threshold fitting.");
            var animation = new ResponsiveAnimation();
            var state = new MotionState { PacketValid = true, Sequence = 1, VibrationAy = 0.08, VibrationAz = -0.02,
                FormalProtocol = true, Calibrated = true, AttitudeValid = true, RmsY = 0, RmsZ = 0,
                MotionActive = false, FrequencyYValid = false };
            animation.Update(state, true, true, false, 0.04, 0.0, settings);
            check("independent_axes_no_rms_fft_gate", animation.Y.Output < 0 && animation.Z.Output > 0 && animation.Z.Active,
                "Weak Z responds with zero RMS and invalid FFT; strong Y does not suppress it.");
            double y = animation.Y.Output, z = animation.Z.Output;
            animation.Update(state, false, true, false, 1, 1, settings);
            check("no_data_freezes_output", animation.Y.Output == y && animation.Z.Output == z, "Frozen output, render grey.");
            animation.Update(state, true, true, true, 1, 1, settings);
            check("pause_freezes_output", animation.Y.Output == y && animation.Z.Output == z, "No smoothing while paused.");
            state.Sequence++; state.FrequencyYValid = true; state.FrequencyYHz = 37;
            animation.Update(state, true, true, false, 0.04, 0.1, settings);
            check("fft_switch_does_not_reverse_or_shrink", animation.Y.Output < y, "Same target despite 37 Hz FFT becoming valid.");
            animation.Update(state, true, false, false, 0.04, 0.2, settings);
            check("invalid_calibration_or_attitude_stops", animation.Y.Output == 0 && animation.Z.Output == 0, "Unsafe state clears both axes.");
            state.Sequence++; state.VibrationAy = 0; state.VibrationAz = 0; state.VibrationAx = 1;
            animation.Update(state, true, true, false, 0.04, 0.3, settings);
            check("x_does_not_drive_transverse_views", !animation.Y.Active && !animation.Z.Active, "X remains longitudinal only.");

            var axis = new AxisResponse();
            axis.Feed(0.002, 0, 0.003, 1); axis.Advance(0.1, 60);
            check("noise_does_not_open_axis", !axis.Active && axis.Output == 0, "Per-axis on threshold.");
            axis.Feed(0.01, 0.1, 0.003, 1); axis.Advance(0.1, 60);
            double positiveAccelerationResponse = axis.Output;
            axis.Feed(-0.01, 0.2, 0.003, 1); axis.Advance(1, 60);
            check("fixed_response_polarity", positiveAccelerationResponse < 0 && axis.Output > 0, "One polarity for transient and periodic signals.");
            axis.Feed(0, 0.3, 0.003, 1); axis.Feed(0, 0.6, 0.003, 1); axis.Advance(0.8, 60);
            check("noise_hysteresis_release", !axis.Active && Math.Abs(axis.Output) < 0.000001, "Quiet release after 250 ms and finite smoothing.");
            axis.Feed(1, 1, 0.003, 20); axis.Advance(1, 40);
            check("finite_display_saturation", axis.Clipped && Math.Abs(axis.Output) <= 0.25, "Limit applies to display only.");
            var fast = new AxisResponse(); var slow = new AxisResponse();
            fast.Feed(0.04, 0, 0.003, 1); slow.Feed(0.04, 0, 0.003, 1);
            fast.Advance(0.04, 40); slow.Advance(0.04, 80);
            check("smoothing_candidates_ordered", Math.Abs(fast.Output) > Math.Abs(slow.Output), "40ms responds faster than 80ms.");

            TestRecords(check, directory);
            TestFitting(check);
            TestLiveReplayUi(check, directory);
            RenderUi(check, directory);
        }

        private static List<ReplayEvent> Fixture(double duration)
        {
            var events = new List<ReplayEvent>();
            for (int i = 0; i <= (int)(duration * 10); i++)
            {
                double time = i / 10.0;
                if (i % 10 == 0)
                    events.Add(new ReplayEvent { Time = time, Features = new McuFeatureState {
                        Sequence = (i / 10) & 255, TimeSeconds = time, Valid = true, Calibrated = true, AttitudeValid = true,
                        PeakY = 0.123, RmsY = 0.055, FrequencyYHz = 2.34, FrequencyYValid = true, RollDeg = -3.21 } });
                events.Add(new ReplayEvent { Time = time, Sample = new Sample {
                    TimeSeconds = time, Sequence = i, WireSequence = i & 255, FormalProtocol = true, HasVibration = true, Valid = true,
                    Ax = 0.1, Ay = -0.2, Az = 0.97, VibrationAy = 0.0004 * Math.Sin(i), VibrationAz = 0.0006 * Math.Cos(i) } });
            }
            return events;
        }

        private static void TestRecords(Action<string, bool, string> check, string directory)
        {
            var settings = new DisplaySettings { GainY = 2.35, NoiseZ = 0.0012, SmoothingZMs = 80 };
            string path;
            List<ReplayEvent> input = Fixture(0.4);
            using (var writer = new ExperimentRecorder(Path.Combine(directory, "record_roundtrip"), "test", settings))
            {
                path = Path.Combine(writer.DirectoryPath, "telemetry.csv");
                writer.RecordBytes(new byte[] { 0xAA, 0x55 }, 2, 0);
                foreach (ReplayEvent e in input) writer.Record(e);
                writer.RecordAnimation(0.4, new MotionState(), true, true, new ResponsiveAnimation(), settings);
            }
            List<ReplayEvent> replay = ExperimentCsv.Load(path);
            check("recording_roundtrip_exact_fields", replay.Select(ExperimentCsv.Format).SequenceEqual(input.Select(ExperimentCsv.Format)),
                "Raw/dynamic axes, wire sequence, MCU features, flags, loss and timestamps preserved.");
            DisplaySettings loaded = DisplaySettings.Load(Path.Combine(Path.GetDirectoryName(path), "display_settings.xml"));
            check("settings_roundtrip", loaded.GainY == 2.35 && loaded.NoiseZ == 0.0012 && loaded.SmoothingZMs == 80, "XML settings persist.");
            var processor = new SignalProcessor();
            foreach (ReplayEvent e in replay)
            {
                if (e.Features != null) processor.ApplyMcuFeatures(e.Features, e.Loss);
                if (e.Sample != null) processor.AddSample(e.Sample, "record replay", e.Loss);
            }
            MotionState result = processor.GetLatest();
            check("formal_replay_uses_mcu_not_pc_features", result.PeakY == 0.123 && result.RmsY == 0.055 && result.FrequencyYHz == 2.34 && result.Calibrated,
                "Tiny waveform does not overwrite separately recorded MCU feature values.");

            int waveCount = 0, featureCount = 0, resets = 0;
            using (var engine = new DataEngine { Mode = SourceMode.CsvReplay })
            {
                engine.LoadCsv(path); engine.SetCsvSpeed(10);
                engine.SampleReady += delegate { Interlocked.Increment(ref waveCount); };
                engine.FeatureReady += delegate { Interlocked.Increment(ref featureCount); };
                engine.StreamReset += delegate { Interlocked.Increment(ref resets); };
                engine.Start();
                WaitUntil(() => engine.GetCsvPaused() && waveCount >= 5 && featureCount >= 1, 2000);
                check("event_replay_worker_preserves_two_rates", waveCount == 5 && featureCount == 1, "5 waves / 1 real feature event; no fabricated features.");
                double time = engine.DataTime; Thread.Sleep(30);
                check("replay_end_freezes_source_clock", Math.Abs(engine.DataTime - time) < 0.000001, "Pause excludes wall time from feature age.");
                engine.RestartCsv();
                WaitUntil(() => waveCount == 10, 2000);
                check("replay_restart_resets_processor_contract", waveCount == 10 && featureCount == 2 && resets == 1, "One stream reset before new run.");
                engine.Stop();
            }
            string bad = Path.Combine(directory, "bad_event.csv");
            File.WriteAllLines(bad, new string[] { ExperimentCsv.Header, ExperimentCsv.Format(input[0]), "truncated" });
            bool rejected = false;
            try { ExperimentCsv.Load(bad); } catch (InvalidDataException) { rejected = true; }
            check("truncated_record_rejected", rejected, "No silently shifted columns.");
        }

        private static void TestFitting(Action<string, bool, string> check)
        {
            var fixture = Fixture(60);
            DisplaySettings fitted = DisplayFitting.Fit(fixture, new DisplaySettings(), "静止噪声");
            check("static_noise_fit_per_axis", fitted.NoiseY < fitted.NoiseZ && fitted.NoiseY >= 0.0002, "P99.5 times 1.5, independent axes.");
            foreach (ReplayEvent e in fixture)
                if (e.Sample != null) { e.Sample.VibrationAy = 0.05 * Math.Sin(e.Time * 2 * Math.PI); e.Sample.VibrationAz = 0; }
            DisplaySettings gain = DisplayFitting.Fit(fixture, fitted, "Y轴增益");
            check("gain_fit_preserves_other_axis", gain.GainY > 1 && gain.GainY < 2 && gain.GainZ == fitted.GainZ, "Y fit targets 70% full-scale, Z unchanged.");
            bool rejected = false;
            try { DisplayFitting.Fit(fixture, fitted, "静止噪声"); } catch (InvalidDataException) { rejected = true; }
            check("moving_record_cannot_hide_as_noise", rejected, "Reject >0.02g instead of inflating a dead zone.");
            fixture[fixture.Count - 1].WaveLoss = 1;
            rejected = false;
            try { DisplayFitting.Fit(fixture, fitted, "Y轴增益"); } catch (InvalidDataException) { rejected = true; }
            check("lossy_fit_rejected", rejected, "Fix transport quality before fitting.");
        }

        private static void WaitUntil(Func<bool> predicate, int timeoutMs)
        {
            var watch = System.Diagnostics.Stopwatch.StartNew();
            while (!predicate() && watch.ElapsedMilliseconds < timeoutMs) Thread.Sleep(5);
        }

        private static void TestLiveReplayUi(Action<string, bool, string> check, string directory)
        {
            string path = Path.Combine(directory, "ui_formal_fixture.csv");
            var fixture = Fixture(3);
            foreach (ReplayEvent e in fixture)
                if (e.Sample != null) { e.Sample.VibrationAy = 0.045; e.Sample.VibrationAz = -0.02; }
            File.WriteAllLines(path, new string[] { ExperimentCsv.Header }.Concat(fixture.Select(ExperimentCsv.Format)).ToArray());
            var flags = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
            using (var form = new MainForm())
            {
                form.ShowInTaskbar = false; form.StartPosition = FormStartPosition.Manual;
                form.Location = new Point(-20000, -20000); form.Show();
                var engine = (DataEngine)typeof(MainForm).GetField("engine", flags).GetValue(form);
                engine.LoadCsv(path);
                ((ComboBox)typeof(MainForm).GetField("sourceCombo", flags).GetValue(form)).SelectedIndex = 1;
                typeof(MainForm).GetField("loadedCsvPath", flags).SetValue(form, path);
                ((Button)typeof(MainForm).GetField("startButton", flags).GetValue(form)).PerformClick();
                var watch = System.Diagnostics.Stopwatch.StartNew();
                while (watch.ElapsedMilliseconds < 900) { Application.DoEvents(); Thread.Sleep(5); }
                var top = (ConductorViewControl)typeof(MainForm).GetField("topView", flags).GetValue(form);
                var side = (ConductorViewControl)typeof(MainForm).GetField("sideView", flags).GetValue(form);
                check("full_ui_formal_replay_both_axes", top.DataAvailable && side.DataAvailable &&
                    Math.Abs(top.DisplacementNormalized - (-0.045 * 0.25 * 0.20 / 0.10)) < 0.001 &&
                    Math.Abs(side.DisplacementNormalized - (0.020 * 0.25 * 0.20 / 0.10)) < 0.001,
                    "Actual MainForm timer, CSV worker, decoder state and both canvas controls.");
                check("laboratory_controls_locked_during_run",
                    !((NumericUpDown)typeof(MainForm).GetField("gainYInput", flags).GetValue(form)).Enabled &&
                    !((NumericUpDown)typeof(MainForm).GetField("noiseZInput", flags).GetValue(form)).Enabled,
                    "Settings cannot change mid-recording.");
                using (var bitmap = new Bitmap(form.Width, form.Height))
                {
                    form.DrawToBitmap(bitmap, new Rectangle(Point.Empty, form.Size));
                    bitmap.Save(Path.Combine(directory, "ui_dual_axis_test.png"));
                }
                form.Close();
            }
        }

        private static void RenderUi(Action<string, bool, string> check, string directory)
        {
            using (var form = new MainForm())
            {
                form.ShowInTaskbar = false;
                form.StartPosition = FormStartPosition.Manual;
                form.Location = new Point(-20000, -20000);
                form.Show();
                Application.DoEvents();
                foreach (int width in new int[] { 1180, 1480 })
                {
                    form.Size = new Size(width, width == 1180 ? 760 : 900);
                    form.PerformLayout();
                    Application.DoEvents();
                    using (var bitmap = new Bitmap(form.Width, form.Height))
                    {
                        form.DrawToBitmap(bitmap, new Rectangle(Point.Empty, form.Size));
                        bitmap.Save(Path.Combine(directory, "ui_" + width + ".png"));
                    }
                }
                TabControl tabs = FindTabs(form);
                if (tabs != null && tabs.TabCount > 2)
                {
                    tabs.SelectedIndex = 2;
                }
                Application.DoEvents();
                using (var bitmap = new Bitmap(form.Width, form.Height))
                {
                    form.DrawToBitmap(bitmap, new Rectangle(Point.Empty, form.Size));
                    bitmap.Save(Path.Combine(directory, "ui_fitting.png"));
                }
                form.Close();
            }
            using (var view = new ConductorViewControl { Size = new Size(540, 310), DataAvailable = true,
                DisplacementNormalized = 0.18, FrequencyHz = 2.4, RmsG = 0.035, PeakG = 0.08, AxisActive = true,
                ViewMode = ConductorViewMode.Side })
            using (var bitmap = new Bitmap(view.Width, view.Height))
            {
                for (int step = 0; step < 8; step++) view.StepAnimation(0.02);
                view.DrawToBitmap(bitmap, view.ClientRectangle);
                bitmap.Save(Path.Combine(directory, "side_response.png"));
            }
            check("winforms_render_desktop_sizes", true, "1180x760 and 1480x900 rendered; visual inspection required.");
        }

        private static TabControl FindTabs(Control parent)
        {
            if (parent is TabControl) return (TabControl)parent;
            foreach (Control child in parent.Controls)
            {
                TabControl found = FindTabs(child);
                if (found != null) return found;
            }
            return null;
        }
    }
}
