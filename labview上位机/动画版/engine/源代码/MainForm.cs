using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Windows.Forms;

namespace SmartGridAnimation
{
    internal sealed class MainForm : Form
    {
        private readonly SignalProcessor processor = new SignalProcessor();
        private readonly ResponsiveAnimation response = new ResponsiveAnimation();
        private readonly MlStatePredictor mlPredictor = new MlStatePredictor();
        private readonly DataEngine engine = new DataEngine();
        private readonly System.Windows.Forms.Timer uiTimer = new System.Windows.Forms.Timer();
        private readonly Dictionary<string, Label> metricValues = new Dictionary<string, Label>();

        private ComboBox sourceCombo;
        private ComboBox portCombo;
        private ComboBox protocolCombo;
        private NumericUpDown csvSpeedInput;
        private NumericUpDown gainYInput, gainZInput, noiseYInput, noiseZInput;
        private CheckBox laboratoryMode;
        private ComboBox smoothingYInput, smoothingZInput;
        private TextBox experimentLabel;
        private Label recordingLabel;
        private int resetPending;
        private double previousDataTime;
        private readonly string settingsPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "display_settings.xml");
        private DisplaySettings displaySettings = new DisplaySettings();
        private Button startButton;
        private Button csvLoadButton;
        private Button csvPauseButton;
        private Button csvRestartButton;
        private Button refreshPortsButton;
        private Label csvFileLabel;
        private Label statusBadge;
        private Label statusDetail;
        private Panel csvPanel;
        private Panel serialPanel;

        private ConductorViewControl topView;
        private ConductorViewControl sideView;
        private TriAxisPlotControl triAxisPlot;
        private LongitudinalBarControl longitudinalBar;

        private DateTime previousUiTickUtc = DateTime.UtcNow;
        private string loadedCsvPath = string.Empty;

        internal string SelectedSourceName
        {
            get { return sourceCombo == null || sourceCombo.SelectedItem == null ? string.Empty : sourceCombo.SelectedItem.ToString(); }
        }

        internal bool ContainsSimulationSource
        {
            get { return sourceCombo != null && sourceCombo.Items.Contains("参数模拟"); }
        }

        internal bool SerialControlsVisible
        {
            get { return serialPanel != null && sourceCombo != null && sourceCombo.SelectedIndex == 0; }
        }

        public MainForm()
        {
            Text = "输电线振动可视化 - 动画版";
            StartPosition = FormStartPosition.CenterScreen;
            MinimumSize = new Size(1180, 760);
            Size = new Size(1480, 900);
            BackColor = Color.FromArgb(244, 246, 248);
            Font = new Font("Microsoft YaHei UI", 9.0f);

            BuildInterface();
            try { SetSettings(DisplaySettings.Load(settingsPath)); }
            catch (Exception ex) { statusDetail.Text = "参数读取失败，使用默认值：" + ex.Message; }
            displaySettings.ApplyLaboratoryProfile();
            SetSettings(displaySettings);
            RefreshSerialPorts();
            UpdateSourcePanels();

            engine.SampleReady += OnSampleReady;
            engine.FeatureReady += OnFeatureReady;
            engine.StatusChanged += OnEngineStatusChanged;
            engine.StreamReset += delegate { processor.Reset(); mlPredictor.Reset(); Interlocked.Exchange(ref resetPending, 1); };

            uiTimer.Interval = 40;
            uiTimer.Tick += OnUiTick;
            uiTimer.Start();

            FormClosing += OnFormClosing;
        }

        private void BuildInterface()
        {
            Controls.Add(BuildMainArea());
            Controls.Add(BuildLeftPanel());
            Controls.Add(BuildHeader());
        }

        private Control BuildHeader()
        {
            var header = new Panel();
            header.Dock = DockStyle.Top;
            header.Height = 76;
            header.BackColor = Color.White;
            header.Padding = new Padding(22, 12, 22, 10);

            var title = new Label();
            title.AutoSize = true;
            title.Text = "输电线振动数据可视化";
            title.Font = new Font("Microsoft YaHei UI", 18.0f, FontStyle.Bold);
            title.ForeColor = Color.FromArgb(31, 43, 55);
            title.Location = new Point(22, 10);

            var subtitle = new Label();
            subtitle.AutoSize = true;
            subtitle.Text = "主机串口实测  |  波形 / 特征 / 健康状态  |  115200 8N1";
            subtitle.Font = new Font("Microsoft YaHei UI", 9.0f);
            subtitle.ForeColor = Color.FromArgb(101, 111, 121);
            subtitle.Location = new Point(24, 48);

            statusBadge = new Label();
            statusBadge.Anchor = AnchorStyles.Top | AnchorStyles.Right;
            statusBadge.TextAlign = ContentAlignment.MiddleCenter;
            statusBadge.Font = new Font("Microsoft YaHei UI", 9.0f, FontStyle.Bold);
            statusBadge.Size = new Size(150, 32);
            statusBadge.Location = new Point(header.Width - 174, 21);
            statusBadge.BackColor = Color.FromArgb(224, 228, 232);
            statusBadge.ForeColor = Color.FromArgb(82, 91, 100);
            statusBadge.Text = "等待启动";
            statusBadge.Anchor = AnchorStyles.Top | AnchorStyles.Right;

            header.Controls.Add(title);
            header.Controls.Add(subtitle);
            header.Controls.Add(statusBadge);
            header.Resize += delegate
            {
                statusBadge.Left = header.ClientSize.Width - statusBadge.Width - 22;
            };
            return header;
        }

        private Control BuildLeftPanel()
        {
            var outer = new Panel();
            outer.Dock = DockStyle.Left;
            outer.Width = 310;
            outer.Padding = new Padding(14, 14, 8, 14);
            outer.BackColor = Color.FromArgb(244, 246, 248);

            var tabs = new TabControl();
            tabs.Dock = DockStyle.Fill;
            tabs.Font = new Font("Microsoft YaHei UI", 9.0f);

            var sourceTab = new TabPage("数据源");
            sourceTab.BackColor = Color.White;
            sourceTab.Padding = new Padding(12);
            sourceTab.Controls.Add(BuildSourceControls());

            var featureTab = new TabPage("实时特征");
            featureTab.BackColor = Color.White;
            featureTab.Padding = new Padding(12);
            featureTab.Controls.Add(BuildFeatureControls());

            tabs.TabPages.Add(sourceTab);
            tabs.TabPages.Add(featureTab);
            var displayTab = new TabPage("实验参数");
            displayTab.BackColor = Color.White;
            displayTab.Padding = new Padding(12);
            displayTab.Controls.Add(BuildDisplayControls());
            tabs.TabPages.Add(displayTab);
            outer.Controls.Add(tabs);
            return outer;
        }

        private Control BuildSourceControls()
        {
            var flow = new FlowLayoutPanel();
            flow.Dock = DockStyle.Fill;
            flow.FlowDirection = FlowDirection.TopDown;
            flow.WrapContents = false;
            flow.AutoScroll = true;
            flow.Padding = new Padding(0, 4, 0, 0);

            sourceCombo = new ComboBox();
            sourceCombo.DropDownStyle = ComboBoxStyle.DropDownList;
            sourceCombo.Width = 246;
            sourceCombo.Items.AddRange(new object[] { "串口实时", "CSV 回放" });
            sourceCombo.SelectedIndex = 0;
            sourceCombo.SelectedIndexChanged += delegate { UpdateSourcePanels(); };
            AddField(flow, "数据源", sourceCombo);

            serialPanel = BuildSerialPanel();
            flow.Controls.Add(serialPanel);
            csvPanel = BuildCsvPanel();
            flow.Controls.Add(csvPanel);

            startButton = CreateCommandButton("开始实测", Color.FromArgb(30, 112, 181));
            startButton.Width = 246;
            startButton.Click += OnStartStop;
            flow.Controls.Add(startButton);

            experimentLabel = new TextBox();
            experimentLabel.Width = 246;
            experimentLabel.MaxLength = 40;
            experimentLabel.Text = "S0_静止";
            AddField(flow, "本次实验名称", experimentLabel);
            var recordingsButton = CreateCommandButton("打开实验记录", Color.FromArgb(90, 101, 112));
            recordingsButton.Width = 246;
            recordingsButton.Click += delegate {
                string path = engine.RecordingPath ?? Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "实验记录");
                Directory.CreateDirectory(path);
                Process.Start("explorer.exe", "\"" + path + "\"");
            };
            flow.Controls.Add(recordingsButton);
            recordingLabel = new Label();
            recordingLabel.Width = 246; recordingLabel.Height = 64;
            recordingLabel.Text = "记录：未开始";
            flow.Controls.Add(recordingLabel);

            statusDetail = new Label();
            statusDetail.Width = 246;
            statusDetail.Height = 54;
            statusDetail.Padding = new Padding(0, 8, 0, 0);
            statusDetail.ForeColor = Color.FromArgb(98, 108, 118);
            statusDetail.Text = "选择主机串口后点击“开始实测”。";
            flow.Controls.Add(statusDetail);
            return flow;
        }

        private Panel BuildCsvPanel()
        {
            var panel = CreateSectionPanel(246, 252);
            var flow = CreateInnerFlow();

            csvLoadButton = CreateCommandButton("选择 CSV", Color.FromArgb(30, 112, 181));
            csvLoadButton.Width = 216;
            csvLoadButton.Click += OnLoadCsv;
            flow.Controls.Add(csvLoadButton);

            csvFileLabel = new Label();
            csvFileLabel.Width = 216;
            csvFileLabel.Height = 42;
            csvFileLabel.Text = "尚未选择文件";
            csvFileLabel.ForeColor = Color.FromArgb(98, 108, 118);
            flow.Controls.Add(csvFileLabel);

            csvSpeedInput = CreateDecimalInput(0.1M, 10.0M, 1.0M, 1);
            csvSpeedInput.ValueChanged += delegate { engine.SetCsvSpeed((double)csvSpeedInput.Value); };
            AddField(flow, "回放倍速", csvSpeedInput);

            var row = new FlowLayoutPanel();
            row.Width = 220;
            row.Height = 38;
            row.WrapContents = false;
            csvPauseButton = CreateCommandButton("暂停", Color.FromArgb(90, 101, 112));
            csvPauseButton.Width = 102;
            csvPauseButton.Click += delegate
            {
                engine.SetCsvPaused(!engine.GetCsvPaused());
                csvPauseButton.Text = engine.GetCsvPaused() ? "继续" : "暂停";
            };
            csvRestartButton = CreateCommandButton("重新开始", Color.FromArgb(90, 101, 112));
            csvRestartButton.Width = 108;
            csvRestartButton.Click += delegate { engine.RestartCsv(); };
            row.Controls.Add(csvPauseButton);
            row.Controls.Add(csvRestartButton);
            flow.Controls.Add(row);
            panel.Controls.Add(flow);
            return panel;
        }

        private Panel BuildSerialPanel()
        {
            var panel = CreateSectionPanel(246, 132);
            var flow = CreateInnerFlow();

            portCombo = new ComboBox();
            portCombo.DropDownStyle = ComboBoxStyle.DropDownList;
            portCombo.Width = 142;
            refreshPortsButton = CreateCommandButton("刷新", Color.FromArgb(90, 101, 112));
            refreshPortsButton.Width = 66;
            refreshPortsButton.Click += delegate { RefreshSerialPorts(); };

            var row = new FlowLayoutPanel();
            row.Width = 220;
            row.Height = 34;
            row.WrapContents = false;
            row.Controls.Add(portCombo);
            row.Controls.Add(refreshPortsButton);
            AddField(flow, "串口 (115200, 8N1)", row);
            protocolCombo = new ComboBox();
            protocolCombo.DropDownStyle = ComboBoxStyle.DropDownList;
            protocolCombo.Width = 220;
            protocolCombo.Items.AddRange(new object[] { "正式协议（CRC校验）", "旧8字节（兼容）" });
            protocolCombo.SelectedIndex = 0;
            AddField(flow, "协议", protocolCombo);

            panel.Controls.Add(flow);
            return panel;
        }

        private Control BuildFeatureControls()
        {
            var flow = new FlowLayoutPanel();
            flow.Dock = DockStyle.Fill;
            flow.FlowDirection = FlowDirection.TopDown;
            flow.WrapContents = false;
            flow.AutoScroll = true;
            flow.Padding = new Padding(0, 5, 0, 0);

            AddMetric(flow, "AX / AY / AZ", "acceleration");
            AddMetric(flow, "Peak X / Y / Z", "peak");
            AddMetric(flow, "RMS X / Y / Z", "rms");
            AddMetric(flow, "RMS 总值", "totalRms");
            AddMetric(flow, "主频（正式协议：MCU）", "frequency");
            AddMetric(flow, "各轴频率 X / Y / Z", "axisFrequency");
            AddMetric(flow, "主导轴", "dominant");
            AddMetric(flow, "Y / Z 独立响应", "motionPlane");
            AddMetric(flow, "Y / Z 显示量（%满幅）", "displacement");
            AddMetric(flow, "MCU冲击提示", "impact");
            AddMetric(flow, "运动状态", "motion");
            AddMetric(flow, "AI 状态识别（MLP+HMM）", "aiRegime");
            AddMetric(flow, "AI 异常评分（马氏距离）", "aiAnomaly");
            AddMetric(flow, "5s 趋势预估（Holt）", "aiForecast");
            AddMetric(flow, "AI 智能预警诊断", "aiWarning");
            AddMetric(flow, "有效帧 / 丢弃字节", "sequence");
            AddMetric(flow, "串口接收速率", "serialRate");
            AddMetric(flow, "串口同步状态", "serialSync");

            longitudinalBar = new LongitudinalBarControl();
            longitudinalBar.Width = 242;
            flow.Controls.Add(longitudinalBar);

            return flow;
        }

        private Control BuildDisplayControls()
        {
            var flow = CreateInnerFlow(); flow.AutoScroll = true;
            laboratoryMode = new CheckBox { Text = "单轴串扰定位实验", Checked = true, AutoSize = true };
            flow.Controls.Add(laboratoryMode);
            gainYInput = CreateDecimalInput(0.01M, 20M, 1M, 2);
            gainZInput = CreateDecimalInput(0.01M, 20M, 1M, 2);
            noiseYInput = CreateDecimalInput(0.0001M, 0.2M, 0.003M, 4);
            noiseZInput = CreateDecimalInput(0.0001M, 0.2M, 0.003M, 4);
            noiseYInput.Increment = noiseZInput.Increment = 0.0001M;
            smoothingYInput = SmoothingCombo(); smoothingZInput = SmoothingCombo();
            AddField(flow, "Y 显示增益", gainYInput); AddField(flow, "Z 显示增益", gainZInput);
            AddField(flow, "Y 开启阈值 (g)", noiseYInput); AddField(flow, "Z 开启阈值 (g)", noiseZInput);
            AddField(flow, "Y 平滑时间 (ms)", smoothingYInput); AddField(flow, "Z 平滑时间 (ms)", smoothingZInput);
            var save = CreateCommandButton("保存显示参数", Color.FromArgb(30, 112, 181));
            save.Width = 216;
            save.Click += delegate {
                try { ReadSettings().Save(settingsPath); statusDetail.Text = "显示参数已保存"; }
                catch (Exception ex) { MessageBox.Show(this, ex.Message, "保存失败"); }
            };
            flow.Controls.Add(save);
            laboratoryMode.CheckedChanged += delegate {
                if (!laboratoryMode.Checked) return;
                var settings = ReadSettings(); settings.ApplyLaboratoryProfile(); SetSettings(settings);
            };
            return flow;
        }

        private static ComboBox SmoothingCombo()
        {
            var combo = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = 216 };
            combo.Items.AddRange(new object[] { 40, 60, 80 }); combo.SelectedIndex = 1;
            return combo;
        }

        private DisplaySettings ReadSettings()
        {
            displaySettings = new DisplaySettings { GainY = (double)gainYInput.Value, GainZ = (double)gainZInput.Value,
                NoiseY = (double)noiseYInput.Value, NoiseZ = (double)noiseZInput.Value,
                SmoothingYMs = (int)smoothingYInput.SelectedItem, SmoothingZMs = (int)smoothingZInput.SelectedItem };
            return displaySettings;
        }

        private void SetSettings(DisplaySettings settings)
        {
            gainYInput.Value = (decimal)settings.GainY; gainZInput.Value = (decimal)settings.GainZ;
            noiseYInput.Value = (decimal)settings.NoiseY; noiseZInput.Value = (decimal)settings.NoiseZ;
            smoothingYInput.SelectedItem = settings.SmoothingYMs; smoothingZInput.SelectedItem = settings.SmoothingZMs;
            displaySettings = settings;
        }

        private void FitFromRecording(string mode)
        {
            using (var dialog = new OpenFileDialog { Filter = "实验记录 (telemetry.csv)|telemetry.csv", Title = mode })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK) return;
                try
                {
                    DisplaySettings proposed = DisplayFitting.Fit(ExperimentCsv.Load(dialog.FileName), ReadSettings(), mode);
                    string detail = string.Format("Y/Z增益：{0:F2} / {1:F2}\r\nY/Z阈值：{2:F4} / {3:F4} g\r\n应用此初步建议？", proposed.GainY, proposed.GainZ, proposed.NoiseY, proposed.NoiseZ);
                    if (MessageBox.Show(this, detail, "实测记录拟合", MessageBoxButtons.YesNo) == DialogResult.Yes) SetSettings(proposed);
                }
                catch (Exception ex) { MessageBox.Show(this, ex.Message, "拟合未完成"); }
            }
        }

        private Control BuildMainArea()
        {
            var outer = new Panel();
            outer.Dock = DockStyle.Fill;
            outer.Padding = new Padding(8, 14, 14, 14);
            outer.BackColor = Color.FromArgb(244, 246, 248);

            var layout = new TableLayoutPanel();
            layout.Dock = DockStyle.Fill;
            layout.RowCount = 2;
            layout.ColumnCount = 1;
            layout.RowStyles.Add(new RowStyle(SizeType.Percent, 48.0f));
            layout.RowStyles.Add(new RowStyle(SizeType.Percent, 52.0f));

            var views = new TableLayoutPanel();
            views.Dock = DockStyle.Fill;
            views.ColumnCount = 2;
            views.RowCount = 1;
            views.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));
            views.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));
            views.Padding = new Padding(0, 0, 0, 8);

            topView = new ConductorViewControl();
            topView.Dock = DockStyle.Fill;
            topView.ViewMode = ConductorViewMode.Top;
            topView.Margin = new Padding(0, 0, 5, 0);

            sideView = new ConductorViewControl();
            sideView.Dock = DockStyle.Fill;
            sideView.ViewMode = ConductorViewMode.Side;
            sideView.Margin = new Padding(5, 0, 0, 0);

            views.Controls.Add(topView, 0, 0);
            views.Controls.Add(sideView, 1, 0);

            triAxisPlot = new TriAxisPlotControl();
            triAxisPlot.Dock = DockStyle.Fill;
            triAxisPlot.Margin = new Padding(0);

            layout.Controls.Add(views, 0, 0);
            layout.Controls.Add(triAxisPlot, 0, 1);
            outer.Controls.Add(layout);
            return outer;
        }

        private void OnStartStop(object sender, EventArgs e)
        {
            if (engine.IsRunning)
            {
                engine.Stop();
                startButton.Text = "开始实测";
                startButton.BackColor = Color.FromArgb(30, 112, 181);
                return;
            }

            try
            {
                ConfigureEngine();
                processor.Reset();
                ResetAnimation();
                engine.Start();
                previousDataTime = engine.DataTime;
                recordingLabel.Text = engine.RecordingPath == null ? "回放：未新增采集记录" : "记录：" + Path.GetFileName(engine.RecordingPath);
                startButton.Text = "停止";
                startButton.BackColor = Color.FromArgb(181, 63, 60);
            }
            catch (Exception ex)
            {
                MessageBox.Show(this, ex.Message, "无法启动", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private void ConfigureEngine()
        {
            if (sourceCombo.SelectedIndex == 0)
            {
                engine.Mode = SourceMode.Serial;
                engine.PortName = portCombo.SelectedItem == null ? string.Empty : portCombo.SelectedItem.ToString();
                engine.BaudRate = 115200;
                engine.ProtocolMode = protocolCombo.SelectedIndex == 0 ?
                    SerialProtocolMode.Formal : SerialProtocolMode.Legacy8Byte;
                engine.RecordingRoot = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "实验记录");
                engine.ExperimentLabel = experimentLabel.Text;
                engine.RecordingSettings = ReadSettings();
            }
            else
            {
                engine.Mode = SourceMode.CsvReplay;
                engine.SetCsvSpeed((double)csvSpeedInput.Value);
                if (string.IsNullOrEmpty(loadedCsvPath))
                {
                    throw new InvalidOperationException("请先选择 CSV 文件。" );
                }
            }
        }

        private void OnLoadCsv(object sender, EventArgs e)
        {
            using (var dialog = new OpenFileDialog())
            {
                dialog.Filter = "CSV 文件 (*.csv)|*.csv|所有文件 (*.*)|*.*";
                dialog.Title = "选择三轴加速度回放文件";
                if (dialog.ShowDialog(this) != DialogResult.OK)
                {
                    return;
                }

                try
                {
                    engine.LoadCsv(dialog.FileName);
                    loadedCsvPath = dialog.FileName;
                    csvFileLabel.Text = Path.GetFileName(dialog.FileName);
                }
                catch (Exception ex)
                {
                    MessageBox.Show(this, ex.Message, "CSV 读取失败", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                }
            }
        }

        private void OnSampleReady(Sample sample, string source, long packetLossCount)
        {
            mlPredictor.AddWaveSample(sample);
            processor.AddSample(sample, source, packetLossCount);
        }

        private void OnFeatureReady(McuFeatureState features, long packetLossCount)
        {
            processor.ApplyMcuFeatures(features, packetLossCount);
        }

        private void OnEngineStatusChanged(string text)
        {
            if (IsDisposed)
            {
                return;
            }
            if (!IsHandleCreated || Disposing) return;
            try
            {
                BeginInvoke((MethodInvoker)delegate
                {
                    if (IsDisposed || Disposing) return;
                    statusDetail.Text = text;
                    if (!engine.IsRunning)
                    {
                        startButton.Text = "开始实测";
                        startButton.BackColor = Color.FromArgb(30, 112, 181);
                    }
                });
            }
            catch (InvalidOperationException) { /* Window may close while the worker stops. */ }
        }

        private void OnUiTick(object sender, EventArgs e)
        {
            DateTime now = DateTime.UtcNow;
            double dt = Math.Max(0.001, Math.Min(0.2, (now - previousUiTickUtc).TotalSeconds));
            previousUiTickUtc = now;

            if (Interlocked.Exchange(ref resetPending, 0) != 0) ResetAnimation();
            sourceCombo.Enabled = !engine.IsRunning;
            portCombo.Enabled = refreshPortsButton.Enabled = csvLoadButton.Enabled = !engine.IsRunning;
            protocolCombo.Enabled = !engine.IsRunning;
            experimentLabel.Enabled = !engine.IsRunning;
            laboratoryMode.Enabled = !engine.IsRunning;
            bool editable = !engine.IsRunning && !laboratoryMode.Checked;
            gainYInput.Enabled = gainZInput.Enabled = editable;
            noiseYInput.Enabled = noiseZInput.Enabled = editable;
            smoothingYInput.Enabled = smoothingZInput.Enabled = editable;
            if (engine.RecordingError != null) recordingLabel.Text = "记录失败：" + engine.RecordingError;

            MotionState state = processor.GetLatest();
            bool dataAvailable = engine.IsRunning && engine.LastSampleUtc != DateTime.MinValue && state.PacketValid &&
                                 engine.DataTime - state.SourceTimeSeconds <= 2.0;
            bool featureFresh = !state.FormalProtocol ||
                                (state.FeatureTimeSeconds >= 0 && engine.DataTime - state.FeatureTimeSeconds <= 3.0);
            bool algorithmReady = !state.FormalProtocol ||
                                  (featureFresh && state.Calibrated && !state.CalibrationFailed && state.AttitudeValid);
            McuHealthState health = engine.Health;
            if (health != null)
            {
                algorithmReady &= health.Ready(engine.DataTime);
                if (!health.FftFresh(engine.DataTime))
                    state.FrequencyValid = state.FrequencyXValid = state.FrequencyYValid = state.FrequencyZValid = false;
            }

            if (engine.IsRunning && engine.Mode == SourceMode.Serial)
            {
                SerialStatistics serial = engine.GetSerialStatistics();
                if (serial.ProtocolName == "正式协议")
                {
                    statusDetail.Text = string.Format(
                        (serial.Aligned ? "已同步" : "等待有效帧") + " / 正式协议  {0:F2}波形帧/秒\r\n波形 {1}  特征 {2}  CRC错 {3}  丢包 {4}/{5}",
                        serial.FramesPerSecond,
                        serial.WaveformFrames,
                        serial.FeatureFrames,
                        serial.CrcErrors,
                        serial.WaveformLoss,
                        serial.FeatureLoss);
                }
                else
                {
                    statusDetail.Text = string.Format(
                        "{0} / {1}  收到 {2} 字节\r\n有效 {3} 帧，丢弃 {4} 字节，{5:F2}帧/秒",
                        serial.Aligned ? "已同步" : "正在识别",
                        serial.ProtocolName,
                        serial.ReceivedBytes,
                        serial.ValidFrames,
                        serial.DiscardedBytes,
                        serial.FramesPerSecond);
                }
            }

            double dataTime = engine.DataTime;
            if (!engine.IsRunning || engine.Mode != SourceMode.Serial) statusDetail.Text = engine.Status;
            if (engine.IsRunning && health != null)
                statusDetail.Text += string.Format("\r\n传感器 {0} / 错误 {1} / 读错 {2} / 间断 {3}",
                    health.SensorState, health.Error, health.ReadErrors, health.Gaps);
            else if (engine.IsRunning && state.FormalProtocol) statusDetail.Text += "\r\n未收到健康包：采样质量未确认";
            bool paused = engine.Mode == SourceMode.CsvReplay && engine.GetCsvPaused();
            double animationDt = engine.Mode == SourceMode.CsvReplay
                ? Math.Max(0.0, dataTime - previousDataTime) : dt;
            previousDataTime = dataTime;
            response.Update(state, dataAvailable, algorithmReady, paused,
                            animationDt, state.SourceTimeSeconds, ReadSettings());

            bool animationAvailable = dataAvailable && algorithmReady;
            Color stateColor = GetStateColor(state.TotalRms, animationAvailable);
            topView.UsesMcuFeatures = sideView.UsesMcuFeatures = state.FormalProtocol;
            ConfigureConductor(topView, response.Y.Output,
                featureFresh && state.FrequencyYValid ? state.FrequencyYHz : 0,
                stateColor, animationAvailable);
            ConfigureConductor(sideView, response.Z.Output,
                featureFresh && state.FrequencyZValid ? state.FrequencyZHz : 0,
                stateColor, animationAvailable);
            engine.RecordAnimation(state, dataAvailable, algorithmReady, response, displaySettings);

            triAxisPlot.SetHistory(processor.GetHistory(100));
            longitudinalBar.ValueNormalized = animationAvailable
                ? Clamp(state.RmsX / 0.05, 0.0, 1.0) : 0.0;
            longitudinalBar.BarColor = stateColor;
            longitudinalBar.Invalidate();

            MlPrediction ml = mlPredictor.Evaluate(state, health, dataAvailable, algorithmReady, dataTime);
            UpdateMetrics(state, dataAvailable, featureFresh, ml);
            UpdateStatusBadge(state, dataAvailable, featureFresh, algorithmReady, ml);
            if (engine.IsRunning && health != null && !health.Ready(engine.DataTime))
            {
                statusBadge.Text = engine.DataTime - health.TimeSeconds > 3 ? "健康状态超时" :
                    (health.SensorState == 2 ? "传感器故障·重试中" :
                    (health.SensorState != 1 ? "传感器启动中" :
                    (!state.Calibrated ? "标定中" : "分析窗口未完整")));
                statusBadge.BackColor = Color.FromArgb(255, 242, 204);
                foreach (string key in new string[] { "peak", "rms", "totalRms", "aiRegime", "aiAnomaly", "aiForecast" })
                    metricValues[key].Text = "无效 / 等待完整窗口";
            }
        }

        private void ConfigureConductor(
            ConductorViewControl view,
            double displacementNormalized,
            double frequencyHz,
            Color color,
            bool available)
        {
            view.DisplacementNormalized = displacementNormalized;
            view.MotionColor = color;
            view.DataAvailable = available;
            view.FrequencyHz = frequencyHz;
            view.Invalidate();
        }

        private void UpdateMetrics(MotionState state, bool dataAvailable, bool featureFresh, MlPrediction ml)
        {
            metricValues["acceleration"].Text = string.Format("{0:F4} / {1:F4} / {2:F4} g", state.Ax, state.Ay, state.Az);
            metricValues["peak"].Text = string.Format("{0:F4} / {1:F4} / {2:F4} g", state.PeakX, state.PeakY, state.PeakZ);
            metricValues["rms"].Text = string.Format("{0:F4} / {1:F4} / {2:F4} g", state.RmsX, state.RmsY, state.RmsZ);
            metricValues["totalRms"].Text = state.TotalRms.ToString("F4") + " g";
            bool frequenciesFresh = !state.FormalProtocol || featureFresh;
            metricValues["frequency"].Text = frequenciesFresh && state.FrequencyValid
                ? state.MainFrequencyHz.ToString("F3") + " Hz" : "无效 / 等待窗口";
            metricValues["axisFrequency"].Text = string.Format(
                "{0} / {1} / {2}",
                FormatFrequency(state.FrequencyXHz, frequenciesFresh && state.FrequencyXValid),
                FormatFrequency(state.FrequencyYHz, frequenciesFresh && state.FrequencyYValid),
                FormatFrequency(state.FrequencyZHz, frequenciesFresh && state.FrequencyZValid));
            metricValues["dominant"].Text = state.DominantAxis;
            metricValues["motionPlane"].Text = (response.Y.Active ? "Y 活动" : "Y 安静") + " / " +
                (response.Z.Active ? "Z 活动" : "Z 安静");
            metricValues["displacement"].Text = string.Format(
                "{0:+0.0;-0.0;0.0}% / {1:+0.0;-0.0;0.0}%",
                response.Y.Output / AxisResponse.MaximumDisplay * 100,
                response.Z.Output / AxisResponse.MaximumDisplay * 100);
            bool impact = featureFresh &&
                ((state.PeakX > 0.08 && state.PeakX > 4 * Math.Max(0.001, state.RmsX)) ||
                 (state.PeakY > 0.08 && state.PeakY > 4 * Math.Max(0.001, state.RmsY)) ||
                 (state.PeakZ > 0.08 && state.PeakZ > 4 * Math.Max(0.001, state.RmsZ)));
            metricValues["impact"].Text = !featureFresh ? "特征过期" : (impact ? "疑似冲击（演示）" : "无冲击提示");
            metricValues["motion"].Text = state.MotionActive ? "存在振动" : "静止 / 微振";

            if (ml == null || ml.GatedByHardware)
            {
                metricValues["aiRegime"].Text = "等待就绪";
                metricValues["aiAnomaly"].Text = "--";
                metricValues["aiForecast"].Text = "--";
                metricValues["aiWarning"].Text = ml != null ? ml.WarningMessage : "等待有效数据";
            }
            else
            {
                metricValues["aiRegime"].Text = string.Format(CultureInfo.InvariantCulture,
                    "{0} ({1}%)", ml.RegimeLabelZh, (int)Math.Round(ml.Confidence * 100.0));
                metricValues["aiAnomaly"].Text = string.Format(CultureInfo.InvariantCulture,
                    "{0:F2} (D={1:F1})", ml.AnomalyScore, ml.MahalanobisDistance);
                string trendArrow = ml.RmsTrendSlopeGps > 0.0015 ? "↑" : (ml.RmsTrendSlopeGps < -0.0015 ? "↓" : "→");
                metricValues["aiForecast"].Text = string.Format(CultureInfo.InvariantCulture,
                    "{0:F4} g {1}", ml.ForecastRms5sG, trendArrow);
                metricValues["aiWarning"].Text = ml.WarningMessage;
            }
            SerialStatistics serial = engine.GetSerialStatistics();
            if (engine.Mode == SourceMode.Serial)
            {
                metricValues["sequence"].Text = state.FormalProtocol
                    ? string.Format("W{0} / F{1}", serial.WaveformFrames, serial.FeatureFrames)
                    : serial.ValidFrames + " / " + serial.DiscardedBytes;
                metricValues["serialRate"].Text = serial.FramesPerSecond.ToString("F2") + " 帧/秒";
                metricValues["serialSync"].Text = serial.Aligned
                    ? serial.ProtocolName : "正在识别协议";
            }
            else
            {
                metricValues["sequence"].Text = (state.Sequence + 1).ToString();
                metricValues["serialRate"].Text = "离线回放";
                metricValues["serialSync"].Text = "不适用";
            }

            foreach (Label label in metricValues.Values)
            {
                label.ForeColor = dataAvailable ? Color.FromArgb(37, 48, 58) : Color.FromArgb(145, 151, 157);
            }
        }

        private void UpdateStatusBadge(MotionState state, bool dataAvailable,
                                       bool featureFresh, bool algorithmReady, MlPrediction ml)
        {
            if (!engine.IsRunning)
            {
                statusBadge.Text = "已停止";
                statusBadge.BackColor = Color.FromArgb(224, 228, 232);
                statusBadge.ForeColor = Color.FromArgb(82, 91, 100);
                return;
            }
            if (!dataAvailable)
            {
                statusBadge.Text = "等待数据";
                statusBadge.BackColor = Color.FromArgb(224, 228, 232);
                statusBadge.ForeColor = Color.FromArgb(82, 91, 100);
                return;
            }

            if (state.FormalProtocol && !featureFresh)
            {
                statusBadge.Text = "特征超时";
                statusBadge.BackColor = Color.FromArgb(224, 228, 232);
                statusBadge.ForeColor = Color.FromArgb(82, 91, 100);
                return;
            }
            if (state.FormalProtocol && state.CalibrationFailed)
            {
                statusBadge.Text = "标定失败·重试中";
                statusBadge.BackColor = Color.FromArgb(251, 224, 222);
                statusBadge.ForeColor = Color.FromArgb(164, 47, 43);
                return;
            }
            if (state.FormalProtocol && !state.Calibrated)
            {
                statusBadge.Text = "标定中";
                statusBadge.BackColor = Color.FromArgb(220, 235, 248);
                statusBadge.ForeColor = Color.FromArgb(30, 93, 145);
                return;
            }
            if (state.FormalProtocol && !state.AttitudeValid)
            {
                statusBadge.Text = "姿态无效";
                statusBadge.BackColor = Color.FromArgb(255, 242, 204);
                statusBadge.ForeColor = Color.FromArgb(132, 92, 10);
                return;
            }
            if (!algorithmReady)
            {
                statusBadge.Text = "等待算法";
                statusBadge.BackColor = Color.FromArgb(224, 228, 232);
                statusBadge.ForeColor = Color.FromArgb(82, 91, 100);
                return;
            }

            if (ml != null && !ml.GatedByHardware)
            {
                if (ml.AlertLevel == MlAlertLevel.Critical)
                {
                    statusBadge.Text = "告警 · " + ml.RegimeLabelZh;
                    statusBadge.BackColor = Color.FromArgb(251, 224, 222);
                    statusBadge.ForeColor = Color.FromArgb(164, 47, 43);
                    return;
                }
                if (ml.AlertLevel == MlAlertLevel.Warning)
                {
                    statusBadge.Text = "预警 · " + ml.RegimeLabelZh;
                    statusBadge.BackColor = Color.FromArgb(255, 242, 204);
                    statusBadge.ForeColor = Color.FromArgb(132, 92, 10);
                    return;
                }
                if (ml.AlertLevel == MlAlertLevel.Attention)
                {
                    statusBadge.Text = ml.IsPredictiveEarlyWarning ? "超前关注·上升" : ("关注 · " + ml.RegimeLabelZh);
                    statusBadge.BackColor = Color.FromArgb(220, 235, 248);
                    statusBadge.ForeColor = Color.FromArgb(30, 93, 145);
                    return;
                }
            }

            if (state.TotalRms < 0.02)
            {
                statusBadge.Text = "正常";
                statusBadge.BackColor = Color.FromArgb(219, 241, 229);
                statusBadge.ForeColor = Color.FromArgb(25, 116, 70);
            }
            else if (state.TotalRms < 0.05)
            {
                statusBadge.Text = "预警";
                statusBadge.BackColor = Color.FromArgb(255, 242, 204);
                statusBadge.ForeColor = Color.FromArgb(132, 92, 10);
            }
            else
            {
                statusBadge.Text = "异常";
                statusBadge.BackColor = Color.FromArgb(251, 224, 222);
                statusBadge.ForeColor = Color.FromArgb(164, 47, 43);
            }
        }

        private void UpdateSourcePanels()
        {
            if (serialPanel == null)
            {
                return;
            }
            serialPanel.Visible = sourceCombo.SelectedIndex == 0;
            csvPanel.Visible = sourceCombo.SelectedIndex == 1;
        }

        private void RefreshSerialPorts()
        {
            if (portCombo == null)
            {
                return;
            }
            string previous = portCombo.SelectedItem == null ? string.Empty : portCombo.SelectedItem.ToString();
            portCombo.Items.Clear();
            string[] ports = SerialPort.GetPortNames();
            Array.Sort(ports, StringComparer.OrdinalIgnoreCase);
            portCombo.Items.AddRange(ports);
            if (ports.Length > 0)
            {
                int index = Array.IndexOf(ports, previous);
                portCombo.SelectedIndex = index >= 0 ? index : 0;
            }
        }

        private void ResetAnimation()
        {
            response.Reset();
            mlPredictor.Reset();
            previousDataTime = engine.DataTime;
        }

        private void OnFormClosing(object sender, FormClosingEventArgs e)
        {
            uiTimer.Stop();
            engine.Dispose();
        }

        private static Panel CreateSectionPanel(int width, int height)
        {
            var panel = new Panel();
            panel.Width = width;
            panel.Height = height;
            panel.BackColor = Color.White;
            panel.Margin = new Padding(0, 6, 0, 8);
            return panel;
        }

        private static FlowLayoutPanel CreateInnerFlow()
        {
            var flow = new FlowLayoutPanel();
            flow.Dock = DockStyle.Fill;
            flow.FlowDirection = FlowDirection.TopDown;
            flow.WrapContents = false;
            flow.Padding = new Padding(0, 4, 0, 0);
            return flow;
        }

        private static NumericUpDown CreateDecimalInput(decimal minimum, decimal maximum, decimal value, int decimals)
        {
            var input = new NumericUpDown();
            input.Minimum = minimum;
            input.Maximum = maximum;
            input.Value = value;
            input.DecimalPlaces = decimals;
            input.Increment = decimals >= 3 ? 0.001M : 0.1M;
            input.Width = 216;
            return input;
        }

        private static Button CreateCommandButton(string text, Color color)
        {
            var button = new Button();
            button.Text = text;
            button.Height = 34;
            button.FlatStyle = FlatStyle.Flat;
            button.FlatAppearance.BorderSize = 0;
            button.BackColor = color;
            button.ForeColor = Color.White;
            button.Font = new Font("Microsoft YaHei UI", 9.0f, FontStyle.Bold);
            button.Cursor = Cursors.Hand;
            return button;
        }

        private static void AddField(FlowLayoutPanel parent, string labelText, Control control)
        {
            var label = new Label();
            label.Text = labelText;
            label.Width = 220;
            label.Height = 21;
            label.ForeColor = Color.FromArgb(75, 85, 95);
            parent.Controls.Add(label);
            parent.Controls.Add(control);
        }

        private void AddMetric(FlowLayoutPanel parent, string title, string key)
        {
            var titleLabel = new Label();
            titleLabel.Text = title;
            titleLabel.Width = 242;
            titleLabel.Height = 19;
            titleLabel.ForeColor = Color.FromArgb(100, 109, 118);

            var valueLabel = new Label();
            valueLabel.Text = "-";
            valueLabel.Width = 242;
            valueLabel.Height = 29;
            valueLabel.Font = new Font("Consolas", 10.0f, FontStyle.Bold);
            valueLabel.ForeColor = Color.FromArgb(37, 48, 58);
            valueLabel.Margin = new Padding(0, 0, 0, 7);

            metricValues[key] = valueLabel;
            parent.Controls.Add(titleLabel);
            parent.Controls.Add(valueLabel);
        }


        private static double Clamp(double value, double minimum, double maximum)
        {
            return Math.Max(minimum, Math.Min(maximum, value));
        }

        private static string FormatFrequency(double frequencyHz, bool valid)
        {
            return valid ? frequencyHz.ToString("F2") + " Hz" : "--";
        }


        private static Color GetStateColor(double totalRms, bool available)
        {
            if (!available)
            {
                return Color.FromArgb(150, 156, 162);
            }
            if (totalRms < 0.02)
            {
                return Color.FromArgb(28, 150, 91);
            }
            if (totalRms < 0.05)
            {
                return Color.FromArgb(218, 159, 25);
            }
            return Color.FromArgb(204, 55, 60);
        }
    }
}
