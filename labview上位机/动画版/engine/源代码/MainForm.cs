using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.IO.Ports;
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
        private ComboBox visualBoostCombo;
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
        private Panel aiBannerPanel;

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
            Text = "输电线智能振动监测与 AI 预警工作台 - 动画版";
            StartPosition = FormStartPosition.CenterScreen;
            MinimumSize = new Size(1180, 760);
            Size = new Size(1480, 900);
            BackColor = Color.FromArgb(241, 245, 249);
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

            uiTimer.Interval = 20;
            uiTimer.Tick += OnUiTick;
            uiTimer.Start();

            FormClosing += OnFormClosing;
        }

        private void BuildInterface()
        {
            Controls.Add(BuildMainArea());
            Controls.Add(BuildRightDashboard());
            Controls.Add(BuildLeftPanel());
            Controls.Add(BuildHeader());
        }

        private Control BuildHeader()
        {
            var header = new Panel();
            header.Dock = DockStyle.Top;
            header.Height = 64;
            header.BackColor = Color.FromArgb(15, 23, 42);
            header.Padding = new Padding(18, 10, 18, 8);

            var title = new Label();
            title.AutoSize = true;
            title.Text = "输电线智能振动监测与 AI 预警终端";
            title.Font = new Font("Microsoft YaHei UI", 15.0f, FontStyle.Bold);
            title.ForeColor = Color.White;
            title.Location = new Point(18, 8);

            var subtitle = new Label();
            subtitle.AutoSize = true;
            subtitle.Text = "一屏全览工作台  |  主机串口实测 (115200 8N1) & CSV 回放  |  双轴多模态柔性动画  |  MLP+HMM 状态估计与 5s 超前预警";
            subtitle.Font = new Font("Microsoft YaHei UI", 8.5f);
            subtitle.ForeColor = Color.FromArgb(148, 163, 184);
            subtitle.Location = new Point(20, 39);

            statusBadge = new Label();
            statusBadge.Anchor = AnchorStyles.Top | AnchorStyles.Right;
            statusBadge.TextAlign = ContentAlignment.MiddleCenter;
            statusBadge.Font = new Font("Microsoft YaHei UI", 9.5f, FontStyle.Bold);
            statusBadge.Size = new Size(168, 34);
            statusBadge.Location = new Point(header.Width - 188, 15);
            statusBadge.BackColor = Color.FromArgb(51, 65, 85);
            statusBadge.ForeColor = Color.FromArgb(226, 232, 240);
            statusBadge.Text = "等待启动";

            header.Controls.Add(title);
            header.Controls.Add(subtitle);
            header.Controls.Add(statusBadge);
            header.Resize += delegate
            {
                statusBadge.Left = header.ClientSize.Width - statusBadge.Width - 18;
            };
            return header;
        }

        private Control BuildLeftPanel()
        {
            var outer = new Panel();
            outer.Dock = DockStyle.Left;
            outer.Width = 288;
            outer.Padding = new Padding(10, 10, 6, 10);
            outer.BackColor = Color.FromArgb(241, 245, 249);
            outer.AutoScroll = true;

            var stack = new FlowLayoutPanel();
            stack.Dock = DockStyle.Fill;
            stack.FlowDirection = FlowDirection.TopDown;
            stack.WrapContents = false;
            stack.AutoScroll = true;
            stack.Padding = new Padding(0);

            stack.Controls.Add(BuildSourceCard());
            stack.Controls.Add(BuildDisplayCard());

            outer.Controls.Add(stack);
            return outer;
        }

        private Control BuildSourceCard()
        {
            var card = CreateCardPanel(266, "1. 数据源与采集控制", Color.FromArgb(37, 99, 235));
            var flow = CreateCardContentFlow(250);

            var topGrid = new TableLayoutPanel();
            topGrid.Width = 248;
            topGrid.Height = 46;
            topGrid.ColumnCount = 2;
            topGrid.RowCount = 2;
            topGrid.Margin = new Padding(0, 0, 0, 4);
            topGrid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 48.0f));
            topGrid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 52.0f));
            topGrid.RowStyles.Add(new RowStyle(SizeType.Absolute, 18.0f));
            topGrid.RowStyles.Add(new RowStyle(SizeType.Absolute, 26.0f));

            sourceCombo = new ComboBox();
            sourceCombo.DropDownStyle = ComboBoxStyle.DropDownList;
            sourceCombo.Dock = DockStyle.Fill;
            sourceCombo.Items.AddRange(new object[] { "串口实时", "CSV 回放" });
            sourceCombo.SelectedIndex = 0;
            sourceCombo.SelectedIndexChanged += delegate { UpdateSourcePanels(); };

            experimentLabel = new TextBox();
            experimentLabel.Dock = DockStyle.Fill;
            experimentLabel.MaxLength = 40;
            experimentLabel.Text = "S0_静止";

            topGrid.Controls.Add(CreateFieldCaption("数据源模式"), 0, 0);
            topGrid.Controls.Add(CreateFieldCaption("本次实验名称"), 1, 0);
            topGrid.Controls.Add(sourceCombo, 0, 1);
            topGrid.Controls.Add(experimentLabel, 1, 1);
            flow.Controls.Add(topGrid);

            serialPanel = BuildSerialPanel();
            flow.Controls.Add(serialPanel);
            csvPanel = BuildCsvPanel();
            flow.Controls.Add(csvPanel);

            var actionRow = new TableLayoutPanel();
            actionRow.Width = 248;
            actionRow.Height = 36;
            actionRow.ColumnCount = 2;
            actionRow.RowCount = 1;
            actionRow.Margin = new Padding(0, 4, 0, 4);
            actionRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 58.0f));
            actionRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 42.0f));

            startButton = CreateCommandButton("开始实测", Color.FromArgb(37, 99, 235));
            startButton.Dock = DockStyle.Fill;
            startButton.Margin = new Padding(0, 0, 4, 0);
            startButton.Click += OnStartStop;

            var recordingsButton = CreateCommandButton("打开记录", Color.FromArgb(71, 85, 105));
            recordingsButton.Dock = DockStyle.Fill;
            recordingsButton.Margin = new Padding(4, 0, 0, 0);
            recordingsButton.Click += delegate
            {
                string path = engine.RecordingPath ?? Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "实验记录");
                Directory.CreateDirectory(path);
                Process.Start("explorer.exe", "\"" + path + "\"");
            };

            actionRow.Controls.Add(startButton, 0, 0);
            actionRow.Controls.Add(recordingsButton, 1, 0);
            flow.Controls.Add(actionRow);

            recordingLabel = new Label();
            recordingLabel.Width = 248;
            recordingLabel.Height = 20;
            recordingLabel.Font = new Font("Microsoft YaHei UI", 8.2f);
            recordingLabel.ForeColor = Color.FromArgb(71, 85, 105);
            recordingLabel.AutoEllipsis = true;
            recordingLabel.Text = "记录：未开始";
            flow.Controls.Add(recordingLabel);

            statusDetail = new Label();
            statusDetail.Width = 248;
            statusDetail.Height = 52;
            statusDetail.BackColor = Color.FromArgb(248, 250, 252);
            statusDetail.Padding = new Padding(6, 4, 6, 4);
            statusDetail.Font = new Font("Microsoft YaHei UI", 8.0f);
            statusDetail.ForeColor = Color.FromArgb(71, 85, 105);
            statusDetail.Text = "选择主机串口后点击“开始实测”，或切换至 CSV 回放。";
            flow.Controls.Add(statusDetail);

            card.Controls.Add(flow);
            return card;
        }

        private Panel BuildSerialPanel()
        {
            var panel = new Panel();
            panel.Width = 248;
            panel.Height = 96;
            panel.BackColor = Color.FromArgb(248, 250, 252);
            panel.Padding = new Padding(6, 4, 6, 4);
            panel.Margin = new Padding(0, 2, 0, 2);

            var grid = new TableLayoutPanel();
            grid.Dock = DockStyle.Fill;
            grid.ColumnCount = 2;
            grid.RowCount = 4;
            grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 68.0f));
            grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 32.0f));
            grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 17.0f));
            grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 27.0f));
            grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 17.0f));
            grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 27.0f));

            portCombo = new ComboBox();
            portCombo.DropDownStyle = ComboBoxStyle.DropDownList;
            portCombo.Dock = DockStyle.Fill;
            portCombo.Margin = new Padding(0, 1, 4, 1);

            refreshPortsButton = CreateCommandButton("刷新", Color.FromArgb(100, 116, 139));
            refreshPortsButton.Dock = DockStyle.Fill;
            refreshPortsButton.Height = 24;
            refreshPortsButton.Margin = new Padding(2, 1, 0, 1);
            refreshPortsButton.Font = new Font("Microsoft YaHei UI", 8.2f, FontStyle.Bold);
            refreshPortsButton.Click += delegate { RefreshSerialPorts(); };

            protocolCombo = new ComboBox();
            protocolCombo.DropDownStyle = ComboBoxStyle.DropDownList;
            protocolCombo.Dock = DockStyle.Fill;
            protocolCombo.Items.AddRange(new object[] { "正式协议（CRC校验）", "旧8字节（兼容）" });
            protocolCombo.SelectedIndex = 0;

            var portLabel = CreateFieldCaption("串口端口 (115200 8N1)");
            grid.SetColumnSpan(portLabel, 2);
            grid.Controls.Add(portLabel, 0, 0);
            grid.Controls.Add(portCombo, 0, 1);
            grid.Controls.Add(refreshPortsButton, 1, 1);

            var protoLabel = CreateFieldCaption("通信协议");
            grid.SetColumnSpan(protoLabel, 2);
            grid.Controls.Add(protoLabel, 0, 2);
            grid.SetColumnSpan(protocolCombo, 2);
            grid.Controls.Add(protocolCombo, 0, 3);

            panel.Controls.Add(grid);
            return panel;
        }

        private Panel BuildCsvPanel()
        {
            var panel = new Panel();
            panel.Width = 248;
            panel.Height = 128;
            panel.BackColor = Color.FromArgb(248, 250, 252);
            panel.Padding = new Padding(6, 4, 6, 4);
            panel.Margin = new Padding(0, 2, 0, 2);

            var flow = new FlowLayoutPanel();
            flow.Dock = DockStyle.Fill;
            flow.FlowDirection = FlowDirection.TopDown;
            flow.WrapContents = false;

            var fileRow = new TableLayoutPanel();
            fileRow.Width = 234;
            fileRow.Height = 28;
            fileRow.ColumnCount = 2;
            fileRow.RowCount = 1;
            fileRow.Margin = new Padding(0, 0, 0, 2);
            fileRow.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 86.0f));
            fileRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100.0f));

            csvLoadButton = CreateCommandButton("选择 CSV", Color.FromArgb(37, 99, 235));
            csvLoadButton.Dock = DockStyle.Fill;
            csvLoadButton.Height = 26;
            csvLoadButton.Font = new Font("Microsoft YaHei UI", 8.2f, FontStyle.Bold);
            csvLoadButton.Click += OnLoadCsv;

            csvFileLabel = new Label();
            csvFileLabel.Dock = DockStyle.Fill;
            csvFileLabel.TextAlign = ContentAlignment.MiddleLeft;
            csvFileLabel.AutoEllipsis = true;
            csvFileLabel.Text = "尚未选择文件";
            csvFileLabel.ForeColor = Color.FromArgb(71, 85, 105);

            fileRow.Controls.Add(csvLoadButton, 0, 0);
            fileRow.Controls.Add(csvFileLabel, 1, 0);
            flow.Controls.Add(fileRow);

            var speedRow = new TableLayoutPanel();
            speedRow.Width = 234;
            speedRow.Height = 28;
            speedRow.ColumnCount = 2;
            speedRow.RowCount = 1;
            speedRow.Margin = new Padding(0, 2, 0, 4);
            speedRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 48.0f));
            speedRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 52.0f));

            var speedCap = CreateFieldCaption("回放倍速 (x)");
            speedCap.Dock = DockStyle.Fill;
            speedCap.TextAlign = ContentAlignment.MiddleLeft;
            csvSpeedInput = CreateDecimalInput(0.1M, 10.0M, 1.0M, 1);
            csvSpeedInput.Dock = DockStyle.Fill;
            csvSpeedInput.ValueChanged += delegate { engine.SetCsvSpeed((double)csvSpeedInput.Value); };
            speedRow.Controls.Add(speedCap, 0, 0);
            speedRow.Controls.Add(csvSpeedInput, 1, 0);
            flow.Controls.Add(speedRow);

            var ctrlRow = new TableLayoutPanel();
            ctrlRow.Width = 234;
            ctrlRow.Height = 28;
            ctrlRow.ColumnCount = 2;
            ctrlRow.RowCount = 1;
            ctrlRow.Margin = new Padding(0);
            ctrlRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));
            ctrlRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));

            csvPauseButton = CreateCommandButton("暂停", Color.FromArgb(100, 116, 139));
            csvPauseButton.Dock = DockStyle.Fill;
            csvPauseButton.Margin = new Padding(0, 0, 3, 0);
            csvPauseButton.Font = new Font("Microsoft YaHei UI", 8.2f, FontStyle.Bold);
            csvPauseButton.Click += delegate
            {
                engine.SetCsvPaused(!engine.GetCsvPaused());
                csvPauseButton.Text = engine.GetCsvPaused() ? "继续" : "暂停";
            };

            csvRestartButton = CreateCommandButton("重新开始", Color.FromArgb(100, 116, 139));
            csvRestartButton.Dock = DockStyle.Fill;
            csvRestartButton.Margin = new Padding(3, 0, 0, 0);
            csvRestartButton.Font = new Font("Microsoft YaHei UI", 8.2f, FontStyle.Bold);
            csvRestartButton.Click += delegate { engine.RestartCsv(); };

            ctrlRow.Controls.Add(csvPauseButton, 0, 0);
            ctrlRow.Controls.Add(csvRestartButton, 1, 0);
            flow.Controls.Add(ctrlRow);

            panel.Controls.Add(flow);
            return panel;
        }

        private Control BuildDisplayCard()
        {
            var card = CreateCardPanel(266, "2. 实验与动画参数 (同屏常驻)", Color.FromArgb(16, 185, 129));
            var flow = CreateCardContentFlow(250);

            laboratoryMode = new CheckBox
            {
                Text = "单轴串扰定位模式 (锁定标准参数)",
                Checked = true,
                AutoSize = true,
                ForeColor = Color.FromArgb(30, 41, 59),
                Margin = new Padding(0, 2, 0, 6)
            };
            flow.Controls.Add(laboratoryMode);

            gainYInput = CreateDecimalInput(0.01M, 20M, 1M, 2);
            gainZInput = CreateDecimalInput(0.01M, 20M, 1M, 2);
            noiseYInput = CreateDecimalInput(0.0001M, 0.2M, 0.003M, 4);
            noiseZInput = CreateDecimalInput(0.0001M, 0.2M, 0.003M, 4);
            noiseYInput.Increment = noiseZInput.Increment = 0.0001M;
            smoothingYInput = SmoothingCombo();
            smoothingZInput = SmoothingCombo();

            var paramGrid = new TableLayoutPanel();
            paramGrid.Width = 248;
            paramGrid.Height = 144;
            paramGrid.ColumnCount = 2;
            paramGrid.RowCount = 6;
            paramGrid.Margin = new Padding(0, 0, 0, 4);
            paramGrid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));
            paramGrid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));
            for (int r = 0; r < 3; r++)
            {
                paramGrid.RowStyles.Add(new RowStyle(SizeType.Absolute, 18.0f));
                paramGrid.RowStyles.Add(new RowStyle(SizeType.Absolute, 29.0f));
            }

            paramGrid.Controls.Add(CreateFieldCaption("Y 轴显示增益"), 0, 0);
            paramGrid.Controls.Add(CreateFieldCaption("Z 轴显示增益"), 1, 0);
            paramGrid.Controls.Add(gainYInput, 0, 1);
            paramGrid.Controls.Add(gainZInput, 1, 1);

            paramGrid.Controls.Add(CreateFieldCaption("Y 开启阈值 (g)"), 0, 2);
            paramGrid.Controls.Add(CreateFieldCaption("Z 开启阈值 (g)"), 1, 2);
            paramGrid.Controls.Add(noiseYInput, 0, 3);
            paramGrid.Controls.Add(noiseZInput, 1, 3);

            paramGrid.Controls.Add(CreateFieldCaption("Y 平滑时间 (ms)"), 0, 4);
            paramGrid.Controls.Add(CreateFieldCaption("Z 平滑时间 (ms)"), 1, 4);
            paramGrid.Controls.Add(smoothingYInput, 0, 5);
            paramGrid.Controls.Add(smoothingZInput, 1, 5);
            flow.Controls.Add(paramGrid);

            var boostRow = new TableLayoutPanel();
            boostRow.Width = 248;
            boostRow.Height = 28;
            boostRow.ColumnCount = 2;
            boostRow.RowCount = 1;
            boostRow.Margin = new Padding(0, 2, 0, 6);
            boostRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 46.0f));
            boostRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 54.0f));

            var boostLabel = CreateFieldCaption("动画灵动增强");
            boostLabel.Dock = DockStyle.Fill;
            boostLabel.TextAlign = ContentAlignment.MiddleLeft;

            visualBoostCombo = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Dock = DockStyle.Fill };
            visualBoostCombo.Items.AddRange(new object[]
            {
                "1.0x 标准比例",
                "1.6x 灵动增强 (推荐)",
                "2.4x 敏锐微振",
                "3.2x 强效放大"
            });
            visualBoostCombo.SelectedIndex = 1;
            visualBoostCombo.SelectedIndexChanged += delegate { ApplyVisualBoost(); };

            boostRow.Controls.Add(boostLabel, 0, 0);
            boostRow.Controls.Add(visualBoostCombo, 1, 0);
            flow.Controls.Add(boostRow);

            var btnRow = new TableLayoutPanel();
            btnRow.Width = 248;
            btnRow.Height = 30;
            btnRow.ColumnCount = 3;
            btnRow.RowCount = 1;
            btnRow.Margin = new Padding(0, 2, 0, 2);
            btnRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 40.0f));
            btnRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 30.0f));
            btnRow.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 30.0f));

            var save = CreateCommandButton("保存参数", Color.FromArgb(37, 99, 235));
            save.Dock = DockStyle.Fill;
            save.Margin = new Padding(0, 0, 3, 0);
            save.Font = new Font("Microsoft YaHei UI", 8.2f, FontStyle.Bold);
            save.Click += delegate
            {
                try { ReadSettings().Save(settingsPath); statusDetail.Text = "显示参数已保存至 display_settings.xml"; }
                catch (Exception ex) { MessageBox.Show(this, ex.Message, "保存失败"); }
            };

            var fitNoiseBtn = CreateCommandButton("静止拟合", Color.FromArgb(100, 116, 139));
            fitNoiseBtn.Dock = DockStyle.Fill;
            fitNoiseBtn.Margin = new Padding(2, 0, 2, 0);
            fitNoiseBtn.Font = new Font("Microsoft YaHei UI", 8.0f, FontStyle.Bold);
            fitNoiseBtn.Click += delegate { FitFromRecording("静止噪声"); };

            var fitGainBtn = CreateCommandButton("增益拟合", Color.FromArgb(100, 116, 139));
            fitGainBtn.Dock = DockStyle.Fill;
            fitGainBtn.Margin = new Padding(3, 0, 0, 0);
            fitGainBtn.Font = new Font("Microsoft YaHei UI", 8.0f, FontStyle.Bold);
            fitGainBtn.Click += delegate { FitFromRecording("Y轴增益"); };

            btnRow.Controls.Add(save, 0, 0);
            btnRow.Controls.Add(fitNoiseBtn, 1, 0);
            btnRow.Controls.Add(fitGainBtn, 2, 0);
            flow.Controls.Add(btnRow);

            laboratoryMode.CheckedChanged += delegate
            {
                if (!laboratoryMode.Checked) return;
                var settings = ReadSettings();
                settings.ApplyLaboratoryProfile();
                SetSettings(settings);
            };

            card.Controls.Add(flow);
            return card;
        }

        private Control BuildRightDashboard()
        {
            var outer = new Panel();
            outer.Dock = DockStyle.Right;
            outer.Width = 342;
            outer.Padding = new Padding(6, 10, 10, 10);
            outer.BackColor = Color.FromArgb(241, 245, 249);
            outer.AutoScroll = true;

            var stack = new FlowLayoutPanel();
            stack.Dock = DockStyle.Fill;
            stack.FlowDirection = FlowDirection.TopDown;
            stack.WrapContents = false;
            stack.AutoScroll = true;
            stack.Padding = new Padding(0);

            // Card A: AI State Estimation & 5s Early Warning
            var aiCard = CreateCardPanel(320, "AI 智能诊断与 5s 趋势预警", Color.FromArgb(124, 58, 237));
            var aiFlow = CreateCardContentFlow(304);

            aiBannerPanel = new Panel();
            aiBannerPanel.Width = 302;
            aiBannerPanel.Height = 46;
            aiBannerPanel.BackColor = Color.FromArgb(243, 244, 246);
            aiBannerPanel.Padding = new Padding(8, 4, 8, 4);
            aiBannerPanel.Margin = new Padding(0, 0, 0, 6);

            var aiWarnTitle = new Label();
            aiWarnTitle.Text = "AI 智能预警诊断";
            aiWarnTitle.AutoSize = true;
            aiWarnTitle.Font = new Font("Microsoft YaHei UI", 7.8f, FontStyle.Bold);
            aiWarnTitle.ForeColor = Color.FromArgb(100, 116, 139);
            aiWarnTitle.Location = new Point(8, 4);

            var aiWarnValue = new Label();
            aiWarnValue.Text = "等待有效数据";
            aiWarnValue.Location = new Point(8, 21);
            aiWarnValue.Size = new Size(286, 20);
            aiWarnValue.AutoEllipsis = true;
            aiWarnValue.Font = new Font("Microsoft YaHei UI", 9.0f, FontStyle.Bold);
            aiWarnValue.ForeColor = Color.FromArgb(30, 41, 59);
            metricValues["aiWarning"] = aiWarnValue;

            aiBannerPanel.Controls.Add(aiWarnTitle);
            aiBannerPanel.Controls.Add(aiWarnValue);
            aiFlow.Controls.Add(aiBannerPanel);

            var aiGrid = CreateTwoColumnMetricGrid(302, 2);
            AddMetricTile(aiGrid, 0, 0, "AI 状态识别 (MLP+HMM)", "aiRegime");
            AddMetricTile(aiGrid, 1, 0, "5s 趋势预估 (Holt)", "aiForecast");
            AddMetricTile(aiGrid, 0, 1, "AI 异常评分 (马氏)", "aiAnomaly");
            AddMetricTile(aiGrid, 1, 1, "运动状态判定", "motion");
            aiFlow.Controls.Add(aiGrid);
            aiCard.Controls.Add(aiFlow);
            stack.Controls.Add(aiCard);

            // Card B: Tri-Axis Real-time Features
            var featCard = CreateCardPanel(320, "三轴振动实时特征 (1Hz 窗口 / 10Hz 波形)", Color.FromArgb(37, 99, 235));
            var featFlow = CreateCardContentFlow(304);
            AddWideMetricTile(featFlow, 302, "瞬时加速度 AX / AY / AZ", "acceleration");
            AddWideMetricTile(featFlow, 302, "三轴峰值 Peak X / Y / Z", "peak");
            AddWideMetricTile(featFlow, 302, "三轴有效值 RMS X / Y / Z", "rms");

            var featGrid = CreateTwoColumnMetricGrid(302, 2);
            AddMetricTile(featGrid, 0, 0, "合成总值 Total RMS", "totalRms");
            AddMetricTile(featGrid, 1, 0, "主导轴向", "dominant");
            AddMetricTile(featGrid, 0, 1, "低频 / MCU 主频 (Hz)", "frequency");
            AddMetricTile(featGrid, 1, 1, "各轴频率 X/Y/Z", "axisFrequency");
            featFlow.Controls.Add(featGrid);
            featCard.Controls.Add(featFlow);
            stack.Controls.Add(featCard);

            // Card C: Dual-Axis Response & Impact
            var respCard = CreateCardPanel(320, "双轴振型响应与冲击监测", Color.FromArgb(16, 185, 129));
            var respFlow = CreateCardContentFlow(304);
            var respGrid = CreateTwoColumnMetricGrid(302, 2);
            AddMetricTile(respGrid, 0, 0, "Y / Z 独立响应", "motionPlane");
            AddMetricTile(respGrid, 1, 0, "Y / Z 显示满幅比", "displacement");
            AddMetricTile(respGrid, 0, 1, "MCU 冲击提示", "impact");
            AddMetricTile(respGrid, 1, 1, "有效帧 / 丢弃", "sequence");
            respFlow.Controls.Add(respGrid);

            longitudinalBar = new LongitudinalBarControl();
            longitudinalBar.Width = 302;
            longitudinalBar.Margin = new Padding(0, 4, 0, 2);
            respFlow.Controls.Add(longitudinalBar);
            respCard.Controls.Add(respFlow);
            stack.Controls.Add(respCard);

            // Card D: Link & Protocol Telemetry
            var linkCard = CreateCardPanel(320, "通信链路与同步状态", Color.FromArgb(100, 116, 139));
            var linkFlow = CreateCardContentFlow(304);
            var linkGrid = CreateTwoColumnMetricGrid(302, 1);
            AddMetricTile(linkGrid, 0, 0, "串口接收速率", "serialRate");
            AddMetricTile(linkGrid, 1, 0, "串口同步状态", "serialSync");
            linkFlow.Controls.Add(linkGrid);
            linkCard.Controls.Add(linkFlow);
            stack.Controls.Add(linkCard);

            outer.Controls.Add(stack);
            return outer;
        }

        private void ApplyVisualBoost()
        {
            if (visualBoostCombo == null || topView == null || sideView == null) return;
            double boost = 1.6;
            if (visualBoostCombo.SelectedIndex == 0) boost = 1.0;
            else if (visualBoostCombo.SelectedIndex == 1) boost = 1.6;
            else if (visualBoostCombo.SelectedIndex == 2) boost = 2.4;
            else if (visualBoostCombo.SelectedIndex == 3) boost = 3.2;
            topView.VisualBoost = boost;
            sideView.VisualBoost = boost;
            topView.Invalidate();
            sideView.Invalidate();
        }

        private static ComboBox SmoothingCombo()
        {
            var combo = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Dock = DockStyle.Fill, Margin = new Padding(0, 1, 4, 2) };
            combo.Items.AddRange(new object[] { 40, 60, 80 });
            combo.SelectedIndex = 1;
            return combo;
        }

        private DisplaySettings ReadSettings()
        {
            displaySettings = new DisplaySettings
            {
                GainY = (double)gainYInput.Value,
                GainZ = (double)gainZInput.Value,
                NoiseY = (double)noiseYInput.Value,
                NoiseZ = (double)noiseZInput.Value,
                SmoothingYMs = (int)smoothingYInput.SelectedItem,
                SmoothingZMs = (int)smoothingZInput.SelectedItem
            };
            return displaySettings;
        }

        private void SetSettings(DisplaySettings settings)
        {
            gainYInput.Value = (decimal)settings.GainY;
            gainZInput.Value = (decimal)settings.GainZ;
            noiseYInput.Value = (decimal)settings.NoiseY;
            noiseZInput.Value = (decimal)settings.NoiseZ;
            smoothingYInput.SelectedItem = settings.SmoothingYMs;
            smoothingZInput.SelectedItem = settings.SmoothingZMs;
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
                    string detail = string.Format("Y/Z增益：{0:F2} / {1:F2}\r\nY/Z阈值：{2:F4} / {3:F4} g\r\n应用此初步建议？",
                        proposed.GainY, proposed.GainZ, proposed.NoiseY, proposed.NoiseZ);
                    if (MessageBox.Show(this, detail, "实测记录拟合", MessageBoxButtons.YesNo) == DialogResult.Yes)
                    {
                        laboratoryMode.Checked = false;
                        SetSettings(proposed);
                    }
                }
                catch (Exception ex) { MessageBox.Show(this, ex.Message, "拟合未完成"); }
            }
        }

        private Control BuildMainArea()
        {
            var outer = new Panel();
            outer.Dock = DockStyle.Fill;
            outer.Padding = new Padding(4, 10, 4, 10);
            outer.BackColor = Color.FromArgb(241, 245, 249);

            var layout = new TableLayoutPanel();
            layout.Dock = DockStyle.Fill;
            layout.RowCount = 2;
            layout.ColumnCount = 1;
            layout.RowStyles.Add(new RowStyle(SizeType.Percent, 53.0f));
            layout.RowStyles.Add(new RowStyle(SizeType.Percent, 47.0f));

            var views = new TableLayoutPanel();
            views.Dock = DockStyle.Fill;
            views.ColumnCount = 2;
            views.RowCount = 1;
            views.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));
            views.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));
            views.Padding = new Padding(0, 0, 0, 6);

            topView = new ConductorViewControl();
            topView.Dock = DockStyle.Fill;
            topView.ViewMode = ConductorViewMode.Top;
            topView.Margin = new Padding(0, 0, 4, 0);

            sideView = new ConductorViewControl();
            sideView.Dock = DockStyle.Fill;
            sideView.ViewMode = ConductorViewMode.Side;
            sideView.Margin = new Padding(4, 0, 0, 0);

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
                startButton.BackColor = Color.FromArgb(37, 99, 235);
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
                startButton.BackColor = Color.FromArgb(220, 38, 38);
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
                    throw new InvalidOperationException("请先选择 CSV 文件。");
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
            McuHealthState health = engine.Health;
            bool healthy = health == null || (health.Ready(sample.TimeSeconds) && health.Error == 0 && health.Saturation == 0);
            processor.AddSample(sample, source, packetLossCount, healthy);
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
                        startButton.BackColor = Color.FromArgb(37, 99, 235);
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
            double visualStepDt = paused ? 0.0 : dt;
            double lowFreq = animationAvailable && featureFresh && state.LowFrequencyHz > 0 ? state.LowFrequencyHz : 0;
            bool hasMcuFreqY = featureFresh && state.FrequencyYValid;
            bool hasMcuFreqZ = featureFresh && state.FrequencyZValid;
            bool useLowFreqY = !hasMcuFreqY && lowFreq > 0 && response.Y.Active;
            bool useLowFreqZ = !hasMcuFreqZ && lowFreq > 0 && response.Z.Active;
            topView.FrequencyLabel = useLowFreqY ? "低频估计" : null;
            sideView.FrequencyLabel = useLowFreqZ ? "低频估计" : null;
            ConfigureConductor(topView, response.Y.Output,
                hasMcuFreqY ? state.FrequencyYHz : (useLowFreqY ? lowFreq : 0),
                state.VibrationAy, state.RmsY, state.PeakY, response.Y.Active,
                stateColor, animationAvailable, visualStepDt);
            ConfigureConductor(sideView, response.Z.Output,
                hasMcuFreqZ ? state.FrequencyZHz : (useLowFreqZ ? lowFreq : 0),
                state.VibrationAz, state.RmsZ, state.PeakZ, response.Z.Active,
                stateColor, animationAvailable, visualStepDt);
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
                statusBadge.ForeColor = Color.FromArgb(132, 92, 10);
                foreach (string key in new string[] { "peak", "rms", "totalRms", "aiRegime", "aiAnomaly", "aiForecast" })
                    metricValues[key].Text = "无效 / 等待完整窗口";
            }
        }

        private static void ConfigureConductor(
            ConductorViewControl view,
            double displacementNormalized,
            double frequencyHz,
            double instantG,
            double rmsG,
            double peakG,
            bool axisActive,
            Color color,
            bool available,
            double stepDt)
        {
            view.DisplacementNormalized = displacementNormalized;
            view.MotionColor = color;
            view.DataAvailable = available;
            view.FrequencyHz = frequencyHz;
            view.InstantAccelerationG = instantG;
            view.RmsG = rmsG;
            view.PeakG = peakG;
            view.AxisActive = axisActive;
            if (stepDt > 0.0)
            {
                view.StepAnimation(stepDt);
            }
            view.Invalidate();
        }

        private void UpdateMetrics(MotionState state, bool dataAvailable, bool featureFresh, MlPrediction ml)
        {
            metricValues["acceleration"].Text = string.Format("{0:F4} / {1:F4} / {2:F4} g", state.Ax, state.Ay, state.Az);
            metricValues["peak"].Text = string.Format("{0:F4} / {1:F4} / {2:F4} g", state.PeakX, state.PeakY, state.PeakZ);
            metricValues["rms"].Text = string.Format("{0:F4} / {1:F4} / {2:F4} g", state.RmsX, state.RmsY, state.RmsZ);
            metricValues["totalRms"].Text = state.TotalRms.ToString("F4") + " g";
            bool frequenciesFresh = !state.FormalProtocol || featureFresh;
            bool ready = dataAvailable && featureFresh && ml != null && !ml.GatedByHardware;
            metricValues["frequency"].Text = FormatFrequency(state.LowFrequencyHz, ready && state.LowFrequencyHz > 0)
                + " / " + FormatFrequency(state.MainFrequencyHz, frequenciesFresh && state.FrequencyValid);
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
                if (aiBannerPanel != null) aiBannerPanel.BackColor = Color.FromArgb(241, 245, 249);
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
                if (aiBannerPanel != null)
                {
                    if (ml.AlertLevel == MlAlertLevel.Critical) aiBannerPanel.BackColor = Color.FromArgb(254, 226, 226);
                    else if (ml.AlertLevel == MlAlertLevel.Warning) aiBannerPanel.BackColor = Color.FromArgb(254, 243, 199);
                    else if (ml.AlertLevel == MlAlertLevel.Attention) aiBannerPanel.BackColor = Color.FromArgb(219, 234, 254);
                    else aiBannerPanel.BackColor = Color.FromArgb(209, 250, 229);
                }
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
                label.ForeColor = dataAvailable ? Color.FromArgb(15, 23, 42) : Color.FromArgb(148, 163, 184);
            }
        }

        private void UpdateStatusBadge(MotionState state, bool dataAvailable,
                                       bool featureFresh, bool algorithmReady, MlPrediction ml)
        {
            if (!engine.IsRunning)
            {
                statusBadge.Text = "已停止";
                statusBadge.BackColor = Color.FromArgb(51, 65, 85);
                statusBadge.ForeColor = Color.FromArgb(226, 232, 240);
                return;
            }
            if (!dataAvailable)
            {
                statusBadge.Text = "等待数据";
                statusBadge.BackColor = Color.FromArgb(51, 65, 85);
                statusBadge.ForeColor = Color.FromArgb(226, 232, 240);
                return;
            }

            if (state.FormalProtocol && !featureFresh)
            {
                statusBadge.Text = "特征超时";
                statusBadge.BackColor = Color.FromArgb(71, 85, 105);
                statusBadge.ForeColor = Color.White;
                return;
            }
            if (state.FormalProtocol && state.CalibrationFailed)
            {
                statusBadge.Text = "标定失败·重试中";
                statusBadge.BackColor = Color.FromArgb(254, 226, 226);
                statusBadge.ForeColor = Color.FromArgb(185, 28, 28);
                return;
            }
            if (state.FormalProtocol && !state.Calibrated)
            {
                statusBadge.Text = "标定中";
                statusBadge.BackColor = Color.FromArgb(219, 234, 254);
                statusBadge.ForeColor = Color.FromArgb(29, 78, 216);
                return;
            }
            if (state.FormalProtocol && !state.AttitudeValid)
            {
                statusBadge.Text = "姿态无效";
                statusBadge.BackColor = Color.FromArgb(254, 243, 199);
                statusBadge.ForeColor = Color.FromArgb(180, 83, 9);
                return;
            }
            if (!algorithmReady)
            {
                statusBadge.Text = "等待算法";
                statusBadge.BackColor = Color.FromArgb(71, 85, 105);
                statusBadge.ForeColor = Color.White;
                return;
            }

            if (ml != null && !ml.GatedByHardware)
            {
                if (ml.AlertLevel == MlAlertLevel.Critical)
                {
                    statusBadge.Text = "告警 · " + ml.RegimeLabelZh;
                    statusBadge.BackColor = Color.FromArgb(254, 226, 226);
                    statusBadge.ForeColor = Color.FromArgb(185, 28, 28);
                    return;
                }
                if (ml.AlertLevel == MlAlertLevel.Warning)
                {
                    statusBadge.Text = "预警 · " + ml.RegimeLabelZh;
                    statusBadge.BackColor = Color.FromArgb(254, 243, 199);
                    statusBadge.ForeColor = Color.FromArgb(180, 83, 9);
                    return;
                }
                if (ml.AlertLevel == MlAlertLevel.Attention)
                {
                    statusBadge.Text = ml.IsPredictiveEarlyWarning ? "超前关注·上升" : ("关注 · " + ml.RegimeLabelZh);
                    statusBadge.BackColor = Color.FromArgb(219, 234, 254);
                    statusBadge.ForeColor = Color.FromArgb(29, 78, 216);
                    return;
                }
            }

            if (state.TotalRms < 0.02)
            {
                statusBadge.Text = "正常";
                statusBadge.BackColor = Color.FromArgb(209, 250, 229);
                statusBadge.ForeColor = Color.FromArgb(4, 120, 87);
            }
            else if (state.TotalRms < 0.05)
            {
                statusBadge.Text = "预警";
                statusBadge.BackColor = Color.FromArgb(254, 243, 199);
                statusBadge.ForeColor = Color.FromArgb(180, 83, 9);
            }
            else
            {
                statusBadge.Text = "异常";
                statusBadge.BackColor = Color.FromArgb(254, 226, 226);
                statusBadge.ForeColor = Color.FromArgb(185, 28, 28);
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
            if (topView != null) topView.ResetVisualState();
            if (sideView != null) sideView.ResetVisualState();
            previousDataTime = engine.DataTime;
        }

        private void OnFormClosing(object sender, FormClosingEventArgs e)
        {
            uiTimer.Stop();
            engine.Dispose();
        }

        private static Panel CreateCardPanel(int width, string title, Color accentColor)
        {
            var card = new Panel();
            card.Width = width;
            card.AutoSize = true;
            card.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            card.BackColor = Color.White;
            card.Margin = new Padding(0, 0, 0, 8);
            card.Padding = new Padding(8, 30, 8, 8);

            card.Paint += delegate(object sender, PaintEventArgs e)
            {
                Graphics g = e.Graphics;
                Rectangle r = card.ClientRectangle;
                using (var borderPen = new Pen(Color.FromArgb(214, 222, 231), 1.0f))
                using (var barBrush = new SolidBrush(accentColor))
                using (var headerBg = new SolidBrush(Color.FromArgb(248, 250, 252)))
                using (var titleFont = new Font("Microsoft YaHei UI", 9.0f, FontStyle.Bold))
                using (var titleBrush = new SolidBrush(Color.FromArgb(15, 23, 42)))
                {
                    g.FillRectangle(headerBg, 1, 1, Math.Max(0, r.Width - 2), 26);
                    g.FillRectangle(barBrush, 1, 1, 4, 26);
                    g.DrawRectangle(borderPen, 0, 0, Math.Max(0, r.Width - 1), Math.Max(0, r.Height - 1));
                    g.DrawString(title, titleFont, titleBrush, 10, 5);
                }
            };
            return card;
        }

        private static FlowLayoutPanel CreateCardContentFlow(int width)
        {
            var flow = new FlowLayoutPanel();
            flow.Width = width;
            flow.AutoSize = true;
            flow.AutoSizeMode = AutoSizeMode.GrowAndShrink;
            flow.FlowDirection = FlowDirection.TopDown;
            flow.WrapContents = false;
            flow.Margin = new Padding(0);
            flow.Padding = new Padding(0);
            return flow;
        }

        private static Label CreateFieldCaption(string text)
        {
            var label = new Label();
            label.Text = text;
            label.AutoSize = true;
            label.Font = new Font("Microsoft YaHei UI", 8.0f);
            label.ForeColor = Color.FromArgb(100, 116, 139);
            label.Margin = new Padding(0, 1, 0, 1);
            return label;
        }

        private static TableLayoutPanel CreateTwoColumnMetricGrid(int width, int rows)
        {
            var grid = new TableLayoutPanel();
            grid.Width = width;
            grid.Height = rows * 44;
            grid.ColumnCount = 2;
            grid.RowCount = rows;
            grid.Margin = new Padding(0);
            grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));
            grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50.0f));
            for (int r = 0; r < rows; r++)
            {
                grid.RowStyles.Add(new RowStyle(SizeType.Absolute, 44.0f));
            }
            return grid;
        }

        private void AddMetricTile(TableLayoutPanel grid, int col, int row, string title, string key)
        {
            var tile = new Panel();
            tile.Dock = DockStyle.Fill;
            tile.BackColor = Color.FromArgb(248, 250, 252);
            tile.Margin = new Padding(col == 0 ? 0 : 2, 2, col == 0 ? 2 : 0, 2);
            tile.Padding = new Padding(6, 3, 4, 2);

            var titleLabel = new Label();
            titleLabel.Text = title;
            titleLabel.Location = new Point(6, 3);
            titleLabel.Size = new Size(136, 15);
            titleLabel.Font = new Font("Microsoft YaHei UI", 7.6f);
            titleLabel.ForeColor = Color.FromArgb(100, 116, 139);

            var valueLabel = new Label();
            valueLabel.Text = "-";
            valueLabel.Location = new Point(6, 19);
            valueLabel.Size = new Size(138, 19);
            valueLabel.AutoEllipsis = true;
            valueLabel.Font = new Font("Consolas", 9.2f, FontStyle.Bold);
            valueLabel.ForeColor = Color.FromArgb(15, 23, 42);

            metricValues[key] = valueLabel;
            tile.Controls.Add(titleLabel);
            tile.Controls.Add(valueLabel);
            grid.Controls.Add(tile, col, row);
        }

        private void AddWideMetricTile(FlowLayoutPanel parent, int width, string title, string key)
        {
            var tile = new Panel();
            tile.Width = width;
            tile.Height = 36;
            tile.BackColor = Color.FromArgb(248, 250, 252);
            tile.Margin = new Padding(0, 0, 0, 4);

            var titleLabel = new Label();
            titleLabel.Text = title;
            titleLabel.Location = new Point(6, 9);
            titleLabel.Size = new Size(132, 18);
            titleLabel.Font = new Font("Microsoft YaHei UI", 7.8f);
            titleLabel.ForeColor = Color.FromArgb(100, 116, 139);

            var valueLabel = new Label();
            valueLabel.Text = "-";
            valueLabel.Location = new Point(138, 8);
            valueLabel.Size = new Size(width - 144, 20);
            valueLabel.TextAlign = ContentAlignment.MiddleRight;
            valueLabel.AutoEllipsis = true;
            valueLabel.Font = new Font("Consolas", 9.2f, FontStyle.Bold);
            valueLabel.ForeColor = Color.FromArgb(15, 23, 42);

            metricValues[key] = valueLabel;
            tile.Controls.Add(titleLabel);
            tile.Controls.Add(valueLabel);
            parent.Controls.Add(tile);
        }

        private static NumericUpDown CreateDecimalInput(decimal minimum, decimal maximum, decimal value, int decimals)
        {
            var input = new NumericUpDown();
            input.Minimum = minimum;
            input.Maximum = maximum;
            input.Value = value;
            input.DecimalPlaces = decimals;
            input.Increment = decimals >= 3 ? 0.001M : 0.1M;
            input.Dock = DockStyle.Fill;
            input.Margin = new Padding(0, 1, 4, 2);
            return input;
        }

        private static Button CreateCommandButton(string text, Color color)
        {
            var button = new Button();
            button.Text = text;
            button.Height = 30;
            button.FlatStyle = FlatStyle.Flat;
            button.FlatAppearance.BorderSize = 0;
            button.BackColor = color;
            button.ForeColor = Color.White;
            button.Font = new Font("Microsoft YaHei UI", 8.8f, FontStyle.Bold);
            button.Cursor = Cursors.Hand;
            return button;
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
                return Color.FromArgb(148, 163, 184);
            }
            if (totalRms < 0.02)
            {
                return Color.FromArgb(16, 185, 129);
            }
            if (totalRms < 0.05)
            {
                return Color.FromArgb(245, 158, 11);
            }
            return Color.FromArgb(220, 38, 38);
        }
    }
}
