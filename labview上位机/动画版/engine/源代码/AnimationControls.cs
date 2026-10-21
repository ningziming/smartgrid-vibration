using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;

namespace SmartGridAnimation
{
    internal enum ConductorViewMode
    {
        Top,
        Side
    }

    internal sealed class ConductorViewControl : Control
    {
        public ConductorViewMode ViewMode { get; set; }
        public double DisplacementNormalized { get; set; }
        public Color MotionColor { get; set; }
        public bool DataAvailable { get; set; }
        public double FrequencyHz { get; set; }
        public bool UsesMcuFeatures { get; set; }

        public ConductorViewControl()
        {
            DoubleBuffered = true;
            BackColor = Color.White;
            ForeColor = Color.FromArgb(32, 42, 52);
            MotionColor = Color.FromArgb(32, 142, 86);
            DataAvailable = false;
            MinimumSize = new Size(320, 220);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;

            Rectangle bounds = ClientRectangle;
            using (var borderPen = new Pen(Color.FromArgb(210, 216, 222)))
            {
                g.DrawRectangle(borderPen, 0, 0, Math.Max(0, bounds.Width - 1), Math.Max(0, bounds.Height - 1));
            }

            string title = ViewMode == ConductorViewMode.Top ? "俯视图：横向摆动 Y" : "侧视图：垂直振动 Z";
            using (var titleFont = new Font("Microsoft YaHei UI", 11.0f, FontStyle.Bold))
            using (var titleBrush = new SolidBrush(ForeColor))
            {
                g.DrawString(title, titleFont, titleBrush, 16, 12);
            }

            using (var smallFont = new Font("Microsoft YaHei UI", 8.5f))
            using (var textBrush = new SolidBrush(Color.FromArgb(92, 102, 112)))
            {
                string note = DataAvailable
                    ? string.Format("响应 {0:+0;-0;0}%  |  {2}频率 {1}",
                        DisplacementNormalized / AxisResponse.MaximumDisplay * 100,
                        FrequencyHz > 0 ? FrequencyHz.ToString("F2") + " Hz" : "--",
                        UsesMcuFeatures ? "MCU" : "兼容估计")
                    : "数据不可用 / 等待标定";
                g.DrawString(note, smallFont, textBrush, new RectangleF(16, 36, Math.Max(1, bounds.Width - 28), 30));
                g.DrawString("运动状态估计 · 非真实位移", smallFont, textBrush, 16, bounds.Height - 27);
            }

            int left = 44;
            int right = Math.Max(left + 20, bounds.Width - 30);
            int top = 67;
            int bottom = Math.Max(top + 20, bounds.Height - 42);

            using (var gridPen = new Pen(Color.FromArgb(236, 239, 242), 1.0f))
            {
                for (int i = 0; i <= 8; i++)
                {
                    float x = left + (right - left) * i / 8.0f;
                    g.DrawLine(gridPen, x, top, x, bottom);
                }
                for (int i = 0; i <= 4; i++)
                {
                    float y = top + (bottom - top) * i / 4.0f;
                    g.DrawLine(gridPen, left, y, right, y);
                }
            }

            PointF[] restPoints = new PointF[41];
            PointF[] points = new PointF[41];
            for (int i = 0; i < points.Length; i++)
            {
                double xNorm = i / 40.0;
                double shape = Math.Sin(Math.PI * xNorm);
                float x = (float)(left + (right - left) * xNorm);
                float y;
                if (ViewMode == ConductorViewMode.Top)
                {
                    double displacement = DisplacementNormalized * shape;
                    restPoints[i] = new PointF(x, (float)((top + bottom) * 0.5));
                    y = (float)((top + bottom) * 0.5 - displacement * (bottom - top));
                }
                else
                {
                    double staticSag = 0.20 * 4.0 * xNorm * (1.0 - xNorm);
                    double vibration = DisplacementNormalized * shape;
                    restPoints[i] = new PointF(
                        x,
                        (float)(top + 0.20 * (bottom - top) + staticSag * (bottom - top)));
                    y = (float)(top + 0.20 * (bottom - top) + (staticSag - vibration) * (bottom - top));
                }
                points[i] = new PointF(x, y);
            }

            using (var restPen = new Pen(Color.FromArgb(160, 168, 176), 1.4f))
            {
                restPen.DashStyle = DashStyle.Dash;
                g.DrawLines(restPen, restPoints);
            }

            Color lineColor = DataAvailable ? MotionColor : Color.FromArgb(150, 156, 162);
            using (var linePen = new Pen(lineColor, 3.0f))
            {
                linePen.LineJoin = LineJoin.Round;
                g.DrawLines(linePen, points);
            }

            DrawSupport(g, points[0]);
            DrawSupport(g, points[points.Length - 1]);
            using (var centerBrush = new SolidBrush(lineColor))
            {
                PointF center = points[points.Length / 2];
                g.FillEllipse(centerBrush, center.X - 4, center.Y - 4, 8, 8);
            }
        }

        private void DrawSupport(Graphics g, PointF point)
        {
            using (var brush = new SolidBrush(Color.FromArgb(43, 52, 61)))
            using (var pen = new Pen(Color.FromArgb(43, 52, 61), 2.0f))
            {
                g.FillEllipse(brush, point.X - 5, point.Y - 5, 10, 10);
                g.DrawLine(pen, point.X, point.Y + 5, point.X, point.Y + 23);
                g.DrawLine(pen, point.X - 9, point.Y + 23, point.X + 9, point.Y + 23);
            }
        }
    }

    internal sealed class TriAxisPlotControl : Control
    {
        private HistorySnapshot history = new HistorySnapshot();

        public TriAxisPlotControl()
        {
            DoubleBuffered = true;
            BackColor = Color.White;
            MinimumSize = new Size(600, 240);
        }

        public void SetHistory(HistorySnapshot snapshot)
        {
            history = snapshot ?? new HistorySnapshot();
            Invalidate();
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;

            Rectangle bounds = ClientRectangle;
            using (var borderPen = new Pen(Color.FromArgb(210, 216, 222)))
            {
                g.DrawRectangle(borderPen, 0, 0, Math.Max(0, bounds.Width - 1), Math.Max(0, bounds.Height - 1));
            }

            using (var titleFont = new Font("Microsoft YaHei UI", 11.0f, FontStyle.Bold))
            using (var titleBrush = new SolidBrush(Color.FromArgb(32, 42, 52)))
            {
                g.DrawString("三轴加速度实时曲线", titleFont, titleBrush, 16, 12);
            }

            DrawLegend(g, 230, 17, Color.FromArgb(210, 57, 68), "X");
            DrawLegend(g, 285, 17, Color.FromArgb(28, 150, 91), "Y");
            DrawLegend(g, 340, 17, Color.FromArgb(39, 105, 198), "Z");

            int left = 58;
            int right = Math.Max(left + 20, bounds.Width - 24);
            int top = 48;
            int bottom = Math.Max(top + 20, bounds.Height - 42);

            using (var gridPen = new Pen(Color.FromArgb(235, 238, 241)))
            using (var axisPen = new Pen(Color.FromArgb(120, 128, 136)))
            using (var labelFont = new Font("Microsoft YaHei UI", 8.0f))
            using (var labelBrush = new SolidBrush(Color.FromArgb(88, 98, 108)))
            {
                for (int i = 0; i <= 10; i++)
                {
                    float x = left + (right - left) * i / 10.0f;
                    g.DrawLine(gridPen, x, top, x, bottom);
                }
                for (int i = 0; i <= 4; i++)
                {
                    float y = top + (bottom - top) * i / 4.0f;
                    g.DrawLine(gridPen, left, y, right, y);
                }
                g.DrawLine(axisPen, left, bottom, right, bottom);
                g.DrawLine(axisPen, left, top, left, bottom);
                g.DrawString("g", labelFont, labelBrush, 18, top - 4);
                g.DrawString("最近 10 秒", labelFont, labelBrush, right - 64, bottom + 10);
            }

            if (history.X.Length < 2)
            {
                using (var font = new Font("Microsoft YaHei UI", 10.0f))
                using (var brush = new SolidBrush(Color.FromArgb(130, 138, 146)))
                {
                    g.DrawString("等待数据...", font, brush, left + 12, top + 12);
                }
                return;
            }

            double minimum = double.MaxValue;
            double maximum = double.MinValue;
            ScanRange(history.X, ref minimum, ref maximum);
            ScanRange(history.Y, ref minimum, ref maximum);
            ScanRange(history.Z, ref minimum, ref maximum);
            if (maximum - minimum < 0.05)
            {
                double middle = (maximum + minimum) * 0.5;
                minimum = middle - 0.025;
                maximum = middle + 0.025;
            }
            double padding = (maximum - minimum) * 0.10;
            minimum -= padding;
            maximum += padding;

            DrawSeries(g, history.X, Color.FromArgb(210, 57, 68), left, right, top, bottom, minimum, maximum);
            DrawSeries(g, history.Y, Color.FromArgb(28, 150, 91), left, right, top, bottom, minimum, maximum);
            DrawSeries(g, history.Z, Color.FromArgb(39, 105, 198), left, right, top, bottom, minimum, maximum);

            using (var labelFont = new Font("Consolas", 8.0f))
            using (var labelBrush = new SolidBrush(Color.FromArgb(88, 98, 108)))
            {
                g.DrawString(maximum.ToString("F3"), labelFont, labelBrush, 6, top - 5);
                g.DrawString(minimum.ToString("F3"), labelFont, labelBrush, 6, bottom - 9);
            }
        }

        private static void DrawLegend(Graphics g, int x, int y, Color color, string label)
        {
            using (var pen = new Pen(color, 3.0f))
            using (var font = new Font("Microsoft YaHei UI", 8.5f, FontStyle.Bold))
            using (var brush = new SolidBrush(Color.FromArgb(58, 68, 78)))
            {
                g.DrawLine(pen, x, y + 6, x + 20, y + 6);
                g.DrawString(label, font, brush, x + 26, y);
            }
        }

        private static void ScanRange(double[] values, ref double minimum, ref double maximum)
        {
            for (int i = 0; i < values.Length; i++)
            {
                minimum = Math.Min(minimum, values[i]);
                maximum = Math.Max(maximum, values[i]);
            }
        }

        private static void DrawSeries(
            Graphics g,
            double[] values,
            Color color,
            int left,
            int right,
            int top,
            int bottom,
            double minimum,
            double maximum)
        {
            var points = new PointF[values.Length];
            for (int i = 0; i < values.Length; i++)
            {
                float x = (float)(left + (right - left) * i / Math.Max(1.0, values.Length - 1.0));
                double normalized = (values[i] - minimum) / Math.Max(1e-12, maximum - minimum);
                float y = (float)(bottom - normalized * (bottom - top));
                points[i] = new PointF(x, y);
            }
            using (var pen = new Pen(color, 1.7f))
            {
                g.DrawLines(pen, points);
            }
        }
    }

    internal sealed class LongitudinalBarControl : Control
    {
        public double ValueNormalized { get; set; }
        public Color BarColor { get; set; }

        public LongitudinalBarControl()
        {
            DoubleBuffered = true;
            Height = 42;
            BarColor = Color.FromArgb(39, 105, 198);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            Rectangle bar = new Rectangle(4, 20, Math.Max(10, Width - 8), 10);
            using (var background = new SolidBrush(Color.FromArgb(226, 231, 235)))
            using (var foreground = new SolidBrush(BarColor))
            using (var font = new Font("Microsoft YaHei UI", 8.5f))
            using (var textBrush = new SolidBrush(Color.FromArgb(65, 75, 85)))
            {
                g.DrawString("X 轴纵向振动强度", font, textBrush, 2, 0);
                g.FillRectangle(background, bar);
                int width = (int)(bar.Width * Math.Max(0.0, Math.Min(1.0, ValueNormalized)));
                if (width > 0)
                {
                    g.FillRectangle(foreground, bar.Left, bar.Top, width, bar.Height);
                }
            }
        }
    }
}
