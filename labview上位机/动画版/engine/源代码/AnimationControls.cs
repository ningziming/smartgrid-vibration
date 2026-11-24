using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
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
        private const int SpanPointCount = 65;
        private const int TrailCapacity = 6;

        private readonly Queue<float[]> trailNormY = new Queue<float[]>();
        private float[] envelopeMinY;
        private float[] envelopeMaxY;

        private double smoothDisp;
        private double smoothVel;
        private double lastRawDisp;
        private double wavePhase;
        private double pulsePhase;

        public ConductorViewMode ViewMode { get; set; }
        public double DisplacementNormalized { get; set; }
        public Color MotionColor { get; set; }
        public bool DataAvailable { get; set; }
        public double FrequencyHz { get; set; }
        public bool UsesMcuFeatures { get; set; }
        public string FrequencyLabel { get; set; }

        public double InstantAccelerationG { get; set; }
        public double RmsG { get; set; }
        public double PeakG { get; set; }
        public bool AxisActive { get; set; }
        public double VisualBoost { get; set; }

        public ConductorViewControl()
        {
            DoubleBuffered = true;
            BackColor = Color.White;
            ForeColor = Color.FromArgb(30, 41, 59);
            MotionColor = Color.FromArgb(16, 185, 129);
            DataAvailable = false;
            VisualBoost = 1.6;
            MinimumSize = new Size(300, 200);
        }

        public void ResetVisualState()
        {
            smoothDisp = 0.0;
            smoothVel = 0.0;
            lastRawDisp = 0.0;
            wavePhase = 0.0;
            pulsePhase = 0.0;
            trailNormY.Clear();
            envelopeMinY = null;
            envelopeMaxY = null;
            Invalidate();
        }

        public void StepAnimation(double dt)
        {
            double clampedDt = Math.Max(0.004, Math.Min(0.08, dt));
            if (!DataAvailable)
            {
                return;
            }

            // Spring-damper follower keeps 60 FPS motion supple between 10 Hz packets
            double target = DisplacementNormalized;
            double rawDelta = target - lastRawDisp;
            lastRawDisp = target;

            double stiffness = 170.0;
            double damping = 22.0;
            double force = stiffness * (target - smoothDisp) - damping * smoothVel + rawDelta * 18.0;
            smoothVel += force * clampedDt;
            smoothDisp += smoothVel * clampedDt;

            double activeFreq = FrequencyHz >= 0.14
                ? Math.Max(0.15, Math.Min(9.5, FrequencyHz))
                : (AxisActive || Math.Abs(target) > 0.0015 ? 2.1 : 0.7);

            wavePhase += 2.0 * Math.PI * activeFreq * clampedDt;
            if (wavePhase > 200.0 * Math.PI)
            {
                wavePhase -= 200.0 * Math.PI;
            }

            pulsePhase += clampedDt * (AxisActive ? 3.6 : 1.2);
            if (pulsePhase > 1.0)
            {
                pulsePhase -= Math.Floor(pulsePhase);
            }

            float[] currentCurve = ComputeNormalizedCurve();
            if (trailNormY.Count >= TrailCapacity)
            {
                trailNormY.Dequeue();
            }
            trailNormY.Enqueue(currentCurve);

            if (envelopeMinY == null || envelopeMinY.Length != SpanPointCount)
            {
                envelopeMinY = (float[])currentCurve.Clone();
                envelopeMaxY = (float[])currentCurve.Clone();
            }
            else
            {
                float decay = (float)Math.Min(0.15, clampedDt * 1.8);
                for (int i = 0; i < SpanPointCount; i++)
                {
                    float rest = GetRestNormalizedY(i / (double)(SpanPointCount - 1));
                    envelopeMinY[i] = Math.Min(currentCurve[i], envelopeMinY[i] + (rest - envelopeMinY[i]) * decay);
                    envelopeMaxY[i] = Math.Max(currentCurve[i], envelopeMaxY[i] + (rest - envelopeMaxY[i]) * decay);
                }
            }
        }

        private float GetRestNormalizedY(double xNorm)
        {
            if (ViewMode == ConductorViewMode.Top)
            {
                return 0.5f;
            }
            double staticSag = 0.18 * 4.0 * xNorm * (1.0 - xNorm);
            return (float)(0.24 + staticSag);
        }

        private float[] ComputeNormalizedCurve()
        {
            var curve = new float[SpanPointCount];
            double rawNorm = DataAvailable ? smoothDisp : DisplacementNormalized;
            if (Math.Abs(rawNorm) < 1e-6 && Math.Abs(DisplacementNormalized) > 1e-6)
            {
                rawNorm = DisplacementNormalized;
            }

            double boost = Math.Max(1.0, Math.Min(4.0, VisualBoost));
            double ratio = Math.Min(1.0, Math.Abs(rawNorm) / AxisResponse.MaximumDisplay);
            double nonLinearMag = Math.Pow(ratio, 0.74) * AxisResponse.MaximumDisplay * Math.Min(1.9, 0.85 + 0.35 * boost);
            double signedPrimary = Math.Sign(rawNorm) * nonLinearMag;

            double dynamicRmsNorm = DataAvailable
                ? Math.Min(0.14, (RmsG / AxisResponse.FullScaleG) * AxisResponse.MaximumDisplay * 0.55 * boost)
                : 0.0;
            double liveOscillation = (AxisActive || Math.Abs(rawNorm) > 0.0008)
                ? dynamicRmsNorm * Math.Sin(wavePhase)
                : 0.0;

            double primaryDisp = Math.Max(-0.34, Math.Min(0.34, signedPrimary + 0.38 * liveOscillation));
            double mode2Amp = DataAvailable && (AxisActive || Math.Abs(primaryDisp) > 0.002)
                ? primaryDisp * 0.24 * Math.Sin(wavePhase * 1.15 + 0.7) + Math.Max(-0.06, Math.Min(0.06, smoothVel * 0.16))
                : 0.0;
            double mode3Amp = DataAvailable && (AxisActive || Math.Abs(primaryDisp) > 0.004)
                ? primaryDisp * 0.10 * Math.Cos(wavePhase * 1.85 - 0.4)
                : 0.0;

            for (int i = 0; i < SpanPointCount; i++)
            {
                double xNorm = i / (double)(SpanPointCount - 1);
                double mode1 = Math.Sin(Math.PI * xNorm);
                double mode2 = Math.Sin(2.0 * Math.PI * xNorm);
                double mode3 = Math.Sin(3.0 * Math.PI * xNorm);
                double totalVibration = primaryDisp * mode1 + mode2Amp * mode2 + mode3Amp * mode3;
                float restY = GetRestNormalizedY(xNorm);
                curve[i] = (float)(restY - totalVibration);
            }
            return curve;
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;

            Rectangle bounds = ClientRectangle;
            using (var bgBrush = new LinearGradientBrush(
                new Rectangle(0, 0, Math.Max(1, bounds.Width), Math.Max(1, bounds.Height)),
                Color.FromArgb(252, 253, 255),
                Color.FromArgb(244, 247, 251),
                LinearGradientMode.Vertical))
            {
                g.FillRectangle(bgBrush, bounds);
            }

            using (var borderPen = new Pen(Color.FromArgb(214, 222, 231), 1.0f))
            {
                g.DrawRectangle(borderPen, 0, 0, Math.Max(0, bounds.Width - 1), Math.Max(0, bounds.Height - 1));
            }

            Color accentColor = DataAvailable ? MotionColor : Color.FromArgb(148, 163, 184);
            using (var topBarBrush = new SolidBrush(accentColor))
            {
                g.FillRectangle(topBarBrush, 1, 1, Math.Max(0, bounds.Width - 2), 3);
            }

            string title = ViewMode == ConductorViewMode.Top
                ? "俯视图 · 横向摆动 Y (水平风偏/舞动)"
                : "侧视图 · 垂直振动 Z (垂向微风振动/弧垂)";
            using (var titleFont = new Font("Microsoft YaHei UI", 10.2f, FontStyle.Bold))
            using (var titleBrush = new SolidBrush(Color.FromArgb(15, 23, 42)))
            {
                g.DrawString(title, titleFont, titleBrush, 14, 10);
            }

            double responsePercent = DisplacementNormalized / AxisResponse.MaximumDisplay * 100.0;
            string badgeText = DataAvailable
                ? string.Format(CultureInfo.InvariantCulture, "响应 {0:+0.0;-0.0;0.0}%  |  {1} {2}",
                    responsePercent,
                    !string.IsNullOrEmpty(FrequencyLabel) ? FrequencyLabel : (UsesMcuFeatures ? "MCU主频" : "估计主频"),
                    FrequencyHz > 0 ? FrequencyHz.ToString("F2", CultureInfo.InvariantCulture) + " Hz" : "--")
                : "等待标定 / 暂无实时数据";

            using (var smallFont = new Font("Microsoft YaHei UI", 8.2f))
            using (var textBrush = new SolidBrush(Color.FromArgb(71, 85, 105)))
            {
                g.DrawString(badgeText, smallFont, textBrush, 14, 33);
                string footerText = string.Format(CultureInfo.InvariantCulture,
                    "状态：{0}   |   多模态柔性振型 · 视觉增益 x{1:F1}（运动状态估计，非真实位移）",
                    !DataAvailable ? "待机" : (AxisActive ? "活动激励" : "微幅基线"),
                    VisualBoost);
                g.DrawString(footerText, smallFont, textBrush, 14, bounds.Height - 23);
            }

            int left = 44;
            int right = Math.Max(left + 40, bounds.Width - 44);
            int top = 58;
            int bottom = Math.Max(top + 40, bounds.Height - 34);

            DrawCoordinateGrid(g, left, right, top, bottom);

            PointF[] restPoints = new PointF[SpanPointCount];
            for (int i = 0; i < SpanPointCount; i++)
            {
                double xNorm = i / (double)(SpanPointCount - 1);
                float x = (float)(left + (right - left) * xNorm);
                float y = top + GetRestNormalizedY(xNorm) * (bottom - top);
                restPoints[i] = new PointF(x, y);
            }

            float[] activeNormCurve = ComputeNormalizedCurve();
            if (DataAvailable && envelopeMinY != null && envelopeMaxY != null && envelopeMinY.Length == SpanPointCount)
            {
                DrawEnvelopeBand(g, left, right, top, bottom, accentColor);
            }

            using (var restPen = new Pen(Color.FromArgb(165, 176, 190), 1.3f))
            {
                restPen.DashStyle = DashStyle.Dash;
                g.DrawLines(restPen, restPoints);
            }

            if (DataAvailable && trailNormY.Count > 1)
            {
                int idx = 0;
                int count = trailNormY.Count;
                foreach (float[] trail in trailNormY)
                {
                    idx++;
                    if (idx == count)
                    {
                        break;
                    }
                    int alpha = 16 + (idx * 52) / count;
                    float width = 1.1f + (idx * 1.2f) / count;
                    PointF[] trailPts = ToScreenPoints(trail, left, right, top, bottom);
                    using (var trailPen = new Pen(Color.FromArgb(alpha, accentColor), width))
                    {
                        trailPen.LineJoin = LineJoin.Round;
                        g.DrawLines(trailPen, trailPts);
                    }
                }
            }

            PointF[] points = ToScreenPoints(activeNormCurve, left, right, top, bottom);

            // Outer soft glow on active conductor
            if (DataAvailable && (AxisActive || Math.Abs(DisplacementNormalized) > 0.002))
            {
                using (var glowPen = new Pen(Color.FromArgb(45, accentColor), 7.0f))
                {
                    glowPen.LineJoin = LineJoin.Round;
                    glowPen.StartCap = LineCap.Round;
                    glowPen.EndCap = LineCap.Round;
                    g.DrawLines(glowPen, points);
                }
            }

            using (var linePen = new Pen(accentColor, 3.2f))
            {
                linePen.LineJoin = LineJoin.Round;
                linePen.StartCap = LineCap.Round;
                linePen.EndCap = LineCap.Round;
                g.DrawLines(linePen, points);
            }

            // Draw Stockbridge dampers near both ends (x ~ 10% and 90%)
            int damperLeftIdx = Math.Max(2, SpanPointCount / 10);
            int damperRightIdx = Math.Min(SpanPointCount - 3, SpanPointCount - 1 - SpanPointCount / 10);
            DrawStockbridgeDamper(g, points[damperLeftIdx], points[damperLeftIdx + 1], accentColor);
            DrawStockbridgeDamper(g, points[damperRightIdx - 1], points[damperRightIdx], accentColor);

            // Draw suspension towers at both ends
            DrawSupport(g, points[0]);
            DrawSupport(g, points[points.Length - 1]);

            // Draw mid-span wireless sensor node, pulse ring & motion vector arrow
            int midIdx = points.Length / 2;
            PointF center = points[midIdx];
            PointF restCenter = restPoints[midIdx];
            DrawMidSpanSensorNode(g, center, restCenter, accentColor);
        }

        private static PointF[] ToScreenPoints(float[] normY, int left, int right, int top, int bottom)
        {
            var pts = new PointF[normY.Length];
            float spanW = right - left;
            float spanH = bottom - top;
            for (int i = 0; i < normY.Length; i++)
            {
                float x = left + spanW * (i / (float)(normY.Length - 1));
                float y = top + normY[i] * spanH;
                pts[i] = new PointF(x, y);
            }
            return pts;
        }

        private void DrawEnvelopeBand(Graphics g, int left, int right, int top, int bottom, Color accentColor)
        {
            var polygon = new PointF[SpanPointCount * 2];
            float spanW = right - left;
            float spanH = bottom - top;
            for (int i = 0; i < SpanPointCount; i++)
            {
                float x = left + spanW * (i / (float)(SpanPointCount - 1));
                polygon[i] = new PointF(x, top + envelopeMinY[i] * spanH);
                polygon[SpanPointCount * 2 - 1 - i] = new PointF(x, top + envelopeMaxY[i] * spanH);
            }
            using (var envBrush = new SolidBrush(Color.FromArgb(22, accentColor)))
            {
                g.FillPolygon(envBrush, polygon);
            }
        }

        private static void DrawCoordinateGrid(Graphics g, int left, int right, int top, int bottom)
        {
            using (var gridBgBrush = new SolidBrush(Color.FromArgb(255, 255, 255)))
            {
                g.FillRectangle(gridBgBrush, left, top, right - left, bottom - top);
            }
            using (var gridPen = new Pen(Color.FromArgb(235, 240, 246), 1.0f))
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
            using (var framePen = new Pen(Color.FromArgb(218, 225, 233), 1.0f))
            {
                g.DrawRectangle(framePen, left, top, right - left, bottom - top);
            }
        }

        private static void DrawStockbridgeDamper(Graphics g, PointF p0, PointF p1, Color accent)
        {
            float dx = p1.X - p0.X;
            float dy = p1.Y - p0.Y;
            float len = (float)Math.Sqrt(dx * dx + dy * dy);
            if (len < 1e-3f) return;
            float ux = dx / len;
            float uy = dy / len;
            float nx = -uy;
            float ny = ux;

            PointF stemEnd = new PointF(p0.X + nx * 6.0f, p0.Y + ny * 6.0f);
            PointF weightL = new PointF(stemEnd.X - ux * 6.5f, stemEnd.Y - uy * 6.5f);
            PointF weightR = new PointF(stemEnd.X + ux * 6.5f, stemEnd.Y + uy * 6.5f);

            using (var damperPen = new Pen(Color.FromArgb(71, 85, 105), 1.6f))
            using (var weightBrush = new SolidBrush(Color.FromArgb(180, accent)))
            {
                g.DrawLine(damperPen, p0, stemEnd);
                g.DrawLine(damperPen, weightL, weightR);
                g.FillEllipse(weightBrush, weightL.X - 2.5f, weightL.Y - 2.5f, 5.0f, 5.0f);
                g.FillEllipse(weightBrush, weightR.X - 2.5f, weightR.Y - 2.5f, 5.0f, 5.0f);
            }
        }

        private void DrawMidSpanSensorNode(Graphics g, PointF center, PointF restCenter, Color accentColor)
        {
            if (DataAvailable && (AxisActive || Math.Abs(center.Y - restCenter.Y) > 1.5f))
            {
                float radius = 7.0f + (float)(pulsePhase * 15.0);
                int alpha = Math.Max(0, (int)((1.0 - pulsePhase) * 130));
                using (var pulsePen = new Pen(Color.FromArgb(alpha, accentColor), 1.8f))
                {
                    g.DrawEllipse(pulsePen, center.X - radius, center.Y - radius, radius * 2.0f, radius * 2.0f);
                }

                float dy = center.Y - restCenter.Y;
                if (Math.Abs(dy) > 3.0f)
                {
                    using (var arrowPen = new Pen(Color.FromArgb(190, accentColor), 1.8f))
                    {
                        arrowPen.CustomEndCap = new AdjustableArrowCap(3.5f, 4.0f);
                        g.DrawLine(arrowPen, restCenter.X, restCenter.Y, center.X, center.Y);
                    }
                }
            }

            using (var haloBrush = new SolidBrush(Color.FromArgb(65, accentColor)))
            using (var centerBrush = new SolidBrush(accentColor))
            using (var coreBrush = new SolidBrush(Color.White))
            {
                g.FillEllipse(haloBrush, center.X - 8.0f, center.Y - 8.0f, 16.0f, 16.0f);
                g.FillEllipse(centerBrush, center.X - 5.0f, center.Y - 5.0f, 10.0f, 10.0f);
                g.FillEllipse(coreBrush, center.X - 2.0f, center.Y - 2.0f, 4.0f, 4.0f);
            }
        }

        private static void DrawSupport(Graphics g, PointF point)
        {
            using (var brush = new SolidBrush(Color.FromArgb(30, 41, 59)))
            using (var pen = new Pen(Color.FromArgb(51, 65, 85), 2.0f))
            using (var insulatorPen = new Pen(Color.FromArgb(100, 116, 139), 1.5f))
            {
                g.FillEllipse(brush, point.X - 4.5f, point.Y - 4.5f, 9.0f, 9.0f);
                g.DrawLine(pen, point.X, point.Y + 4.5f, point.X, point.Y + 24.0f);
                g.DrawLine(insulatorPen, point.X - 5.0f, point.Y + 10.0f, point.X + 5.0f, point.Y + 10.0f);
                g.DrawLine(insulatorPen, point.X - 6.0f, point.Y + 15.0f, point.X + 6.0f, point.Y + 15.0f);
                g.DrawLine(pen, point.X - 10.0f, point.Y + 24.0f, point.X + 10.0f, point.Y + 24.0f);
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
            MinimumSize = new Size(520, 210);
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
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;

            Rectangle bounds = ClientRectangle;
            using (var borderPen = new Pen(Color.FromArgb(214, 222, 231), 1.0f))
            {
                g.DrawRectangle(borderPen, 0, 0, Math.Max(0, bounds.Width - 1), Math.Max(0, bounds.Height - 1));
            }
            using (var topBarBrush = new SolidBrush(Color.FromArgb(37, 99, 235)))
            {
                g.FillRectangle(topBarBrush, 1, 1, Math.Max(0, bounds.Width - 2), 3);
            }

            using (var titleFont = new Font("Microsoft YaHei UI", 10.2f, FontStyle.Bold))
            using (var titleBrush = new SolidBrush(Color.FromArgb(15, 23, 42)))
            {
                g.DrawString("三轴加速度实时波形 (10 Hz 滑动窗口)", titleFont, titleBrush, 14, 11);
            }

            string lastX = history.X.Length > 0 ? history.X[history.X.Length - 1].ToString("+0.000;-0.000;0.000", CultureInfo.InvariantCulture) + "g" : "--";
            string lastY = history.Y.Length > 0 ? history.Y[history.Y.Length - 1].ToString("+0.000;-0.000;0.000", CultureInfo.InvariantCulture) + "g" : "--";
            string lastZ = history.Z.Length > 0 ? history.Z[history.Z.Length - 1].ToString("+0.000;-0.000;0.000", CultureInfo.InvariantCulture) + "g" : "--";

            int legendLeft = Math.Max(265, bounds.Width - 360);
            DrawLegend(g, legendLeft, 13, Color.FromArgb(220, 38, 38), "X " + lastX);
            DrawLegend(g, legendLeft + 115, 13, Color.FromArgb(16, 185, 129), "Y " + lastY);
            DrawLegend(g, legendLeft + 230, 13, Color.FromArgb(37, 99, 235), "Z " + lastZ);

            int left = 58;
            int right = Math.Max(left + 20, bounds.Width - 20);
            int top = 42;
            int bottom = Math.Max(top + 20, bounds.Height - 32);

            using (var gridPen = new Pen(Color.FromArgb(236, 240, 245)))
            using (var axisPen = new Pen(Color.FromArgb(148, 163, 184)))
            using (var labelFont = new Font("Microsoft YaHei UI", 8.0f))
            using (var labelBrush = new SolidBrush(Color.FromArgb(100, 116, 139)))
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
                g.DrawString("g", labelFont, labelBrush, 16, top - 4);
                g.DrawString("最近 10 秒实时轨迹", labelFont, labelBrush, right - 102, bottom + 8);
            }

            if (history.X.Length < 2)
            {
                using (var font = new Font("Microsoft YaHei UI", 9.5f))
                using (var brush = new SolidBrush(Color.FromArgb(148, 163, 184)))
                {
                    g.DrawString("等待实时采样或 CSV 回放数据...", font, brush, left + 14, top + 14);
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

            DrawSeries(g, history.X, Color.FromArgb(220, 38, 38), left, right, top, bottom, minimum, maximum);
            DrawSeries(g, history.Y, Color.FromArgb(16, 185, 129), left, right, top, bottom, minimum, maximum);
            DrawSeries(g, history.Z, Color.FromArgb(37, 99, 235), left, right, top, bottom, minimum, maximum);

            using (var labelFont = new Font("Consolas", 8.0f))
            using (var labelBrush = new SolidBrush(Color.FromArgb(71, 85, 105)))
            {
                double mid = 0.5 * (maximum + minimum);
                g.DrawString(maximum.ToString("F3", CultureInfo.InvariantCulture), labelFont, labelBrush, 6, top - 5);
                g.DrawString(mid.ToString("F3", CultureInfo.InvariantCulture), labelFont, labelBrush, 6, (top + bottom) * 0.5f - 6);
                g.DrawString(minimum.ToString("F3", CultureInfo.InvariantCulture), labelFont, labelBrush, 6, bottom - 9);
            }
        }

        private static void DrawLegend(Graphics g, int x, int y, Color color, string label)
        {
            using (var pen = new Pen(color, 3.0f))
            using (var font = new Font("Consolas", 8.5f, FontStyle.Bold))
            using (var brush = new SolidBrush(Color.FromArgb(51, 65, 85)))
            {
                g.DrawLine(pen, x, y + 7, x + 16, y + 7);
                g.DrawString(label, font, brush, x + 20, y);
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
            using (var pen = new Pen(color, 1.85f))
            {
                pen.LineJoin = LineJoin.Round;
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
            Height = 36;
            BarColor = Color.FromArgb(37, 99, 235);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            int barWidth = Math.Max(10, Width - 8);
            Rectangle bar = new Rectangle(4, 19, barWidth, 10);
            double clamped = Math.Max(0.0, Math.Min(1.0, ValueNormalized));
            using (var background = new SolidBrush(Color.FromArgb(226, 232, 240)))
            using (var foreground = new SolidBrush(BarColor))
            using (var font = new Font("Microsoft YaHei UI", 8.2f, FontStyle.Bold))
            using (var textBrush = new SolidBrush(Color.FromArgb(51, 65, 85)))
            {
                string title = string.Format(CultureInfo.InvariantCulture, "X 轴纵向振动能量 ({0:0}%)", clamped * 100.0);
                g.DrawString(title, font, textBrush, 2, 1);
                g.FillRectangle(background, bar);
                int fillW = (int)(bar.Width * clamped);
                if (fillW > 0)
                {
                    g.FillRectangle(foreground, bar.Left, bar.Top, fillW, bar.Height);
                }
            }
        }
    }
}
