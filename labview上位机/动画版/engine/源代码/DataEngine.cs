using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Threading;

namespace SmartGridAnimation
{
    internal sealed class DataEngine : IDisposable
    {
        private readonly object sync = new object();
        private readonly object serialStatsSync = new object();
        private readonly HybridStreamParser serialParser = new HybridStreamParser();
        private readonly Queue<double> serialFrameTimes = new Queue<double>();
        private readonly Stopwatch stopwatch = new Stopwatch();

        private Thread worker;
        private volatile bool stopRequested;
        private SerialPort serialPort;
        private long sequence;
        private long packetLossCount;
        private double lastSerialFrameTimeSeconds;
        private List<ReplayEvent> csvSamples = new List<ReplayEvent>();
        private int csvIndex;
        private bool csvPaused;
        private double csvSpeed = 1.0;
        private double csvStartEngineTime;
        private double csvStartSourceTime;
        private double pausedSourceTime;
        private bool restartPending;
        private ExperimentRecorder recorder;
        public string RecordingRoot { get; set; }
        public string ExperimentLabel { get; set; }
        public DisplaySettings RecordingSettings { get; set; }
        public string RecordingPath { get; private set; }
        public string RecordingError { get { return recorder == null ? null : recorder.Error; } }
        public event Action StreamReset;
        public double DataTime
        {
            get
            {
                lock (sync)
                {
                    return Mode == SourceMode.Serial ? stopwatch.Elapsed.TotalSeconds :
                        (csvPaused ? pausedSourceTime : csvStartSourceTime + (stopwatch.Elapsed.TotalSeconds - csvStartEngineTime) * csvSpeed);
                }
            }
        }

        public SourceMode Mode { get; set; }
        public string PortName { get; set; }
        public SerialProtocolMode ProtocolMode = SerialProtocolMode.Formal;
        private McuHealthState health;
        public McuHealthState Health { get { lock (sync) { return health; } } }
        public int BaudRate { get; set; }
        public bool IsRunning { get; private set; }
        public string Status { get; private set; }
        public DateTime LastSampleUtc { get; private set; }

        public event Action<Sample, string, long> SampleReady;
        public event Action<McuFeatureState, long> FeatureReady;
        public event Action<string> StatusChanged;

        public DataEngine()
        {
            Mode = SourceMode.Serial;
            BaudRate = 115200;
            Status = "Stopped";
        }

        public void Start()
        {
            if (IsRunning)
            {
                return;
            }

            stopRequested = false;
            LastSampleUtc = DateTime.MinValue;
            RecordingPath = null;
            sequence = 0;
            packetLossCount = 0;
            lock (sync) { health = null; }
            lock (serialStatsSync)
            {
                serialParser.RequestedMode = ProtocolMode;
                serialParser.Reset();
                serialFrameTimes.Clear();
                lastSerialFrameTimeSeconds = 0.0;
            }
            stopwatch.Reset();
            stopwatch.Start();

            if (Mode == SourceMode.Serial)
            {
                try
                {
                    OpenSerialPort();
                    if (!string.IsNullOrEmpty(RecordingRoot))
                    {
                        recorder = new ExperimentRecorder(RecordingRoot, ExperimentLabel ?? "capture", RecordingSettings ?? new DisplaySettings());
                        RecordingPath = recorder.DirectoryPath;
                    }
                }
                catch { CloseSerialPort(); stopwatch.Stop(); throw; }
            }
            else if (Mode == SourceMode.CsvReplay)
            {
                lock (sync)
                {
                    if (csvSamples.Count == 0)
                    {
                        throw new InvalidOperationException("Load a CSV file before starting replay.");
                    }
                    csvIndex = 0;
                    csvPaused = false;
                    csvStartEngineTime = 0.0;
                    csvStartSourceTime = csvSamples[0].Time;
                    pausedSourceTime = csvStartSourceTime;
                    restartPending = false;
                }
            }

            IsRunning = true;
            SetStatus("Running");
            worker = new Thread(WorkerLoop);
            worker.IsBackground = true;
            worker.Name = "SmartGridDataLoop";
            worker.Start();
        }

        public void Stop()
        {
            stopRequested = true;
            if (worker != null && worker.IsAlive)
            {
                if (!worker.Join(1500))
                    throw new InvalidOperationException("Data worker is still stopping; do not reopen the port yet.");
            }
            worker = null;
            CloseSerialPort();
            if (recorder != null) { recorder.Dispose(); recorder = null; }
            stopwatch.Stop();
            IsRunning = false;
            SetStatus("Stopped");
        }

        public void LoadCsv(string path)
        {
            if (IsRunning) throw new InvalidOperationException("Stop replay before loading another file.");
            List<ReplayEvent> loaded = ExperimentCsv.Load(path);
            lock (sync)
            {
                csvSamples = loaded;
                csvIndex = 0;
                csvPaused = false;
            }
            SetStatus("CSV loaded: " + Path.GetFileName(path));
        }

        public void SetCsvPaused(bool paused)
        {
            lock (sync)
            {
                if (csvPaused == paused)
                {
                    return;
                }

                if (paused) pausedSourceTime = csvStartSourceTime + (stopwatch.Elapsed.TotalSeconds - csvStartEngineTime) * csvSpeed;
                csvPaused = paused;
                if (!paused)
                {
                    csvStartEngineTime = stopwatch.Elapsed.TotalSeconds;
                    csvStartSourceTime = pausedSourceTime;
                }
            }
            SetStatus(paused ? "CSV paused" : "CSV replaying");
        }

        public bool GetCsvPaused()
        {
            lock (sync)
            {
                return csvPaused;
            }
        }

        public void RestartCsv()
        {
            lock (sync)
            {
                restartPending = true;
            }
            SetStatus("CSV restarted");
        }

        public void SetCsvSpeed(double speed)
        {
            lock (sync)
            {
                double current = csvPaused ? pausedSourceTime : csvStartSourceTime + (stopwatch.Elapsed.TotalSeconds - csvStartEngineTime) * csvSpeed;
                csvStartSourceTime = current;
                csvStartEngineTime = stopwatch.Elapsed.TotalSeconds;
                csvSpeed = Math.Max(0.1, Math.Min(10.0, speed));
            }
        }

        private void WorkerLoop()
        {
            try
            {
                if (Mode == SourceMode.Serial)
                {
                    SerialLoop();
                }
                else if (Mode == SourceMode.CsvReplay)
                {
                    CsvLoop();
                }
            }
            catch (Exception ex)
            {
                SetStatus("Error: " + ex.Message);
            }
            finally
            {
                CloseSerialPort();
                if (recorder != null) recorder.Dispose();
                IsRunning = false;
                SetStatus("Stopped / " + Status);
            }
        }

        private void CsvLoop()
        {
            while (!stopRequested)
            {
                ReplayEvent next = null;
                bool reset = false;
                bool reachedEnd = false;
                lock (sync)
                {
                    if (restartPending)
                    {
                        restartPending = false;
                        csvIndex = 0;
                        csvPaused = false;
                        csvStartEngineTime = stopwatch.Elapsed.TotalSeconds;
                        csvStartSourceTime = csvSamples[0].Time;
                        pausedSourceTime = csvStartSourceTime;
                        reset = true;
                    }
                    if (!csvPaused && csvIndex < csvSamples.Count)
                    {
                        double sourceElapsed = (stopwatch.Elapsed.TotalSeconds - csvStartEngineTime) * csvSpeed;
                        double targetSourceTime = csvStartSourceTime + sourceElapsed;
                        if (csvSamples[csvIndex].Time <= targetSourceTime + 0.0005)
                        {
                            next = csvSamples[csvIndex++];
                        }
                    }
                    reachedEnd = csvIndex >= csvSamples.Count;
                    if (reachedEnd && !csvPaused)
                    {
                        pausedSourceTime = csvSamples[csvSamples.Count - 1].Time;
                        csvPaused = true;
                    }
                }

                if (reset)
                {
                    lock (sync) { health = null; }
                    if (StreamReset != null) StreamReset();
                }
                if (next != null)
                {
                    packetLossCount = next.Loss;
                    if (next.Sample != null) Publish(next.Sample, "CSV Replay");
                    if (next.Features != null) PublishFeatures(next.Features.Clone());
                    if (next.Health != null) { lock (sync) { health = next.Health; } }
                    if (reachedEnd) SetStatus("CSV finished");
                }
                else if (reachedEnd)
                {
                    Thread.Sleep(50);
                }
                else
                {
                    Thread.Sleep(2);
                }
            }
        }

        private void SerialLoop()
        {
            byte[] readBuffer = new byte[256];
            while (!stopRequested)
            {
                int available = serialPort.BytesToRead;
                if (available > 0)
                {
                    int read = serialPort.Read(readBuffer, 0, Math.Min(available, readBuffer.Length));
                    if (recorder != null) recorder.RecordBytes(readBuffer, read, stopwatch.Elapsed.TotalSeconds);
                    lock (serialStatsSync)
                    {
                        serialParser.Append(readBuffer, read);
                    }

                    while (true)
                    {
                        ParsedTelemetry parsed;
                        long currentPacketLoss;
                        lock (serialStatsSync)
                        {
                            if (!serialParser.TryRead(out parsed,
                                                      stopwatch.Elapsed.TotalSeconds,
                                                      ref sequence))
                            {
                                break;
                            }
                            if (parsed.Sample != null)
                            {
                                double frameTime = stopwatch.Elapsed.TotalSeconds;
                                serialFrameTimes.Enqueue(frameTime);
                                lastSerialFrameTimeSeconds = frameTime;
                                while (serialFrameTimes.Count > 1 &&
                                       frameTime - serialFrameTimes.Peek() > 5.0)
                                {
                                    serialFrameTimes.Dequeue();
                                }
                            }
                            currentPacketLoss = serialParser.PacketLossCount;
                        }

                        packetLossCount = currentPacketLoss;
                        if (recorder != null)
                        {
                            SerialStatistics stats = GetSerialStatistics();
                            recorder.Record(new ReplayEvent {
                                Time = parsed.Sample != null ? parsed.Sample.TimeSeconds :
                                    (parsed.Features != null ? parsed.Features.TimeSeconds : parsed.Health.TimeSeconds),
                                Sample = parsed.Sample, Features = parsed.Features, Health = parsed.Health, Loss = currentPacketLoss,
                                CrcErrors = stats.CrcErrors, WaveLoss = stats.WaveformLoss, FeatureLoss = stats.FeatureLoss });
                        }
                        if (parsed.Sample != null)
                        {
                            Publish(parsed.Sample, "Serial " + PortName);
                        }
                        if (parsed.Features != null)
                        {
                            PublishFeatures(parsed.Features);
                        }
                        if (parsed.Health != null) { lock (sync) { health = parsed.Health; } }
                    }
                }
                else
                {
                    Thread.Sleep(4);
                }
            }
        }

        private void OpenSerialPort()
        {
            if (string.IsNullOrWhiteSpace(PortName))
            {
                throw new InvalidOperationException("Select a serial port first.");
            }

            serialPort = new SerialPort(PortName, BaudRate, Parity.None, 8, StopBits.One);
            serialPort.Handshake = Handshake.None;
            serialPort.DtrEnable = false;
            serialPort.RtsEnable = false;
            serialPort.ReadTimeout = 100;
            serialPort.WriteTimeout = 100;
            serialPort.Open();
            serialPort.DiscardInBuffer();
            SetStatus(ProtocolMode == SerialProtocolMode.Formal ?
                "串口已打开，等待正式协议CRC帧" : "串口已打开，旧8字节兼容模式");
        }

        private void CloseSerialPort()
        {
            if (serialPort == null)
            {
                return;
            }

            try
            {
                if (serialPort.IsOpen)
                {
                    serialPort.Close();
                }
            }
            catch
            {
            }
            serialPort.Dispose();
            serialPort = null;
        }

        private void Publish(Sample sample, string source)
        {
            LastSampleUtc = DateTime.UtcNow;
            Action<Sample, string, long> handler = SampleReady;
            if (handler != null)
            {
                handler(sample, source, packetLossCount);
            }
        }

        private void PublishFeatures(McuFeatureState features)
        {
            Action<McuFeatureState, long> handler = FeatureReady;
            if (handler != null)
            {
                handler(features, packetLossCount);
            }
        }

        private void SetStatus(string status)
        {
            Status = status;
            Action<string> handler = StatusChanged;
            if (handler != null)
            {
                handler(status);
            }
        }

        public SerialStatistics GetSerialStatistics()
        {
            lock (serialStatsSync)
            {
                double rate = 0.0;
                double now = stopwatch.Elapsed.TotalSeconds;
                if (serialFrameTimes.Count >= 2 && now - lastSerialFrameTimeSeconds <= 2.0)
                {
                    double span = lastSerialFrameTimeSeconds - serialFrameTimes.Peek();
                    if (span > 0.0)
                    {
                        rate = (serialFrameTimes.Count - 1) / span;
                    }
                }

                var result = new SerialStatistics();
                result.ReceivedBytes = serialParser.ReceivedBytes;
                result.ValidFrames = serialParser.ValidFrameCount;
                result.DiscardedBytes = serialParser.DiscardedBytes;
                result.Aligned = serialParser.Aligned;
                result.FramesPerSecond = rate;
                result.PortName = PortName ?? string.Empty;
                result.ProtocolName = serialParser.ProtocolName;
                result.WaveformFrames = serialParser.WaveformFrames;
                result.FeatureFrames = serialParser.FeatureFrames;
                result.CrcErrors = serialParser.CrcErrors;
                result.WaveformLoss = serialParser.WaveformLoss;
                result.FeatureLoss = serialParser.FeatureLoss;
                return result;
            }
        }

        public void Dispose()
        {
            Stop();
        }

        public void RecordAnimation(MotionState state, bool available, bool ready, ResponsiveAnimation response, DisplaySettings settings)
        {
            if (recorder != null && Mode == SourceMode.Serial)
                recorder.RecordAnimation(stopwatch.Elapsed.TotalSeconds, state, available, ready, response, settings);
        }
    }

    internal sealed class LegacyStreamParser
    {
        private const int FrameLength = 8;
        private const int RequiredAlignmentFrames = 3;
        private readonly List<byte> buffer = new List<byte>();

        public long ReceivedBytes { get; private set; }
        public long ValidFrameCount { get; private set; }
        public long DiscardedBytes { get; private set; }
        public bool Aligned { get; private set; }

        public void Reset()
        {
            buffer.Clear();
            ReceivedBytes = 0;
            ValidFrameCount = 0;
            DiscardedBytes = 0;
            Aligned = false;
        }

        public void Append(byte[] data, int count)
        {
            if (data == null)
            {
                throw new ArgumentNullException("data");
            }
            if (count < 0 || count > data.Length)
            {
                throw new ArgumentOutOfRangeException("count");
            }

            for (int i = 0; i < count; i++)
            {
                buffer.Add(data[i]);
            }
            ReceivedBytes += count;
        }

        public bool TryReadFrame(out byte[] frame)
        {
            frame = null;
            while (true)
            {
                if (!Aligned)
                {
                    if (buffer.Count < FrameLength * RequiredAlignmentFrames)
                    {
                        return false;
                    }

                    int offset = FindAlignmentOffset();
                    if (offset < 0)
                    {
                        Discard(1);
                        continue;
                    }
                    if (offset > 0)
                    {
                        Discard(offset);
                    }
                    Aligned = true;
                }

                if (buffer.Count < FrameLength)
                {
                    return false;
                }

                if (!IsPlausibleFrame(buffer, 0))
                {
                    Aligned = false;
                    Discard(1);
                    continue;
                }

                frame = buffer.GetRange(0, FrameLength).ToArray();
                buffer.RemoveRange(0, FrameLength);
                ValidFrameCount++;
                return true;
            }
        }

        private int FindAlignmentOffset()
        {
            int bestOffset = -1;
            int bestScore = 0;
            long bestContinuity = long.MaxValue;
            for (int offset = 0; offset < FrameLength; offset++)
            {
                int availableFrames = Math.Min(5, (buffer.Count - offset) / FrameLength);
                if (availableFrames < RequiredAlignmentFrames)
                {
                    continue;
                }

                int score = 0;
                for (int frameIndex = 0; frameIndex < availableFrames; frameIndex++)
                {
                    if (IsPlausibleFrame(buffer, offset + frameIndex * FrameLength))
                    {
                        score++;
                    }
                }

                if (score == availableFrames && score > bestScore)
                {
                    bestOffset = offset;
                    bestScore = score;
                    bestContinuity = CalculateContinuity(offset, availableFrames);
                }
                else if (score == availableFrames && score == bestScore)
                {
                    long continuity = CalculateContinuity(offset, availableFrames);
                    if (continuity < bestContinuity)
                    {
                        bestOffset = offset;
                        bestContinuity = continuity;
                    }
                }
            }
            return bestOffset;
        }

        private long CalculateContinuity(int offset, int frameCount)
        {
            long total = 0;
            short previousX = ReadInt16(offset, 0);
            short previousY = ReadInt16(offset, 2);
            short previousZ = ReadInt16(offset, 4);
            for (int i = 1; i < frameCount; i++)
            {
                int frameOffset = offset + i * FrameLength;
                short x = ReadInt16(frameOffset, 0);
                short y = ReadInt16(frameOffset, 2);
                short z = ReadInt16(frameOffset, 4);
                total += Math.Abs((int)x - previousX);
                total += Math.Abs((int)y - previousY);
                total += Math.Abs((int)z - previousZ);
                previousX = x;
                previousY = y;
                previousZ = z;
            }
            return total;
        }

        private short ReadInt16(int frameOffset, int fieldOffset)
        {
            int index = frameOffset + fieldOffset;
            return (short)((buffer[index] << 8) | buffer[index + 1]);
        }

        private static bool IsPlausibleFrame(List<byte> data, int offset)
        {
            if (offset < 0 || offset + FrameLength > data.Count)
            {
                return false;
            }

            byte integerPart = data[offset + 6];
            byte fractionPart = data[offset + 7];
            bool positiveTemperature = integerPart <= 125 &&
                                       (fractionPart == 0 || fractionPart == 25 ||
                                        fractionPart == 50 || fractionPart == 75);
            bool negativeTemperature = (integerPart == 0 || integerPart >= 200) &&
                                       (fractionPart == 0 || fractionPart == 181 ||
                                        fractionPart == 206 || fractionPart == 231);
            return positiveTemperature || negativeTemperature;
        }

        private void Discard(int count)
        {
            int actual = Math.Min(count, buffer.Count);
            if (actual <= 0)
            {
                return;
            }
            buffer.RemoveRange(0, actual);
            DiscardedBytes += actual;
        }
    }

    internal static class LegacyPacketDecoder
    {
        public static Sample Decode(byte[] frame, double timeSeconds, long sequence)
        {
            if (frame == null || frame.Length < 8)
            {
                throw new ArgumentException("Legacy packet must contain 8 bytes.", "frame");
            }

            var sample = new Sample();
            sample.TimeSeconds = timeSeconds;
            sample.Ax = ReadInt16BigEndian(frame, 0) / 16384.0;
            sample.Ay = ReadInt16BigEndian(frame, 2) / 16384.0;
            sample.Az = ReadInt16BigEndian(frame, 4) / 16384.0;
            sample.Sequence = sequence;
            sample.Valid = true;
            return sample;
        }

        private static short ReadInt16BigEndian(byte[] data, int offset)
        {
            int value = (data[offset] << 8) | data[offset + 1];
            if (value >= 0x8000)
            {
                value -= 0x10000;
            }
            return (short)value;
        }
    }

    internal static class CsvFiles
    {
        public static List<Sample> Load(string path)
        {
            var result = new List<Sample>();
            string[] lines = File.ReadAllLines(path, Encoding.UTF8);
            for (int i = 0; i < lines.Length; i++)
            {
                string line = lines[i].Trim();
                if (line.Length == 0 || line.StartsWith("time_s", StringComparison.OrdinalIgnoreCase))
                {
                    continue;
                }

                string[] parts = line.Split(',');
                if (parts.Length < 4)
                {
                    throw new FormatException("CSV line " + (i + 1) + " must contain time_s,ax_g,ay_g,az_g.");
                }

                var sample = new Sample();
                sample.TimeSeconds = double.Parse(parts[0], CultureInfo.InvariantCulture);
                sample.Ax = double.Parse(parts[1], CultureInfo.InvariantCulture);
                sample.Ay = double.Parse(parts[2], CultureInfo.InvariantCulture);
                sample.Az = double.Parse(parts[3], CultureInfo.InvariantCulture);
                sample.Sequence = result.Count;
                sample.Valid = true;
                if (double.IsNaN(sample.TimeSeconds) || double.IsInfinity(sample.TimeSeconds) ||
                    double.IsNaN(sample.Ax) || double.IsInfinity(sample.Ax) ||
                    double.IsNaN(sample.Ay) || double.IsInfinity(sample.Ay) ||
                    double.IsNaN(sample.Az) || double.IsInfinity(sample.Az) ||
                    sample.TimeSeconds < 0 || (result.Count > 0 && sample.TimeSeconds < result[result.Count - 1].TimeSeconds))
                    throw new FormatException("CSV values must be finite with monotonic nonnegative time.");
                result.Add(sample);
            }

            if (result.Count == 0)
            {
                throw new InvalidOperationException("CSV contains no data rows.");
            }
            return result;
        }

        public static void GenerateExamples(string directory)
        {
            Directory.CreateDirectory(directory);
            WriteScenario(Path.Combine(directory, "静止_30s.csv"), 30.0, 0.0, 0.0, false);
            WriteScenario(Path.Combine(directory, "周期摆动_1Hz.csv"), 30.0, 1.0, 0.035, false);
            WriteScenario(Path.Combine(directory, "周期摆动_2Hz.csv"), 30.0, 2.0, 0.035, false);
            WriteScenario(Path.Combine(directory, "周期摆动_3Hz.csv"), 30.0, 3.0, 0.035, false);
            WriteScenario(Path.Combine(directory, "冲击_20s.csv"), 20.0, 1.0, 0.008, true);
        }

        private static void WriteScenario(string path, double duration, double frequency, double amplitude, bool impact)
        {
            var random = new Random(path.GetHashCode());
            using (var writer = new StreamWriter(path, false, new UTF8Encoding(true)))
            {
                writer.WriteLine("time_s,ax_g,ay_g,az_g");
                int count = (int)Math.Round(duration * 10.0);
                for (int i = 0; i <= count; i++)
                {
                    double time = i / 10.0;
                    double wave = frequency > 0.0 ? Math.Sin(2.0 * Math.PI * frequency * time) : 0.0;
                    double noiseX = (random.NextDouble() - 0.5) * 0.002;
                    double noiseY = (random.NextDouble() - 0.5) * 0.002;
                    double noiseZ = (random.NextDouble() - 0.5) * 0.002;
                    double ax = 0.2 * amplitude * wave + noiseX;
                    double ay = amplitude * Math.Sin(2.0 * Math.PI * frequency * time + Math.PI / 5.0) + noiseY;
                    double az = 1.0 + 0.55 * amplitude * wave + noiseZ;
                    if (impact && Math.Abs(time - 8.0) < 0.051)
                    {
                        ay += 0.28;
                        az -= 0.20;
                    }
                    writer.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "{0:F3},{1:F6},{2:F6},{3:F6}", time, ax, ay, az));
                }
            }
        }
    }
}
