using System;
using System.Collections.Generic;

namespace SmartGridAnimation
{
    internal enum SerialProtocolMode
    {
        Unknown,
        Formal,
        Legacy8Byte
    }

    internal sealed class ParsedTelemetry
    {
        public Sample Sample;
        public McuFeatureState Features;
        public McuHealthState Health;
    }

    internal sealed class McuHealthState
    {
        public double TimeSeconds;
        public int Sequence, SensorState, Error, ReadErrors, Gaps;
        public int FftSequence, FftAgeMs, Quality, Saturation;
        public bool Ready(double now)
        {
            return now >= TimeSeconds && now - TimeSeconds <= 3.0 &&
                   SensorState == 1 && (Quality & 3) == 3;
        }
        public bool FftFresh(double now)
        {
            return Ready(now) && (Quality & 4) != 0 && FftAgeMs != 65535 &&
                   FftAgeMs + (now - TimeSeconds) * 1000.0 <= 3000.0;
        }
    }

    internal sealed class FormalTelemetryFrame
    {
        public byte Type;
        public byte Sequence;
        public byte[] Bytes;
    }

    internal static class TelemetryProtocol
    {
        public const byte Header0 = 0xAA;
        public const byte Header1 = 0x55;
        public const byte Version = 0x01;  // historical +/-2 g frames
        public const byte FourGVersion = 0x02;
        public const byte WaveformType = 0x01;
        public const byte FeatureType = 0x02;
        public const byte HealthType = 0x03;
        public const int WaveformPayloadLength = 12;
        public const int FeaturePayloadLength = 26;

        public static ushort Crc16Ccitt(byte[] data, int offset, int length)
        {
            ushort crc = 0xFFFF;
            for (int index = 0; index < length; index++)
            {
                crc ^= (ushort)(data[offset + index] << 8);
                for (int bit = 0; bit < 8; bit++)
                {
                    crc = (crc & 0x8000) != 0
                        ? (ushort)((crc << 1) ^ 0x1021)
                        : (ushort)(crc << 1);
                }
            }
            return crc;
        }

        public static short ReadInt16BigEndian(byte[] data, int offset)
        {
            return unchecked((short)((data[offset] << 8) | data[offset + 1]));
        }

        public static ushort ReadUInt16BigEndian(byte[] data, int offset)
        {
            return (ushort)((data[offset] << 8) | data[offset + 1]);
        }
    }

    internal sealed class FormalStreamParser
    {
        private readonly List<byte> buffer = new List<byte>();
        private readonly bool[] sequenceSeen = new bool[4];
        private readonly byte[] lastSequence = new byte[4];

        public long DiscardedBytes { get; private set; }
        public long ValidFrameCount { get; private set; }
        public long WaveformFrames { get; private set; }
        public long FeatureFrames { get; private set; }
        public long CrcErrors { get; private set; }
        public long WaveformLoss { get; private set; }
        public long FeatureLoss { get; private set; }
        public long HealthLoss { get; private set; }

        public void Reset()
        {
            buffer.Clear();
            Array.Clear(sequenceSeen, 0, sequenceSeen.Length);
            Array.Clear(lastSequence, 0, lastSequence.Length);
            DiscardedBytes = 0;
            ValidFrameCount = 0;
            WaveformFrames = 0;
            FeatureFrames = 0;
            CrcErrors = 0;
            WaveformLoss = 0;
            FeatureLoss = 0;
            HealthLoss = 0;
        }

        public void Append(byte[] data, int count)
        {
            for (int index = 0; index < count; index++)
            {
                buffer.Add(data[index]);
            }
        }

        public bool TryReadFrame(out FormalTelemetryFrame frame)
        {
            frame = null;
            while (true)
            {
                if (buffer.Count < 8)
                {
                    return false;
                }

                int headerOffset = FindHeader();
                if (headerOffset < 0)
                {
                    int keep = buffer[buffer.Count - 1] == TelemetryProtocol.Header0 ? 1 : 0;
                    Discard(buffer.Count - keep);
                    return false;
                }
                if (headerOffset > 0)
                {
                    Discard(headerOffset);
                }
                if (buffer.Count < 8)
                {
                    return false;
                }

                byte type = buffer[3];
                int payloadLength = buffer[5];
                int expectedPayload = type == TelemetryProtocol.WaveformType
                    ? TelemetryProtocol.WaveformPayloadLength
                    : (type == TelemetryProtocol.FeatureType
                       ? TelemetryProtocol.FeaturePayloadLength :
                       (type == TelemetryProtocol.HealthType ? 12 : -1));

                if ((buffer[2] != TelemetryProtocol.Version && buffer[2] != TelemetryProtocol.FourGVersion) ||
                    expectedPayload < 0 || payloadLength != expectedPayload)
                {
                    Discard(1);
                    continue;
                }

                int frameLength = 6 + payloadLength + 2;
                if (buffer.Count < frameLength)
                {
                    return false;
                }

                byte[] bytes = buffer.GetRange(0, frameLength).ToArray();
                ushort expectedCrc = TelemetryProtocol.ReadUInt16BigEndian(bytes, frameLength - 2);
                ushort actualCrc = TelemetryProtocol.Crc16Ccitt(bytes, 0, frameLength - 2);
                if (actualCrc != expectedCrc)
                {
                    CrcErrors++;
                    Discard(1);
                    continue;
                }

                buffer.RemoveRange(0, frameLength);
                frame = new FormalTelemetryFrame();
                frame.Type = type;
                frame.Sequence = bytes[4];
                frame.Bytes = bytes;
                ValidFrameCount++;
                TrackSequence(type, frame.Sequence);
                if (type == TelemetryProtocol.WaveformType)
                {
                    WaveformFrames++;
                }
                else if (type == TelemetryProtocol.FeatureType)
                {
                    FeatureFrames++;
                }
                return true;
            }
        }

        private int FindHeader()
        {
            for (int index = 0; index + 1 < buffer.Count; index++)
            {
                if (buffer[index] == TelemetryProtocol.Header0 &&
                    buffer[index + 1] == TelemetryProtocol.Header1)
                {
                    return index;
                }
            }
            return -1;
        }

        private void TrackSequence(byte type, byte sequence)
        {
            int index = type;
            if (sequenceSeen[index])
            {
                int expected = (lastSequence[index] + 1) & 0xFF;
                int missing = (sequence - expected) & 0xFF;
                if (missing > 0 && missing < 128)
                {
                    if (type == TelemetryProtocol.WaveformType)
                    {
                        WaveformLoss += missing;
                    }
                    else if (type == TelemetryProtocol.FeatureType)
                    {
                        FeatureLoss += missing;
                    }
                    else HealthLoss += missing;
                }
            }
            sequenceSeen[index] = true;
            lastSequence[index] = sequence;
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

    internal sealed class HybridStreamParser
    {
        public HybridStreamParser() { Reset(); }
        private const long LegacyFallbackBytes = 48;
        private readonly FormalStreamParser formal = new FormalStreamParser();
        private readonly LegacyStreamParser legacy = new LegacyStreamParser();

        public SerialProtocolMode Mode { get; private set; }
        public SerialProtocolMode RequestedMode = SerialProtocolMode.Formal;
        public long ReceivedBytes { get; private set; }
        public long ValidFrameCount { get; private set; }

        public long DiscardedBytes
        {
            get
            {
                return Mode == SerialProtocolMode.Formal
                    ? formal.DiscardedBytes : legacy.DiscardedBytes;
            }
        }

        public bool Aligned { get { return ValidFrameCount > 0; } }
        public string ProtocolName
        {
            get
            {
                return Mode == SerialProtocolMode.Formal ? "正式协议" :
                       (Mode == SerialProtocolMode.Legacy8Byte ? "旧8字节" : "识别中");
            }
        }
        public long WaveformFrames { get { return formal.WaveformFrames; } }
        public long FeatureFrames { get { return formal.FeatureFrames; } }
        public long CrcErrors { get { return formal.CrcErrors; } }
        public long WaveformLoss { get { return formal.WaveformLoss; } }
        public long FeatureLoss { get { return formal.FeatureLoss; } }
        public long PacketLossCount
        {
            get
            {
                return Mode == SerialProtocolMode.Formal
                    ? formal.WaveformLoss + formal.FeatureLoss
                    : legacy.DiscardedBytes;
            }
        }

        public void Reset()
        {
            Mode = RequestedMode;
            ReceivedBytes = 0;
            ValidFrameCount = 0;
            formal.Reset();
            legacy.Reset();
        }

        public void Append(byte[] data, int count)
        {
            ReceivedBytes += count;
            if (Mode != SerialProtocolMode.Legacy8Byte)
            {
                formal.Append(data, count);
            }
            if (Mode != SerialProtocolMode.Formal)
            {
                legacy.Append(data, count);
            }
        }

        public bool TryRead(out ParsedTelemetry parsed,
                            double timeSeconds,
                            ref long outputSequence)
        {
            parsed = null;

            if (Mode != SerialProtocolMode.Legacy8Byte)
            {
                FormalTelemetryFrame frame;
                if (formal.TryReadFrame(out frame))
                {
                    Mode = SerialProtocolMode.Formal;
                    parsed = TelemetryPacketDecoder.Decode(frame,
                                                           timeSeconds,
                                                           ref outputSequence);
                    ValidFrameCount++;
                    return true;
                }
                if (Mode == SerialProtocolMode.Formal)
                {
                    return false;
                }
            }

            if (Mode == SerialProtocolMode.Legacy8Byte ||
                ReceivedBytes >= LegacyFallbackBytes)
            {
                byte[] frame;
                if (legacy.TryReadFrame(out frame))
                {
                    Mode = SerialProtocolMode.Legacy8Byte;
                    parsed = new ParsedTelemetry();
                    parsed.Sample = LegacyPacketDecoder.Decode(frame,
                                                               timeSeconds,
                                                               outputSequence++);
                    ValidFrameCount++;
                    return true;
                }
            }
            return false;
        }
    }

    internal static class TelemetryPacketDecoder
    {
        public static ParsedTelemetry Decode(FormalTelemetryFrame frame,
                                             double timeSeconds,
                                             ref long outputSequence)
        {
            if (frame.Type == TelemetryProtocol.WaveformType)
            {
                return DecodeWaveform(frame.Bytes, timeSeconds, outputSequence++);
            }
            if (frame.Type == TelemetryProtocol.FeatureType)
            {
                ParsedTelemetry result = DecodeFeature(frame.Bytes, frame.Sequence);
                result.Features.TimeSeconds = timeSeconds;
                return result;
            }
            if (frame.Type == TelemetryProtocol.HealthType)
            {
                byte[] b = frame.Bytes;
                return new ParsedTelemetry { Health = new McuHealthState {
                    TimeSeconds = timeSeconds, Sequence = frame.Sequence,
                    SensorState = b[6], Error = b[7],
                    ReadErrors = TelemetryProtocol.ReadUInt16BigEndian(b, 8),
                    Gaps = TelemetryProtocol.ReadUInt16BigEndian(b, 10),
                    FftSequence = TelemetryProtocol.ReadUInt16BigEndian(b, 12),
                    FftAgeMs = TelemetryProtocol.ReadUInt16BigEndian(b, 14),
                    Quality = b[16], Saturation = b[17] } };
            }
            throw new ArgumentException("Unsupported telemetry frame type.", "frame");
        }

        private static ParsedTelemetry DecodeWaveform(byte[] data,
                                                      double timeSeconds,
                                                      long sequence)
        {
            double scale = data[2] == TelemetryProtocol.FourGVersion ? 8192.0 : 16384.0;
            var sample = new Sample();
            sample.TimeSeconds = timeSeconds;
            sample.VibrationAx = TelemetryProtocol.ReadInt16BigEndian(data, 6) / scale;
            sample.VibrationAy = TelemetryProtocol.ReadInt16BigEndian(data, 8) / scale;
            sample.VibrationAz = TelemetryProtocol.ReadInt16BigEndian(data, 10) / scale;
            sample.Ax = TelemetryProtocol.ReadInt16BigEndian(data, 12) / scale;
            sample.Ay = TelemetryProtocol.ReadInt16BigEndian(data, 14) / scale;
            sample.Az = TelemetryProtocol.ReadInt16BigEndian(data, 16) / scale;
            sample.Sequence = sequence;
            sample.WireSequence = data[4];
            sample.Valid = true;
            sample.HasVibration = true;
            sample.FormalProtocol = true;

            var parsed = new ParsedTelemetry();
            parsed.Sample = sample;
            return parsed;
        }

        private static ParsedTelemetry DecodeFeature(byte[] data, byte sequence)
        {
            double scale = data[2] == TelemetryProtocol.FourGVersion ? 8192.0 : 16384.0;
            byte flags = data[31];
            var features = new McuFeatureState();
            features.PeakX = TelemetryProtocol.ReadUInt16BigEndian(data, 6) / scale;
            features.PeakY = TelemetryProtocol.ReadUInt16BigEndian(data, 8) / scale;
            features.PeakZ = TelemetryProtocol.ReadUInt16BigEndian(data, 10) / scale;
            features.RmsX = TelemetryProtocol.ReadUInt16BigEndian(data, 12) / scale;
            features.RmsY = TelemetryProtocol.ReadUInt16BigEndian(data, 14) / scale;
            features.RmsZ = TelemetryProtocol.ReadUInt16BigEndian(data, 16) / scale;
            features.FrequencyXHz = TelemetryProtocol.ReadUInt16BigEndian(data, 18) / 100.0;
            features.FrequencyYHz = TelemetryProtocol.ReadUInt16BigEndian(data, 20) / 100.0;
            features.FrequencyZHz = TelemetryProtocol.ReadUInt16BigEndian(data, 22) / 100.0;
            features.MainFrequencyHz = TelemetryProtocol.ReadUInt16BigEndian(data, 24) / 100.0;
            features.RollDeg = TelemetryProtocol.ReadInt16BigEndian(data, 26) / 100.0;
            features.PitchDeg = TelemetryProtocol.ReadInt16BigEndian(data, 28) / 100.0;
            features.DominantAxis = data[30] <= 2 ? data[30] : -1;
            features.Calibrated = (flags & 0x01) != 0;
            features.CalibrationFailed = (flags & 0x80) != 0;
            features.AttitudeValid = (flags & 0x02) != 0;
            features.MotionActive = (flags & 0x04) != 0;
            features.MainFrequencyValid = (flags & 0x08) != 0;
            features.FrequencyXValid = (flags & 0x10) != 0;
            features.FrequencyYValid = (flags & 0x20) != 0;
            features.FrequencyZValid = (flags & 0x40) != 0;
            features.Sequence = sequence;
            features.TimestampUtc = DateTime.UtcNow;
            features.Valid = true;

            var parsed = new ParsedTelemetry();
            parsed.Features = features;
            return parsed;
        }
    }
}
