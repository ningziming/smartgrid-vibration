#include "telemetry.h"

static void write_u16_be(uint8_t * destination, uint16_t value)
{
    destination[0] = (uint8_t)(value >> 8);
    destination[1] = (uint8_t)(value & 0xFFu);
}

static void write_s16_be(uint8_t * destination, int16_t value)
{
    write_u16_be(destination, (uint16_t)value);
}

static uint16_t scale_u16(float value, float scale)
{
    float scaled = value * scale;

    if (scaled <= 0.0f)
    {
        return 0u;
    }
    if (scaled >= 65535.0f)
    {
        return 65535u;
    }
    return (uint16_t)(scaled + 0.5f);
}

static int16_t scale_s16(float value, float scale)
{
    float scaled = value * scale;

    if (scaled >= 32767.0f)
    {
        return 32767;
    }
    if (scaled <= -32768.0f)
    {
        return -32768;
    }
    return (int16_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

static void write_header(uint8_t * frame,
                         uint8_t type,
                         uint8_t sequence,
                         uint8_t payload_length)
{
    frame[0] = TELEMETRY_HEADER_0;
    frame[1] = TELEMETRY_HEADER_1;
    frame[2] = TELEMETRY_VERSION;
    frame[3] = type;
    frame[4] = sequence;
    frame[5] = payload_length;
}

static void append_crc(uint8_t * frame, uint16_t frame_length)
{
    uint16_t crc = telemetry_crc16_ccitt(frame, frame_length - 2u);

    write_u16_be(&frame[frame_length - 2u], crc);
}

uint16_t telemetry_crc16_ccitt(uint8_t const * data, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    uint16_t index;
    uint8_t bit;

    for (index = 0u; index < length; index++)
    {
        crc ^= (uint16_t)data[index] << 8;
        for (bit = 0u; bit < 8u; bit++)
        {
            if ((crc & 0x8000u) != 0u)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

void telemetry_build_health(uint8_t sequence, uint8_t sensor_state,
    uint8_t error, uint16_t read_errors, uint16_t gaps, uint16_t fft_sequence,
    uint16_t fft_age_ms, uint8_t quality, uint8_t saturation,
    uint8_t frame[TELEMETRY_HEALTH_FRAME_LEN])
{
    write_header(frame, TELEMETRY_TYPE_HEALTH, sequence, 12u);
    frame[6] = sensor_state;
    frame[7] = error;
    write_u16_be(frame + 8, read_errors);
    write_u16_be(frame + 10, gaps);
    write_u16_be(frame + 12, fft_sequence);
    write_u16_be(frame + 14, fft_age_ms);
    frame[16] = quality;
    frame[17] = saturation;
    append_crc(frame, TELEMETRY_HEALTH_FRAME_LEN);
}

void telemetry_build_waveform(uint8_t sequence,
                              int16_t const dynamic_accel[3],
                              int16_t const raw_accel[3],
                              uint8_t frame[TELEMETRY_WAVEFORM_FRAME_LEN])
{
    uint8_t axis;

    write_header(frame,
                 TELEMETRY_TYPE_WAVEFORM,
                 sequence,
                 TELEMETRY_WAVEFORM_PAYLOAD_LEN);

    for (axis = 0u; axis < 3u; axis++)
    {
        write_s16_be(&frame[6u + axis * 2u], dynamic_accel[axis]);
        write_s16_be(&frame[12u + axis * 2u], raw_accel[axis]);
    }
    append_crc(frame, TELEMETRY_WAVEFORM_FRAME_LEN);
}

void telemetry_build_feature(uint8_t sequence,
                             uint16_t const peak_raw[3],
                             float const rms_raw[3],
                             float const frequency_hz[3],
                             float main_frequency_hz,
                             float roll_deg,
                             float pitch_deg,
                             uint8_t dominant_axis,
                             uint8_t flags,
                             uint8_t frame[TELEMETRY_FEATURE_FRAME_LEN])
{
    uint8_t axis;

    write_header(frame,
                 TELEMETRY_TYPE_FEATURE,
                 sequence,
                 TELEMETRY_FEATURE_PAYLOAD_LEN);

    for (axis = 0u; axis < 3u; axis++)
    {
        write_u16_be(&frame[6u + axis * 2u], peak_raw[axis]);
        write_u16_be(&frame[12u + axis * 2u], scale_u16(rms_raw[axis], 1.0f));
        write_u16_be(&frame[18u + axis * 2u], scale_u16(frequency_hz[axis], 100.0f));
    }

    write_u16_be(&frame[24], scale_u16(main_frequency_hz, 100.0f));
    write_s16_be(&frame[26], scale_s16(roll_deg, 100.0f));
    write_s16_be(&frame[28], scale_s16(pitch_deg, 100.0f));
    frame[30] = dominant_axis;
    frame[31] = flags;
    append_crc(frame, TELEMETRY_FEATURE_FRAME_LEN);
}
