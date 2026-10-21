#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

#define TELEMETRY_HEADER_0                 0xAAu
#define TELEMETRY_HEADER_1                 0x55u
#define TELEMETRY_VERSION                  0x01u
#define TELEMETRY_TYPE_WAVEFORM            0x01u
#define TELEMETRY_TYPE_FEATURE             0x02u
#define TELEMETRY_TYPE_HEALTH              0x03u
#define TELEMETRY_HEALTH_FRAME_LEN         20u

#define TELEMETRY_WAVEFORM_PAYLOAD_LEN     12u
#define TELEMETRY_FEATURE_PAYLOAD_LEN      26u
#define TELEMETRY_WAVEFORM_FRAME_LEN       20u
#define TELEMETRY_FEATURE_FRAME_LEN        34u

#define TELEMETRY_FLAG_CALIBRATED          (1u << 0)
#define TELEMETRY_FLAG_ATTITUDE_VALID      (1u << 1)
#define TELEMETRY_FLAG_MOTION_ACTIVE       (1u << 2)
#define TELEMETRY_FLAG_FFT_MAIN_VALID      (1u << 3)
#define TELEMETRY_FLAG_FFT_X_VALID         (1u << 4)
#define TELEMETRY_FLAG_FFT_Y_VALID         (1u << 5)
#define TELEMETRY_FLAG_FFT_Z_VALID         (1u << 6)
#define TELEMETRY_FLAG_CALIBRATION_FAILED  (1u << 7)

#define TELEMETRY_AXIS_INVALID             0xFFu

uint16_t telemetry_crc16_ccitt(uint8_t const * data, uint16_t length);
void telemetry_build_health(uint8_t sequence, uint8_t sensor_state,
    uint8_t error, uint16_t read_errors, uint16_t gaps, uint16_t fft_sequence,
    uint16_t fft_age_ms, uint8_t quality, uint8_t saturation,
    uint8_t frame[TELEMETRY_HEALTH_FRAME_LEN]);

void telemetry_build_waveform(uint8_t sequence,
                              int16_t const dynamic_accel[3],
                              int16_t const raw_accel[3],
                              uint8_t frame[TELEMETRY_WAVEFORM_FRAME_LEN]);

void telemetry_build_feature(uint8_t sequence,
                             uint16_t const peak_raw[3],
                             float const rms_raw[3],
                             float const frequency_hz[3],
                             float main_frequency_hz,
                             float roll_deg,
                             float pitch_deg,
                             uint8_t dominant_axis,
                             uint8_t flags,
                             uint8_t frame[TELEMETRY_FEATURE_FRAME_LEN]);

#endif
