#ifndef DYNAMIC_H
#define DYNAMIC_H

#include <stdint.h>
#include <stdbool.h>

#define DYNAMIC_SAMPLE_INTERVAL_MS 10u
#define DYNAMIC_SAMPLE_RATE_HZ     (1000u / DYNAMIC_SAMPLE_INTERVAL_MS)

#define ACCEL_LSB_PER_G 8192.0f
#define WAVE_AVERAGE_SAMPLES (DYNAMIC_SAMPLE_RATE_HZ / 10u)

typedef struct {
    int32_t raw_sum[3], visual_sum[3];
    uint8_t count;
} waveform_average_t;
void waveform_average_reset(waveform_average_t *average);
bool waveform_average_add(waveform_average_t *average, const int16_t raw[3],
                          const int16_t visual[3], int16_t raw_out[3], int16_t visual_out[3]);

typedef enum
{
    ACC_CAL_WARMUP = 0,
    ACC_CAL_COLLECT,
    ACC_CAL_FINISHED,
    ACC_CAL_FAILED
} acc_cal_state_t;

extern volatile acc_cal_state_t g_cal_state;
extern volatile uint16_t g_cal_count;
extern volatile uint16_t g_cal_retry_wait_count;
extern volatile uint32_t g_cal_failure_count;
extern volatile int16_t g_acc_base[3];
extern volatile float g_acc_gravity_reference_raw;
extern volatile uint16_t g_acc_noise_band[3];
extern volatile float g_acc_std[3];
extern volatile int16_t g_acc_calibrated[3];
extern volatile int16_t g_acc_world_linear[3];
extern volatile int16_t g_acc_filtered[3];
extern volatile int16_t g_acc_visual[3];
extern volatile uint16_t g_feature_count;
extern volatile uint32_t g_feature_sequence;
extern volatile uint16_t g_peak_raw[3];
extern volatile float g_rms_raw[3];
extern volatile float g_motion_rms_total;
extern volatile uint8_t g_motion_active;

void dynamic_init(void);
void dynamic_invalidate_window(void);
extern volatile uint8_t g_feature_valid;
void dynamic_process_sample(const int16_t accel_raw[3],
                            const int16_t gyro_raw[3],
                            int16_t visual[3]);

#endif
