#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

#include "dynamic.h"

extern volatile uint8_t g_attitude_valid;
extern volatile float g_attitude_q[4];
extern volatile float g_roll_deg;
extern volatile float g_pitch_deg;
extern volatile float g_yaw_deg;
extern volatile float g_gyro_bias_raw[3];

void attitude_init(void);
void attitude_update_display_angles(void);
void attitude_handle_clipping(const int16_t gyro[3], bool gyro_clipped);
void attitude_set_sample_interval(float seconds);
void attitude_process_sample(const int16_t accel_raw[3],
                             const int16_t gyro_raw[3],
                             acc_cal_state_t calibration_state);
bool attitude_get_world_linear_accel(const int16_t accel_raw[3],
                                     int16_t world_linear_raw[3]);

#endif
