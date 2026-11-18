#ifndef LAB_DIAGNOSTICS_H
#define LAB_DIAGNOSTICS_H

#include <stdbool.h>
#include <stdint.h>

#ifndef LAB_DIAGNOSTICS_ENABLED
#define LAB_DIAGNOSTICS_ENABLED 0
#endif

#if LAB_DIAGNOSTICS_ENABLED
extern volatile uint32_t g_diag_attempts;
extern volatile uint32_t g_diag_dropped;
extern volatile uint32_t g_diag_read_errors;
extern volatile uint8_t g_diag_ready;

void diagnostics_init(void);
void diagnostics_record(uint32_t rtc_ticks, const int16_t accel[3],
                        const int16_t gyro[3], bool sensor_ok,
                        const uint8_t *wave_frame, uint8_t wave_sequence, uint8_t flags);
#else
#define diagnostics_init() ((void)0)
#define diagnostics_record(t, a, g, ok, queued, seq, flags) ((void)0)
#endif

#endif
