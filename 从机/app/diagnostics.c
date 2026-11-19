#include "diagnostics.h"

#if LAB_DIAGNOSTICS_ENABLED
#include <string.h>
#include "SEGGER_RTT.h"
#include "attitude.h"
#include "dynamic.h"
#include "telemetry.h"
#include "sdk_config.h"

#if APP_TIMER_CONFIG_RTC_FREQUENCY > 4095
#error Unsupported diagnostic RTC prescaler
#endif
#if SEGGER_RTT_CONFIG_MAX_NUM_UP_BUFFERS < 2
#error Diagnostic recording requires RTT up channel 1
#endif

#define DIAG_FRAME_SIZE 92u
#define DIAG_CHANNEL 1u
static char m_rtt_buffer[2048];
volatile uint32_t g_diag_attempts;
volatile uint32_t g_diag_dropped;
volatile uint32_t g_diag_read_errors;
volatile uint8_t g_diag_ready;

static void u16_be(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)(value >> 8);
    p[1] = (uint8_t)value;
}

static void u32_be(uint8_t *p, uint32_t value)
{
    u16_be(p, (uint16_t)(value >> 16));
    u16_be(p + 2, (uint16_t)value);
}

static void float_be(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    u32_be(p, bits);
}

void diagnostics_init(void)
{
    g_diag_attempts = g_diag_dropped = g_diag_read_errors = 0u;
    g_diag_ready = (SEGGER_RTT_ConfigUpBuffer(DIAG_CHANNEL, "SmartGrid100Hz",
        m_rtt_buffer, sizeof(m_rtt_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP) == 0);
}

/* Only the acquisition main loop writes channel 1; never wait for the debugger. */
void diagnostics_record(uint32_t rtc_ticks, const int16_t accel[3],
                        const int16_t gyro[3], bool sensor_ok,
                        const uint8_t *wave_frame, uint8_t wave_sequence, uint8_t flags)
{
    uint8_t frame[DIAG_FRAME_SIZE] = {0};
    uint8_t axis;
    uint32_t sequence = g_diag_attempts++;
    if (!sensor_ok) g_diag_read_errors++;
    if (!g_diag_ready) { g_diag_dropped++; return; }

    frame[0] = 0xD3u; frame[1] = 0x91u;
    frame[2] = 2u; frame[3] = DIAG_FRAME_SIZE;
    u32_be(frame + 4, sequence);
    u32_be(frame + 8, rtc_ticks & 0xFFFFFFu);
    u32_be(frame + 12, g_diag_dropped);
    u32_be(frame + 16, g_diag_read_errors);
    frame[20] = (uint8_t)g_cal_state;
    frame[21] = flags;
    frame[22] = (sensor_ok ? 1u : 0u) | (wave_frame ? 2u : 0u);
    frame[23] = wave_sequence;
    /* Failed reads carry invalid zero payload, never last-sample values. */
    if (sensor_ok)
    {
        for (axis = 0u; axis < 3u; axis++)
        {
            u16_be(frame + 24 + 2 * axis, (uint16_t)accel[axis]);
            u16_be(frame + 30 + 2 * axis, (uint16_t)gyro[axis]);
            u16_be(frame + 58 + 2 * axis, (uint16_t)g_acc_world_linear[axis]);
            u16_be(frame + 64 + 2 * axis, (uint16_t)g_acc_filtered[axis]);
            u16_be(frame + 70 + 2 * axis, (uint16_t)g_acc_visual[axis]);
        }
        for (axis = 0u; axis < 4u; axis++) float_be(frame + 36 + 4 * axis, g_attitude_q[axis]);
        attitude_update_display_angles();
        u16_be(frame + 52, (uint16_t)(int16_t)(g_roll_deg * 100.0f));
        u16_be(frame + 54, (uint16_t)(int16_t)(g_pitch_deg * 100.0f));
        u16_be(frame + 56, (uint16_t)(int16_t)(g_yaw_deg * 100.0f));
    }
    u16_be(frame + 76, APP_TIMER_CONFIG_RTC_FREQUENCY + 1u);
    /* Keep instantaneous stages and the exact averaged W payload for alignment. */
    if (wave_frame != NULL) memcpy(frame + 78, wave_frame + 6, 12);
    u16_be(frame + 90, telemetry_crc16_ccitt(frame, 90u));
    /* This SDK's WriteSkipNoLock returns 1 for success, NOT the byte count. */
    if (SEGGER_RTT_WriteSkipNoLock(DIAG_CHANNEL, frame, sizeof(frame)) == 0u)
        g_diag_dropped++;
}
#endif
