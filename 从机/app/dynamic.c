#include "dynamic.h"
#include "attitude.h"
#include "spectrum.h"
#include <string.h>

/* Initial placeholders only. Failed calibration never enables analysis. */
#define ACC_X_BASE_DEFAULT_RAW      -246
#define ACC_Y_BASE_DEFAULT_RAW      -82
#define ACC_Z_BASE_DEFAULT_RAW      8602

#define ACC_X_NOISE_BAND_DEFAULT_RAW  82u
#define ACC_Y_NOISE_BAND_DEFAULT_RAW  82u
#define ACC_Z_NOISE_BAND_DEFAULT_RAW  82u

/* Use every 100 Hz sample during the 30-second stationary calibration. */
#define ACC_CAL_SAMPLE_RATE_HZ     DYNAMIC_SAMPLE_RATE_HZ
#define ACC_CAL_SAMPLE_DIVIDER     (DYNAMIC_SAMPLE_RATE_HZ / ACC_CAL_SAMPLE_RATE_HZ)
#define ACC_WARMUP_SAMPLES         (5u * DYNAMIC_SAMPLE_RATE_HZ)
#define ACC_CALIB_SAMPLES          (30u * ACC_CAL_SAMPLE_RATE_HZ)
#define ACC_CAL_RETRY_DELAY_SAMPLES (2u * DYNAMIC_SAMPLE_RATE_HZ)
#define ACC_BAND_SIGMA_FACTOR      3u
#define ACC_MIN_NOISE_BAND_RAW     8u
#define ACC_CAL_MAX_RANGE_RAW      2048
#define ACC_NOMINAL_1G_RAW         ACCEL_LSB_PER_G
#define ACC_GRAVITY_MIN_RAW        (0.75f * ACC_NOMINAL_1G_RAW)
#define ACC_GRAVITY_MAX_RAW        (1.25f * ACC_NOMINAL_1G_RAW)
#define FEATURE_WINDOW_SAMPLES DYNAMIC_SAMPLE_RATE_HZ
#define MOTION_OFF_THRESHOLD_FACTOR 0.60f

/*
 * The MPU6050 DLPF supplies the approximately 44 Hz low-pass side.
 * This 0.15 Hz first-order high-pass removes residual gravity and slow drift.
 * alpha = RC / (RC + dt), fc = 0.15 Hz, fs = 100 Hz.
 */
#define ACC_HIGHPASS_ALPHA         0.99066322f

/* 4 Hz first-order low-pass for the 10 Hz animation stream.
 * alpha = dt / (RC + dt), fc = 4 Hz, fs = 100 Hz.
 */
#define ACC_VISUAL_LOWPASS_ALPHA   0.20084864f

volatile acc_cal_state_t g_cal_state = ACC_CAL_WARMUP;
volatile uint16_t g_cal_count = 0;
volatile uint16_t g_cal_retry_wait_count = 0;
volatile uint32_t g_cal_failure_count = 0u;
volatile int16_t g_acc_base[3] =
{
    ACC_X_BASE_DEFAULT_RAW,
    ACC_Y_BASE_DEFAULT_RAW,
    ACC_Z_BASE_DEFAULT_RAW
};
volatile float g_acc_gravity_reference_raw = ACC_NOMINAL_1G_RAW;
volatile uint16_t g_acc_noise_band[3] =
{
    ACC_X_NOISE_BAND_DEFAULT_RAW,
    ACC_Y_NOISE_BAND_DEFAULT_RAW,
    ACC_Z_NOISE_BAND_DEFAULT_RAW
};
volatile float g_acc_std[3] = {0.0f, 0.0f, 0.0f};
volatile int16_t g_acc_calibrated[3] = {0, 0, 0};
volatile int16_t g_acc_world_linear[3] = {0, 0, 0};
volatile int16_t g_acc_filtered[3] = {0, 0, 0};
volatile int16_t g_acc_visual[3] = {0, 0, 0};
volatile uint16_t g_feature_count = 0;
volatile uint32_t g_feature_sequence = 0;
volatile uint8_t g_feature_valid = 0;
volatile uint16_t g_peak_raw[3] = {0, 0, 0};
volatile float g_rms_raw[3] = {0.0f, 0.0f, 0.0f};
volatile float g_motion_rms_total = 0.0f;
volatile uint8_t g_motion_active = 0u;

static uint16_t m_warmup_count = 0;
static uint8_t m_cal_sample_divider = 0;
static float m_cal_mean[3] = {0.0f, 0.0f, 0.0f};
static float m_cal_m2[3] = {0.0f, 0.0f, 0.0f};
static int16_t m_cal_min[3] = {32767, 32767, 32767};
static int16_t m_cal_max[3] = {-32768, -32768, -32768};
static float m_feature_sum_square[3] = {0.0f, 0.0f, 0.0f};
static uint16_t m_feature_peak[3] = {0, 0, 0};
static float m_filter_previous_input[3] = {0.0f, 0.0f, 0.0f};
static float m_filter_previous_output[3] = {0.0f, 0.0f, 0.0f};
static uint8_t m_filter_initialized[3] = {0, 0, 0};
static float m_visual_lowpass_output[3] = {0.0f, 0.0f, 0.0f};
static uint8_t m_visual_lowpass_initialized[3] = {0, 0, 0};

static void calibration_reset_attempt(void)
{
    uint8_t axis;

    g_cal_count = 0u;
    g_cal_retry_wait_count = 0u;
    m_warmup_count = 0u;
    m_cal_sample_divider = 0u;

    for (axis = 0u; axis < 3u; axis++)
    {
        m_cal_mean[axis] = 0.0f;
        m_cal_m2[axis] = 0.0f;
        m_cal_min[axis] = 32767;
        m_cal_max[axis] = -32768;
    }
}

static void calibration_mark_failed(void)
{
    g_cal_state = ACC_CAL_FAILED;
    g_cal_retry_wait_count = 0u;
    g_cal_failure_count++;
}

static float sqrt_approx(float value)
{
    uint8_t iteration;
    float estimate = 128.0f;

    if (value <= 0.0f)
    {
        return 0.0f;
    }

    for (iteration = 0; iteration < 12u; iteration++)
    {
        estimate = 0.5f * (estimate + value / estimate);
    }

    return estimate;
}

static int16_t saturate_int16(int32_t value)
{
    if (value > 32767)
    {
        value = 32767;
    }
    else if (value < -32768)
    {
        value = -32768;
    }

    return (int16_t)value;
}

static int16_t vibration_filter_sample(uint8_t axis, int16_t calibrated)
{
    float input = (float)calibrated;
    float output;
    int32_t rounded;

    if (m_filter_initialized[axis] == 0u)
    {
        m_filter_previous_input[axis] = input;
        m_filter_previous_output[axis] = 0.0f;
        m_filter_initialized[axis] = 1u;
        return 0;
    }

    output = ACC_HIGHPASS_ALPHA *
             (m_filter_previous_output[axis] +
              input - m_filter_previous_input[axis]);

    m_filter_previous_input[axis] = input;
    m_filter_previous_output[axis] = output;

    rounded = (int32_t)((output >= 0.0f) ?
                        (output + 0.5f) : (output - 0.5f));
    return saturate_int16(rounded);
}

static int16_t animation_filter_sample(uint8_t axis, int16_t filtered)
{
    float input = (float)filtered;
    float output;
    int32_t rounded;

    if (m_visual_lowpass_initialized[axis] == 0u)
    {
        m_visual_lowpass_output[axis] = 0.0f;
        m_visual_lowpass_initialized[axis] = 1u;
        return 0;
    }

    output = m_visual_lowpass_output[axis] +
             ACC_VISUAL_LOWPASS_ALPHA *
             (input - m_visual_lowpass_output[axis]);
    m_visual_lowpass_output[axis] = output;

    rounded = (int32_t)((output >= 0.0f) ?
                        (output + 0.5f) : (output - 0.5f));
    return saturate_int16(rounded);
}

static void calibration_finish(void)
{
    uint8_t axis;
    int16_t new_base[3];
    uint16_t new_noise_band[3];
    float new_std[3];
    float gravity_reference_raw;

    if (g_cal_count != ACC_CALIB_SAMPLES)
    {
        calibration_mark_failed();
        return;
    }

    for (axis = 0; axis < 3; axis++)
    {
        float mean = m_cal_mean[axis];
        float variance;
        float stddev;
        int32_t base;
        uint32_t noise_band;

        if (((int32_t)m_cal_max[axis] - m_cal_min[axis]) > ACC_CAL_MAX_RANGE_RAW)
        {
            calibration_mark_failed();
            return;
        }

        variance = m_cal_m2[axis] / (float)(g_cal_count - 1u);
        stddev = sqrt_approx(variance);
        base = (int32_t)((mean >= 0.0f) ? (mean + 0.5f) : (mean - 0.5f));
        noise_band = (uint32_t)(ACC_BAND_SIGMA_FACTOR * stddev + 0.999999f);

        if (noise_band < ACC_MIN_NOISE_BAND_RAW)
        {
            noise_band = ACC_MIN_NOISE_BAND_RAW;
        }
        if ((base > 32767) || (base < -32768) || (noise_band > 32767u))
        {
            calibration_mark_failed();
            return;
        }

        new_base[axis] = (int16_t)base;
        new_std[axis] = stddev;
        new_noise_band[axis] = (uint16_t)noise_band;
    }

    gravity_reference_raw = sqrt_approx(
        (float)new_base[0] * (float)new_base[0] +
        (float)new_base[1] * (float)new_base[1] +
        (float)new_base[2] * (float)new_base[2]);
    if ((gravity_reference_raw < ACC_GRAVITY_MIN_RAW) ||
        (gravity_reference_raw > ACC_GRAVITY_MAX_RAW))
    {
        calibration_mark_failed();
        return;
    }

    for (axis = 0; axis < 3; axis++)
    {
        g_acc_base[axis] = new_base[axis];
        g_acc_std[axis] = new_std[axis];
        g_acc_noise_band[axis] = new_noise_band[axis];
    }
    g_acc_gravity_reference_raw = gravity_reference_raw;

    g_cal_state = ACC_CAL_FINISHED;
}

static void calibration_feed(const int16_t sample[3])
{
    uint8_t axis;

    if (g_cal_state == ACC_CAL_FAILED)
    {
        g_cal_retry_wait_count++;
        if (g_cal_retry_wait_count >= ACC_CAL_RETRY_DELAY_SAMPLES)
        {
            calibration_reset_attempt();
            g_cal_state = ACC_CAL_WARMUP;
        }
        return;
    }

    if (g_cal_state == ACC_CAL_WARMUP)
    {
        m_warmup_count++;
        if (m_warmup_count >= ACC_WARMUP_SAMPLES)
        {
            g_cal_state = ACC_CAL_COLLECT;
            g_cal_count = 0;
        }
        return;
    }

    if (g_cal_state != ACC_CAL_COLLECT)
    {
        return;
    }

    m_cal_sample_divider++;
    if (m_cal_sample_divider < ACC_CAL_SAMPLE_DIVIDER)
    {
        return;
    }
    m_cal_sample_divider = 0;

    g_cal_count++;
    for (axis = 0; axis < 3; axis++)
    {
        float value = (float)sample[axis];
        float delta = value - m_cal_mean[axis];

        m_cal_mean[axis] += delta / (float)g_cal_count;
        m_cal_m2[axis] += delta * (value - m_cal_mean[axis]);
        if (sample[axis] < m_cal_min[axis])
        {
            m_cal_min[axis] = sample[axis];
        }
        if (sample[axis] > m_cal_max[axis])
        {
            m_cal_max[axis] = sample[axis];
        }

        if (((int32_t)m_cal_max[axis] - m_cal_min[axis]) > ACC_CAL_MAX_RANGE_RAW)
        {
            calibration_mark_failed();
            return;
        }
    }

    if (g_cal_count >= ACC_CALIB_SAMPLES)
    {
        calibration_finish();
    }
}

static void feature_clear_window(void)
{
    uint8_t axis;

    g_feature_count = 0;

    for (axis = 0; axis < 3; axis++)
    {
        m_feature_sum_square[axis] = 0.0f;
        m_feature_peak[axis] = 0;
    }
}
static void feature_feed(const int16_t filtered[3])
{
    uint8_t axis;

    for (axis = 0; axis < 3; axis++)
    {
        int32_t value = filtered[axis];
        uint32_t magnitude;

        if (value < 0)
        {
            magnitude = (uint32_t)(-value);
        }
        else
        {
            magnitude = (uint32_t)value;
        }

        if (magnitude > m_feature_peak[axis])
        {
            m_feature_peak[axis] = (uint16_t)magnitude;
        }

        m_feature_sum_square[axis] +=
            (float)value * (float)value;
    }

    g_feature_count++;

    if (g_feature_count >= FEATURE_WINDOW_SAMPLES)
    {
        float rms_total_square = 0.0f;
        uint8_t above_on_threshold = 0u;
        uint8_t below_all_off_threshold = 1u;

        for (axis = 0; axis < 3; axis++)
        {
            g_peak_raw[axis] = m_feature_peak[axis];

            g_rms_raw[axis] = sqrt_approx(
                m_feature_sum_square[axis] /
                (float)FEATURE_WINDOW_SAMPLES);

            rms_total_square += g_rms_raw[axis] * g_rms_raw[axis];
            if (g_rms_raw[axis] > (float)g_acc_noise_band[axis])
            {
                above_on_threshold = 1u;
            }
            if (g_rms_raw[axis] >
                (float)g_acc_noise_band[axis] * MOTION_OFF_THRESHOLD_FACTOR)
            {
                below_all_off_threshold = 0u;
            }
        }

        g_motion_rms_total = sqrt_approx(rms_total_square);
        if ((g_motion_active == 0u) && (above_on_threshold != 0u))
        {
            g_motion_active = 1u;
        }
        else if ((g_motion_active != 0u) &&
                 (below_all_off_threshold != 0u))
        {
            g_motion_active = 0u;
        }

        g_feature_valid = 1u;
        g_feature_sequence++;
        feature_clear_window();
    }
}
void waveform_average_reset(waveform_average_t *average)
{
    memset(average, 0, sizeof(*average));
}

bool waveform_average_add(waveform_average_t *average, const int16_t raw[3],
                          const int16_t visual[3], int16_t raw_out[3], int16_t visual_out[3])
{
    uint8_t axis;
    for (axis = 0; axis < 3; axis++)
    {
        average->raw_sum[axis] += raw[axis];
        average->visual_sum[axis] += visual[axis];
    }
    if (++average->count < WAVE_AVERAGE_SAMPLES) return false;
    for (axis = 0; axis < 3; axis++)
    {
        raw_out[axis] = (int16_t)(average->raw_sum[axis] / (int32_t)average->count);
        visual_out[axis] = (int16_t)(average->visual_sum[axis] / (int32_t)average->count);
    }
    waveform_average_reset(average);
    return true;
}

void dynamic_invalidate_window(void)
{
    uint8_t axis;
    feature_clear_window();
    g_feature_valid = 0u;
    g_motion_active = 0u;
    g_motion_rms_total = 0.0f;
    for (axis = 0; axis < 3; axis++)
    {
        g_peak_raw[axis] = 0;
        g_rms_raw[axis] = 0.0f;
        g_acc_filtered[axis] = g_acc_visual[axis] = 0;
        m_filter_initialized[axis] = 0u;
        m_visual_lowpass_initialized[axis] = 0u;
    }
    spectrum_invalidate();
}

void dynamic_init(void)
{
    uint8_t axis;

    g_cal_state = ACC_CAL_WARMUP;
    g_cal_count = 0;
    g_cal_retry_wait_count = 0u;
    g_cal_failure_count = 0u;
    m_warmup_count = 0;
    m_cal_sample_divider = 0;

    for (axis = 0; axis < 3; axis++)
    {
        m_cal_mean[axis] = 0.0f;
        m_cal_m2[axis] = 0.0f;
        m_cal_min[axis] = 32767;
        m_cal_max[axis] = -32768;
        g_acc_std[axis] = 0.0f;
        g_acc_calibrated[axis] = 0;
        g_acc_world_linear[axis] = 0;
        g_acc_filtered[axis] = 0;
        g_acc_visual[axis] = 0;
        m_filter_previous_input[axis] = 0.0f;
        m_filter_previous_output[axis] = 0.0f;
        m_filter_initialized[axis] = 0u;
        m_visual_lowpass_output[axis] = 0.0f;
        m_visual_lowpass_initialized[axis] = 0u;
    }

    g_acc_base[0] = ACC_X_BASE_DEFAULT_RAW;
    g_acc_base[1] = ACC_Y_BASE_DEFAULT_RAW;
    g_acc_base[2] = ACC_Z_BASE_DEFAULT_RAW;
    g_acc_noise_band[0] = ACC_X_NOISE_BAND_DEFAULT_RAW;
    g_acc_noise_band[1] = ACC_Y_NOISE_BAND_DEFAULT_RAW;
    g_acc_noise_band[2] = ACC_Z_NOISE_BAND_DEFAULT_RAW;
    g_acc_gravity_reference_raw = ACC_NOMINAL_1G_RAW;
	
	g_feature_sequence = 0;
	g_feature_valid = 0;

	g_peak_raw[0] = 0;
	g_peak_raw[1] = 0;
	g_peak_raw[2] = 0;

	g_rms_raw[0] = 0.0f;
	g_rms_raw[1] = 0.0f;
	g_rms_raw[2] = 0.0f;
	g_motion_rms_total = 0.0f;
	g_motion_active = 0u;

	feature_clear_window();
	attitude_init();
}

void dynamic_process_sample(const int16_t accel_raw[3],
                            const int16_t gyro_raw[3],
                            int16_t visual[3])
{
    uint8_t axis;
    int16_t world_linear[3] = {0, 0, 0};
    int16_t filtered[3] = {0, 0, 0};
    bool world_linear_valid;

    if (g_cal_state != ACC_CAL_FINISHED)
    {
        calibration_feed(accel_raw);
    }

    /* Attitude keeps gravity/low-frequency information and calibrates gyro bias. */
    attitude_process_sample(accel_raw, gyro_raw, g_cal_state);
    world_linear_valid = attitude_get_world_linear_accel(accel_raw,
                                                         world_linear);

    for (axis = 0; axis < 3; axis++)
    {
        if ((g_cal_state == ACC_CAL_FINISHED) && world_linear_valid)
        {
            int32_t calibrated =
                (int32_t)accel_raw[axis] - g_acc_base[axis];

            g_acc_calibrated[axis] = saturate_int16(calibrated);
            g_acc_world_linear[axis] = world_linear[axis];
            filtered[axis] = vibration_filter_sample(axis,
                                                      world_linear[axis]);
            g_acc_filtered[axis] = filtered[axis];

            /* Existing display low-pass; stop-band rejection still needs lab validation. */
            visual[axis] = animation_filter_sample(axis, filtered[axis]);
        }
        else
        {
            g_acc_calibrated[axis] = 0;
            g_acc_world_linear[axis] = 0;
            g_acc_filtered[axis] = 0;
            visual[axis] = 0;
            m_visual_lowpass_output[axis] = 0.0f;
            m_visual_lowpass_initialized[axis] = 0u;
        }
        g_acc_visual[axis] = visual[axis];
    }
	if ((g_cal_state == ACC_CAL_FINISHED) && world_linear_valid)
	{
		/* Peak/RMS and FFT consume filtered, non-dead-zoned 100 Hz data. */
		feature_feed(filtered);
		spectrum_feed_sample(filtered);
	}
}
