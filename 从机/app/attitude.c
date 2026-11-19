#include "attitude.h"

#define ATTITUDE_DT_SECONDS          (DYNAMIC_SAMPLE_INTERVAL_MS / 1000.0f)
static float m_sample_dt = ATTITUDE_DT_SECONDS;
void attitude_set_sample_interval(float seconds)
{
    m_sample_dt = (seconds >= 0.001f && seconds <= 0.030f) ?
                  seconds : ATTITUDE_DT_SECONDS;
}
static uint8_t recovery_samples;
#define GYRO_LSB_PER_DPS             65.5f
#define DEG_TO_RAD                   0.01745329252f
#define RAD_TO_DEG                   57.29577951f
#define ATTITUDE_KP                  2.0f
#define ATTITUDE_EPSILON             0.000001f
#define PI_F                         3.14159265359f
#define HALF_PI_F                    1.57079632679f
#define GRAVITY_REFERENCE_MIN_RAW    (0.75f * ACCEL_LSB_PER_G)
#define GRAVITY_REFERENCE_MAX_RAW    (1.25f * ACCEL_LSB_PER_G)

volatile uint8_t g_attitude_valid = 0u;
volatile float g_attitude_q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
volatile float g_roll_deg = 0.0f;
volatile float g_pitch_deg = 0.0f;
volatile float g_yaw_deg = 0.0f;
volatile float g_gyro_bias_raw[3] = {0.0f, 0.0f, 0.0f};

static float m_q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static float m_gyro_sum[3] = {0.0f, 0.0f, 0.0f};
static uint32_t m_gyro_count = 0u;
static acc_cal_state_t m_previous_calibration_state = ACC_CAL_WARMUP;
static float m_yaw_zero_rad = 0.0f;
static bool m_display_angles_dirty;

static float abs_float(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float gravity_reference_raw(void)
{
    float reference = g_acc_gravity_reference_raw;

    if ((reference < GRAVITY_REFERENCE_MIN_RAW) ||
        (reference > GRAVITY_REFERENCE_MAX_RAW))
    {
        reference = ACCEL_LSB_PER_G;
    }
    return reference;
}

static float inverse_sqrt(float value)
{
    union
    {
        float f;
        uint32_t i;
    } converter;
    float half;

    if (value <= 0.0f)
    {
        return 0.0f;
    }

    half = 0.5f * value;
    converter.f = value;
    converter.i = 0x5F3759DFu - (converter.i >> 1);
    converter.f = converter.f * (1.5f - half * converter.f * converter.f);
    converter.f = converter.f * (1.5f - half * converter.f * converter.f);
    return converter.f;
}

static float sqrt_fast(float value)
{
    if (value <= 0.0f)
    {
        return 0.0f;
    }
    return value * inverse_sqrt(value);
}

static float atan2_fast(float y, float x)
{
    float abs_y;
    float angle;
    float ratio;

    if ((abs_float(x) < ATTITUDE_EPSILON) &&
        (abs_float(y) < ATTITUDE_EPSILON))
    {
        return 0.0f;
    }

    abs_y = abs_float(y) + ATTITUDE_EPSILON;
    if (x >= 0.0f)
    {
        ratio = (x - abs_y) / (x + abs_y);
        angle = 0.78539816339f;
    }
    else
    {
        ratio = (x + abs_y) / (abs_y - x);
        angle = 2.35619449019f;
    }

    angle += (0.1963f * ratio * ratio - 0.9817f) * ratio;
    return (y < 0.0f) ? -angle : angle;
}

static float wrap_pi(float angle)
{
    while (angle > PI_F)
    {
        angle -= 2.0f * PI_F;
    }
    while (angle < -PI_F)
    {
        angle += 2.0f * PI_F;
    }
    return angle;
}

static int16_t float_to_int16(float value)
{
    int32_t rounded;

    if (value > 32767.0f)
    {
        return 32767;
    }
    if (value < -32768.0f)
    {
        return -32768;
    }

    rounded = (int32_t)((value >= 0.0f) ?
                        (value + 0.5f) : (value - 0.5f));
    return (int16_t)rounded;
}

static void update_display_angles(bool reset_yaw)
{
    float sin_pitch;
    float cos_pitch;
    float roll;
    float pitch;
    float yaw;

    roll = atan2_fast(2.0f * (m_q[0] * m_q[1] + m_q[2] * m_q[3]),
                      1.0f - 2.0f * (m_q[1] * m_q[1] + m_q[2] * m_q[2]));

    sin_pitch = 2.0f * (m_q[0] * m_q[2] - m_q[3] * m_q[1]);
    if (sin_pitch > 1.0f)
    {
        sin_pitch = 1.0f;
    }
    else if (sin_pitch < -1.0f)
    {
        sin_pitch = -1.0f;
    }
    cos_pitch = sqrt_fast(1.0f - sin_pitch * sin_pitch);
    pitch = atan2_fast(sin_pitch, cos_pitch);

    yaw = atan2_fast(2.0f * (m_q[0] * m_q[3] + m_q[1] * m_q[2]),
                     1.0f - 2.0f * (m_q[2] * m_q[2] + m_q[3] * m_q[3]));

    if (reset_yaw)
    {
        m_yaw_zero_rad = yaw;
    }

    g_roll_deg = roll * RAD_TO_DEG;
    g_pitch_deg = pitch * RAD_TO_DEG;
    g_yaw_deg = wrap_pi(yaw - m_yaw_zero_rad) * RAD_TO_DEG;
}

void attitude_update_display_angles(void)
{
    if (m_display_angles_dirty)
    {
        update_display_angles(false);
        m_display_angles_dirty = false;
    }
}

static void publish_quaternion(bool reset_yaw)
{
    g_attitude_q[0] = m_q[0];
    g_attitude_q[1] = m_q[1];
    g_attitude_q[2] = m_q[2];
    g_attitude_q[3] = m_q[3];

    if (reset_yaw) update_display_angles(true);
    m_display_angles_dirty = !reset_yaw;
}

static void initialize_from_accelerometer(const int16_t accel_raw[3])
{
    float ax = (float)accel_raw[0];
    float ay = (float)accel_raw[1];
    float az = (float)accel_raw[2];
    float inverse_norm = inverse_sqrt(ax * ax + ay * ay + az * az);
    float scalar;
    float inverse_quaternion_norm;

    if (inverse_norm == 0.0f)
    {
        m_q[0] = 1.0f;
        m_q[1] = 0.0f;
        m_q[2] = 0.0f;
        m_q[3] = 0.0f;
        return;
    }

    ax *= inverse_norm;
    ay *= inverse_norm;
    az *= inverse_norm;

    if (az < -0.9999f)
    {
        m_q[0] = 0.0f;
        m_q[1] = 1.0f;
        m_q[2] = 0.0f;
        m_q[3] = 0.0f;
    }
    else
    {
        scalar = sqrt_fast(0.5f * (1.0f + az));
        m_q[0] = scalar;
        m_q[1] = ay / (2.0f * scalar);
        m_q[2] = -ax / (2.0f * scalar);
        m_q[3] = 0.0f;
    }

    inverse_quaternion_norm = inverse_sqrt(
        m_q[0] * m_q[0] + m_q[1] * m_q[1] +
        m_q[2] * m_q[2] + m_q[3] * m_q[3]);
    m_q[0] *= inverse_quaternion_norm;
    m_q[1] *= inverse_quaternion_norm;
    m_q[2] *= inverse_quaternion_norm;
    m_q[3] *= inverse_quaternion_norm;
}

static void update_filter(const int16_t accel_raw[3],
                          const int16_t gyro_raw[3])
{
    float ax = (float)accel_raw[0];
    float ay = (float)accel_raw[1];
    float az = (float)accel_raw[2];
    float gx = ((float)gyro_raw[0] - g_gyro_bias_raw[0]) /
               GYRO_LSB_PER_DPS * DEG_TO_RAD;
    float gy = ((float)gyro_raw[1] - g_gyro_bias_raw[1]) /
               GYRO_LSB_PER_DPS * DEG_TO_RAD;
    float gz = ((float)gyro_raw[2] - g_gyro_bias_raw[2]) /
               GYRO_LSB_PER_DPS * DEG_TO_RAD;
    float accel_norm_squared;
    float accel_magnitude_g;
    float accel_deviation_g;
    float correction_weight;
    float inverse_accel_norm;
    float estimated_x;
    float estimated_y;
    float estimated_z;
    float error_x;
    float error_y;
    float error_z;
    float q0 = m_q[0];
    float q1 = m_q[1];
    float q2 = m_q[2];
    float q3 = m_q[3];
    float half_dt = 0.5f * m_sample_dt;
    float inverse_quaternion_norm;
    float gravity_reference = gravity_reference_raw();

    accel_norm_squared = ax * ax + ay * ay + az * az;
    inverse_accel_norm = inverse_sqrt(accel_norm_squared);
    if (inverse_accel_norm > 0.0f)
    {
        accel_magnitude_g = sqrt_fast(accel_norm_squared) / gravity_reference;
        accel_deviation_g = abs_float(accel_magnitude_g - 1.0f);
        if (accel_deviation_g <= 0.05f)
        {
            correction_weight = 1.0f;
        }
        else if (accel_deviation_g >= 0.25f)
        {
            correction_weight = 0.0f;
        }
        else
        {
            correction_weight = (0.25f - accel_deviation_g) / 0.20f;
        }

        ax *= inverse_accel_norm;
        ay *= inverse_accel_norm;
        az *= inverse_accel_norm;

        estimated_x = 2.0f * (q1 * q3 - q0 * q2);
        estimated_y = 2.0f * (q0 * q1 + q2 * q3);
        estimated_z = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        error_x = ay * estimated_z - az * estimated_y;
        error_y = az * estimated_x - ax * estimated_z;
        error_z = ax * estimated_y - ay * estimated_x;

        gx += ATTITUDE_KP * correction_weight * error_x;
        gy += ATTITUDE_KP * correction_weight * error_y;
        gz += ATTITUDE_KP * correction_weight * error_z;
    }

    m_q[0] += (-q1 * gx - q2 * gy - q3 * gz) * half_dt;
    m_q[1] += ( q0 * gx + q2 * gz - q3 * gy) * half_dt;
    m_q[2] += ( q0 * gy - q1 * gz + q3 * gx) * half_dt;
    m_q[3] += ( q0 * gz + q1 * gy - q2 * gx) * half_dt;

    inverse_quaternion_norm = inverse_sqrt(
        m_q[0] * m_q[0] + m_q[1] * m_q[1] +
        m_q[2] * m_q[2] + m_q[3] * m_q[3]);
    if (inverse_quaternion_norm > 0.0f)
    {
        m_q[0] *= inverse_quaternion_norm;
        m_q[1] *= inverse_quaternion_norm;
        m_q[2] *= inverse_quaternion_norm;
        m_q[3] *= inverse_quaternion_norm;
    }

    publish_quaternion(false);
}

void attitude_handle_clipping(const int16_t gyro[3], bool gyro_clipped)
{
    static const int16_t no_gravity_correction[3] = {0, 0, 0};
    recovery_samples = 0u;
    if (gyro_clipped) g_attitude_valid = 0u;
    else if (g_attitude_valid) update_filter(no_gravity_correction, gyro);
}

void attitude_init(void)
{
    uint8_t axis;

    m_q[0] = 1.0f;
    m_q[1] = 0.0f;
    m_q[2] = 0.0f;
    m_q[3] = 0.0f;
    m_gyro_count = 0u;
    recovery_samples = 0u;
    m_previous_calibration_state = ACC_CAL_WARMUP;
    m_yaw_zero_rad = 0.0f;
    g_attitude_valid = 0u;
    g_roll_deg = 0.0f;
    g_pitch_deg = 0.0f;
    g_yaw_deg = 0.0f;

    for (axis = 0; axis < 3u; axis++)
    {
        m_gyro_sum[axis] = 0.0f;
        g_gyro_bias_raw[axis] = 0.0f;
    }

    publish_quaternion(true);
}

void attitude_process_sample(const int16_t accel_raw[3],
                             const int16_t gyro_raw[3],
                             acc_cal_state_t calibration_state)
{
    uint8_t axis;

    if ((calibration_state == ACC_CAL_COLLECT) &&
        (m_previous_calibration_state != ACC_CAL_COLLECT))
    {
        m_gyro_count = 0u;
        for (axis = 0; axis < 3u; axis++)
        {
            m_gyro_sum[axis] = 0.0f;
        }
    }

    if (calibration_state == ACC_CAL_COLLECT)
    {
        for (axis = 0; axis < 3u; axis++)
        {
            m_gyro_sum[axis] += (float)gyro_raw[axis];
        }
        m_gyro_count++;
        g_attitude_valid = 0u;
    }
    else if (calibration_state == ACC_CAL_FINISHED)
    {
        if (m_previous_calibration_state != ACC_CAL_FINISHED)
        {
            if (m_gyro_count > 0u)
            {
                for (axis = 0; axis < 3u; axis++)
                {
                    g_gyro_bias_raw[axis] =
                        m_gyro_sum[axis] / (float)m_gyro_count;
                }
            }
            initialize_from_accelerometer(accel_raw);
            publish_quaternion(true);
            g_attitude_valid = 1u;
        }

        if (!g_attitude_valid)
        {
            float norm_sq = 0.0f, max_rate = 0.0f;
            for (axis = 0; axis < 3; axis++)
            {
                float rate = abs_float((float)gyro_raw[axis] - g_gyro_bias_raw[axis]);
                if (rate > max_rate) max_rate = rate;
                norm_sq += (float)accel_raw[axis] * accel_raw[axis];
            }
            if (abs_float(sqrt_fast(norm_sq) / gravity_reference_raw() - 1.0f) <= 0.05f
                && max_rate < 5.0f * GYRO_LSB_PER_DPS)
                recovery_samples++;
            else recovery_samples = 0u;
            if (recovery_samples < 10u) return;
            initialize_from_accelerometer(accel_raw);
            publish_quaternion(true);
            g_attitude_valid = 1u;
            recovery_samples = 0u;
        }
        update_filter(accel_raw, gyro_raw);
    }
    else
    {
        g_attitude_valid = 0u;
    }

    m_previous_calibration_state = calibration_state;
}

bool attitude_get_world_linear_accel(const int16_t accel_raw[3],
                                     int16_t world_linear_raw[3])
{
    float ax;
    float ay;
    float az;
    float world_x;
    float world_y;
    float world_z;
    float q0 = m_q[0];
    float q1 = m_q[1];
    float q2 = m_q[2];
    float q3 = m_q[3];
    float inverse_gravity_reference;

    if (g_attitude_valid == 0u)
    {
        world_linear_raw[0] = 0;
        world_linear_raw[1] = 0;
        world_linear_raw[2] = 0;
        return false;
    }

    /* Normalize with the measured stationary 1g magnitude, not an ideal sensor. */
    inverse_gravity_reference = 1.0f / gravity_reference_raw();
    ax = (float)accel_raw[0] * inverse_gravity_reference;
    ay = (float)accel_raw[1] * inverse_gravity_reference;
    az = (float)accel_raw[2] * inverse_gravity_reference;

    world_x = (1.0f - 2.0f * (q2 * q2 + q3 * q3)) * ax +
              2.0f * (q1 * q2 - q0 * q3) * ay +
              2.0f * (q1 * q3 + q0 * q2) * az;
    world_y = 2.0f * (q1 * q2 + q0 * q3) * ax +
              (1.0f - 2.0f * (q1 * q1 + q3 * q3)) * ay +
              2.0f * (q2 * q3 - q0 * q1) * az;
    world_z = 2.0f * (q1 * q3 - q0 * q2) * ax +
              2.0f * (q2 * q3 + q0 * q1) * ay +
              (1.0f - 2.0f * (q1 * q1 + q2 * q2)) * az - 1.0f;

    world_linear_raw[0] = float_to_int16(world_x * ACCEL_LSB_PER_G);
    world_linear_raw[1] = float_to_int16(world_y * ACCEL_LSB_PER_G);
    world_linear_raw[2] = float_to_int16(world_z * ACCEL_LSB_PER_G);
    return true;
}
