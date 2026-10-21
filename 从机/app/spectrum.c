#include "spectrum.h"

#include "nrf.h"
#include "dynamic.h"

#define SPECTRUM_AXIS_COUNT        3u
#define SPECTRUM_BUFFER_COUNT      2u
#define SPECTRUM_INVALID_BUFFER    0xFFu
#define SPECTRUM_NYQUIST_BIN       (SPECTRUM_FFT_SIZE / 2u)
#define SPECTRUM_MIN_BIN           3u
#define SPECTRUM_MAX_BIN           102u
#define SPECTRUM_POWER_EPSILON     1.0e-12f
#define HANN_STEP_COS              0.99969645198f
#define HANN_STEP_SIN              0.02463744920f

#if DYNAMIC_SAMPLE_RATE_HZ != 100u
#error "Update SPECTRUM_MIN_BIN and SPECTRUM_MAX_BIN for the new sample rate."
#endif

typedef enum
{
    SPECTRUM_BUFFER_FREE = 0,
    SPECTRUM_BUFFER_WRITING,
    SPECTRUM_BUFFER_READY,
    SPECTRUM_BUFFER_PROCESSING
} spectrum_buffer_state_t;

volatile float g_fft_frequency_hz[3] = {0.0f, 0.0f, 0.0f};
volatile float g_fft_peak_power[3] = {0.0f, 0.0f, 0.0f};
volatile float g_fft_peak_ratio[3] = {0.0f, 0.0f, 0.0f};
volatile float g_fft_main_frequency_hz = 0.0f;
volatile float g_fft_main_peak_power = 0.0f;
volatile float g_fft_main_peak_ratio = 0.0f;
volatile uint8_t g_fft_dominant_axis = 0u;
volatile uint8_t g_fft_valid = 0u;
volatile uint8_t g_fft_axis_valid[3] = {0u, 0u, 0u};
volatile uint8_t g_fft_initialized = 0u;
volatile int32_t g_fft_init_status = 0;
volatile uint32_t g_fft_sequence = 0u;
volatile uint32_t g_fft_dropped_samples = 0u;

static int16_t m_sample_buffer[SPECTRUM_BUFFER_COUNT]
                              [SPECTRUM_AXIS_COUNT]
                              [SPECTRUM_FFT_SIZE];
static volatile uint8_t m_buffer_state[SPECTRUM_BUFFER_COUNT];
static volatile uint8_t m_write_buffer = SPECTRUM_INVALID_BUFFER;
static volatile uint16_t m_write_index = 0u;

static float m_hann_window[SPECTRUM_FFT_SIZE];
static float m_fft_real[SPECTRUM_FFT_SIZE];
static float m_fft_imaginary[SPECTRUM_FFT_SIZE];
static float m_axis_power[SPECTRUM_AXIS_COUNT][SPECTRUM_NYQUIST_BIN + 1u];
static float m_sum_power[SPECTRUM_NYQUIST_BIN + 1u];

/* Forward FFT stage factors for lengths 2, 4, 8, ..., 256. */
static const float m_stage_cos[8] =
{
    -1.0f,
     0.0f,
     0.70710678119f,
     0.92387953251f,
     0.98078528040f,
     0.99518472667f,
     0.99879545621f,
     0.99969881870f
};

static const float m_stage_sin[8] =
{
     0.0f,
    -1.0f,
    -0.70710678119f,
    -0.38268343237f,
    -0.19509032202f,
    -0.09801714033f,
    -0.04906767433f,
    -0.02454122852f
};

static void fft_256_in_place(void)
{
    uint16_t index;
    uint16_t reversed = 0u;
    uint16_t length;
    uint8_t stage = 0u;

    /* Bit-reversal permutation. */
    for (index = 1u; index < SPECTRUM_FFT_SIZE; index++)
    {
        uint16_t bit = SPECTRUM_FFT_SIZE >> 1u;

        while ((reversed & bit) != 0u)
        {
            reversed ^= bit;
            bit >>= 1u;
        }
        reversed ^= bit;

        if (index < reversed)
        {
            float temporary = m_fft_real[index];
            m_fft_real[index] = m_fft_real[reversed];
            m_fft_real[reversed] = temporary;

            temporary = m_fft_imaginary[index];
            m_fft_imaginary[index] = m_fft_imaginary[reversed];
            m_fft_imaginary[reversed] = temporary;
        }
    }

    /* Iterative radix-2 Cooley-Tukey butterflies. */
    for (length = 2u; length <= SPECTRUM_FFT_SIZE; length <<= 1u)
    {
        uint16_t block;
        uint16_t half_length = length >> 1u;
        float stage_cos = m_stage_cos[stage];
        float stage_sin = m_stage_sin[stage];

        for (block = 0u; block < SPECTRUM_FFT_SIZE; block += length)
        {
            uint16_t offset;
            float twiddle_real = 1.0f;
            float twiddle_imaginary = 0.0f;

            for (offset = 0u; offset < half_length; offset++)
            {
                uint16_t even_index = block + offset;
                uint16_t odd_index = even_index + half_length;
                float odd_real =
                    m_fft_real[odd_index] * twiddle_real -
                    m_fft_imaginary[odd_index] * twiddle_imaginary;
                float odd_imaginary =
                    m_fft_real[odd_index] * twiddle_imaginary +
                    m_fft_imaginary[odd_index] * twiddle_real;
                float even_real = m_fft_real[even_index];
                float even_imaginary = m_fft_imaginary[even_index];
                float next_twiddle_real =
                    twiddle_real * stage_cos -
                    twiddle_imaginary * stage_sin;

                m_fft_real[even_index] = even_real + odd_real;
                m_fft_imaginary[even_index] = even_imaginary + odd_imaginary;
                m_fft_real[odd_index] = even_real - odd_real;
                m_fft_imaginary[odd_index] = even_imaginary - odd_imaginary;

                twiddle_imaginary =
                    twiddle_real * stage_sin +
                    twiddle_imaginary * stage_cos;
                twiddle_real = next_twiddle_real;
            }
        }
        stage++;
    }
}

static void clear_public_results(void)
{
    uint8_t axis;

    for (axis = 0u; axis < SPECTRUM_AXIS_COUNT; axis++)
    {
        g_fft_frequency_hz[axis] = 0.0f;
        g_fft_peak_power[axis] = 0.0f;
        g_fft_peak_ratio[axis] = 0.0f;
        g_fft_axis_valid[axis] = 0u;
    }

    g_fft_main_frequency_hz = 0.0f;
    g_fft_main_peak_power = 0.0f;
    g_fft_main_peak_ratio = 0.0f;
    g_fft_dominant_axis = 0u;
    g_fft_valid = 0u;
}

static uint8_t start_free_write_buffer(void)
{
    uint8_t buffer;

    for (buffer = 0u; buffer < SPECTRUM_BUFFER_COUNT; buffer++)
    {
        if (m_buffer_state[buffer] == SPECTRUM_BUFFER_FREE)
        {
            m_buffer_state[buffer] = SPECTRUM_BUFFER_WRITING;
            m_write_buffer = buffer;
            m_write_index = 0u;
            return 1u;
        }
    }

    return 0u;
}

static uint8_t claim_ready_buffer(void)
{
    uint8_t buffer = SPECTRUM_INVALID_BUFFER;
    uint8_t index;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    for (index = 0u; index < SPECTRUM_BUFFER_COUNT; index++)
    {
        if (m_buffer_state[index] == SPECTRUM_BUFFER_READY)
        {
            m_buffer_state[index] = SPECTRUM_BUFFER_PROCESSING;
            buffer = index;
            break;
        }
    }
    if (primask == 0u)
    {
        __enable_irq();
    }

    return buffer;
}

static void release_processed_buffer(uint8_t buffer)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    m_buffer_state[buffer] = SPECTRUM_BUFFER_FREE;
    if (primask == 0u)
    {
        __enable_irq();
    }
}

static float bin_to_frequency(uint16_t bin, float offset)
{
    return ((float)bin + offset) *
           ((float)DYNAMIC_SAMPLE_RATE_HZ / (float)SPECTRUM_FFT_SIZE);
}

static void analyze_power(const float power[SPECTRUM_NYQUIST_BIN + 1u],
                          float * frequency_hz,
                          float * peak_power,
                          float * peak_ratio,
                          uint16_t * peak_bin)
{
    uint16_t bin;
    uint16_t best_bin = SPECTRUM_MIN_BIN;
    uint16_t noise_count = 0u;
    float best_power = 0.0f;
    float noise_sum = 0.0f;
    float denominator;
    float offset = 0.0f;

    for (bin = SPECTRUM_MIN_BIN; bin <= SPECTRUM_MAX_BIN; bin++)
    {
        if (power[bin] > best_power)
        {
            best_power = power[bin];
            best_bin = bin;
        }
    }

    if (best_power <= SPECTRUM_POWER_EPSILON)
    {
        *frequency_hz = 0.0f;
        *peak_power = 0.0f;
        *peak_ratio = 0.0f;
        *peak_bin = 0u;
        return;
    }

    for (bin = SPECTRUM_MIN_BIN; bin <= SPECTRUM_MAX_BIN; bin++)
    {
        if ((bin + 1u < best_bin) || (bin > best_bin + 1u))
        {
            noise_sum += power[bin];
            noise_count++;
        }
    }

    denominator = power[best_bin - 1u] -
                  2.0f * power[best_bin] +
                  power[best_bin + 1u];
    if ((denominator > SPECTRUM_POWER_EPSILON) ||
        (denominator < -SPECTRUM_POWER_EPSILON))
    {
        offset = 0.5f *
                 (power[best_bin - 1u] - power[best_bin + 1u]) /
                 denominator;
        if (offset > 0.5f)
        {
            offset = 0.5f;
        }
        else if (offset < -0.5f)
        {
            offset = -0.5f;
        }
    }

    *frequency_hz = bin_to_frequency(best_bin, offset);
    *peak_power = best_power;
    *peak_ratio = best_power /
                  ((noise_sum / (float)noise_count) +
                   SPECTRUM_POWER_EPSILON);
    *peak_bin = best_bin;
}

static void calculate_axis_power(uint8_t buffer, uint8_t axis)
{
    uint16_t sample;
    uint16_t bin;
    float mean = 0.0f;

    for (sample = 0u; sample < SPECTRUM_FFT_SIZE; sample++)
    {
        mean += (float)m_sample_buffer[buffer][axis][sample];
    }
    mean /= (float)SPECTRUM_FFT_SIZE;

    for (sample = 0u; sample < SPECTRUM_FFT_SIZE; sample++)
    {
        m_fft_real[sample] =
            ((float)m_sample_buffer[buffer][axis][sample] - mean) *
            m_hann_window[sample];
        m_fft_imaginary[sample] = 0.0f;
    }

    fft_256_in_place();

    for (bin = 0u; bin <= SPECTRUM_NYQUIST_BIN; bin++)
    {
        float real = m_fft_real[bin];
        float imaginary = m_fft_imaginary[bin];
        m_axis_power[axis][bin] = real * real + imaginary * imaginary;
    }
}

/* Called only from the main-loop owner, never concurrently with the FFT. */
void spectrum_invalidate(void)
{
    uint8_t buffer;
    clear_public_results();
    for (buffer = 0; buffer < SPECTRUM_BUFFER_COUNT; buffer++)
        m_buffer_state[buffer] = SPECTRUM_BUFFER_FREE;
    m_write_buffer = SPECTRUM_INVALID_BUFFER;
    m_write_index = 0;
    start_free_write_buffer();
}

void spectrum_init(void)
{
    uint16_t sample;
    uint8_t buffer;
    float window_cos = 1.0f;
    float window_sin = 0.0f;

    g_fft_initialized = 0u;
    g_fft_init_status = 0;
    clear_public_results();
    g_fft_sequence = 0u;
    g_fft_dropped_samples = 0u;

    for (buffer = 0u; buffer < SPECTRUM_BUFFER_COUNT; buffer++)
    {
        m_buffer_state[buffer] = SPECTRUM_BUFFER_FREE;
    }
    m_write_buffer = SPECTRUM_INVALID_BUFFER;
    m_write_index = 0u;

    for (sample = 0u; sample < SPECTRUM_FFT_SIZE; sample++)
    {
        float next_cos;

        m_hann_window[sample] = 0.5f * (1.0f - window_cos);
        next_cos = window_cos * HANN_STEP_COS -
                   window_sin * HANN_STEP_SIN;
        window_sin = window_sin * HANN_STEP_COS +
                     window_cos * HANN_STEP_SIN;
        window_cos = next_cos;
    }

    start_free_write_buffer();
    g_fft_initialized = 1u;
}

void spectrum_feed_sample(const int16_t sample[3])
{
    uint8_t axis;
    uint8_t buffer;
    uint16_t index;

    if (g_fft_initialized == 0u)
    {
        return;
    }

    if ((m_write_buffer == SPECTRUM_INVALID_BUFFER) &&
        (start_free_write_buffer() == 0u))
    {
        g_fft_dropped_samples++;
        return;
    }

    buffer = m_write_buffer;
    index = m_write_index;
    for (axis = 0u; axis < SPECTRUM_AXIS_COUNT; axis++)
    {
        m_sample_buffer[buffer][axis][index] = sample[axis];
    }

    index++;
    if (index >= SPECTRUM_FFT_SIZE)
    {
        m_buffer_state[buffer] = SPECTRUM_BUFFER_READY;
        m_write_buffer = SPECTRUM_INVALID_BUFFER;
        m_write_index = 0u;
    }
    else
    {
        m_write_index = index;
    }
}

void spectrum_process_if_ready(uint8_t motion_active)
{
    uint8_t axis;
    uint8_t buffer = claim_ready_buffer();
    uint16_t bin;
    uint16_t axis_peak_bin;
    uint16_t main_peak_bin;
    float frequency;
    float peak_power;
    float peak_ratio;
    float dominant_power = 0.0f;

    if (buffer == SPECTRUM_INVALID_BUFFER)
    {
        return;
    }

    if (motion_active == 0u)
    {
        clear_public_results();
        g_fft_sequence++;
        release_processed_buffer(buffer);
        return;
    }

    for (bin = 0u; bin <= SPECTRUM_NYQUIST_BIN; bin++)
    {
        m_sum_power[bin] = 0.0f;
    }

    for (axis = 0u; axis < SPECTRUM_AXIS_COUNT; axis++)
    {
        calculate_axis_power(buffer, axis);
        analyze_power(m_axis_power[axis],
                      &frequency,
                      &peak_power,
                      &peak_ratio,
                      &axis_peak_bin);
        g_fft_frequency_hz[axis] = frequency;
        g_fft_peak_power[axis] = peak_power;
        g_fft_peak_ratio[axis] = peak_ratio;
        g_fft_axis_valid[axis] =
            ((frequency >= SPECTRUM_MIN_FREQUENCY_HZ) &&
             (frequency <= SPECTRUM_MAX_FREQUENCY_HZ) &&
             (peak_ratio >= SPECTRUM_MIN_PEAK_RATIO)) ? 1u : 0u;

        for (bin = SPECTRUM_MIN_BIN; bin <= SPECTRUM_MAX_BIN; bin++)
        {
            m_sum_power[bin] += m_axis_power[axis][bin];
        }
    }

    analyze_power(m_sum_power,
                  &frequency,
                  &peak_power,
                  &peak_ratio,
                  &main_peak_bin);
    g_fft_main_frequency_hz = frequency;
    g_fft_main_peak_power = peak_power;
    g_fft_main_peak_ratio = peak_ratio;

    g_fft_dominant_axis = 0u;
    if (main_peak_bin != 0u)
    {
        for (axis = 0u; axis < SPECTRUM_AXIS_COUNT; axis++)
        {
            if (m_axis_power[axis][main_peak_bin] > dominant_power)
            {
                dominant_power = m_axis_power[axis][main_peak_bin];
                g_fft_dominant_axis = axis;
            }
        }
    }

    g_fft_valid = ((g_fft_main_frequency_hz >= SPECTRUM_MIN_FREQUENCY_HZ) &&
                   (g_fft_main_frequency_hz <= SPECTRUM_MAX_FREQUENCY_HZ) &&
                   (g_fft_main_peak_ratio >= SPECTRUM_MIN_PEAK_RATIO)) ? 1u : 0u;
    g_fft_sequence++;
    release_processed_buffer(buffer);
}
