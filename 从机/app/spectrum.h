#ifndef SPECTRUM_H
#define SPECTRUM_H

#include <stdint.h>

#define SPECTRUM_FFT_SIZE             256u
#define SPECTRUM_MIN_FREQUENCY_HZ     0.8f
#define SPECTRUM_MAX_FREQUENCY_HZ     40.0f
#define SPECTRUM_MIN_PEAK_RATIO       6.0f

/* Keil Watch outputs. Frequencies are in Hz; power is an FFT-relative value. */
extern volatile float g_fft_frequency_hz[3];
extern volatile float g_fft_peak_power[3];
extern volatile float g_fft_peak_ratio[3];
extern volatile float g_fft_main_frequency_hz;
extern volatile float g_fft_main_peak_power;
extern volatile float g_fft_main_peak_ratio;
extern volatile uint8_t g_fft_dominant_axis;
extern volatile uint8_t g_fft_valid;
extern volatile uint8_t g_fft_axis_valid[3];
extern volatile uint8_t g_fft_initialized;
extern volatile int32_t g_fft_init_status;
extern volatile uint32_t g_fft_sequence;
extern volatile uint32_t g_fft_dropped_samples;

void spectrum_init(void);
void spectrum_invalidate(void);
void spectrum_feed_sample(const int16_t sample[3]);
void spectrum_process_if_ready(uint8_t motion_active);

#endif
