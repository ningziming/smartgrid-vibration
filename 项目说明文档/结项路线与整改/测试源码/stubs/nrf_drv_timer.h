#ifndef MOCK_DEADLINE_TIMER_H
#define MOCK_DEADLINE_TIMER_H
#include <stdbool.h>
#include <stdint.h>
typedef int nrf_drv_timer_t;
typedef int nrf_timer_event_t;
typedef struct { int frequency; } nrf_drv_timer_config_t;
typedef void (*timer_handler_t)(nrf_timer_event_t, void *);
#define NRF_DRV_TIMER_INSTANCE(id) (id)
#define NRF_DRV_TIMER_DEFAULT_CONFIG {0}
#define NRF_TIMER_FREQ_125kHz 125000u
#define NRF_TIMER_CC_CHANNEL0 0
#define NRF_TIMER_SHORT_COMPARE0_STOP_MASK 1
uint32_t nrf_drv_timer_init(const nrf_drv_timer_t *, const nrf_drv_timer_config_t *, timer_handler_t);
void nrf_drv_timer_clear(const nrf_drv_timer_t *);
uint32_t nrf_drv_timer_ms_to_ticks(const nrf_drv_timer_t *, uint32_t);
void nrf_drv_timer_extended_compare(const nrf_drv_timer_t *, int, uint32_t, int, bool);
void nrf_drv_timer_enable(const nrf_drv_timer_t *);
void nrf_drv_timer_disable(const nrf_drv_timer_t *);
#endif
