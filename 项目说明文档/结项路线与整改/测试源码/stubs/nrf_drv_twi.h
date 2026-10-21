#ifndef MOCK_TWI_H
#define MOCK_TWI_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef uint32_t ret_code_t;
typedef int nrf_drv_twi_t;
typedef struct {int type;} nrf_drv_twi_evt_t;
typedef struct {int scl,sda,frequency,interrupt_priority;bool clear_bus_init;} nrf_drv_twi_config_t;
typedef void (*handler_t)(nrf_drv_twi_evt_t const *, void *);
#define NRF_DRV_TWI_INSTANCE(x) (x)
#define NRF_DRV_TWI_FREQ_100K 100000
#define APP_IRQ_PRIORITY_HIGH 2
#define NRF_DRV_TWI_EVT_DONE 0
#define NRF_SUCCESS 0
ret_code_t nrf_drv_twi_init(const nrf_drv_twi_t*,const nrf_drv_twi_config_t*,handler_t,void*);
void nrf_drv_twi_enable(const nrf_drv_twi_t*);
void nrf_drv_twi_disable(const nrf_drv_twi_t*);
void nrf_drv_twi_uninit(const nrf_drv_twi_t*);
ret_code_t nrf_drv_twi_tx(const nrf_drv_twi_t*,uint8_t,const uint8_t*,uint8_t,bool);
ret_code_t nrf_drv_twi_rx(const nrf_drv_twi_t*,uint8_t,uint8_t*,uint8_t);
#endif
