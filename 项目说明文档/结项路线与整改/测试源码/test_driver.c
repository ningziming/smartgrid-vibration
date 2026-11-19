#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "nrf_drv_twi.h"
#include "mpu6050.h"
#include "nrf_drv_timer.h"
#include "nrf_soc.h"

static handler_t callback;
static uint8_t registers[256];
enum bus_mode { IMMEDIATE, MISSING_IRQ, NACK, DELAYED_IRQ, INIT_ERROR, START_ERROR,
                LATE_IRQ, DONE_AT_DEADLINE };
static enum bus_mode mode;
static int disabled, calls, waits, corrupt_reg = -1;
static bool deadline_running;
static timer_handler_t deadline_callback;
static nrf_drv_twi_evt_t done = {NRF_DRV_TWI_EVT_DONE};
static bool fail_deadline_init;

uint32_t nrf_drv_timer_init(const nrf_drv_timer_t *t, const nrf_drv_timer_config_t *cfg,
                            timer_handler_t handler)
{
    assert(*t == 1 && cfg->frequency == NRF_TIMER_FREQ_125kHz);
    deadline_callback = handler;
    return fail_deadline_init ? 1u : 0u;
}
void nrf_drv_timer_clear(const nrf_drv_timer_t *t) { (void)t; assert(!deadline_running); }
uint32_t nrf_drv_timer_ms_to_ticks(const nrf_drv_timer_t *t, uint32_t ms)
{
    (void)t;
    return ms * 125u;
}
void nrf_drv_timer_extended_compare(const nrf_drv_timer_t *t, int channel, uint32_t ticks,
                                    int shortcut, bool irq)
{
    (void)t;
    assert(channel == 0 && shortcut == NRF_TIMER_SHORT_COMPARE0_STOP_MASK && irq && ticks == 1250u);
}
void nrf_drv_timer_enable(const nrf_drv_timer_t *t) { (void)t; deadline_running = true; }
void nrf_drv_timer_disable(const nrf_drv_timer_t *t) { (void)t; deadline_running = false; }

uint32_t sd_app_evt_wait(void)
{
    assert(deadline_running && ++waits < 4);
    if (waits == 1) return 0; /* Unrelated radio interrupt. */
    if (mode == DELAYED_IRQ || mode == DONE_AT_DEADLINE) callback(&done, NULL);
    if (mode != DELAYED_IRQ) deadline_callback(0, NULL);
    if (mode == LATE_IRQ) callback(&done, NULL);
    return 0;
}
ret_code_t nrf_drv_twi_init(const nrf_drv_twi_t*p,const nrf_drv_twi_config_t*c,handler_t h,void*x)
{ (void)p;(void)c;(void)x; callback=h; return mode==INIT_ERROR ? 1:0; }
void nrf_drv_twi_enable(const nrf_drv_twi_t*p){(void)p;}
void nrf_drv_twi_disable(const nrf_drv_twi_t*p){(void)p;disabled++;}
void nrf_drv_twi_uninit(const nrf_drv_twi_t*p){(void)p;}
static ret_code_t finish(void)
{
    nrf_drv_twi_evt_t event = {mode == NACK ? 1 : NRF_DRV_TWI_EVT_DONE};
    calls++;
    if (mode == START_ERROR) return 1;
    if (mode == IMMEDIATE || mode == NACK) callback(&event, NULL);
    return 0;
}
ret_code_t nrf_drv_twi_tx(const nrf_drv_twi_t *t, uint8_t addr, const uint8_t *b, uint8_t n, bool hold)
{
    (void)t;
    assert(addr == MPU6050_ADDRESS && n == 2 && !hold);
    registers[b[0]] = b[1];
    return finish();
}
ret_code_t nrf_drv_twi_xfer(const nrf_drv_twi_t *t, const nrf_drv_twi_xfer_desc_t *x, uint32_t flags)
{
    (void)t;
    assert(x->address == MPU6050_ADDRESS && x->tx_len == 1 && flags == 0);
    memcpy(x->rx, registers + x->tx[0], x->rx_len);
    if (x->tx[0] == corrupt_reg) x->rx[0] ^= 1;
    return finish();
}
int main(void)
{
    int16_t a[3],g[3];int before;
    registers[ADDRESS_WHO_AM_I]=0x68;
    fail_deadline_init = true;
    assert(!mpu6050_init() && g_mpu_error == MPU_ERROR_BUS_INIT && !deadline_running);
    fail_deadline_init = false;
    puts("PASS deadline_initialization_failure_is_recoverable");
    assert(mpu6050_init() && waits == 0);
    assert(registers[MPU_SAMPLE_RATE_REG]==9 && registers[MPU_GYRO_CFG_REG]==8 && registers[MPU_ACCEL_CFG_REG]==8);
    puts("PASS init_all_configuration_read_back");
    corrupt_reg=MPU_CFG_REG;assert(!mpu6050_init() && g_mpu_error==MPU_ERROR_CONFIG);
    assert(g_mpu_failed_register==MPU_CFG_REG && !mpu6050_register_write(MPU_CFG_REG, 3));
    corrupt_reg=-1;
    puts("PASS mismatched_configuration_rejected");
    mode=NACK;assert(!mpu6050_init() && g_mpu_error==MPU_ERROR_TRANSFER);
    puts("PASS nack_returns_without_hang");
    mode=IMMEDIATE;assert(mpu6050_init());
    mode=DELAYED_IRQ;before=calls;waits=0;
    assert(MPU6050_ReadMotion6(a,g) && waits==2 && calls==before+1 && !deadline_running);
    puts("PASS sleep_across_radio_irq_and_read_six_axes_in_one_transfer");
    mode=MISSING_IRQ;before=disabled;waits=0;
    assert(!MPU6050_ReadMotion6(a,g) && g_mpu_error==MPU_ERROR_TIMEOUT && disabled>before);
    assert(waits==2 && !deadline_running);
    puts("PASS missing_irq_times_out_without_sampling_clock_and_stops_dma");
    mode=IMMEDIATE;assert(mpu6050_init());mode=LATE_IRQ;waits=0;
    assert(!MPU6050_ReadMotion6(a,g) && g_mpu_error==MPU_ERROR_TIMEOUT && !deadline_running);
    puts("PASS completion_after_deadline_does_not_publish");
    mode=IMMEDIATE;assert(mpu6050_init());mode=DONE_AT_DEADLINE;waits=0;
    assert(MPU6050_ReadMotion6(a,g) && !deadline_running);
    puts("PASS completed_transfer_survives_late_timer_irq");
    mode=START_ERROR;assert(!MPU6050_ReadMotion6(a,g) && !deadline_running);
    puts("PASS immediate_transfer_error_aborts");
    mode=INIT_ERROR;assert(!mpu6050_init() && g_mpu_error==MPU_ERROR_BUS_INIT);
    puts("PASS driver_init_failure_is_not_fatal");
    mode=IMMEDIATE;registers[ADDRESS_WHO_AM_I]=0;assert(!mpu6050_init() && g_mpu_error==MPU_ERROR_ID);
    registers[ADDRESS_WHO_AM_I]=0x68;assert(mpu6050_init());
    registers[MPU6050_ACC_OUT]=0x80;registers[MPU6050_ACC_OUT+1]=0;
    registers[MPU6050_ACC_OUT+8]=0x40;assert(MPU6050_ReadMotion6(a,g));
    assert(a[0]==-32768 && g[0]==16384 && g_mpu_error==0);
    puts("PASS recovery_and_signed_six_axis_burst");
    return 0;
}
