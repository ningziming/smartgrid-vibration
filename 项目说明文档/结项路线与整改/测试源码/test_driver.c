#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "nrf_drv_twi.h"
#include "mpu6050.h"

static handler_t callback;
static uint8_t registers[256], selected;
static int mode, disabled, calls, delay_count, corrupt_reg = -1;
static uint32_t clock_us;
ret_code_t nrf_drv_twi_init(const nrf_drv_twi_t*p,const nrf_drv_twi_config_t*c,handler_t h,void*x)
{ (void)p;(void)c;(void)x; callback=h; return mode==4 ? 1:0; }
void nrf_drv_twi_enable(const nrf_drv_twi_t*p){(void)p;}
void nrf_drv_twi_disable(const nrf_drv_twi_t*p){(void)p;disabled++;}
void nrf_drv_twi_uninit(const nrf_drv_twi_t*p){(void)p;}
void nrf_delay_us(uint32_t us){delay_count++;if(mode!=3)clock_us+=us;}
uint32_t app_timer_cnt_get(void){return clock_us & 0xFFFFFF;}
uint32_t app_timer_cnt_diff_compute(uint32_t now,uint32_t start){return (now-start)&0xFFFFFF;}
static ret_code_t finish(void)
{
    nrf_drv_twi_evt_t event={mode==2?1:0};calls++;
    if(mode==5)return 1;
    if(mode!=1 && mode!=3)callback(&event,NULL);
    return 0;
}
ret_code_t nrf_drv_twi_tx(const nrf_drv_twi_t*p,uint8_t a,const uint8_t*b,uint8_t n,bool hold)
{
    (void)p;(void)a;(void)hold;selected=b[0];
    if(n==2)registers[selected]=b[1];
    return finish();
}
ret_code_t nrf_drv_twi_rx(const nrf_drv_twi_t*p,uint8_t a,uint8_t*b,uint8_t n)
{
    uint8_t i;(void)p;(void)a;
    for(i=0;i<n;i++)b[i]=registers[selected+i];
    if(selected==corrupt_reg)b[0]^=1;
    return finish();
}
int main(void)
{
    int16_t a[3],g[3];int before;
    registers[ADDRESS_WHO_AM_I]=0x68;
    assert(mpu6050_init());
    assert(registers[MPU_SAMPLE_RATE_REG]==9 && registers[MPU_GYRO_CFG_REG]==8 && registers[MPU_ACCEL_CFG_REG]==8);
    puts("PASS init_all_configuration_read_back");
    corrupt_reg=MPU_CFG_REG;assert(!mpu6050_init() && g_mpu_error==MPU_ERROR_CONFIG);
    assert(g_mpu_failed_register==MPU_CFG_REG);corrupt_reg=-1;
    puts("PASS mismatched_configuration_rejected");
    mode=2;assert(!mpu6050_init() && g_mpu_error==MPU_ERROR_TRANSFER);
    puts("PASS nack_returns_without_hang");
    mode=0;assert(mpu6050_init());mode=1;before=disabled;clock_us=0xFFFFF0;
    assert(!MPU6050_ReadMotion6(a,g) && g_mpu_error==MPU_ERROR_TIMEOUT && disabled>before);
    puts("PASS timeout_handles_clock_wrap_and_stops_dma");
    mode=0;assert(mpu6050_init());mode=3;delay_count=0;
    assert(!MPU6050_ReadMotion6(a,g) && delay_count<2001);
    puts("PASS stalled_clock_poll_budget_is_finite");
    mode=0;assert(mpu6050_init());mode=5;assert(!MPU6050_ReadMotion6(a,g));
    puts("PASS immediate_transfer_error_aborts");
    mode=4;assert(!mpu6050_init() && g_mpu_error==MPU_ERROR_BUS_INIT);
    puts("PASS driver_init_failure_is_not_fatal");
    mode=0;registers[ADDRESS_WHO_AM_I]=0;assert(!mpu6050_init() && g_mpu_error==MPU_ERROR_ID);
    registers[ADDRESS_WHO_AM_I]=0x68;assert(mpu6050_init());
    registers[MPU6050_ACC_OUT]=0x80;registers[MPU6050_ACC_OUT+1]=0;
    registers[MPU6050_ACC_OUT+8]=0x40;assert(MPU6050_ReadMotion6(a,g));
    assert(a[0]==-32768 && g[0]==16384 && g_mpu_error==0);
    puts("PASS recovery_and_signed_six_axis_burst");
    return 0;
}
