/****************************************Copyright (c)************************************************
**                                      [艾克姆科技]
**                                        IIKMSIK 
**                            官方店铺：https://acmemcu.taobao.com
**                            官方论坛：http://www.e930bbs.com
**                                   
**--------------File Info-----------------------------------------------------------------------------
** File name:			     main.c
** Last modified Date: 2019-12-25         
** Last Version:		   
** Descriptions:		   使用的SDK版本-SDK_16.0
**						
**----------------------------------------------------------------------------------------------------
** Created by:			
** Created date:		2019-4-3
** Version:			    1.0
** Descriptions:		mpu6050驱动程序
**---------------------------------------------------------------------------------------------------*/
/* MPU6050 driver adapted from the project's IIKMSIK TWI driver.
 * Transfers are synchronous to the caller, but only called from main context.
 */
#include <stdbool.h>
#include <stdint.h>
#include "nrf_drv_twi.h"
#include "nrf_delay.h"
#include "app_timer.h"
#include "mpu6050.h"

#define TRANSFER_TIMEOUT_TICKS APP_TIMER_TICKS(10)
#define TRANSFER_POLL_LIMIT 2000u
static const nrf_drv_twi_t m_twi = NRF_DRV_TWI_INSTANCE(0);
static volatile bool m_xfer_done;
static volatile bool m_xfer_success;
static bool m_initialized;
volatile uint32_t g_mpu_timeout_count;
volatile uint8_t g_mpu_error;
volatile uint8_t g_mpu_failed_register;

static void twi_handler(nrf_drv_twi_evt_t const * event, void * context)
{
    (void)context;
    m_xfer_success = event->type == NRF_DRV_TWI_EVT_DONE;
    m_xfer_done = true;
}

static void bus_abort(void)
{
    if (m_initialized)
    {
        /* Disable EasyDMA before any stack-backed transfer buffer expires. */
        nrf_drv_twi_disable(&m_twi);
        nrf_drv_twi_uninit(&m_twi);
        m_initialized = false;
    }
}

void twi_master_init(void)
{
    const nrf_drv_twi_config_t config = {
        .scl = TWI_SCL_M, .sda = TWI_SDA_M,
        .frequency = NRF_DRV_TWI_FREQ_100K,
        .interrupt_priority = APP_IRQ_PRIORITY_HIGH,
        .clear_bus_init = false
    };
    if (m_initialized) return;
    if (nrf_drv_twi_init(&m_twi, &config, twi_handler, NULL) != NRF_SUCCESS)
    {
        g_mpu_error = MPU_ERROR_BUS_INIT;
        return;
    }
    m_initialized = true;
    nrf_drv_twi_enable(&m_twi);
}

static bool transfer_wait(ret_code_t result)
{
    uint32_t start = app_timer_cnt_get();
    uint32_t polls = 0u;
    if (result != NRF_SUCCESS)
    {
        g_mpu_error = MPU_ERROR_TRANSFER;
        bus_abort();
        return false;
    }
    while (!m_xfer_done)
    {
        if (app_timer_cnt_diff_compute(app_timer_cnt_get(), start) >= TRANSFER_TIMEOUT_TICKS ||
            ++polls >= TRANSFER_POLL_LIMIT)
        {
            g_mpu_timeout_count++;
            g_mpu_error = MPU_ERROR_TIMEOUT;
            bus_abort();
            return false;
        }
        nrf_delay_us(5);
    }
    if (!m_xfer_success)
    {
        g_mpu_error = MPU_ERROR_TRANSFER;
        bus_abort();
        return false;
    }
    return true;
}

bool mpu6050_register_write(uint8_t reg, uint8_t value)
{
    uint8_t bytes[2] = {reg, value};
    if (!m_initialized) return false;
    g_mpu_failed_register = reg;
    m_xfer_done = m_xfer_success = false;
    return transfer_wait(nrf_drv_twi_tx(&m_twi, MPU6050_ADDRESS, bytes, 2, false));
}

bool mpu6050_register_read(uint8_t reg, uint8_t * destination, uint8_t length)
{
    if (!m_initialized || !destination || !length) return false;
    g_mpu_failed_register = reg;
    m_xfer_done = m_xfer_success = false;
    if (!transfer_wait(nrf_drv_twi_tx(&m_twi, MPU6050_ADDRESS, &reg, 1, true))) return false;
    m_xfer_done = m_xfer_success = false;
    return transfer_wait(nrf_drv_twi_rx(&m_twi, MPU6050_ADDRESS, destination, length));
}

bool mpu6050_verify_product_id(void)
{
    uint8_t id;
    if (!mpu6050_register_read(ADDRESS_WHO_AM_I, &id, 1)) return false;
    if (id != MPU6050_WHO_AM_I)
    {
        g_mpu_error = MPU_ERROR_ID;
        return false;
    }
    return true;
}

bool mpu6050_init(void)
{
    static const uint8_t settings[][2] = {
        {MPU_PWR_MGMT1_REG, 0x01}, {MPU_PWR_MGMT2_REG, 0x00},
        {MPU_SAMPLE_RATE_REG, 0x09}, {MPU_CFG_REG, 0x03},
        {MPU_INT_EN_REG, 0x00}, {MPU_GYRO_CFG_REG, 0x08},
        {MPU_ACCEL_CFG_REG, 0x08} /* +/-4 g, 8192 LSB/g */
    };
    uint8_t index, actual;
    bus_abort();
    twi_master_init();
    if (!m_initialized || !mpu6050_verify_product_id()) return false;
    for (index = 0; index < sizeof(settings) / sizeof(settings[0]); index++)
    {
        if (!mpu6050_register_write(settings[index][0], settings[index][1]) ||
            !mpu6050_register_read(settings[index][0], &actual, 1)) return false;
        if (actual != settings[index][1])
        {
            g_mpu_error = MPU_ERROR_CONFIG;
            return false;
        }
    }
    g_mpu_error = MPU_ERROR_NONE;
    g_mpu_failed_register = 0;
    return true;
}

static int16_t signed_be(const uint8_t * bytes)
{
    return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

bool MPU6050_ReadMotion6(int16_t accel[3], int16_t gyro[3])
{
    uint8_t bytes[14], axis;
    if (!mpu6050_register_read(MPU6050_ACC_OUT, bytes, sizeof(bytes))) return false;
    for (axis = 0; axis < 3; axis++)
    {
        accel[axis] = signed_be(&bytes[axis * 2]);
        gyro[axis] = signed_be(&bytes[8 + axis * 2]);
    }
    g_mpu_error = MPU_ERROR_NONE;
    return true;
}

static bool read_three(uint8_t reg, int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t bytes[6];
    if (!mpu6050_register_read(reg, bytes, sizeof(bytes))) return false;
    *x = signed_be(bytes); *y = signed_be(bytes + 2); *z = signed_be(bytes + 4);
    return true;
}
bool MPU6050_ReadAcc(int16_t *x, int16_t *y, int16_t *z)
{
    return read_three(MPU6050_ACC_OUT, x, y, z);
}
bool MPU6050_ReadGyro(int16_t *x, int16_t *y, int16_t *z)
{
    return read_three(MPU6050_GYRO_OUT, x, y, z);
}





