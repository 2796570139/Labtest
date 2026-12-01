#include "test_mpu6050.h"
#include "mpu6050.h"
#include "ahrs.h"
#include "stm32f1xx_hal.h"
#include <stdio.h>
#include <string.h>

#define MPU_TEST_READ_INTERVAL_MS  10U
#define MPU_TEST_PRINT_INTERVAL_MS 100U

MPU6050TestData_t mpu6050_test_data;
static uint32_t last_read_tick;
static uint32_t last_print_tick;
static uint32_t last_sample_tick;

bool Test_MPU6050_Init(void)
{
    memset(&mpu6050_test_data, 0, sizeof(mpu6050_test_data));
    ahrs_init();
    ahrs_get(mpu6050_test_data.quat);
    mpu6050_test_data.initialized = MPU6050_Init(ACCEL_FS_4G, GYRO_FS_500DPS, DLPF_CFG_260HZ);
    last_read_tick = HAL_GetTick();
    last_print_tick = last_read_tick;
    last_sample_tick = last_read_tick;
    printf("MPU6050 test: %s\r\n", mpu6050_test_data.initialized ? "ready" : "initialization failed");
    if (mpu6050_test_data.initialized)
        printf("ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_C,qw,qx,qy,qz,quat_valid\r\n");
    return mpu6050_test_data.initialized;
}

void Test_MPU6050_Update(void)
{
    if (!mpu6050_test_data.initialized) return;
    uint32_t now = HAL_GetTick();
    if (now - last_read_tick >= MPU_TEST_READ_INTERVAL_MS) {
        last_read_tick = now;
        mpu6050_test_data.sample_valid = MPU6050_Read_And_Process();
        uint32_t sample_tick = HAL_GetTick();
        float dt = (float)(sample_tick - last_sample_tick) * 0.001f;
        /* A failed read consumes this interval too: do not integrate the next
         * sample's angular rate over a gap for which there was no sensor data. */
        last_sample_tick = sample_tick;
        if (mpu6050_test_data.sample_valid) {
            MPU6050_Get_Physical_Data(&mpu6050_test_data.accel_g[0],
                                      &mpu6050_test_data.accel_g[1],
                                      &mpu6050_test_data.accel_g[2],
                                      &mpu6050_test_data.gyro_dps[0],
                                      &mpu6050_test_data.gyro_dps[1],
                                      &mpu6050_test_data.gyro_dps[2]);
            mpu6050_test_data.temperature_c = MPU6050_Get_Temperature();
            mpu6050_test_data.quat_valid = ahrs_update(
                mpu6050_test_data.accel_g[0], mpu6050_test_data.accel_g[1], mpu6050_test_data.accel_g[2],
                mpu6050_test_data.gyro_dps[0], mpu6050_test_data.gyro_dps[1], mpu6050_test_data.gyro_dps[2], dt);
            ahrs_get(mpu6050_test_data.quat);
        } else {
            mpu6050_test_data.read_failures++;
            mpu6050_test_data.quat_valid = false;
            memset(mpu6050_test_data.accel_g, 0, sizeof(mpu6050_test_data.accel_g));
            memset(mpu6050_test_data.gyro_dps, 0, sizeof(mpu6050_test_data.gyro_dps));
            mpu6050_test_data.temperature_c = 0.0f;
        }
    }
    if (now - last_print_tick >= MPU_TEST_PRINT_INTERVAL_MS) {
        last_print_tick = now;
        if (mpu6050_test_data.sample_valid) {
            printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.6f,%.6f,%.6f,%.6f,%u\r\n",
                   (double)mpu6050_test_data.accel_g[0], (double)mpu6050_test_data.accel_g[1],
                   (double)mpu6050_test_data.accel_g[2], (double)mpu6050_test_data.gyro_dps[0],
                   (double)mpu6050_test_data.gyro_dps[1], (double)mpu6050_test_data.gyro_dps[2],
                   (double)mpu6050_test_data.temperature_c,
                   (double)mpu6050_test_data.quat[0], (double)mpu6050_test_data.quat[1],
                   (double)mpu6050_test_data.quat[2], (double)mpu6050_test_data.quat[3],
                   (unsigned int)mpu6050_test_data.quat_valid);
        } else {
            printf("MPU6050 read failed; read_errors=%lu\r\n",
                   (unsigned long)mpu6050_test_data.read_failures);
        }
    }
}

void Test_MPU6050_Stop(void)
{
    mpu6050_test_data.initialized = false;
    mpu6050_test_data.sample_valid = false;
    mpu6050_test_data.quat_valid = false;
}
