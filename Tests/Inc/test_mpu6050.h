#ifndef TEST_MPU6050_H
#define TEST_MPU6050_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool initialized;
    bool sample_valid;
    uint32_t read_failures;
    float accel_g[3];
    float gyro_dps[3];
    float temperature_c;
    bool quat_valid;
    float quat[4]; /* Normalized [w, x, y, z], body to reference. */
} MPU6050TestData_t;

extern MPU6050TestData_t mpu6050_test_data;

/* Call after MX_I2C2_Init and MX_USART3_UART_Init. No motor dependency. */
bool Test_MPU6050_Init(void);
/* Poll at about 10 ms intervals and print at about 100 ms intervals.
 * Call frequently from the main loop. Includes six-axis quaternion fusion. */
void Test_MPU6050_Update(void);
/* Stops polling; it does not put the sensor into sleep mode. */
void Test_MPU6050_Stop(void);

#endif
