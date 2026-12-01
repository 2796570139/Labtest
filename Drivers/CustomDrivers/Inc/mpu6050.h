#ifndef CUSTOMDRIVERS_INC_MPU6050_H_
#define CUSTOMDRIVERS_INC_MPU6050_H_

#include <stdbool.h>
#include <stdint.h>

#define XAXIS 0
#define YAXIS 1
#define ZAXIS 2
#define ROLL  0
#define PITCH 1
#define YAW   2

/* AD0 grounded; HAL expects the 7-bit address shifted left by one. */
#define MPU6050_I2C_ADDR (0x68U << 1)
#define MPU_WHO_AM_I_VAL 0x68U
#define REG_WHO_AM_I     0x75U
#define REG_SMPLRT_DIV   0x19U
#define REG_CONFIG       0x1AU
#define REG_GYRO_CONFIG  0x1BU
#define REG_ACCEL_CONFIG 0x1CU
#define REG_PWR_MGMT_1   0x6BU
#define REG_PWR_MGMT_2   0x6CU
#define REG_ACCEL_XOUT_H 0x3BU
#define REG_TEMP_OUT_H   0x41U
#define REG_GYRO_XOUT_H  0x43U
#define MPU_DATA_LENGTH  14U
#define PWR1_WAKEUP_Z_GYRO 0x03U
/* Names assume a 1 kHz internal rate; actual rate also depends on DLPF. */
#define SMPLRT_DIV_100HZ 9U
#define SMPLRT_DIV_200HZ 4U
#define SMPLRT_DIV_500HZ 1U
#define DLPF_CFG_260HZ  0x00U
#define DLPF_CFG_184HZ  0x01U
#define DLPF_CFG_98HZ   0x02U
#define DLPF_CFG_42HZ   0x03U
#define DLPF_CFG_20HZ   0x04U
#define DLPF_CFG_10HZ   0x05U
#define DLPF_CFG_5HZ    0x06U
#define DLPF_CFG_BYPASS 0x07U
#define GYRO_FS_250DPS  0x00U
#define GYRO_FS_500DPS  0x08U
#define GYRO_FS_1000DPS 0x10U
#define GYRO_FS_2000DPS 0x18U
#define ACCEL_FS_2G     0x00U
#define ACCEL_FS_4G     0x08U
#define ACCEL_FS_8G     0x10U
#define ACCEL_FS_16G    0x18U
#define GYRO_SENS_250  131.0f
#define GYRO_SENS_500  65.5f
#define GYRO_SENS_1000 32.8f
#define GYRO_SENS_2000 16.4f
#define ACCEL_SENS_2G  16384.0f
#define ACCEL_SENS_4G  8192.0f
#define ACCEL_SENS_8G  4096.0f
#define ACCEL_SENS_16G 2048.0f
#define TEMP_SENS        340.0f
#define TEMP_ROOM_OFFSET 36.53f

typedef union {
    int16_t value;
    uint8_t bytes[2];
} Int16_Converter_t;

/* Original mounting: [X, Z, -Y]. No bias correction. */
extern Int16_Converter_t rawAccel[3];
extern Int16_Converter_t rawGyro[3];
extern Int16_Converter_t rawMPU6050Temperature;
extern int16_t orientationMatrix[9];

bool MPU6050_Init(uint8_t accel_fs, uint8_t gyro_fs, uint8_t dlpf);
/* False on I2C error; clears data instead of reusing the previous sample. */
bool MPU6050_Read_And_Process(void);
/* Converts the latest sample to g and degrees/second; does not read I2C. */
void MPU6050_Get_Physical_Data(float *ax, float *ay, float *az,
                               float *gx, float *gy, float *gz);
float MPU6050_Get_Temperature(void);
void MPU6050_Send_VOFA_Plus_Float(float ax, float ay, float az,
                                 float gx, float gy, float gz, float temp);
void matrixMultiply(uint8_t aRows, uint8_t aCols_bRows, uint8_t bCols,
                    int16_t matrixC[], int16_t matrixA[], int16_t matrixB[]);

#endif
