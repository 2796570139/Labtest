/* Migrated MPU6050 hardware driver; independent of PID, AHRS and EEPROM. */
#include "mpu6050.h"
#include "i2c.h"
#include <stdio.h>
#include <string.h>

Int16_Converter_t rawAccel[3];
Int16_Converter_t rawGyro[3];
Int16_Converter_t rawMPU6050Temperature;
/* Original orientIMU() selected case 10. Initialize before the first read. */
int16_t orientationMatrix[9] = {1, 0, 0, 0, 0, 1, 0, -1, 0};
static float g_accel_sens = ACCEL_SENS_2G;
static float g_gyro_sens = GYRO_SENS_250;

void matrixMultiply(uint8_t aRows, uint8_t aCols_bRows, uint8_t bCols,
                    int16_t matrixC[], int16_t matrixA[], int16_t matrixB[])
{
    for (uint8_t i = 0; i < aRows; ++i) {
        for (uint8_t j = 0; j < bCols; ++j) {
            int32_t sum = 0;
            for (uint8_t k = 0; k < aCols_bRows; ++k)
                sum += (int32_t)matrixA[i * aCols_bRows + k] * matrixB[k * bCols + j];
            /* Avoid sign wrap when negating the most negative sensor count. */
            if (sum > INT16_MAX) sum = INT16_MAX;
            if (sum < INT16_MIN) sum = INT16_MIN;
            matrixC[i * bCols + j] = (int16_t)sum;
        }
    }
}

static HAL_StatusTypeDef MPU_Write_Reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c2, MPU6050_I2C_ADDR, reg,
                            I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
}

static HAL_StatusTypeDef MPU_Read_Reg(uint8_t reg, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Mem_Read(&hi2c2, MPU6050_I2C_ADDR, reg,
                           I2C_MEMADD_SIZE_8BIT, data, length, 100);
}

bool MPU6050_Init(uint8_t accel_fs, uint8_t gyro_fs, uint8_t dlpf)
{
    uint8_t id = 0;
    HAL_StatusTypeDef status = HAL_ERROR;
    HAL_Delay(200);
    for (uint8_t retry = 0; retry < 3; ++retry) {
        status = MPU_Read_Reg(REG_WHO_AM_I, &id, 1);
        if (status == HAL_OK && id == MPU_WHO_AM_I_VAL) break;
        HAL_Delay(50);
    }
    if (status != HAL_OK || id != MPU_WHO_AM_I_VAL) {
        printf("MPU6050 init failed: HAL status=%d, WHO_AM_I=0x%02X\r\n",
               (int)status, (unsigned int)id);
        return false;
    }
    if (MPU_Write_Reg(REG_PWR_MGMT_1, PWR1_WAKEUP_Z_GYRO) != HAL_OK) return false;
    HAL_Delay(10);
    if (MPU_Write_Reg(REG_SMPLRT_DIV, SMPLRT_DIV_100HZ) != HAL_OK) return false;
    if (MPU_Write_Reg(REG_CONFIG, dlpf) != HAL_OK) return false;
    if (MPU_Write_Reg(REG_GYRO_CONFIG, gyro_fs) != HAL_OK) return false;
    if (MPU_Write_Reg(REG_ACCEL_CONFIG, accel_fs) != HAL_OK) return false;
    switch (accel_fs & 0x18U) {
        case ACCEL_FS_4G:  g_accel_sens = ACCEL_SENS_4G;  break;
        case ACCEL_FS_8G:  g_accel_sens = ACCEL_SENS_8G;  break;
        case ACCEL_FS_16G: g_accel_sens = ACCEL_SENS_16G; break;
        default:          g_accel_sens = ACCEL_SENS_2G;  break;
    }
    switch (gyro_fs & 0x18U) {
        case GYRO_FS_500DPS:  g_gyro_sens = GYRO_SENS_500;  break;
        case GYRO_FS_1000DPS: g_gyro_sens = GYRO_SENS_1000; break;
        case GYRO_FS_2000DPS: g_gyro_sens = GYRO_SENS_2000; break;
        default:             g_gyro_sens = GYRO_SENS_250;  break;
    }
    return true;
}

bool MPU6050_Read_And_Process(void)
{
    uint8_t buffer[MPU_DATA_LENGTH];
    int16_t straightAccel[3], straightGyro[3];
    int16_t rotatedAccel[3], rotatedGyro[3];
    if (MPU_Read_Reg(REG_ACCEL_XOUT_H, buffer, sizeof(buffer)) != HAL_OK) {
        memset(rawAccel, 0, sizeof(rawAccel));
        memset(rawGyro, 0, sizeof(rawGyro));
        rawMPU6050Temperature.value = 0;
        return false;
    }
    for (uint8_t axis = 0; axis < 3; ++axis) {
        straightAccel[axis] = (int16_t)(((uint16_t)buffer[2 * axis] << 8)
                                    | buffer[2 * axis + 1]);
        straightGyro[axis] = (int16_t)(((uint16_t)buffer[8 + 2 * axis] << 8)
                                   | buffer[9 + 2 * axis]);
    }
    rawMPU6050Temperature.value = (int16_t)(((uint16_t)buffer[6] << 8) | buffer[7]);
    matrixMultiply(3, 3, 1, rotatedAccel, orientationMatrix, straightAccel);
    matrixMultiply(3, 3, 1, rotatedGyro, orientationMatrix, straightGyro);
    for (uint8_t axis = 0; axis < 3; ++axis) {
        rawAccel[axis].value = rotatedAccel[axis];
        rawGyro[axis].value = rotatedGyro[axis];
    }
    return true;
}

void MPU6050_Get_Physical_Data(float *ax, float *ay, float *az,
                               float *gx, float *gy, float *gz)
{
    *ax = rawAccel[XAXIS].value / g_accel_sens;
    *ay = rawAccel[YAXIS].value / g_accel_sens;
    *az = rawAccel[ZAXIS].value / g_accel_sens;
    *gx = rawGyro[ROLL].value / g_gyro_sens;
    *gy = rawGyro[PITCH].value / g_gyro_sens;
    *gz = rawGyro[YAW].value / g_gyro_sens;
}

float MPU6050_Get_Temperature(void)
{
    return rawMPU6050Temperature.value / TEMP_SENS + TEMP_ROOM_OFFSET;
}

void MPU6050_Send_VOFA_Plus_Float(float ax, float ay, float az,
                                 float gx, float gy, float gz, float temp)
{
    printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f\r\n",
           (double)ax, (double)ay, (double)az,
           (double)gx, (double)gy, (double)gz, (double)temp);
}
