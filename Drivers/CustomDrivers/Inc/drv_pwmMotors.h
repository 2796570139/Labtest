#ifndef DRV_PWMMOTORS_H
#define DRV_PWMMOTORS_H

#include "stm32f1xx_hal.h"

#define SIN_TABLE_SIZE 720
#define SIN_SCALE 32767
#define MOTOR_MAX_POWER_PERCENT 40.0f
typedef enum {
    MOTOR_ROLL = 0, /* MOT1: PA6, PA3, PA2 */
    MOTOR_PITCH,    /* MOT0: PA7, PB0, PB1 */
    MOTOR_YAW      /* MOT2: PB9, PA1, PB8 */
} MotorAxis_t;

/* Call after MX_TIM2/3/4_Init. Starts nine equal-duty PWM outputs. */
HAL_StatusTypeDef PWM_Motor_Init(void);
/* Electrical angle in radians; amplitude clamped to 0..40 percent.
 * Zero amplitude means equal 50% duty, not a disabled output. */
void PWM_Motor_SetAngle(MotorAxis_t axis, float angle_rad, float power_percent);
/* Sets all nine compare values to zero. */
void PWM_Motor_StopAll(void);

#endif
