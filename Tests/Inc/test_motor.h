#ifndef TEST_MOTOR_H
#define TEST_MOTOR_H

#include "drv_pwmMotors.h"
#include <stdbool.h>

/* Open-loop bring-up settings. Angles are ELECTRICAL radians, not mechanical. */
#define MOTOR_TEST_POWER_PERCENT     20.0f
#define MOTOR_TEST_SWEEP_ANGLE_RAD   3.14159265359f
#define MOTOR_TEST_START_DELAY_MS    500U
#define MOTOR_TEST_RAMP_UP_MS        300U
#define MOTOR_TEST_ALIGN_MS          200U
#define MOTOR_TEST_FORWARD_MS        500U
#define MOTOR_TEST_REVERSE_MS        1000U
#define MOTOR_TEST_RETURN_MS         500U
#define MOTOR_TEST_RAMP_DOWN_MS      300U
#define MOTOR_TEST_PAUSE_MS          300U
typedef enum {
    MOTOR_TEST_IDLE = 0,
    MOTOR_TEST_WAITING,
    MOTOR_TEST_RAMP_UP,
    MOTOR_TEST_ALIGN,
    MOTOR_TEST_FORWARD,
    MOTOR_TEST_REVERSE,
    MOTOR_TEST_RETURN,
    MOTOR_TEST_RAMP_DOWN,
    MOTOR_TEST_PAUSE,
    MOTOR_TEST_COMPLETE
} MotorTestStage_t;

/* Optional debugger watch variables: these describe commands, not feedback. */
extern volatile MotorAxis_t motor_test_axis;
extern volatile MotorTestStage_t motor_test_stage;
extern volatile float motor_test_angle_rad;
extern volatile float motor_test_power_percent;

/* Call after MX_TIM2/3/4_Init. Returns with every motor output set to zero. */
HAL_StatusTypeDef Test_Motor_Init(void);
/* Start one bounded sequence: Pitch/MOT0, Roll/MOT1, then Yaw/MOT2. */
bool Test_Motor_StartAll(void);
/* Start only the selected axis. Stops any previous sequence first. */
bool Test_Motor_StartSingle(MotorAxis_t axis);
/* Call frequently from the main loop. Does not call HAL_Delay or use the IMU. */
void Test_Motor_Update(void);
void Test_Motor_Stop(void);
bool Test_Motor_IsRunning(void);

#endif
