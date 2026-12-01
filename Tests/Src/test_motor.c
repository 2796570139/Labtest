#include "test_motor.h"
#include <stdio.h>

static const MotorAxis_t motor_order[3] = {MOTOR_PITCH, MOTOR_ROLL, MOTOR_YAW};
static bool initialized;
static bool running;
static bool test_all;
static uint8_t sequence_index;
static uint32_t stage_start_tick;

volatile MotorAxis_t motor_test_axis = MOTOR_PITCH;
volatile MotorTestStage_t motor_test_stage = MOTOR_TEST_IDLE;
volatile float motor_test_angle_rad;
volatile float motor_test_power_percent;

static const char *MotorName(MotorAxis_t axis)
{
    switch (axis) {
        case MOTOR_PITCH: return "Pitch (MOT0)";
        case MOTOR_ROLL:  return "Roll (MOT1)";
        case MOTOR_YAW:   return "Yaw (MOT2)";
        default:          return "Unknown";
    }
}

static float Progress(uint32_t elapsed, uint32_t duration)
{
    return duration == 0U || elapsed >= duration ? 1.0f : (float)elapsed / duration;
}

static void SetCommand(float angle_rad, float power_percent)
{
    motor_test_angle_rad = angle_rad;
    motor_test_power_percent = power_percent;
    PWM_Motor_SetAngle(motor_test_axis, angle_rad, power_percent);
}

static void StopOutputs(void)
{
    PWM_Motor_StopAll();
    motor_test_angle_rad = 0.0f;
    motor_test_power_percent = 0.0f;
}

static void EnterStage(MotorTestStage_t stage, uint32_t now, const char *message)
{
    motor_test_stage = stage;
    stage_start_tick = now;
    printf("%s: %s\r\n", MotorName(motor_test_axis), message);
}

HAL_StatusTypeDef Test_Motor_Init(void)
{
    HAL_StatusTypeDef status = PWM_Motor_Init();
    StopOutputs();
    initialized = status == HAL_OK;
    running = false;
    motor_test_stage = MOTOR_TEST_IDLE;
    printf("Motor test driver: %s\r\n", initialized ? "ready" : "initialization failed");
    return status;
}

static bool StartSequence(MotorAxis_t axis, bool all)
{
    if (!initialized || (unsigned int)axis >= 3U) return false;
    StopOutputs();
    test_all = all;
    sequence_index = 0;
    motor_test_axis = axis;
    running = true;
    EnterStage(MOTOR_TEST_WAITING, HAL_GetTick(), "waiting to start");
    return true;
}

bool Test_Motor_StartAll(void)
{
    return StartSequence(motor_order[0], true);
}

bool Test_Motor_StartSingle(MotorAxis_t axis)
{
    return StartSequence(axis, false);
}

void Test_Motor_Update(void)
{
    if (!running) return;
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - stage_start_tick;
    float progress;

    switch (motor_test_stage) {
        case MOTOR_TEST_WAITING:
            if (elapsed >= MOTOR_TEST_START_DELAY_MS)
                EnterStage(MOTOR_TEST_RAMP_UP, now, "ramp up");
            break;
        case MOTOR_TEST_RAMP_UP:
            progress = Progress(elapsed, MOTOR_TEST_RAMP_UP_MS);
            SetCommand(0.0f, MOTOR_TEST_POWER_PERCENT * progress);
            if (elapsed >= MOTOR_TEST_RAMP_UP_MS)
                EnterStage(MOTOR_TEST_ALIGN, now, "alignment hold");
            break;
        case MOTOR_TEST_ALIGN:
            SetCommand(0.0f, MOTOR_TEST_POWER_PERCENT);
            if (elapsed >= MOTOR_TEST_ALIGN_MS)
                EnterStage(MOTOR_TEST_FORWARD, now, "forward sweep");
            break;
        case MOTOR_TEST_FORWARD:
            progress = Progress(elapsed, MOTOR_TEST_FORWARD_MS);
            SetCommand(MOTOR_TEST_SWEEP_ANGLE_RAD * progress, MOTOR_TEST_POWER_PERCENT);
            if (elapsed >= MOTOR_TEST_FORWARD_MS)
                EnterStage(MOTOR_TEST_REVERSE, now, "reverse sweep");
            break;
        case MOTOR_TEST_REVERSE:
            progress = Progress(elapsed, MOTOR_TEST_REVERSE_MS);
            SetCommand(MOTOR_TEST_SWEEP_ANGLE_RAD * (1.0f - 2.0f * progress),
                       MOTOR_TEST_POWER_PERCENT);
            if (elapsed >= MOTOR_TEST_REVERSE_MS)
                EnterStage(MOTOR_TEST_RETURN, now, "return to initial electrical phase");
            break;
        case MOTOR_TEST_RETURN:
            progress = Progress(elapsed, MOTOR_TEST_RETURN_MS);
            SetCommand(MOTOR_TEST_SWEEP_ANGLE_RAD * (progress - 1.0f), MOTOR_TEST_POWER_PERCENT);
            if (elapsed >= MOTOR_TEST_RETURN_MS)
                EnterStage(MOTOR_TEST_RAMP_DOWN, now, "ramp down");
            break;
        case MOTOR_TEST_RAMP_DOWN:
            progress = Progress(elapsed, MOTOR_TEST_RAMP_DOWN_MS);
            SetCommand(0.0f, MOTOR_TEST_POWER_PERCENT * (1.0f - progress));
            if (elapsed >= MOTOR_TEST_RAMP_DOWN_MS) {
                StopOutputs();
                EnterStage(MOTOR_TEST_PAUSE, now, "outputs stopped");
            }
            break;
        case MOTOR_TEST_PAUSE:
            if (elapsed >= MOTOR_TEST_PAUSE_MS) {
                if (test_all && sequence_index < 2U) {
                    motor_test_axis = motor_order[++sequence_index];
                    EnterStage(MOTOR_TEST_RAMP_UP, now, "ramp up");
                } else {
                    StopOutputs();
                    running = false;
                    motor_test_stage = MOTOR_TEST_COMPLETE;
                    printf("Motor test sequence complete. All outputs stopped.\r\n");
                }
            }
            break;
        default:
            Test_Motor_Stop();
            break;
    }
}

void Test_Motor_Stop(void)
{
    StopOutputs();
    running = false;
    motor_test_stage = MOTOR_TEST_IDLE;
}

bool Test_Motor_IsRunning(void)
{
    return running;
}
