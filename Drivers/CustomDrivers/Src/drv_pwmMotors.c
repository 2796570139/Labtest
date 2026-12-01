/* Original sine modulation and phase mapping, without the old controller. */
#include "drv_pwmMotors.h"
#include "tim.h"
#include <math.h>
#include <stdbool.h>

#define MOTOR_TWO_PI 6.28318530717958647692f
typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
} MotorOutput_t;
/* Enum order: Roll, Pitch, Yaw. Each row: phase A, B, C. */
static const MotorOutput_t outputs[3][3] = {
    {{&htim3, TIM_CHANNEL_1}, {&htim2, TIM_CHANNEL_4}, {&htim2, TIM_CHANNEL_3}},
    {{&htim3, TIM_CHANNEL_2}, {&htim3, TIM_CHANNEL_3}, {&htim3, TIM_CHANNEL_4}},
    {{&htim4, TIM_CHANNEL_4}, {&htim2, TIM_CHANNEL_2}, {&htim4, TIM_CHANNEL_3}}
};
static int16_t sinTable[SIN_TABLE_SIZE];
static bool isInitialized;

HAL_StatusTypeDef PWM_Motor_Init(void)
{
    if (isInitialized) return HAL_OK;
    if (htim2.Init.Period != htim3.Init.Period ||
        htim4.Init.Period != htim3.Init.Period ||
        htim2.Init.Prescaler != htim3.Init.Prescaler ||
        htim4.Init.Prescaler != htim3.Init.Prescaler) return HAL_ERROR;
    for (int i = 0; i < SIN_TABLE_SIZE; ++i)
        sinTable[i] = (int16_t)(sinf((float)i * MOTOR_TWO_PI / SIN_TABLE_SIZE) * SIN_SCALE);

    /* Equalize all duties BEFORE starting; generated pulse defaults differ. */
    uint32_t neutral = (htim3.Init.Period + 1U) / 2U;
    for (uint8_t axis = 0; axis < 3; ++axis) {
        for (uint8_t phase = 0; phase < 3; ++phase)
            __HAL_TIM_SET_COMPARE(outputs[axis][phase].timer,
                                  outputs[axis][phase].channel, neutral);
    }
    /* PWM compare preload is enabled by HAL. Latch the neutral values before
     * outputs start, rather than waiting for the first timer overflow. */
    if (HAL_TIM_GenerateEvent(&htim2, TIM_EVENTSOURCE_UPDATE) != HAL_OK ||
        HAL_TIM_GenerateEvent(&htim3, TIM_EVENTSOURCE_UPDATE) != HAL_OK ||
        HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE) != HAL_OK) return HAL_ERROR;
    for (uint8_t axis = 0; axis < 3; ++axis) {
        for (uint8_t phase = 0; phase < 3; ++phase) {
            HAL_StatusTypeDef status = HAL_TIM_PWM_Start(outputs[axis][phase].timer,
                                                        outputs[axis][phase].channel);
            if (status != HAL_OK) {
                for (uint8_t a = 0; a < 3; ++a) {
                    for (uint8_t p = 0; p < 3; ++p)
                        (void)HAL_TIM_PWM_Stop(outputs[a][p].timer, outputs[a][p].channel);
                }
                PWM_Motor_StopAll();
                return status;
            }
        }
    }
    /* Sequential software alignment as in the original; not hardware sync. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    __set_PRIMASK(primask);
    isInitialized = true;
    return HAL_OK;
}

void PWM_Motor_SetAngle(MotorAxis_t axis, float angle_rad, float power_percent)
{
    if (!isInitialized || (unsigned int)axis >= 3U ||
        !isfinite(angle_rad) || !isfinite(power_percent)) return;
    if (power_percent > MOTOR_MAX_POWER_PERCENT) power_percent = MOTOR_MAX_POWER_PERCENT;
    if (power_percent < 0.0f) power_percent = 0.0f;
    float angle = fmodf(angle_rad, MOTOR_TWO_PI);
    if (angle < 0.0f) angle += MOTOR_TWO_PI;
    unsigned int index = (unsigned int)(angle * SIN_TABLE_SIZE / MOTOR_TWO_PI);
    if (index >= SIN_TABLE_SIZE) index = 0;
    uint32_t period = htim3.Init.Period + 1U;
    uint32_t half_period = period / 2U;
    int32_t amplitude = (int32_t)(half_period * power_percent / 100.0f);
    uint32_t compare[3];
    for (uint8_t phase = 0; phase < 3; ++phase) {
        int32_t sine = sinTable[(index + phase * (SIN_TABLE_SIZE / 3U)) % SIN_TABLE_SIZE];
        int32_t value = (int32_t)half_period + sine * amplitude / SIN_SCALE;
        if (value < 0) value = 0;
        if (value > (int32_t)period) value = (int32_t)period;
        compare[phase] = (uint32_t)value;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t phase = 0; phase < 3; ++phase)
        __HAL_TIM_SET_COMPARE(outputs[axis][phase].timer,
                              outputs[axis][phase].channel, compare[phase]);
    __set_PRIMASK(primask);
}

void PWM_Motor_StopAll(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t axis = 0; axis < 3; ++axis) {
        for (uint8_t phase = 0; phase < 3; ++phase)
            __HAL_TIM_SET_COMPARE(outputs[axis][phase].timer,
                                  outputs[axis][phase].channel, 0);
    }
    __set_PRIMASK(primask);
}
