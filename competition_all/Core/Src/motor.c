#include "motor.h"
#include "tim.h"
static const int8_t motor_dir[4] = {-1, -1, 1, 1};

static void Motor_SetDir(GPIO_TypeDef *port, uint16_t pin, int16_t pwm)
{
    if (pwm >= 0)
    {
        HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    }
}

void Motor_Init(void)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3, GPIO_PIN_RESET);

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);
}

void Motor_SetPwm(uint8_t id, int16_t pwm)
{
    if (id<1||id>4){return;}
    uint32_t duty;


    if (pwm > MOTOR_PWM_MAX)  pwm = MOTOR_PWM_MAX;
    if (pwm < -MOTOR_PWM_MAX) pwm = -MOTOR_PWM_MAX;

    pwm = (int16_t)(pwm * motor_dir[id - 1]);
    duty = (uint32_t)((pwm < 0) ? (MOTOR_PWM_MAX + pwm) : pwm);

    switch (id)
    {
    case MOTOR_1:
        Motor_SetDir(GPIOC, GPIO_PIN_0, pwm);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, duty);
        break;

    case MOTOR_2:
        Motor_SetDir(GPIOC, GPIO_PIN_1, pwm);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, duty);
        break;

    case MOTOR_3:
        Motor_SetDir(GPIOC, GPIO_PIN_2, pwm);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, duty);
        break;

    case MOTOR_4:
        Motor_SetDir(GPIOC, GPIO_PIN_3, pwm);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, duty);
        break;

    default:
        break;
    }
}