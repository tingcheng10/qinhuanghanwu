#include "motor.h"
#include "tim.h"

static const int8_t motor_dir[4] = {-1, -1, 1, 1};
uint8_t pid_direction[4] = {0, 0, 0, 0};
typedef struct
{
    float k_roll_low;
    float room_roll_low;
    float k_roll_high;
    float room_roll_high;
} motor_roll_t;
static const motor_roll_t global_roll_motor[MOTOR_NUM] =
{  { 660.0f,  735.0f,
       1518.0f,  104.0f},
   { 727.0f,  704.0f,
       1680.0f,   79.0f},
   { 797.0f,  672.0f,
       1619.0f,   70.0f},
   { 822.0f,  734.0f,
       1619.0f,   82.0f}
          };

typedef struct
{
    float k_stiction_low;
    float room_stiction_low;
    float k_stiction_high;
    float room_stiction_high;
} motor_stiction_t;
static const motor_stiction_t global_stiction_motor[MOTOR_NUM] =
{
    {
        660.0f, 2376.0f,
        1518.0f, 1260.0f
      },

      {
          727.0f, 2412.0f,//low斜率，死区high斜率，死区
          1680.0f, 864.0f
        },

        {
            797.0f, 1800.0f,
            1619.0f, 1116.0f
          },

          {
              822.0f, 2448.0f,
              1619.0f, 1152.0f
            },
          };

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
        uint32_t duty;
        float ccr;
        if (id<1||id>4){return;}

        if (pwm > MOTOR_PWM_MAX) pwm = MOTOR_PWM_MAX;
        if (pwm < -MOTOR_PWM_MAX) pwm = -MOTOR_PWM_MAX;

        pwm = (int16_t)(pwm * motor_dir[id - 1]);

        if (pwm >= 0)
        {
            duty = (uint32_t)pwm;
        }
        else
        {
            duty = (uint32_t)(MOTOR_PWM_MAX + pwm);
        }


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
float Motor_FeedForward(uint8_t id, float v)
{
    float av;
    float drive;
    float sign;

    if (id < 1 || id > 4)
    {
        return 0.0f;
    }

    if (v >= 0.0f)
    {
        av = v;
        sign =  1.0f;
        if (motor_dir[id-1]>0.0f)
        {
            pid_direction[id-1] = 0;
        }
        else
        {
            pid_direction[id-1] = 1;
        }
    }
    else
    {
        av = -v;
        sign = -1.0f;
        if (motor_dir[id-1]>0.0f)
        {
            pid_direction[id-1] = 1;
        }
        else
        {
            pid_direction[id-1] = 0;
        }
    }

    if (av > FF_VMAX)
    {
        av = FF_VMAX;
    }
    if (av < FF_VMIN)
    {
        return 0.0f;
    }

    if (pid_direction[id-1]==0)
    {
        drive = global_roll_motor[id - 1].k_roll_low  * av
              + global_roll_motor[id - 1].room_roll_low;
    }
    else
    {
        drive = global_roll_motor[id - 1].k_roll_high * av
              + global_roll_motor[id - 1].room_roll_high;
    }

    if (drive > 3600.0f)
    {
        drive = 3600.0f;
    }

    return sign * drive;
}
float Motor_BreakStiction(uint8_t id, float v)
{
    float sign, gap;

    if (id < 1 || id > 4) { return 0.0f; }

    if (v >= 0.0f)
    {
        sign =  1.0f;
        if (motor_dir[id-1]>0.0f)
        {
            pid_direction[id-1] = 0;
        }
        else
        {
            pid_direction[id-1] = 1;
        }
    }
    else
    {
        sign = -1.0f;
        if (motor_dir[id-1]>0.0f)
        {
            pid_direction[id-1] = 1;
        }
        else
        {
            pid_direction[id-1] = 0;
        }
    }
    if (pid_direction[id-1] == 0)
    {
        gap = global_stiction_motor[id - 1].room_stiction_low
            - global_roll_motor[id - 1].room_roll_low;
    }
    else
    {
        gap = global_stiction_motor[id - 1].room_stiction_high
            - global_roll_motor[id - 1].room_roll_high;
    }

    return sign * gap;
}
