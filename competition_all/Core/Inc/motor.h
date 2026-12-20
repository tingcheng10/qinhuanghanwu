#ifndef COMPETITION_MOTOR_H
#define COMPETITION_MOTOR_H

#include "main.h"

#define MOTOR_1  1
#define MOTOR_2  2
#define MOTOR_3  3
#define MOTOR_4  4

#define MOTOR_NUM 4

#define FF_VMAX  1.0f
#define FF_VMIN  0.02f

#define MOTOR_PWM_MAX  3600

extern uint8_t pid_direction[4];

void Motor_SetPwm(uint8_t id, int16_t pwm);

float Motor_BreakStiction(uint8_t id, float v);
float Motor_FeedForward(uint8_t id, float v);

void Motor_Init(void);

#endif
