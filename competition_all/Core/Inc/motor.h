#ifndef COMPETITION_MOTOR_H
#define COMPETITION_MOTOR_H

#include "main.h"

#define MOTOR_1  1
#define MOTOR_2  2
#define MOTOR_3  3
#define MOTOR_4  4

#define MOTOR_PWM_MAX  3600

void Motor_SetPwm(uint8_t id, int16_t pwm);

void Motor_Init(void);

#endif