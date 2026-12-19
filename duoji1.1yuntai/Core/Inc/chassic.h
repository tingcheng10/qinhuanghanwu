#ifndef COMPETITION_CHASSIC_H
#define COMPETITION_CHASSIC_H

#include "main.h"

#define CHASSIS_LENGTH_M     0.190f
#define CHASSIS_WIDTH_M      0.236f
#define WHEEL_RADIUS_M       0.026f
#define WHEEL_CIRCUM_M       (2.0f * 3.14159265f * WHEEL_RADIUS_M)

#define CHASSIS_PID_KP           2000.0f
#define CHASSIS_PID_KI           300.0f
#define CHASSIS_PID_KD           0.0f
#define CHASSIS_PID_MAX_OUT      3600.0f
#define CHASSIS_PID_MAX_INTEGRAL 12.0f

extern float auto_chassis_wheel_speed[4];
extern float auto_wheel_actual_speed[4];
extern float chassis_dist;
extern float chassis_yaw;

uint8_t Auto_GetMode(void);


void Chassis_Init(void);
void Chassis_InverseKinematics(float vx, float vy, float wz);
void Chassis_SetSpeed(float vx, float vy, float wz);
void Chassis_SendSpeed(void);

#endif