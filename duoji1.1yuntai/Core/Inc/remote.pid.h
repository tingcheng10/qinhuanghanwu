//
// Created by tingcheng on 2026/12/18.
//

#ifndef DUOJI1_1YUNTAI_REMOTE_PID_H
#define DUOJI1_1YUNTAI_REMOTE_PID_H

#include "main.h"

#define REMOTE_CHASSIS_LENGTH_M    0.190f
#define REMOTE_CHASSIS_WIDTH_M     0.236f
#define REMOTE_CHASSIS_PID_KD      0.0f
#define REMOTE_CHASSIS_PID_MAX_OUT 3600.0f

extern float chassis_wheel_speed[4];
extern float chassis_wheel_actual[4];

void RemoteChassis_Init(void);
void RemoteChassis_InverseKinematics(float vx, float vy, float wz);
void RemoteChassis_SetSpeed(float vx, float vy, float wz);
void RemoteChassis_SendSpeed(void);
void RemoteChassis_Reset(void);

#endif //DUOJI1_1YUNTAI_REMOTE_PID_H
