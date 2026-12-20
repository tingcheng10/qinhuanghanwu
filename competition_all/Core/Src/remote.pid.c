//
// Created by tingcheng on 2026/12/18.
//
#include "remote.pid.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"

typedef struct
{
    float  low_kp;
    float  low_ki;
    float  low_imax;
    float  high_kp;
    float  high_ki;
    float  high_imax;
}pid_motor_t;
static const pid_motor_t global_pid_motor[MOTOR_NUM] =
{
    { 800.0f, 900.0f,1.75f,1840.0f,690.0f,1.20f},
    {1049.3f,1180.0f,1.65f,2036.3f,763.6f,0.55f},
    {1150.0f,1250.0f,0.95f,1962.4f,735.9f,0.95f},
    {1185.7f,1334.2f,1.45f,1962.4f,735.9f,0.98f}
};

float chassis_wheel_speed[4];
float chassis_wheel_actual[4];

static PID_Data pid_wheel[4][2];
static uint8_t pid_raw_direction[4] = {0, 0, 0, 0};

static float kick[4] = {0.0f};

void RemoteChassis_Init(void)
{
    uint8_t i;
    for (i = 0; i < 4; i++)
    {
        PID_Init(&pid_wheel[i][0],
                 global_pid_motor[i].low_kp,
                 global_pid_motor[i].low_ki,
                 REMOTE_CHASSIS_PID_KD,
                 REMOTE_CHASSIS_PID_MAX_OUT,
                 global_pid_motor[i].low_imax);

        PID_Init(&pid_wheel[i][1],
                 global_pid_motor[i].high_kp,
                 global_pid_motor[i].high_ki,
                 REMOTE_CHASSIS_PID_KD,
                 REMOTE_CHASSIS_PID_MAX_OUT,
                 global_pid_motor[i].high_imax);
    }
}

void RemoteChassis_InverseKinematics(float vx, float vy, float wz)
{
    float a = (REMOTE_CHASSIS_LENGTH_M + REMOTE_CHASSIS_WIDTH_M) / 2.0f;

    chassis_wheel_speed[0] = vx - vy + a * wz;
    chassis_wheel_speed[1] = vx + vy + a * wz;
    chassis_wheel_speed[2] = vx + vy - a * wz;
    chassis_wheel_speed[3] = vx - vy - a * wz;
}

void RemoteChassis_SetSpeed(float vx, float vy, float wz)
{
    RemoteChassis_InverseKinematics(vx, vy, wz);
}

void RemoteChassis_SendSpeed(void)
{
    uint8_t i;
    float actual;
    float out;
    float feedforward;
    float pwm=0.0f;

    for (i = 0; i < 4; i++)
    {
        actual = Encoder_GetSpeed((uint8_t)(i + 1));
        chassis_wheel_actual[i] = actual;

        if ((chassis_wheel_speed[i] == 0.0f) &&
            (actual < 0.02f) && (actual > -0.02f))
        {
            PID_Reset(&pid_wheel[i][0]);
            PID_Reset(&pid_wheel[i][1]);
            Motor_SetPwm((uint8_t)(i + 1), 0);
            kick[i] = 0.0f;
            pid_raw_direction[i] = pid_direction[i];
            continue;
        }
        feedforward=Motor_FeedForward((uint8_t)(i + 1), chassis_wheel_speed[i]);
        if ((actual > -0.02f) && (actual < 0.02f) &&
            ((chassis_wheel_speed[i] >= 0.02f)  ||
             (chassis_wheel_speed[i] <= -0.02f) )
             &&(kick[i] <= 0.01f)&&(kick[i] >= -0.01f))
        {
            kick[i] = Motor_BreakStiction((uint8_t)(i + 1), chassis_wheel_speed[i]);
        }
        if ((actual <= -0.02f)||actual >= 0.02f)
        {
            kick[i] = 0.0f;
        }
        if (pid_raw_direction[i]!=pid_direction[i])
        {
            if ((chassis_wheel_speed[i]>=0.02f) || (chassis_wheel_speed[i]<=-0.02f))
            {
                pid_raw_direction[i]=pid_direction[i];
                PID_Reset(&pid_wheel[i][pid_raw_direction[i]]);
            }
        }
        out = PID_Calc(&pid_wheel[i][pid_raw_direction[i]],
            chassis_wheel_speed[i], actual);
        pwm = feedforward + out + kick[i];
        if (pwm >  3600.0f)
        {
            pwm =  3600.0f;
        }
        if (pwm < -3600.0f)
        {
            pwm = -3600.0f;
        }
        Motor_SetPwm((uint8_t)(i + 1), (int16_t)pwm);
        kick[i] *= 0.80f;
    }
}
void RemoteChassis_Reset(void)
{
    uint8_t i;
    for (i = 0; i < 4; i++)
    {
        PID_Reset(&pid_wheel[i][0]);
        PID_Reset(&pid_wheel[i][1]);
        kick[i] = 0.0f;
        pid_raw_direction[i] = pid_direction[i];
    }
}
