#include "chassic.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"

float auto_chassis_wheel_speed[4];
float auto_wheel_actual_speed[4];
float chassis_dist = 0.0f;
float chassis_yaw = 0.0f;

static PID_Data pid_wheel[4];
static uint32_t last_send_tick = 0;

void Chassis_Init(void)
{
    uint8_t i;

    for (i = 0; i < 4; i++)
    {
        PID_Init(&pid_wheel[i], CHASSIS_PID_KP, CHASSIS_PID_KI, CHASSIS_PID_KD,
                 CHASSIS_PID_MAX_OUT, CHASSIS_PID_MAX_INTEGRAL);
    }
    chassis_dist = 0.0f;
    chassis_yaw = 0.0f;
    last_send_tick = HAL_GetTick();
}

void Chassis_InverseKinematics(float vx, float vy, float wz)
{
    float a = (CHASSIS_LENGTH_M + CHASSIS_WIDTH_M) / 2.0f;

    auto_chassis_wheel_speed[0] = vx - vy + a * wz;
    auto_chassis_wheel_speed[1] = vx + vy + a * wz;
    auto_chassis_wheel_speed[2] = vx + vy - a * wz;
    auto_chassis_wheel_speed[3] = vx - vy - a * wz;
}

void Chassis_SetSpeed(float vx, float vy, float wz)
{
    Chassis_InverseKinematics(vx, vy, wz);
}

void Chassis_SendSpeed(void)
{
    uint8_t i;
    float actual;
    float out;
    float v_avg;
    float a;
    float wz_actual;
    uint32_t now_tick;
    float dt;

    now_tick = HAL_GetTick();
    dt = (float)(now_tick - last_send_tick) / 1000.0f;
    last_send_tick = now_tick;
    if (dt > 0.1f)
    {
        dt = 0.01f;
    }

    for (i = 0; i < 4; i++)
    {
        actual = Encoder_GetSpeed((uint8_t)(i + 1));
        auto_wheel_actual_speed[i] = actual;
        if ((auto_chassis_wheel_speed[i] == 0.0f) &&
            (actual < 0.02f) && (actual > -0.02f))
        {
            PID_Reset(&pid_wheel[i]);
            Motor_SetPwm((uint8_t)(i + 1), 0);
            continue;
        }
        out = PID_Calc(&pid_wheel[i], auto_chassis_wheel_speed[i], actual);
        Motor_SetPwm((uint8_t)(i + 1), (int16_t)out);
    }
    v_avg = (auto_wheel_actual_speed[0] + auto_wheel_actual_speed[1] +
             auto_wheel_actual_speed[2] + auto_wheel_actual_speed[3]) * 0.25f;
    chassis_dist += v_avg * dt;
    a = (CHASSIS_LENGTH_M + CHASSIS_WIDTH_M) / 2.0f;
    wz_actual = ((auto_wheel_actual_speed[0] + auto_wheel_actual_speed[1]) -
                 (auto_wheel_actual_speed[2] + auto_wheel_actual_speed[3])) / (4.0f * a);
    chassis_yaw += wz_actual * dt * 57.29578f;
}
