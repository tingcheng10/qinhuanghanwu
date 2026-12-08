#include "pid.h"

void PID_Init(PID_Data *pid, float kp, float ki, float kd,
              float max_out, float max_integral)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_out = max_out;
    pid->max_integral = max_integral;

    pid->integral = 0.0f;
    pid->last_err = 0.0f;
    pid->out = 0.0f;
}

float PID_Calc(PID_Data *pid, float target, float actual)
{
    float err, p, i, d;

    err = target - actual;

    pid->integral += err;

    if (pid->integral >  pid->max_integral) pid->integral =  pid->max_integral;
    if (pid->integral < -pid->max_integral) pid->integral = -pid->max_integral;

    p = pid->kp * err;
    i = pid->ki * pid->integral;
    d = pid->kd * (err - pid->last_err);

    pid->out = p + i + d;

    if (pid->out >  pid->max_out) pid->out =  pid->max_out;
    if (pid->out < -pid->max_out) pid->out = -pid->max_out;

    pid->last_err = err;

    return pid->out;
}

void PID_Reset(PID_Data *pid)
{
    pid->integral = 0.0f;
    pid->last_err = 0.0f;
    pid->out = 0.0f;
}