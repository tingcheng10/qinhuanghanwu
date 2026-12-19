#ifndef COMPETITION_PID_H
#define COMPETITION_PID_H

typedef struct
{
    float kp;
    float ki;
    float kd;
    float max_out;
    float max_integral;

    float integral;
    float last_err;
    float out;
} PID_Data;

void  PID_Init(PID_Data *pid, float kp, float ki, float kd,
               float max_out, float max_integral);
float PID_Calc(PID_Data *pid, float target, float actual);
void  PID_Reset(PID_Data *pid);

#endif