//
// Created by tingcheng on 2026/12/5.
//
#include "chassis_rc.h"
#include "chassic.h"
#include "motor.h"
#include "encoder.h"

#define REMOTE_TIMEOUT_MS   600u
#define CHASSIS_PERIOD_MS   10u

#define SPEED_SCALE         0.007f
#define YAW_SCALE           0.020f
#define SPEED_LIMIT         0.700f
#define YAW_LIMIT           2.000f
#define RAMP_V  0.02f
#define RAMP_W  0.05f

static float s_vx = 0.0f;
static float s_vy = 0.0f;
static float s_wz = 0.0f;


extern int8_t   global_velocity_x;
extern int8_t   global_velocity_y;
extern int8_t   global_angular_velocity;
extern uint32_t global_remote_ms;

static float ramp_float(float current, float target, float step)
{
  if (target > (current + step))
  {
    return current + step;
  }
  if (target < (current - step))
  {
    return current - step;
  }
  return target;
}

static float limit_float(float v, float max_v)
{
  if (v >  max_v)
  {
    return  max_v;
  }
  if (v < -max_v)
  {
    return -max_v;
  }
  return v;
}

void chassis_rc_update(uint32_t now)
{
  static uint32_t t_chassis = 0;
  float vx;
  float vy;
  float wz;

  if ((now - t_chassis) < CHASSIS_PERIOD_MS)
  {
    return;
  }
  t_chassis = now;

  if ((now - global_remote_ms) > REMOTE_TIMEOUT_MS)
  {
    s_vx = ramp_float(s_vx, 0.0f, RAMP_V);
    s_vy = ramp_float(s_vy, 0.0f, RAMP_V);
    s_wz = ramp_float(s_wz, 0.0f, RAMP_W);
    Chassis_SetSpeed(s_vx, s_vy, s_wz);
    Chassis_SendSpeed();
    return;
  }

  vx = VX_SIGN*(float)global_velocity_x * SPEED_SCALE;
  vy = VY_SIGN*(float)global_velocity_y * SPEED_SCALE;
  wz = WZ_SIGN*(float)global_angular_velocity * YAW_SCALE;

  vx = limit_float(vx, SPEED_LIMIT);
  vy = limit_float(vy, SPEED_LIMIT);
  wz = limit_float(wz, YAW_LIMIT);

  s_vx = ramp_float(s_vx, vx, RAMP_V);
  s_vy = ramp_float(s_vy, vy, RAMP_V);
  s_wz = ramp_float(s_wz, wz, RAMP_W);

  Chassis_SetSpeed(s_vx, s_vy, s_wz);
  Chassis_SendSpeed();
}