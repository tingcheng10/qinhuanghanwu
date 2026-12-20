//
// Created by tingcheng on 2026/12/4.
//
#include "arm.h"
#include "main.h"
#include "servo.h"
#include <stdio.h>
#include "auto_task.h"
#include "chassis_rc.h"
#include <string.h>

static uint32_t t_grip = 0;
static uint16_t grip_last = 0;
static uint8_t grip_same = 0;
static uint8_t grip_blocked = 0;
static uint8_t ctrl_last = 0;


extern UART_HandleTypeDef huart1;


static int32_t global_step_remainder[4] = {0};

static char txbuf[32];

static int8_t   global_servo_speed[4] = {0};

uint32_t global_remote_ms = 0;

uint8_t global_homing = 0;

static uint16_t global_home_step[4] = {0};

int8_t global_velocity_x       = 0;
int8_t global_velocity_y       = 0;
int8_t global_angular_velocity = 0;

static uint16_t global_position[JOYSTICK_NUM];

static const joint_t global_joint[JOYSTICK_NUM] =
{
  {
    1, 600,
    2400, ID1HOME
  },

  {
    2, 750,
    2050, ID2HOME
  },

  {
    3, 950,
    2300, ID3HOME
  },

  {
    4, 1200,
    1700, ID4HOME
  },
};

uint16_t joystick_clamp(uint8_t i, int32_t pwm)
{
  if (pwm < (int32_t) global_joint[i].pwmmin)
  {
    pwm = (int32_t) global_joint[i].pwmmin;
  }
  if (pwm > (int32_t) global_joint[i].pwmmax)
  {
    pwm = (int32_t) global_joint[i].pwmmax;
  }
  return (uint16_t) pwm;
}

void gimbal_set_mode(void)
{
  if (GIMBAL_MODE == 1)
  {
    servo_send("#004PMOD1!");
  }
  else
  {
    servo_send("#004PMOD2!");
  }
  HAL_Delay(100);
}

void gimbal_to(uint8_t id, float deg)
{
  int dir;
  int pwm;
  float span;
  if (GIMBAL_MODE == 1)
  {
    dir = 1;
  }
  else
  {
    dir = -1;
  }

  span = deg * GIMBAL_PWM_PER_DEG;
  pwm = GIMBAL_MIN_PWM + (int) (dir * span);
  if (pwm <= GIMBAL_MIN_PWM)
  {
    pwm = GIMBAL_MIN_PWM;
  }
  if (pwm >= GIMBAL_MAX_PWM)
  {
    pwm = GIMBAL_MAX_PWM;
  }
  snprintf(txbuf, sizeof txbuf,
    "#%03uP%04dT0800!", id, pwm);

  servo_send(txbuf);
}

void servo_set_id(uint8_t old_id,
  uint8_t new_id)
{
  snprintf(txbuf, sizeof txbuf, "#%03uPID%03u!",
           (unsigned) old_id, (unsigned) new_id);

  servo_send(txbuf);
  HAL_Delay(100);
}

void arm_sync(uint16_t time_ms)
{
static char cmd[96];
  int n = 0;
  uint8_t i;
  static uint16_t busy_count = 0;
  if (huart1.gState != HAL_UART_STATE_READY)
  {
    if (++busy_count > 10u)
    {
      HAL_UART_AbortTransmit(&huart1);
      busy_count = 0;
    }
    return;
  }
  busy_count = 0;
  n += snprintf(cmd + n,
    sizeof cmd - (size_t) n, "{G0000");

  for (i = 0; i < JOYSTICK_NUM; i++)
  {
    n += snprintf(cmd + n,
      sizeof cmd - (size_t) n, "#%03uP%04uT%04u!",
      (unsigned) global_joint[i].id,
      (unsigned) joystick_clamp(i, (int32_t) global_position[i]),
      (unsigned) time_ms);
  }
  n += snprintf(cmd + n,
    sizeof cmd - (size_t) n, "}");

  servo_send_dma(cmd);
  __HAL_UART_CLEAR_OREFLAG(&huart1);
}

void arm_read_all(void)
{
  char cmd[16];
  char rsp[32];
  uint8_t i;

  for (i = 0; i < JOYSTICK_NUM; i++)
  {
    snprintf(cmd, sizeof cmd,
      "#%03uPRAD!", (unsigned) global_joint[i].id);

    servo_ask(cmd, rsp,
      sizeof rsp, 100);
  }
}

static uint8_t parse_prad(uint8_t id, const char *s, uint16_t *pos)
{
  char pfx[8];
  const char *p = s;
  uint32_t v;
  uint8_t n;

  snprintf(pfx, sizeof pfx, "#%03uP", (unsigned) id);

  while ((p = strstr(p, pfx)) != NULL)
  {
    p += 5;
    v = 0;
    n = 0;
    while (*p >= '0' && *p <= '9' && n < 4u)
    {
      v = v * 10u + (uint32_t)(*p - '0');
      p++;
      n++;
    }
    if (n >= 3u)
    {
      *pos = (uint16_t) v;
      return 1;
    }
  }
  return 0;
}

uint8_t servo_read_position(uint8_t id, uint16_t *pos)
{
  if (huart1.gState != HAL_UART_STATE_READY)
  {
    return 0;
  }
  char cmd[16];
  char rsp[32];

  snprintf(cmd, sizeof cmd, "#%03uPRAD!", (unsigned) id);
  servo_ask(cmd, rsp, sizeof rsp, 30);

  return parse_prad(id, rsp, pos);
}

void arm_start_home(void)
{
  uint8_t i;
  uint16_t ticks = (uint16_t) (ARM_HOME_MS / 10);
  uint8_t any = 0;

  if (ticks == 0)
  {
    ticks = 1;
  }
  for (i = 0; i < JOYSTICK_NUM; i++)
  {
    int32_t d;
    uint32_t ad;
    uint16_t s;

    d = (int32_t) global_joint[i].home - (int32_t) global_position[i];

    if (d < 0)
    {
      ad = (uint32_t) (-d);
    }
    else
    {
      ad = (uint32_t) d;
    }

    s = (uint16_t) ((ad + ticks / 2) / ticks);

    if (s == 0 && ad > 0)
    {
      s = 1;
    }
    global_home_step[i] = s;
    if (ad > 0) any = 1;
  }

  global_homing = any;
}

void arm_stop_speeds(void)
{
  uint8_t i;

  for (i = 0; i < JOYSTICK_NUM; i++)
  {
    global_servo_speed[i] = 0;
    global_step_remainder[i] = 0;
  }
}
void rc_on_frame(const uint8_t *f)
{
  uint8_t ctrl_now=0;
  uint8_t cmd = f[2];
  uint8_t k=0;

  int8_t s1 = (int8_t) f[4]/2;
  int8_t s2 = (int8_t) f[5]/2;
  int8_t s3 = (int8_t) f[6];
  int8_t s4 = (int8_t) f[7];

  if (cmd == 0x02)
  {
    if (ctrl_last == 0)
    {
      Auto_ToggleMode();
    }
    arm_stop_speeds();
    global_velocity_x      = 0;
    global_velocity_y      = 0;
    global_angular_velocity= 0;
    global_homing = OFF;
    grip_blocked = 0;
    grip_same = 0;
    chassis_rc_reset();
  }
  else if (cmd == 0x03)
  {
    arm_stop_speeds();
    arm_start_home();
    grip_blocked = 0;
    grip_same = 0;
  }else if (cmd == 0x04||cmd == 0x05)
  {
    arm_stop_speeds();
    int8_t v = PARALLEL_SPEED;
    if (cmd == 0x05)
    {
      v = (int8_t)-PARALLEL_SPEED;
    }
    global_servo_speed[0] = 0;
    global_servo_speed[3] = 0;
    if ((v > 0) &&
          ((global_position[1] >= global_joint[1].pwmmax) ||
           (global_position[2] >= global_joint[2].pwmmax)))
    {
      global_servo_speed[1] = 0;
      global_servo_speed[2] = 0;
    }
    else if ((v < 0) &&
             ((global_position[1] <= global_joint[1].pwmmin) ||
              (global_position[2] <= global_joint[2].pwmmin)))
    {
      global_servo_speed[1] = 0;
      global_servo_speed[2] = 0;
    }
    else
    {

      global_servo_speed[1] = v;
      global_servo_speed[2] = (int8_t)(PARALLEL_K*(float)v);

    }
    global_homing = OFF;
  }
  else if (cmd == 0x01)
  {
    global_servo_speed[0] = s1;
    global_servo_speed[1] = s2;
    global_servo_speed[2] = s3;
    global_servo_speed[3] = s4;
    global_velocity_x       = (int8_t)f[8];
    global_velocity_y       = (int8_t)f[9];
    global_angular_velocity = (int8_t)f[10];
    global_homing = OFF;
    if (global_servo_speed[3] > 0)
    {
      grip_blocked = 0;
      grip_same = 0;
    }
  }
  for (k=0;k<JOYSTICK_NUM;k++)
  {
    if ((global_position[k] >= global_joint[k].pwmmax) &&
    (global_servo_speed[k] > 0))
    {
      global_servo_speed[k] = 0;
    }
    if ((global_position[k] <= global_joint[k].pwmmin) &&
    (global_servo_speed[k] < 0))
    {
      global_servo_speed[k] = 0;
    }
  }
  ctrl_last = (cmd == 0x02);
  global_remote_ms = HAL_GetTick();
}

void arm_update(uint32_t now)
{
  static uint32_t t_ctrl = 0;
  static uint32_t t_sync = 0;

  if ((now - t_ctrl) >= 10u)
  {
    uint8_t i;

    t_ctrl = now;

    if ((now - global_remote_ms) > 600u)
    {
      arm_stop_speeds();
    }

    if (global_homing)
    {
      uint8_t done = 1;

      for (i = 0; i < JOYSTICK_NUM; i++)
      {
        int32_t d = (int32_t)global_joint[i].home - (int32_t)global_position[i];
        int32_t s = (int32_t)global_home_step[i];

        if (s < 1) s = 1;

        if (d > s)
        {
          global_position[i] = (uint16_t)((int32_t)global_position[i] + s);
          done = 0;
        }
        else if (d < -s)
        {
          global_position[i] = (uint16_t)((int32_t)global_position[i] - s);
          done = 0;
        }
        else if (d != 0)
        {
          global_position[i] = global_joint[i].home;
        }
      }
      if (done) global_homing = 0;
    }
    else
    {
      for (i = 0; i < JOYSTICK_NUM; i++)
      {
        int32_t total;
        int32_t step;
        uint16_t p=0;

        if ((i == 3u) && grip_blocked && (global_servo_speed[i] < 0))
        {
          global_servo_speed[i] = 0;
        }
        global_step_remainder[i] += (int32_t) global_servo_speed[i] * 10;
        step = global_step_remainder[i] / 100;
        global_step_remainder[i] -= step * 100;
        total = (int32_t) global_position[i] + step;
        p = (uint16_t) joystick_clamp(i, total);
        if ((int32_t) p != total)
        {
          global_servo_speed[i] = 0;
          global_step_remainder[i] = 0;
        }
        global_position[i] = p;
      }
    }
  }
/*  if (!global_homing && (now - t_grip) >= 500u
    && (global_servo_speed[3] < 0))
  {
    uint16_t p = 0;

    t_grip = now;

    if (servo_read_position(global_joint[3].id, &p)&& p >=global_joint[3].pwmmin  && p <= global_joint[3].pwmmax)
    {
      int32_t d = (int32_t) p - (int32_t) grip_last;
      if (d < 0)
      {
        d = -d;
      }
      if (global_servo_speed[3] < 0)
      {
        if (d <= 5)
        {
          grip_same++;
        }
        else
        {
          grip_same = 0;
        }
      }
      else
      {
        grip_same = 0;
      }

      grip_last = p;

      if (grip_same >= 2u)
      {
        grip_blocked = 1;
        global_position[3] = joystick_clamp(3, (int32_t) p);
        global_step_remainder[3] = 0;
      }
    }
  }*/

  if ((now - t_sync) >= SERVO_SYNC_MS)
  {
    t_sync = now;
    arm_sync(SERVO_MOVE_MS);
  }
}
void arm_home(void)
  {
  uint8_t i;

  //arm_read_all();

  for (i = 0; i < JOYSTICK_NUM; i++)
  {
    global_position[i] = global_joint[i].home;
  }
  arm_sync(2500);
  HAL_Delay(2550);

    //arm_read_all();
  }

