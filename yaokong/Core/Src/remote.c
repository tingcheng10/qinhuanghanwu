//
// Created by tingcheng on 2026/12/5.
//
#include "remote.h"
#include "main.h"
#include "lora.h"
#include "adc.h"

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t      pin;
} key_t;

static uint16_t joystick_span_negative
[JOYSTICK_NUM]={1640, 1840, 1941, 1869};

static uint16_t joystick_span_positive
[JOYSTICK_NUM]={1840, 1980, 2024, 1853};

static uint16_t global_adc[JOYSTICK_NUM];

static uint16_t global_middle[JOYSTICK_NUM];

static int8_t   global_joysticks[JOYSTICK_NUM];

static uint32_t last_now=0;
static uint8_t  key_state[KEY_NUM];
static uint8_t  key_prev[KEY_NUM];
static uint32_t key_change_ms[KEY_NUM];

static const key_t global_konstant_key[KEY_NUM] =
{
  { GPIOA, GPIO_PIN_6  }, /* 0 */
  { GPIOA, GPIO_PIN_7  }, /* 1 */
  { GPIOB, GPIO_PIN_0  }, /* 2 */
  { GPIOB, GPIO_PIN_1  }, /* 3 */
  { GPIOB, GPIO_PIN_10 }, /* 4 */
  { GPIOB, GPIO_PIN_11 }, /* 5 */
  { GPIOB, GPIO_PIN_12 }, /* 6 */
  { GPIOB, GPIO_PIN_13 }, /* 7 */
  { GPIOA, GPIO_PIN_4  }, /* 8 */
  { GPIOA, GPIO_PIN_5  }, /* 9 */
};
static uint8_t ctrl_last = 0;
static uint32_t ctrl_ms  = 0;

static int8_t joystick_map(uint16_t raw, uint16_t middle,
  uint16_t span_negative,uint16_t span_positive)
{
  int32_t d = (int32_t)raw - (int32_t)middle;
  int32_t v;

  if (d >=  span_positive)
  {
    d =  span_positive;
    v = d * SPEED / span_positive;
  }
  else if (d <= -span_negative)
  {
    d = -span_negative;
    v = d * SPEED / span_negative;
  }
  else
  {
    if (d>=0)
    {
      v = d * SPEED / span_positive;
    }
    else
    {
      v = d * SPEED / span_negative;
    }
  }
  if (v >  SPEED) v =  SPEED;
  if (v < -SPEED) v = -SPEED;

  if (v > -JOYSTICK_DEADZONE && v < JOYSTICK_DEADZONE)
  {
    v = 0;
  }

  return (int8_t)v;
}
static void joystick_calibrate(void)
{
  uint32_t sum[JOYSTICK_NUM] = {0};
  uint16_t i, k;

  for (k = 0; k < 256; k++)
  {
    HAL_Delay(1);
    for (i = 0; i < JOYSTICK_NUM; i++)
    {
      sum[i] += global_adc[i];
    }
  }

  for (i = 0; i < JOYSTICK_NUM; i++)
  {
    global_middle[i] = (uint16_t)(sum[i] / 256u);
  }
}

static void key_scan(uint8_t raw[KEY_NUM])
{
  uint8_t i;

  for (i = 0; i < KEY_NUM; i++)
  {
    if (HAL_GPIO_ReadPin(global_konstant_key[i].port,
                         global_konstant_key[i].pin) == GPIO_PIN_RESET)
    {
      raw[i] = 1u;
    }
    else
    {
      raw[i] = 0u;
    }
  }
}

static void key_update(uint32_t now)
{
  uint8_t raw[KEY_NUM];
  uint8_t i;

  key_scan(raw);

  for (i = 0; i < KEY_NUM; i++)
  {
    if (raw[i] != key_prev[i])
    {
      key_change_ms[i] = now;
    }

    if ((raw[i] != key_state[i]) &&
        ((now - key_change_ms[i]) >= 40u))
    {
      key_state[i] = raw[i];
    }

    key_prev[i] = raw[i];
  }
}


void remote_init(void)
{
  HAL_ADCEx_Calibration_Start(&hadc1);

  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)global_adc, JOYSTICK_NUM);

  HAL_Delay(50);

  joystick_calibrate();

  last_now = HAL_GetTick();
}

void remote_poll(uint32_t now)
{
  static uint32_t t_send = 0;
  if ((now - last_now) >= 10u)
  {
    last_now = now;
    key_update(now);
  }

  if ((now - t_send) >= SEND_CYCLE)
  {
    uint16_t i;
    uint8_t  cmd = CMD_CONTROL;
    uint8_t  ctrl_now;
    uint8_t  ctrl_pulse;
    int8_t   s3  = 0;
    int8_t   s4  = 0;
    int8_t   wz  = 0;

    t_send = now;

    for (i = 0; i < JOYSTICK_NUM; i++)
    {
      global_joysticks[i] = joystick_map(global_adc[i], global_middle[i],
        joystick_span_negative[i],joystick_span_positive[i]);
    }

    if (key_state[KEY_CTRL])
    {
      ctrl_now = 1;
    }
    else
    {
      ctrl_now = 0;
    }

    if ((ctrl_now == 1) && (ctrl_last == 0) && ((now - ctrl_ms) >= 150u))
    {
      ctrl_pulse = 1;
      ctrl_ms = now;
    }
    else
    {
      ctrl_pulse = 0;
    }
    ctrl_last = ctrl_now;

    if (key_state[VR1])      { cmd = CMD_PARALLEL_UP; }
    if (key_state[VR2])      { cmd = CMD_PARALLEL_DOWN; }
    if (key_state[KEY_HOME]) { cmd = CMD_MIDST; }
    if (ctrl_pulse==1){cmd = CMD_CTRL;}

    if (key_state[KEY_RIGHT1]) { s3 =  S3_V; }
    if (key_state[KEY_RIGHT2]) { s3 = -S3_V; }
    if (key_state[KEY_A])  { s4 =  S4_V; }
    if (key_state[KEY_B])  { s4 = -S4_V; }

    if (key_state[KEY_LEFT1]) { wz = -WZ_W; }
    if (key_state[KEY_LEFT2]) { wz =  WZ_W; }

    rc_send(cmd,
            global_joysticks[3], global_joysticks[2], s3, s4,
            (int8_t)(-global_joysticks[0]),
            (int8_t)( global_joysticks[1]),
            wz);
  }
}