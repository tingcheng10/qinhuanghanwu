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

static uint16_t global_adc[JOYSTICK_NUM];

static uint16_t global_middle[JOYSTICK_NUM];

static int8_t   global_joysticks[JOYSTICK_NUM];

static uint32_t last_now=0;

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

static uint16_t global_key;
static uint16_t global_key_raw;
static uint8_t global_key_hold;

static int8_t joystick_map(uint16_t raw, uint16_t middle)
{
  int32_t d = (int32_t)raw - (int32_t)middle;
  int32_t v;

  if (d >  2047) d =  2047;
  if (d < -2048) d = -2048;

  v = d * SPEED / 2048;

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


static uint16_t key_scan(void)
{
  uint16_t m = 0;
  uint8_t i;

  for (i = 0; i < KEY_NUM; i++)
  {
    if (HAL_GPIO_ReadPin(global_konstant_key[i].port,
      global_konstant_key[i].pin) == GPIO_PIN_RESET)
    {
      m |= (uint16_t)(1u << i);
    }
  }
  return m;
}

static void key_update(void)
{
  uint16_t raw = key_scan();

  if (raw == global_key_raw)
  {
    if (global_key_hold < 3)
    {
      global_key_hold++;
    }
  }
  else
  {
    global_key_raw  = raw;
    global_key_hold = 0;
  }

  if (global_key_hold >= 2)
  {
    global_key = raw;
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
    key_update();
  }

  if ((now - t_send) >= SENDCYCLE)
  {
    uint16_t i;
    uint8_t  cmd = CMD_CONTROL;
    int8_t   s3  = 0;
    int8_t   s4  = 0;
    int8_t   wz  = 0;

    t_send = now;

    for (i = 0; i < JOYSTICK_NUM; i++)
    {
      global_joysticks[i] = joystick_map(global_adc[i], global_middle[i]);
    }

    if (global_key & (1u << VR1))      { cmd = CMD_PARALLEL_UP; }
    if (global_key & (1u << VR2))      { cmd = CMD_PARALLEL_DOWN; }
    if (global_key & (1u << KEY_HOME)) { cmd = CMD_MIDST; }
    if (global_key & (1u << KEY_STOP)) { cmd = CMD_STOP; }


    if (global_key & (1u << KEY_RIGHT1)) { s3 =  S3_V; }
    if (global_key & (1u << KEY_RIGHT2)) { s3 = -S3_V; }
    if (global_key & (1u << KEY_A))  { s4 =  S4_V; }
    if (global_key & (1u << KEY_B))  { s4 = -S4_V; }

    if (global_key & (1u << KEY_LEFT1)) { wz = -WZ_W; }
    if (global_key & (1u << KEY_LEFT2)) { wz =  WZ_W; }

    rc_send(cmd,
            global_joysticks[3], global_joysticks[2], s3, s4,
            (int8_t)(-global_joysticks[1]),
            (int8_t)( global_joysticks[0]),
            wz);
  }
}