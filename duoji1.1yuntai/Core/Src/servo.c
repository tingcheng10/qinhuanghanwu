//
// Created by tingcheng on 2026/12/4.
//
#include "servo.h"
#include "main.h"
#include <string.h>
#include <stdio.h>

extern UART_HandleTypeDef huart1;

static char servo_tx_dma[96];

void servo_send(const char *s)
{
  HAL_UART_Transmit(&huart1, (uint8_t *) s,
    (uint16_t) strlen(s), 20);
}

void servo_send_dma(const char *s)
{
  size_t n = strlen(s);

  if (n == 0u || n > sizeof servo_tx_dma)
  {
    return;
  }
  if (huart1.gState != HAL_UART_STATE_READY)
  {
    return;
  }

  memcpy(servo_tx_dma, s, n);
  HAL_UART_Transmit_DMA(&huart1,
    (uint8_t *) servo_tx_dma, (uint16_t) n);
}

void servo_flush(void)
{
  uint8_t c;
  uint16_t n = 0;

  while ((n<128u)&&HAL_UART_Receive(&huart1, &c,
    1, 1) == HAL_OK)
  {
    n++;
  }
  __HAL_UART_CLEAR_OREFLAG(&huart1);
}

uint16_t servo_read(char *buf,
  uint16_t max, uint32_t ms)

{
  uint8_t c;
  uint16_t n = 0;
  uint32_t last_time = HAL_GetTick();

  while ((HAL_GetTick() - last_time) < ms
    && n < (uint16_t) (max - 1))

  {
    if (HAL_UART_Receive(&huart1, &c,
      1, 1) == HAL_OK)

    {
      buf[n++] = (char) c;
      if ((char)c == '!')
      {
        break;
      }
    }
  }
  buf[n] = '\0';
  return n;
}

void servo_ask(const char *cmd,
  char *buf, uint16_t max, uint32_t ms)

{
  servo_flush();
  servo_send(cmd);
  servo_flush();
  servo_read(buf, max, ms);
}

void servo_move(uint8_t id,
  uint16_t pos, uint16_t time_ms)

{
  char cmd[24];
  snprintf(cmd, sizeof cmd,
    "#%03uP%04uT%04u!", (unsigned) id,
    (unsigned) pos, (unsigned) time_ms);

  servo_send_dma(cmd);
}
