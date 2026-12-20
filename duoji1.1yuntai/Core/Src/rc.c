//
// Created by tingcheng on 2026/12/4.
//
#include "rc.h"
#include "main.h"

extern UART_HandleTypeDef huart3;
extern void rc_on_frame(const uint8_t *f);

static uint8_t  rc_rx[RC_RX_SIZE];
static uint16_t rc_rx_read = 0;
static uint8_t  global_remote_frame[RC_LEN];
static uint8_t  global_remote_frame_index = 0;

static void rc_feed(uint8_t b);

void rc_init(void)
{
  rc_rx_read = 0;
  global_remote_frame_index = 0;

  if (HAL_UART_Receive_DMA(&huart3, rc_rx, RC_RX_SIZE) != HAL_OK)
  {
    Error_Handler();
  }
}

void rc_poll(void)
{
  if (huart3.RxState != HAL_UART_STATE_BUSY_RX)
  {
    HAL_UART_AbortReceive(&huart3);

    __HAL_UART_CLEAR_OREFLAG(&huart3);
    __HAL_UART_CLEAR_FEFLAG(&huart3);
    __HAL_UART_CLEAR_NEFLAG(&huart3);
    __HAL_UART_CLEAR_PEFLAG(&huart3);

    if (HAL_UART_Receive_DMA(&huart3, rc_rx, RC_RX_SIZE) == HAL_OK)
    {
      rc_rx_read = 0;
      global_remote_frame_index = 0;
    }
    else
    {
      return;
    }
  }

  uint16_t w = (uint16_t) ((RC_RX_SIZE
    - __HAL_DMA_GET_COUNTER(huart3.hdmarx))
    % RC_RX_SIZE);

  while (rc_rx_read != w)
  {
    rc_feed(rc_rx[rc_rx_read]);
    rc_rx_read = (uint16_t) ((rc_rx_read + 1) % RC_RX_SIZE);
  }
}

static void rc_feed(uint8_t b)
{
  if (global_remote_frame_index == 0)
  {
    if (b == 0xFA)
    {
      global_remote_frame[global_remote_frame_index++] = b;
    }
    return;
  }

  if (global_remote_frame_index == 1)
  {
    if (b == 0xFA)
    {


    }
    else if (b == 0x30)
    {
      global_remote_frame[global_remote_frame_index++] = b;
    }
    else
    {
      global_remote_frame_index = 0;
    }
    return;
  }
    global_remote_frame[global_remote_frame_index++] = b;

    if (global_remote_frame_index == RC_LEN)
    {
      uint8_t chk = 0;
      uint8_t i;

      for (i = 2; i <= 10; i++)
      {
        chk ^= global_remote_frame[i];
      }
      if (chk == global_remote_frame[11])
      {
        rc_on_frame(global_remote_frame);
      }

      global_remote_frame_index = 0;
    }
}