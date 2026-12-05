//
// Created by tingcheng on 2026/12/5.
//
#include "lora.h"
#include "main.h"
#include "usart.h"

static uint8_t global_sequence;

/* 0xAA 0x55  CMD    SEQ    S1   S2   S3   S4   VX   VY   WZ   CHK */
void rc_send(uint8_t cmd,int8_t s1, int8_t s2, int8_t s3, int8_t s4,
                    int8_t vx, int8_t vy, int8_t wz)
{
  uint8_t b[RC_FRAME_LEN];
  uint8_t chk;
  uint8_t i;

  b[0]  = 0xAA;
  b[1]  = 0x55;
  b[2]  = cmd;
  b[3]  = global_sequence++;
  b[4]  = (uint8_t)s1;
  b[5]  = (uint8_t)s2;
  b[6]  = (uint8_t)s3;
  b[7]  = (uint8_t)s4;
  b[8]  = (uint8_t)vx;
  b[9]  = (uint8_t)vy;
  b[10] = (uint8_t)wz;

  chk = 0;
  for (i = 2; i <= 10; i++)
  {
    chk ^= b[i];
  }
  b[11] = chk;

  HAL_UART_Transmit(&huart1, b, RC_FRAME_LEN, 50);
}