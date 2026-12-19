//
// Created by Ricardo on 2026/11/23.
//

#ifndef COMPETITION_ENCODER_H
#define COMPETITION_ENCODER_H
#include "main.h"

void Encoder_Init(void);
float Encoder_GetSpeed(uint8_t id);

/* 调试用：四个编码器的原始值与增量 */
extern volatile uint16_t chassis_enc_raw[4];
extern volatile int16_t  chassis_enc_delta[4];

#endif //COMPETITION_ENCODER_H
