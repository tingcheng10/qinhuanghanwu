//
// Created by tingcheng on 2026/12/5.
//

#ifndef YAOKONG_LORA_H
#define YAOKONG_LORA_H

#include <stdint.h>

void rc_send(uint8_t cmd, int8_t s1, int8_t s2, int8_t s3, int8_t s4,
             int8_t vx, int8_t vy, int8_t wz);

#endif //YAOKONG_LORA_H
