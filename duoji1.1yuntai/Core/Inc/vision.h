#ifndef COMPETITION_VISION_H
#define COMPETITION_VISION_H

#define VISION_HEAD_1 0xFF
#define VISION_HEAD_2 0xAA
#define VISION_HEAD_3 0x01
#define VISION_TAIL_1 0x0D
#define VISION_TAIL_2 0x0A
#define VISION_LIGHT_NONE 0
#define VISION_LIGHT_RED 1
#define VISION_LIGHT_GREEN 2
#define VISION_LIGHT_YELLOW 3

#include "main.h"

void Vision_Init(void);
uint8_t  Vision_GetRoute(void);
uint8_t  Vision_GetColor(void);



#endif //COMPETITION_VISION_H
