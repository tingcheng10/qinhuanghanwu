#ifndef LINE_H
#define LINE_H
#define LINE_ALL_WHITE  0x00

#include "main.h"

uint8_t Line_Read(void);
#define LINE_BLACK_LEVEL   1
int8_t Line_GetError(uint8_t v);
int8_t Line_GetErrorRight(uint8_t v);
int8_t Line_GetErrorLeft(uint8_t v);
#endif