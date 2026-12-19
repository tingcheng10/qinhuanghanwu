#ifndef LINE_H
#define LINE_H

#include "main.h"

void Line_Read(uint8_t  s[5]);
#define LINE_BLACK   1
#define LINE_WHITE  0
int8_t Line_GetError(const uint8_t s[5]);
int8_t Line_GetErrorRight(const uint8_t s[5]);
int8_t Line_GetErrorLeft(const uint8_t s[5]);
void Line_Reset(void);
uint8_t Line_CountBlack(const uint8_t s[5]);
uint8_t Line_IsBothSides(const uint8_t s[5]);
uint8_t Line_IsCross(const uint8_t s[5]);
#endif