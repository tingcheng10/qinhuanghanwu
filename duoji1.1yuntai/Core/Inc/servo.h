//
// Created by tingcheng on 2026/12/4.
//

#ifndef DUOJI1_1YUNTAI_SERVO_H
#define DUOJI1_1YUNTAI_SERVO_H

#include <stdint.h>

void     servo_send(const char *s);
void     servo_send_dma(const char *s);
void     servo_flush(void);
uint16_t servo_read(char *buf, uint16_t max, uint32_t ms);
void     servo_ask(const char *cmd, char *buf, uint16_t max, uint32_t ms);
void     servo_move(uint8_t id, uint16_t pos, uint16_t time_ms);


#endif //DUOJI1_1YUNTAI_SERVO_H
