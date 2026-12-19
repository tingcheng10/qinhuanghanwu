//
// Created by tingcheng on 2026/12/4.
//

#ifndef DUOJI1_1YUNTAI_ARM_H
#define DUOJI1_1YUNTAI_ARM_H

#include <stdint.h>
#include "main.h"

extern uint8_t global_homing;
uint8_t servo_read_position(uint8_t id, uint16_t *pos);

typedef struct {
  uint8_t id;
  uint16_t pwmmin;
  uint16_t pwmmax;
  uint16_t home;
} joint_t;

void     arm_sync(uint16_t time_ms);
void     arm_read_all(void);
void     arm_start_home(void);
void     arm_stop_speeds(void);
void     arm_update(uint32_t now);
void     rc_on_frame(const uint8_t *f);
void     gimbal_set_mode(void);
void     gimbal_to(uint8_t id, float deg);
void     servo_set_id(uint8_t old_id, uint8_t new_id);
void     arm_home(void);


#endif //DUOJI1_1YUNTAI_ARM_H
