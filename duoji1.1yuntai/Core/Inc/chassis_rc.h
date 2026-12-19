//
// Created by tingcheng on 2026/12/5.
//

#ifndef DUOJI1_1YUNTAI_CHASSIS_RC_H
#define DUOJI1_1YUNTAI_CHASSIS_RC_H

#include "main.h"

#define VX_SIGN   (-1.0f)
#define VY_SIGN   (-1.0f)
#define WZ_SIGN   (-1.0f)

void chassis_rc_update(uint32_t now);
void Auto_ToggleMode(void);
void chassis_rc_reset(void);

#endif //DUOJI1_1YUNTAI_CHASSIS_RC_H
