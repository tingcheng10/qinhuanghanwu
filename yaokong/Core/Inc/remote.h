//
// Created by tingcheng on 2026/12/5.
//

#ifndef YAOKONG_REMOTE_H
#define YAOKONG_REMOTE_H

#include <stdint.h>

void remote_init(void);

void remote_poll(uint32_t now);

#endif //YAOKONG_REMOTE_H