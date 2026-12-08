#ifndef COMPETITION_AUTO_TASK_H
#define COMPETITION_AUTO_TASK_H
typedef enum {
    AUTO_WAIT_ROUTE=0,
    AUTO_SELECT_ROUTE,
    AUTO_LINE_1,
    AUTO_WAIT_GREEN,
    AUTO_CROSS_TUNNEL,
    AUTO_LINE_2,
    AUTO_DONE,
}AutoState;

#include"main.h"



void Auto_Init(void);
void Auto_Update(void);
uint8_t Auto_IsDone(void);
void Auto_ForceDone(void);




#endif //COMPETITION_AUTO_TASK_H
