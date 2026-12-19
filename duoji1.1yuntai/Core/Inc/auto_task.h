#ifndef COMPETITION_AUTO_TASK_H
#define COMPETITION_AUTO_TASK_H
typedef enum {
    AUTO_WAIT_ROUTE=0,
    AUTO_LEAVE_START,
    AUTO_TO_CROSS,
    AUTO_CROSS_ADV,
    AUTO_TURN_ROUTE,
    AUTO_ROUTE_RUN,
    AUTO_MERGE_PASS,
    AUTO_CIRCLE_LAP,
    AUTO_CIRCLE_EXIT,
    AUTO_TO_CORNER,
    AUTO_TO_TUNNEL,
    AUTO_WAIT_GREEN,
    AUTO_CROSS_TUNNEL,
    AUTO_LINE2_CORNER,
    AUTO_LINE2_DASH,
    AUTO_DONE,
}AutoState;




#include"main.h"



void Auto_Init(void);
void Auto_Update(void);
uint8_t Auto_IsDone(void);
void Auto_ForceDone(void);




#endif //COMPETITION_AUTO_TASK_H
