#include "main.h"
#include "pid.h"
#include "auto_task.h"

#include <stdatomic.h>

#include  "chassic.h"
#include "line.h"
#include "vision.h"

/*总控*/
#define AUTO_TOTAL_TIME 60000
#define AUTO_SIDE  -1  //1为蓝方 -1为红方
#define AUTO_DEBUG  0 //1是调试 0是比赛
#define AUTO_DEBUG_ROUTE  3 //调试路线

/*速度*/
#define AUTO_SELECT_SPEED_W 2.5f //开局十字路口选路速度
#define AUTO_FAST_SPEED 0.23f    //正常循迹走直线的速度
#define AUTO_ROUTE2_SPEED 0.19f  //2号线方波直道速度
#define AUTO_LINE_SPEED 0.13f    //循迹走稍微弯一点的线的速度
#define AUTO_CURVE_SPEED 0.08f   //弯道速度
#define AUTO_CIRCLE_SPEED 0.20f  //在圆环里的速度
#define AUTO_TUNNEL_SPEED 0.28f  //冲隧道时的速度可以大一点
#define AUTO_DASH_SPEED   0.33f  //最后冲刺

/*PID*/
#define KP 0.075f
#define KI 0.00f
#define KD 0.008f
#define MAX_OUT  4.0f
#define MAX_INTEGRAL 20.0f
#define CIRCLE_KP 0.030f  //为了转圈圆滑的kp系数

/*起步*/
#define START_LEAVE_DISTANCE 0.14f   //开局冲出方框到压到十字
#define CROSS_ADV_DISTANCE 0.07f     //压到十字后往前微调 车中心到十字

/*绕园*/
#define CIRCLE_LAP_YAW 340.0f        //绕园时绕到多少度出去
#define CIRCLE_EXIT_DISTANCE 0.16f   //出圆环逃离圆环的距离

/*隧道*/
#define TUNNEL_CROSS_DISTANCE 0.95f   //冲隧道距离



static uint32_t auto_start_time=0;
static PID_Data line_pid;
static AutoState auto_state=AUTO_WAIT_ROUTE;
static uint8_t target_route;
static uint32_t state_start_time = 0;
static uint8_t green_cnt = 0;
static uint8_t red_cnt = 0;
static uint8_t seen_red = 0;
static uint8_t route3_recover = 0;

typedef enum {
    TRACK_NORMAL=0,
    TRACK_RIGHT,
    TRACK_LEFT,
}AUTO_TRACK;

static void Auto_setstate(AutoState auto_state_next) {
    auto_state = auto_state_next;
    chassis_dist=0;
    chassis_yaw=0;
    state_start_time = HAL_GetTick();
    green_cnt = 0;
    red_cnt = 0;
    seen_red = 0;
    route3_recover = 0;
}
static float Auto_AbsFloat(float f) {
    return (f>0)?f:-f;
}
static void Auto_Track(const uint8_t s[5], AUTO_TRACK mode, float max_vx) {
    int8_t e=0;
    int8_t abs_e=0;
    float vx=0;
    float wz=0;

    if (mode==TRACK_LEFT) {
        e=(AUTO_SIDE==1)?Line_GetErrorLeft(s):Line_GetErrorRight(s);
    }else if (mode==TRACK_RIGHT) {
        e=(AUTO_SIDE==1)?Line_GetErrorRight(s):Line_GetErrorLeft(s);
    }else e=Line_GetError(s);

    abs_e=(e>0)?e:-e;
    if (abs_e==0) {
        vx=max_vx;
    }else if (abs_e<50) {
        vx=AUTO_LINE_SPEED;
    }else if (abs_e<100) {
        vx=AUTO_CURVE_SPEED;
    }else vx=0;

    if (vx>max_vx) {vx=max_vx;}
    wz=PID_Calc(&line_pid,0.0f, (float)e);
    Chassis_SetSpeed(vx,0.0f,wz);
}

static void Auto_TrackFast(const uint8_t s[5], float max_vx) {
    int8_t e = Line_GetError(s);
    int8_t abs_e = (e > 0) ? e : -e;
    float vx = 0.0f;
    float wz = 0.0f;

    if (abs_e == 0) {
        vx = max_vx;
    } else if (abs_e < 50) {
        vx = max_vx * 0.85f;
    } else if (abs_e < 100) {
        vx = AUTO_LINE_SPEED;
    } else {
        vx = 0.0f;
    }

    if (vx > max_vx) {
        vx = max_vx;
    }
    wz = PID_Calc(&line_pid, 0.0f, (float)e);
    Chassis_SetSpeed(vx, 0.0f, wz);
}

static void Auto_TrackCircle(const uint8_t s[5], AUTO_TRACK mode) {            //为圆环单独写的一套pid使其可以自然顺滑
    int8_t e = 0;
    int8_t abs_e = 0;
    float vx = 0.0f;
    float wz = 0.0f;

   if (mode==TRACK_LEFT) {
       e=(AUTO_SIDE==1)?Line_GetErrorLeft(s):Line_GetErrorRight(s);
   }else if (mode==TRACK_RIGHT) {
       e=(AUTO_SIDE==1)?Line_GetErrorRight(s):Line_GetErrorLeft(s);
   }
    abs_e = (e > 0) ? e : -e;
    vx = (abs_e >= 100) ? 0.08f : AUTO_CIRCLE_SPEED;   //让vx不要停下来 达到柔和的效果
    wz = -CIRCLE_KP * (float)e;  //单纯kp的pid 因为正常kp太大 需要一个柔和的都kp
    Chassis_SetSpeed(vx, 0.0f, wz);


}
void Auto_Init(void) {
    PID_Init(&line_pid,KP,KI,KD,MAX_OUT,MAX_INTEGRAL);
    Line_Reset();
    auto_start_time=HAL_GetTick();
    if (AUTO_DEBUG) {
        target_route = AUTO_DEBUG_ROUTE;
        Auto_setstate(AUTO_LEAVE_START);
    }else {
        target_route = 0;
        Auto_setstate(AUTO_WAIT_ROUTE);
    }
}
uint8_t  Auto_IsDone(void) {
    if (auto_state==AUTO_DONE) {
        return 1;
    }else return 0;

}
void Auto_ForceDone(void) {
    Auto_setstate(AUTO_DONE);
    Chassis_SetSpeed(0.0f,0.0f,0.0f);
}
void Auto_Update(void) {
    uint8_t s[5];
    uint8_t route=0;
    float wz=0;
    if (auto_state != AUTO_WAIT_ROUTE && HAL_GetTick()-auto_start_time>AUTO_TOTAL_TIME) {
        Auto_setstate(AUTO_DONE);
    }
    Line_Read(s);
    switch (auto_state) {
        case AUTO_WAIT_ROUTE:
            Chassis_SetSpeed(0.0f,0.0f,0.0f);
            route=Vision_GetRoute();
            if (route>=1 && route<=3) {
                target_route=route;
                auto_start_time=HAL_GetTick();
                Auto_setstate(AUTO_LEAVE_START);
            }
            break;

            case AUTO_LEAVE_START:
            Chassis_SetSpeed(AUTO_LINE_SPEED,0.0f,0.0f);
             if (chassis_dist>=START_LEAVE_DISTANCE) {
                 Auto_setstate(AUTO_TO_CROSS);
             }
            break;

            case AUTO_TO_CROSS:
            if (Line_IsCross(s)) {
             Chassis_SetSpeed(AUTO_LINE_SPEED,0.0f,0.0f);
                Auto_setstate(AUTO_CROSS_ADV);
            }else Auto_Track(s,TRACK_NORMAL,AUTO_LINE_SPEED);
            break;
            case AUTO_CROSS_ADV:
            Chassis_SetSpeed(AUTO_LINE_SPEED,0.0f,0.0f);
            if (chassis_dist>=CROSS_ADV_DISTANCE) {
                if (target_route==2) {
                    PID_Reset(&line_pid);
                    Line_Reset();
                    Auto_setstate(AUTO_ROUTE_RUN);
                }else Auto_setstate(AUTO_TURN_ROUTE);
            }
            break;
            case AUTO_TURN_ROUTE:
            wz = (target_route == 1) ? (-AUTO_SELECT_SPEED_W * AUTO_SIDE) : (AUTO_SELECT_SPEED_W * AUTO_SIDE);
            Chassis_SetSpeed(0.0f, 0.0f, wz);
            if ((Auto_AbsFloat(chassis_yaw) >= 30.0f && s[2] == LINE_BLACK) || Auto_AbsFloat(chassis_yaw) >= 90.0f) {
                PID_Reset(&line_pid);
                Line_Reset();
                Auto_setstate(AUTO_ROUTE_RUN);
            }
            break;
            case AUTO_ROUTE_RUN:
            if (route3_recover) {
                Chassis_SetSpeed(0.0f, 0.0f, AUTO_SELECT_SPEED_W * AUTO_SIDE);
                if ((Auto_AbsFloat(chassis_yaw) >= 60.0f && s[2] == LINE_BLACK) ||
                    Auto_AbsFloat(chassis_yaw) >= 150.0f ||
                    (HAL_GetTick() - state_start_time >= 1500u)) {
                    PID_Reset(&line_pid);
                    Line_Reset();
                    Auto_setstate(AUTO_MERGE_PASS);
                }
                break;
            }
            Auto_Track(s,TRACK_NORMAL,(target_route == 2) ? AUTO_ROUTE2_SPEED : AUTO_FAST_SPEED);
            float merge_dist = (target_route == 3) ? 1.20f : 1.4f;
            if (chassis_dist >= merge_dist && Line_IsBothSides(s)) {
                Auto_setstate(AUTO_MERGE_PASS);
            } else if (target_route == 3 && chassis_dist >= 0.90f && ((-chassis_yaw * (float)AUTO_SIDE) >= 185.0f)) {
                route3_recover = 1;
                chassis_yaw = 0;
                state_start_time = HAL_GetTick();
                Chassis_SetSpeed(0.0f, 0.0f, AUTO_SELECT_SPEED_W * AUTO_SIDE);
            }
            break;

            case AUTO_MERGE_PASS:
            if (target_route==1) {
                Auto_Track(s,TRACK_RIGHT,AUTO_LINE_SPEED);
            }else if (target_route==3) {
                Auto_Track(s,TRACK_LEFT,AUTO_LINE_SPEED);
            }else Auto_Track(s,TRACK_NORMAL,AUTO_LINE_SPEED);
            uint8_t black_cnt=Line_CountBlack(s);
            float pass_dist = (target_route == 3) ? 0.16f : 0.1f;
            if (chassis_dist >= pass_dist && !Line_IsBothSides(s) && black_cnt >= 1 && black_cnt <= 2) {
                Auto_setstate(AUTO_CIRCLE_LAP);

            }
            break;

            case AUTO_CIRCLE_LAP:
            Auto_TrackCircle(s,TRACK_RIGHT);
            if (Auto_AbsFloat(chassis_yaw) >= CIRCLE_LAP_YAW) {
                PID_Reset(&line_pid);
                Auto_setstate(AUTO_CIRCLE_EXIT);
            }
            break;

            case AUTO_CIRCLE_EXIT:
            Auto_Track(s,TRACK_LEFT,AUTO_LINE_SPEED);
            if (chassis_dist >= CIRCLE_EXIT_DISTANCE) {
                Auto_setstate(AUTO_TO_CORNER);
            } else if (chassis_dist >= 0.04f && Line_CountBlack(s) == 0) {
                const uint8_t corner_s[5] = {
                    (AUTO_SIDE == 1) ? LINE_BLACK : LINE_WHITE,
                    (AUTO_SIDE == 1) ? LINE_BLACK : LINE_WHITE,
                    LINE_BLACK,
                    (AUTO_SIDE == 1) ? LINE_WHITE : LINE_BLACK,
                    (AUTO_SIDE == 1) ? LINE_WHITE : LINE_BLACK
                };
                Line_GetError(corner_s);
                PID_Reset(&line_pid);
                Auto_setstate(AUTO_TO_CORNER);
            }
            break;
            case AUTO_TO_CORNER:
            Auto_Track(s,TRACK_NORMAL,AUTO_LINE_SPEED);
            if ((Auto_AbsFloat(chassis_yaw) >= 70.0f && (s[1] == LINE_BLACK || s[2] == LINE_BLACK || s[3] == LINE_BLACK)) ||
                Auto_AbsFloat(chassis_yaw) >= 110.0f) {
                Chassis_SetSpeed(0.0f,0.0f,0.0f);
                PID_Reset(&line_pid);
                Line_Reset();
                Auto_setstate(AUTO_WAIT_GREEN);
            }
            break;
            case AUTO_TO_TUNNEL:
            Auto_Track(s,TRACK_NORMAL,AUTO_FAST_SPEED);
            if (chassis_dist >= 0.60f || (chassis_dist >= 0.40f && Line_CountBlack(s) == 0)) {
                Chassis_SetSpeed(0.0f,0.0f,0.0f);
                PID_Reset(&line_pid);
                Line_Reset();
                Auto_setstate(AUTO_WAIT_GREEN);

            }
            break;
            case AUTO_WAIT_GREEN:
            Chassis_SetSpeed(0.0f,0.0f,0.0f);
            if (AUTO_DEBUG) {
                PID_Reset(&line_pid);
                Line_Reset();
                Auto_setstate(AUTO_CROSS_TUNNEL);
            } else if (HAL_GetTick() - state_start_time >= 200) {
                uint8_t color = Vision_GetColor();
                if (!seen_red) {
                    if (color == VISION_LIGHT_RED) {
                        if (red_cnt < 255) {
                            red_cnt++;
                        }
                        if (red_cnt >= 30) {
                            seen_red = 1;
                            green_cnt = 0;
                        }
                    } else {
                        red_cnt = 0;
                    }
                    if (HAL_GetTick() - state_start_time >= 15000) {
                        seen_red = 1;
                        green_cnt = 0;
                    }
                } else {
                    if (color == VISION_LIGHT_GREEN) {
                        if (green_cnt < 255) {
                            green_cnt++;
                        }
                    } else {
                        green_cnt = 0;
                    }
                    if (green_cnt >= 15) {
                        PID_Reset(&line_pid);
                        Line_Reset();
                        Auto_setstate(AUTO_CROSS_TUNNEL);
                    }
                }
            }
            break;
            case AUTO_CROSS_TUNNEL:
            Auto_TrackFast(s,AUTO_TUNNEL_SPEED);
            if (chassis_dist >= TUNNEL_CROSS_DISTANCE) {
                PID_Reset(&line_pid);
                Line_Reset();
                Auto_setstate(AUTO_LINE2_CORNER);
            }
            break;
            case AUTO_LINE2_CORNER:
            Auto_Track(s,TRACK_NORMAL,AUTO_LINE_SPEED);
            if ((Auto_AbsFloat(chassis_yaw) >= 70.0f && (s[1] == LINE_BLACK || s[2] == LINE_BLACK || s[3] == LINE_BLACK)) ||
                Auto_AbsFloat(chassis_yaw) >= 105.0f) {
                PID_Reset(&line_pid);
                Auto_setstate(AUTO_LINE2_DASH);
            }
            break;
            case AUTO_LINE2_DASH:
            if (Line_CountBlack(s) >=4 ) {
                Chassis_SetSpeed(0.0f, 0.0f, 0.0f);
                Auto_setstate(AUTO_DONE);
            }else if (Line_CountBlack(s) ==0 ) {
                Chassis_SetSpeed(AUTO_DASH_SPEED, 0.0f, 0.0f);
            }else Auto_TrackFast(s,AUTO_DASH_SPEED);
            break;
            case AUTO_DONE:
            Chassis_SetSpeed(0.0f,0.0f,0.0f);
            break;
            default:
            Chassis_SetSpeed(0.0f,0.0f,0.0f);




    }Chassis_SendSpeed();


}