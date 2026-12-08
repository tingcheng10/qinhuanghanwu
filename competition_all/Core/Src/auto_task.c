#include "main.h"
#include "pid.h"
#include "auto_task.h"
#include  "chassic.h"
#include  "motor.h"
#include "line.h"
#include "usart.h"
#include "encoder.h"
#include "vision.h"



#define AUTO_TOTAL_TIME_MS 60000
#define AUTO_SELECT_TIME_MS 800
#define AUTO_FAST_SPEED   0.20f
#define AUTO_LINE_SPEED   0.14f
#define AUTO_CIRCLE_SPEED 0.13f
#define AUTO_TURN_SPEED   0.00f
#define AUTO_TUNNEL_SPEED 0.28f
#define AUTO_DASH_SPEED   0.24f
#define AUTO_LINE_KP 0.045f
#define AUTO_LINE_KI 0.00f
#define AUTO_LINE_KD 0.008f
#define AUTO_MAX_OUT 2.5f
#define AUTO_MAX_INTEGRAL 20.0f
#define AUTO_SELECT_WZ 2.5f
#define AUTO_FIELD_SIDE 1
#define AUTO_CROSS_ADV_DIST 0.06f
#define AUTO_SELECT_MIN_YAW 30.0f
#define ROUTE1_MERGE_MIN_DIST 1.25f
#define ROUTE1_MERGE_PASS_DIST 0.10f
#define ROUTE3_LEFT_DIST 1.05f
#define CIRCLE_START_DIST_1 1.75f
#define CIRCLE_START_DIST_2 1.70f
#define CIRCLE_START_DIST_3 1.54f
#define CIRCLE_LAP_DIST_1 0.76f
#define CIRCLE_LAP_DIST_2 0.76f
#define CIRCLE_LAP_DIST_3 0.78f
#define CIRCLE_OUT_DIST   0.14f
#define TUNNEL_CORNER_YAW 45.0f
#define TUNNEL_STOP_DIST  0.60f
#define TUNNEL_CROSS_DIST 0.55f


static uint32_t auto_start_time;
static uint32_t auto_state_time;
static PID_Data line_pid;
static AutoState auto_state = AUTO_WAIT_ROUTE;
static uint8_t target_route = 0;
static uint8_t select_step = 0;
static float select_mark_dist = 0.0f;
static float select_mark_yaw = 0.0f;
static uint8_t circle_step = 0;
static float circle_mark_yaw = 0.0f;
static float circle_mark_dist = 0.0f;
static float tunnel_mark_dist = 0.0f;
static uint8_t line2_step = 0;
static float line2_mark_yaw = 0.0f;
static uint8_t merge_step = 0;
static float merge_mark_dist = 0.0f;


void Auto_Init(void) {
      PID_Init(&line_pid,AUTO_LINE_KP,AUTO_LINE_KI,AUTO_LINE_KD,AUTO_MAX_OUT,AUTO_MAX_INTEGRAL);
      auto_state = AUTO_SELECT_ROUTE;
      target_route = 1
      ;
      auto_start_time = HAL_GetTick();
      auto_state_time = auto_start_time;
      chassis_dist = 0.0f;
      chassis_yaw = 0.0f;
      select_step = 0;
      circle_step = 0;
      tunnel_mark_dist = 0.0f;
      line2_step = 0;
      merge_step = 0;
}
uint8_t Auto_IsDone(void) {
      if (auto_state==AUTO_DONE) {
            return 1;
      }else return 0;
}
void Auto_ForceDone(void) {
      auto_state = AUTO_DONE;
      Chassis_SetSpeed(0.0f, 0.0f, 0.0f);
}

void Auto_Update(void) {
      uint32_t current_time = HAL_GetTick();
      uint8_t route=0;
      float wz=0;
      float vx=AUTO_LINE_SPEED;
      uint8_t v = 0;
      int8_t e = 0;
      if (current_time-auto_start_time>AUTO_TOTAL_TIME_MS) {
            auto_state = AUTO_DONE;
      }
      switch (auto_state) {
            case AUTO_WAIT_ROUTE:
                  Chassis_SetSpeed(0.0f,0.0f,0.0f);
                  route=Vision_GetRoute();
                  if (route>=1&&route<=3) {
                        target_route=route;
                        auto_state_time = current_time;
                        auto_state = AUTO_SELECT_ROUTE;
                        select_step = 0;
                  }

                  break;
                  case AUTO_SELECT_ROUTE:
                  v = Line_Read();
                  if (select_step == 0) {
                        Chassis_SetSpeed(AUTO_LINE_SPEED, 0.0f, 0.0f);
                        if (chassis_dist >= 0.14f) {
                              select_step = 1;
                        }
                  } else if (select_step == 1) {
                        if ((v & 0x07) == 0x07 || (v & 0x1C) == 0x1C || ((v & 0x18) && (v & 0x03))) {
                              select_mark_dist = chassis_dist;
                              select_step = 2;
                              Chassis_SetSpeed(AUTO_LINE_SPEED, 0.0f, 0.0f);
                        } else {
                              e = Line_GetError(v);
                              wz = PID_Calc(&line_pid, 0.0f, e);
                              Chassis_SetSpeed(AUTO_LINE_SPEED, 0.0f, wz);
                        }
                  } else if (select_step == 2) {
                        float adv_dist = (target_route == 2) ? 0.09f : AUTO_CROSS_ADV_DIST;
                        Chassis_SetSpeed(AUTO_LINE_SPEED, 0.0f, 0.0f);
                        if (chassis_dist - select_mark_dist >= adv_dist) {
                              if (target_route == 2) {
                                    PID_Reset(&line_pid);
                                    chassis_dist = 0.0f;
                                    chassis_yaw = 0.0f;
                                    circle_step = 0;
                                    merge_step = 0;
                                    auto_state_time = current_time;
                                    auto_state = AUTO_LINE_1;
                              } else {
                                    select_mark_yaw = chassis_yaw;
                                    select_step = 3;
                              }
                        }
                  } else if (select_step == 3) {
                        float yaw_diff;
                        if (target_route == 1) {
                              wz = -AUTO_SELECT_WZ * AUTO_FIELD_SIDE;
                        } else {
                              wz = AUTO_SELECT_WZ * AUTO_FIELD_SIDE;
                        }
                        Chassis_SetSpeed(0.0f, 0.0f, wz);
                        yaw_diff = chassis_yaw - select_mark_yaw;
                        if (yaw_diff < 0.0f) {
                              yaw_diff = -yaw_diff;
                        }
                        if ((yaw_diff >= AUTO_SELECT_MIN_YAW && (((v >> 2) & 1) == LINE_BLACK_LEVEL)) || yaw_diff >= 90.0f) {
                              PID_Reset(&line_pid);
                              chassis_dist = 0.0f;
                              chassis_yaw = 0.0f;
                              circle_step = 0;
                              merge_step = 0;
                              auto_state_time = current_time;
                              auto_state = AUTO_LINE_1;
                        }
                  }
                  break;

                  case AUTO_LINE_1:
                  v = Line_Read();
                  if (circle_step == 0) {
                        float start_dist = CIRCLE_START_DIST_2;
                        if (target_route == 1) {
                              start_dist = CIRCLE_START_DIST_1;
                              if (merge_step == 0 && chassis_dist >= ROUTE1_MERGE_MIN_DIST) {
                                    if ((AUTO_FIELD_SIDE == 1 && (v & 0x1C) == 0x1C) || (AUTO_FIELD_SIDE == -1 && (v & 0x07) == 0x07)) {
                                          merge_mark_dist = chassis_dist;
                                          merge_step = 1;
                                    }
                              }
                              if (merge_step == 1) {
                                    if (AUTO_FIELD_SIDE == 1) {
                                          e = Line_GetErrorRight(v);
                                    } else {
                                          e = Line_GetErrorLeft(v);
                                    }
                                    if (e >= 100 || e <= -100) {
                                          vx = AUTO_TURN_SPEED;
                                    } else {
                                          vx = AUTO_LINE_SPEED;
                                    }
                                    wz = PID_Calc(&line_pid, 0.0f, e);
                                    Chassis_SetSpeed(vx, 0.0f, wz);
                                    if (chassis_dist - merge_mark_dist >= ROUTE1_MERGE_PASS_DIST) {
                                          merge_step = 2;
                                    }
                                    break;
                              }
                        } else if (target_route == 3) {
                              start_dist = CIRCLE_START_DIST_3;
                        }
                        if (target_route == 3 && chassis_dist >= ROUTE3_LEFT_DIST) {
                              if (AUTO_FIELD_SIDE == 1) {
                                    e = Line_GetErrorLeft(v);
                              } else {
                                    e = Line_GetErrorRight(v);
                              }
                        } else {
                              e = Line_GetError(v);
                        }
                        if (e >= 50 || e <= -50) {
                              vx = AUTO_TURN_SPEED;
                        } else if (e == 0 && target_route == 1) {
                              vx = AUTO_FAST_SPEED;
                        } else {
                              vx = AUTO_LINE_SPEED;
                        }
                        if (chassis_dist >= start_dist) {
                              circle_mark_dist = chassis_dist;
                              circle_step = 1;
                        }
                  } else if (circle_step == 1) {
                        if (AUTO_FIELD_SIDE == 1) {
                              e = Line_GetErrorRight(v);
                        } else {
                              e = Line_GetErrorLeft(v);
                        }
                        if (e >= 100 || e <= -100) {
                              vx = AUTO_TURN_SPEED;
                        } else {
                              vx = AUTO_CIRCLE_SPEED;
                        }
                        float lap_dist = CIRCLE_LAP_DIST_1;
                        if (target_route == 2) {
                              lap_dist = CIRCLE_LAP_DIST_2;
                        } else if (target_route == 3) {
                              lap_dist = CIRCLE_LAP_DIST_3;
                        }
                        if (chassis_dist - circle_mark_dist >= lap_dist) {
                              circle_mark_dist = chassis_dist;
                              circle_step = 2;
                        }
                  } else if (circle_step == 2) {
                        if (AUTO_FIELD_SIDE == 1) {
                              e = Line_GetErrorLeft(v);
                        } else {
                              e = Line_GetErrorRight(v);
                        }
                        if (e >= 100 || e <= -100) {
                              vx = AUTO_TURN_SPEED;
                        } else {
                              vx = AUTO_CIRCLE_SPEED;
                        }
                        if (chassis_dist - circle_mark_dist >= CIRCLE_OUT_DIST) {
                              circle_mark_yaw = chassis_yaw;
                              circle_step = 3;
                        }
                  } else if (circle_step == 3) {
                        float yaw_diff;
                        e = Line_GetError(v);
                        if (e >= 50 || e <= -50) {
                              vx = AUTO_TURN_SPEED;
                        } else {
                              vx = AUTO_LINE_SPEED;
                        }
                        yaw_diff = chassis_yaw - circle_mark_yaw;
                        if (yaw_diff < 0.0f) {
                              yaw_diff = -yaw_diff;
                        }
                        if (yaw_diff >= TUNNEL_CORNER_YAW) {
                              circle_mark_dist = chassis_dist;
                              circle_step = 4;
                        }
                  } else {
                        e = Line_GetError(v);
                        if (e >= 50 || e <= -50) {
                              vx = AUTO_TURN_SPEED;
                        } else if (e == 0) {
                              vx = AUTO_FAST_SPEED;
                        } else {
                              vx = AUTO_LINE_SPEED;
                        }
                        if (chassis_dist - circle_mark_dist >= TUNNEL_STOP_DIST) {
                              Chassis_SetSpeed(0.0f, 0.0f, 0.0f);
                              PID_Reset(&line_pid);
                              auto_state_time = current_time;
                              auto_state = AUTO_WAIT_GREEN;
                              break;
                        }
                  }
                  wz = PID_Calc(&line_pid, 0.0f, e);
                  Chassis_SetSpeed(vx, 0.0f, wz);
                  break;

                  case AUTO_WAIT_GREEN:
                  tunnel_mark_dist = chassis_dist;
                  auto_state_time = current_time;
                  auto_state = AUTO_CROSS_TUNNEL;
                  break;

                  case AUTO_CROSS_TUNNEL:
                  Chassis_SetSpeed(AUTO_TUNNEL_SPEED, 0.0f, 0.0f);
                  if (chassis_dist - tunnel_mark_dist >= TUNNEL_CROSS_DIST) {
                        PID_Reset(&line_pid);
                        line2_step = 0;
                        line2_mark_yaw = chassis_yaw;
                        auto_state_time = current_time;
                        auto_state = AUTO_LINE_2;
                  }
                  break;

                  case AUTO_LINE_2:
                  v=Line_Read();
                  if (line2_step == 0) {
                        float yaw_diff;
                        e = Line_GetError(v);
                        yaw_diff = chassis_yaw - line2_mark_yaw;
                        if (yaw_diff < 0.0f) {
                              yaw_diff = -yaw_diff;
                        }
                        if (yaw_diff >= TUNNEL_CORNER_YAW) {
                              line2_step = 1;
                        }
                  } else {
                        if (v == LINE_ALL_WHITE) {
                              e = 0;
                        } else {
                              e = Line_GetError(v);
                        }
                  }
                  wz= PID_Calc(&line_pid,0.0f,e);
                  if (e >= 50 || e <= -50) {
                        vx = AUTO_TURN_SPEED;
                  } else if (line2_step == 1 && e == 0) {
                        vx = AUTO_DASH_SPEED;
                  } else {
                        vx = AUTO_LINE_SPEED;
                  }
                  Chassis_SetSpeed(vx,0.0f,wz);
                  if (line2_step == 1 && v==0x1F) {
                        Chassis_SetSpeed(0.0f, 0.0f, 0.0f);
                        auto_state = AUTO_DONE;
                  }
                  break;

                  case AUTO_DONE:
                  Chassis_SetSpeed(0.0f,0.0f,0.0f);
                  break;

               default:
                  Chassis_SetSpeed(0.0f,0.0f,0.0f);
                  break;

      }
      Chassis_SendSpeed();




}