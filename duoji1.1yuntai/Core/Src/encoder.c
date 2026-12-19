#include "encoder.h"
#include "chassic.h"
#include "tim.h"
static const  int8_t encoder_dir[4]={-1, -1 , 1, 1};

#define ENCODER_CPR      1040

static int16_t  last_cnt[4];
static uint32_t last_tick[4];

/* 调试用：给 monitor / 曲线看 */
volatile uint16_t chassis_enc_raw[4];    /* 当前 CNT 原始值 */
volatile int16_t  chassis_enc_delta[4];  /* 本次采样增量，与速度成正比 */

void Encoder_Init(void)
{
    uint32_t now = HAL_GetTick();

    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

    __HAL_TIM_SET_COUNTER(&htim5, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    __HAL_TIM_SET_COUNTER(&htim2, 0);

    for (uint8_t i = 0; i < 4; i++)
    {
        last_cnt[i]  = 0;
        last_tick[i] = now;
    }
}

float Encoder_GetSpeed(uint8_t id) {
    TIM_TypeDef *tim;
    int16_t  now_cnt, delta;
    uint32_t now_tick, dt;
    float rev, mps;
    if (id<1||id>4){return 0;}


    switch (id)
    {
        case 1:  tim = TIM5; break;
        case 2:  tim = TIM3; break;
        case 3:  tim = TIM4; break;
        case 4:  tim = TIM2; break;
        default: return 0.0f;
    }

    now_cnt  = (int16_t)tim->CNT;
    now_tick = HAL_GetTick();

    delta = now_cnt - last_cnt[id - 1];
    dt    = now_tick - last_tick[id - 1];

    if (dt == 0) return 0.0f;

    last_cnt[id - 1]  = now_cnt;
    last_tick[id - 1] = now_tick;

    chassis_enc_raw[id - 1]   = (uint16_t)now_cnt;
    chassis_enc_delta[id - 1] = delta;

    rev = (float)delta / ENCODER_CPR;
    mps = rev / ((float)dt / 1000.0f) * WHEEL_CIRCUM_M;
    mps*=encoder_dir[id - 1];

    return mps;
}