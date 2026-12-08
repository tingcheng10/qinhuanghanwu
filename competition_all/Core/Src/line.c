#include "main.h"
#include "line.h"
static int8_t last_err = 0;



uint8_t Line_Read(void)
{
    uint8_t v = 0;
    v |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) << 0;
    v |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) << 1;
    v |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) << 2;
    v |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) << 3;
    v |= HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_12) << 4;
    return v;
}
int8_t Line_GetError(uint8_t v)
{
    const int8_t w[5] = {100, 50, 0, -50, -100};
    int16_t sum = 0;
    uint8_t cnt = 0;

    if ((v & 0x17) == 0x07) {
        last_err = 100;
        return 100;
    }
    if ((v & 0x1D) == 0x1C) {
        last_err = -100;
        return -100;
    }

    for (uint8_t i = 0; i < 5; i++) {
        if (((v >> i) & 1) == LINE_BLACK_LEVEL) {
            sum += w[i];
            cnt++;
        }
    }

    if (cnt == 0) {
        return last_err;
    }
     last_err = sum/cnt;
    return (int8_t)(sum / cnt);
}
int8_t Line_GetErrorRight(uint8_t v)
{
    const int8_t w[5] = {100, 50, 0, -50, -100};
    for (int8_t i = 0; i < 5; i++) {
        if (((v >> i) & 1) == LINE_BLACK_LEVEL) {
            last_err = w[i];
            return w[i];
        }
    }
    return last_err;
}

int8_t Line_GetErrorLeft(uint8_t v)
{
    const int8_t w[5] = {100, 50, 0, -50, -100};
    for (int8_t i = 4; i >= 0; i--) {
        if (((v >> i) & 1) == LINE_BLACK_LEVEL) {
            last_err = w[i];
            return w[i];
        }
    }
    return last_err;
}