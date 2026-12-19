#include "main.h"
#include "line.h"
static int8_t last_err = 0;




void Line_Read(uint8_t  s[5])
{
    s[0] = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_SET) ? LINE_BLACK : LINE_WHITE;
    s[1]=(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_SET) ? LINE_BLACK : LINE_WHITE;
    s[2]=(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_SET) ? LINE_BLACK : LINE_WHITE;
    s[3]=(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_SET) ? LINE_BLACK : LINE_WHITE;
    s[4]=(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_12) == GPIO_PIN_SET) ? LINE_BLACK : LINE_WHITE;

}
int8_t Line_GetError(const uint8_t s[5])
{
    const int8_t w[5] = {100, 50, 0, -50, -100};
    int16_t sum = 0;
    uint8_t cnt = 0;

   if (s[0]==LINE_BLACK&&s[1]==LINE_BLACK&&s[2]==LINE_BLACK&&s[4]==LINE_WHITE) {
       last_err = 100;
       return 100;
   }
    if (s[4]==LINE_BLACK&&s[3]==LINE_BLACK&&s[2]==LINE_BLACK&&s[0]==LINE_WHITE) {
        last_err = -100;
        return -100;
    }

    for (uint8_t i = 0; i < 5; i++) {
        if (s[i]==LINE_BLACK) {
            cnt++;
            sum+=w[i];
        }
        }


    if (cnt == 0) {
        return last_err;
    }
     last_err = sum/cnt;
    return (int8_t)(sum / cnt);
}
int8_t Line_GetErrorRight(const uint8_t s[5])
{
    const int8_t w[5] = {100, 50, 0, -50, -100};
    for (int8_t i = 0; i < 5; i++) {
        if (s[i]==LINE_BLACK) {
            last_err = w[i];
            return w[i];
        }
    }
    return last_err;
}

int8_t Line_GetErrorLeft(const uint8_t s[5])
{
    const int8_t w[5] = {100, 50, 0, -50, -100};
    for (int8_t i = 4; i >= 0; i--) {
        if (s[i]==LINE_BLACK) {
            last_err = w[i];
            return w[i];
        }
    }
    return last_err;
}
void Line_Reset(void) {

    last_err = 0;
}
uint8_t Line_CountBlack(const uint8_t s[5]) {
      uint8_t cnt = 0;
    for (uint8_t i = 0; i < 5; i++) {
        if (s[i]==LINE_BLACK) {
            cnt++;
        }
    }
   return cnt;
}
uint8_t Line_IsBothSides(const uint8_t s[5]) {
          if ((s[0] == LINE_BLACK || s[1] == LINE_BLACK) && (s[3] == LINE_BLACK || s[4] == LINE_BLACK)){
              return 1;
          }else return 0;



}
uint8_t Line_IsCross(const uint8_t s[5]) {
         if (s[0]==LINE_BLACK&&s[1]==LINE_BLACK&&s[2]==LINE_BLACK) {
             return 1;
         }
        if (s[4]==LINE_BLACK&&s[3]==LINE_BLACK&&s[2]==LINE_BLACK) {
            return 1;
        }if (Line_IsBothSides(s)) {
            return 1;
        }
          return 0;


}