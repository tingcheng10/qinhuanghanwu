#include "vision.h"
#include "main.h"


static uint8_t rx_byte;
static volatile uint8_t vision_route=0;
static volatile uint8_t vision_color=0;
static volatile uint8_t rx_byte_state=0;
static volatile uint8_t temp_digit=0;
static volatile uint8_t temp_light=0;

void Vision_Init(void) {
    HAL_UART_Receive_IT(&huart4, &rx_byte, 1);

}
uint8_t Vision_GetRoute(void) {
     return vision_route;

}
uint8_t Vision_GetColor(void) {
    return vision_color;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == UART4) {
        switch (rx_byte_state) {
            case 0:
                if (rx_byte == VISION_HEAD_1) {
                    rx_byte_state = 1;
                }else rx_byte_state = 0;
                break;
                case 1:
                if (rx_byte == VISION_HEAD_2) {
                    rx_byte_state = 2;
                }else rx_byte_state = 0;
                break;
                case 2:
                if (rx_byte == VISION_HEAD_3) {
                    rx_byte_state = 3;
                }else rx_byte_state = 0;
                break;
                case 3:
                temp_digit = rx_byte;
                rx_byte_state = 4;
                break;
                case 4:
                temp_light = rx_byte;
                rx_byte_state = 5;
                break;
                case 5:
                if (rx_byte == VISION_TAIL_1) {
                    rx_byte_state = 6;
                }else rx_byte_state = 0;
                break;
                case 6:
                if (rx_byte == VISION_TAIL_2) {
                    if (temp_digit>=1 && temp_digit<4) {vision_route=temp_digit;}
                    if (temp_light>=0 && temp_light<4) {vision_color=temp_light;}
                }
                rx_byte_state = 0;
                break;
                default:
                rx_byte_state = 0;
        }
        HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == UART4) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        rx_byte_state = 0;
        HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
    }
}


