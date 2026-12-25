#include "main.h"
#include "tim.h"
#include "usart.h"
#include "dma.h"
#include <string.h>

static void send_text(const char *text)
{
    HAL_UART_Transmit(&huart1, (const uint8_t *)text, strlen(text), 100);
}

static void handle_line(char *line)
{
    if (strcmp(line, "STOP") == 0) {
        HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);
        HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_2);
        send_text("OK STOP\r\n");
        return;
    }
    char axis = line[0];
    if ((axis != 'P' && axis != 'T') || line[1] == 0) {
        send_text("ERR use P90 T90 STOP\r\n");
        return;
    }
    int angle = 0;
    for (int i = 1; line[i]; i++) {
        if (line[i] < '0' || line[i] > '9' || i > 3) {
            send_text("ERR angle\r\n");
            return;
        }
        angle = angle * 10 + line[i] - '0';
    }
    if ((axis == 'P' && (angle < 45 || angle > 135)) ||
        (axis == 'T' && (angle < 70 || angle > 110))) {
        send_text("ERR P45-135 T70-110\r\n");
        return;
    }
    uint32_t channel = axis == 'P' ? TIM_CHANNEL_1 : TIM_CHANNEL_2;
    __HAL_TIM_SET_COMPARE(&htim4, channel, 1500 + (angle - 90) * 10);
    uint32_t enable = axis == 'P' ? TIM_CCER_CC1E : TIM_CCER_CC2E;
    if ((htim4.Instance->CCER & enable) == 0 && HAL_TIM_PWM_Start(&htim4, channel) != HAL_OK) {
        send_text("ERR PWM\r\n");
        return;
    }
    send_text("OK\r\n");
}

void gimbal_debug_run(void)
{
    MX_DMA_Init();
    MX_TIM4_Init();
    MX_USART1_UART_Init();
    send_text("GIMBAL READY P45-135 T70-110 STOP\r\n");
    char line[16];
    unsigned length = 0;
    int overflow = 0;
    for (;;) {
        uint8_t byte;
        if (HAL_UART_Receive(&huart1, &byte, 1, 10) != HAL_OK) continue;
        if (byte == '\r' || byte == '\n') {
            if (overflow) send_text("ERR line too long\r\n");
            else if (length) {
                line[length] = 0;
                handle_line(line);
            }
            length = 0;
            overflow = 0;
        } else if (!overflow && length < sizeof(line) - 1) {
            line[length++] = (char)byte;
        } else {
            overflow = 1;
        }
    }
}
