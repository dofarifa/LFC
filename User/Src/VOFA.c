/**
 * @file    VOFA.c
 * @brief   VOFA 上位机串口通信实现 (JustFloat 协议 + 参数调参)
 * @author  dofarifa
 * @date    2026-05-08
 */

#include "VOFA.h"
#include "usart.h"
#include <stdlib.h>

static uint8_t rx_byte;
static char    cmd_buf[16];
static uint8_t cmd_idx = 0;
const  uint8_t vofa_tail[4] = {0x00, 0x00, 0x80, 0x7F};

/**
 * @brief  初始化 VOFA 通信 (启动 UART 中断接收)
 */
void VOFA_Init(void)
{
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

/**
 * @brief  发送 JustFloat 格式数据到 VOFA 上位机
 * @param  tarL  目标值 (通道1)
 * @param  curL  当前值 (通道2)
 * @param  tarR  目标值 (通道3)
 * @param  curR  当前值 (通道4)
 * @param  pwm   附加数据 (通道5)
 */
void VOFA_Send_JustFloat(float tarL, float curL, float tarR, float curR, float pwm)
{
    float data[5] = {tarL, curL, tarR, curR, pwm};
    HAL_UART_Transmit(&huart1, (uint8_t *)data, sizeof(data), 20);
    HAL_UART_Transmit(&huart1, (uint8_t *)vofa_tail, 4, 10);
}

/**
 * @brief  处理 VOFA 串口接收数据 (解析调参命令)
 * @note   命令格式: <命令字><数值>\n
 *         1/2/3=左轮 Kp/Ki/Kd, 4/5/6=右轮 Kp/Ki/Kd, X=急停
 */
void VOFA_Receive_Handler(void)
{
    if (rx_byte == '\n' || rx_byte == '\r')
    {
        cmd_buf[cmd_idx] = '\0';
        if (cmd_idx > 0)
        {
            float val = atof(&cmd_buf[1]);
            switch (cmd_buf[0])
            {
                case '1': Kpl = val; pid_speed_L.Kp = Kpl; break;
                case '2': Kil = val; pid_speed_L.Ki = Kil; pid_speed_L.Integral = 0; break;
                case '3': Kdl = val; pid_speed_L.Kd = Kdl; break;

                case '4': Kpr = val; pid_speed_R.Kp = Kpr; break;
                case '5': Kir = val; pid_speed_R.Ki = Kir; pid_speed_R.Integral = 0; break;
                case '6': Kdr = val; pid_speed_R.Kd = Kdr; break;

                case 'X': Is_Stop = 1; break;
            }
        }
        cmd_idx = 0;
    }
    else
    {
        if (cmd_idx < 15) cmd_buf[cmd_idx++] = rx_byte;
    }
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}
