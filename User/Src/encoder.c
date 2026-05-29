/**
 * @file    encoder.c
 * @brief   编码器读取实现 (TIM2/TIM3 正交编码器, 读取后清零)
 * @author  dofarifa
 * @date    2026-05-08
 */

#include "tim.h"
#include "encoder.h"

/**
 * @brief  读取指定电机的编码器增量并清零
 * @param  motor_id 电机编号 (1=左轮 TIM2, 2=右轮 TIM3)
 * @return 编码器计数值 (有符号, 清零前的值)
 */
int Read_Encoder(uint8_t motor_id)
{
    int count = 0;
    if (motor_id == 1) {
        count = (short)__HAL_TIM_GET_COUNTER(&htim2);
        __HAL_TIM_SET_COUNTER(&htim2, 0);
    } else if (motor_id == 2) {
        count = (short)__HAL_TIM_GET_COUNTER(&htim3);
        __HAL_TIM_SET_COUNTER(&htim3, 0);
    }
    return count;
}
