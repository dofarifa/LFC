/**
 * @file    track.c
 * @brief   8 路灰度巡线实现 (查表法偏差估计 + 预检测状态机)
 * @author  dofarifa
 * @date    2026-05-08
 */

#include "track.h"
#include "motor.h"

static uint8_t  turning_state = 0;
static uint8_t  turn_pre_state = 0;
static uint16_t pre_state_timeout = 0;
static uint8_t  all_white_counter = 0;
static int8_t   err = 0;

/**
 * @brief  读取 8 路灰度传感器原始数据
 * @return 8 位数据, bit0=x1, bit7=x8, 1=黑线 0=白底
 */
uint8_t Track_Read(void)
{
    uint8_t data = 0;

    if (HAL_GPIO_ReadPin(OUT1_GPIO_Port, OUT1_Pin) == GPIO_PIN_SET) data |= (1 << 0);
    if (HAL_GPIO_ReadPin(OUT2_GPIO_Port, OUT2_Pin) == GPIO_PIN_SET) data |= (1 << 1);
    if (HAL_GPIO_ReadPin(OUT3_GPIO_Port, OUT3_Pin) == GPIO_PIN_SET) data |= (1 << 2);
    if (HAL_GPIO_ReadPin(OUT4_GPIO_Port, OUT4_Pin) == GPIO_PIN_SET) data |= (1 << 3);
    if (HAL_GPIO_ReadPin(OUT5_GPIO_Port, OUT5_Pin) == GPIO_PIN_SET) data |= (1 << 4);
    if (HAL_GPIO_ReadPin(OUT6_GPIO_Port, OUT6_Pin) == GPIO_PIN_SET) data |= (1 << 5);
    if (HAL_GPIO_ReadPin(OUT7_GPIO_Port, OUT7_Pin) == GPIO_PIN_SET) data |= (1 << 6);
    if (HAL_GPIO_ReadPin(OUT8_GPIO_Port, OUT8_Pin) == GPIO_PIN_SET) data |= (1 << 7);

    return data;
}

/**
 * @brief  判断当前是否有任意传感器在黑线上
 * @param  data 传感器数据
 * @return 1=有线, 0=全白
 */
static int LineCheck(uint8_t data)
{
    return (data != 0x00) ? 1 : 0;
}

/**
 * @brief  巡线核心控制逻辑
 * @param  data       8 路传感器数据
 * @param  base_speed 基础线速度
 * @param  turn_mode  转弯模式 (0=无偏置, 1=左转弯, 2=右转弯)
 */
void Track_Control_Pro(uint8_t data, float base_speed, int turn_mode)
{
    float targetL = 0, targetR = 0;

    uint8_t x1 = (data >> 0) & 0x01; uint8_t x2 = (data >> 1) & 0x01;
    uint8_t x3 = (data >> 2) & 0x01; uint8_t x4 = (data >> 3) & 0x01;
    uint8_t x5 = (data >> 4) & 0x01; uint8_t x6 = (data >> 5) & 0x01;
    uint8_t x7 = (data >> 6) & 0x01; uint8_t x8 = (data >> 7) & 0x01;

    uint8_t left_white  = ((x1 || x2 || x3) && (x1 + x2 + x3 >= 2) && x7 == 0 && x8 == 0);
    uint8_t right_white = ((x6 || x7 || x8) && (x6 + x7 + x8 >= 2) && x1 == 0 && x2 == 0);

    if (turn_pre_state != 0) {
        pre_state_timeout++;
        if (pre_state_timeout > PRE_STATE_TIMEOUT_MAX) {
            turn_pre_state = 0;
            pre_state_timeout = 0;
        }
    }

    if (LineCheck(data) == 0)
    {
        all_white_counter++;
        if (all_white_counter >= ALL_WHITE_THRESHOLD)
        {
            if (turn_pre_state == 1)      turning_state = 1;
            else if (turn_pre_state == 2) turning_state = 2;
        }
    }
    else
    {
        all_white_counter = 0;

        if (turning_state != 0) {
            turning_state = 0;
        }
    }

    if (turning_state == 1)
    {
        targetL = -TURN_SPEED_FORCE;
        targetR = TURN_SPEED_FORCE;
    }
    else if (turning_state == 2)
    {
        targetL = TURN_SPEED_FORCE;
        targetR = -TURN_SPEED_FORCE;
    }
    else if (left_white)
    {
        turn_pre_state = 1;
        pre_state_timeout = 0;
        targetL = base_speed * 0.5f;
        targetR = base_speed * 1.2f;
    }
    else if (right_white)
    {
        turn_pre_state = 2;
        pre_state_timeout = 0;
        targetL = base_speed * 1.2f;
        targetR = base_speed * 0.5f;
    }
    else
    {
        if (x1 == 0 && x2 == 0 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 0 && x7 == 0 && x8 == 0)      err = -30;
        else if (x1 == 0 && x2 == 0 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 && x8 == 0) err = -45;
        else if (x1 == 0 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 && x8 == 0) err = -60;
        else if (x1 == 0 && x2 == 1 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 && x8 == 0) err = -75;
        else if (x1 == 1 && x2 == 1 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 && x8 == 0) err = -90;
        else if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 0 && x8 == 0) err = 30;
        else if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 0 && x8 == 0) err = 45;
        else if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 0) err = 60;
        else if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 1 && x8 == 0) err = 75;
        else if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 1 && x8 == 1) err = 90;
        else if (x4 || x5) err = 0;

        if (turn_mode == 1)
        {
            if (err >= 0) err -= 20;
            turn_pre_state = 1;
        }
        else if (turn_mode == 2)
        {
            if (err <= 0) err += 20;
            turn_pre_state = 2;
        }
        if (turn_mode == 0)
        {
            turn_pre_state = 0;
        }

        float pid_out = PID_Compute_Position(&pid_track, 0, (float)err);
        targetL = base_speed + pid_out;
        targetR = base_speed - pid_out;
    }

    Set_Motor((int)targetL, (int)targetR);
}

/**
 * @brief  重置巡线内部状态 (在阶段切换时调用)
 */
void Track_Reset_Internal_State(void)
{
    turning_state = 0;
    turn_pre_state = 0;
    all_white_counter = 0;
    pre_state_timeout = 0;
    err = 0;
}
