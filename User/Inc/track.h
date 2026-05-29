/**
 * @file    track.h
 * @brief   8 路灰度巡线模块 (查表法 + 预检测状态机)
 * @author  dofarifa
 * @date    2026-05-08
 */

#ifndef __TRACK_H
#define __TRACK_H

#include "main.h"
#include "pid.h"

/** @brief 预检测状态保持的最大计数 */
#define PRE_STATE_TIMEOUT_MAX 50
/** @brief 判定丢线的连续全白阈值 */
#define ALL_WHITE_THRESHOLD   5
/** @brief 原地转向时的目标速度 */
#define TURN_SPEED_FORCE      500

/** @brief 传感器检测到黑线 */
#define BLACK 1
/** @brief 传感器检测到白底 */
#define WHITE 0

extern PID_TypeDef pid_track;

uint8_t Track_Read(void);
void    Track_Control_Pro(uint8_t data, float base_speed, int turn_mode);
void    Track_Reset_Internal_State(void);

#endif /* __TRACK_H */
