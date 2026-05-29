/**
 * @file    VOFA.h
 * @brief   VOFA 上位机串口通信模块 (波形显示 + 参数调参)
 * @author  dofarifa
 * @date    2026-05-08
 */

#ifndef VOFA_H
#define VOFA_H

#include "main.h"
#include "car_sm.h"

void VOFA_Init(void);
void VOFA_Send_JustFloat(float tarL, float curL, float tarR, float curR, float pwm);
void VOFA_Receive_Handler(void);

#endif //VOFA_H
