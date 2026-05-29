/**
 * @file    motor.h
 * @brief   电机驱动模块 (TIM1 PWM + GPIO 方向控制)
 * @author  dofarifa
 * @date    2026-05-08
 */

#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include "tim.h"

void Motor_Init(void);
void Set_Motor(int outA, int outB);
void Motor_Brake(void);

#endif //MOTOR_H
