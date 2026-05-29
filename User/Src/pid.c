/**
 * @file    pid.c
 * @brief   PID 控制器实现 (增量式 + 位置式)
 * @author  dofarifa
 * @date    2026-05-08
 */

#include "pid.h"

/**
 * @brief  初始化 PID 控制器
 * @param  pid   PID 对象指针
 * @param  p     比例系数
 * @param  i     积分系数
 * @param  d     微分系数
 * @param  limit 输出限幅
 */
void PID_Init(PID_TypeDef *pid, float p, float i, float d, float limit)
{
    pid->Kp = p; pid->Ki = i; pid->Kd = d;
    pid->Limit = limit;
    pid->Integral = 0; pid->Last_Error = 0;
}

/**
 * @brief  执行一次增量式 PID 计算
 * @param  pid      PID 对象指针
 * @param  target   设定值
 * @param  measure  测量值
 * @return PID 输出值
 */
float PID_Compute(PID_TypeDef *pid, float target, float measure)
{
    pid->Error = target - measure;
    pid->Integral += pid->Error;
    if (pid->Integral > pid->Limit)  pid->Integral = pid->Limit;
    if (pid->Integral < -pid->Limit) pid->Integral = -pid->Limit;

    pid->Output = (pid->Kp * pid->Error)
                + (pid->Ki * pid->Integral)
                + (pid->Kd * (pid->Error - pid->Last_Error));
    pid->Last_Error = pid->Error;

    if (pid->Output > pid->Limit)  pid->Output = pid->Limit;
    if (pid->Output < -pid->Limit) pid->Output = -pid->Limit;
    return pid->Output;
}

/**
 * @brief  执行一次位置式 PID 计算
 * @param  pid      PID 对象指针
 * @param  target   设定值
 * @param  measure  测量值
 * @return PID 输出值
 */
float PID_Compute_Position(PID_TypeDef *pid, float target, float measure)
{
    pid->Error = target - measure;

    pid->Integral += pid->Error;
    if (pid->Integral > pid->Limit * 0.5f)  pid->Integral = pid->Limit * 0.5f;
    if (pid->Integral < -pid->Limit * 0.5f) pid->Integral = -pid->Limit * 0.5f;

    pid->Output = (pid->Kp * pid->Error)
                + (pid->Ki * pid->Integral)
                + (pid->Kd * (pid->Error - pid->Last_Error));
    pid->Last_Error = pid->Error;

    if (pid->Output > pid->Limit)  pid->Output = pid->Limit;
    if (pid->Output < -pid->Limit) pid->Output = -pid->Limit;
    return pid->Output;
}

/**
 * @brief  重置 PID 控制器 (清零积分和误差)
 * @param  pid  PID 对象指针
 */
void PID_Reset(PID_TypeDef *pid)
{
    pid->Integral = 0;
    pid->Last_Error = 0;
    pid->Output = 0;
}
