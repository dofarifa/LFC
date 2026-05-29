/**
 * @file    pid.h
 * @brief   PID 控制器模块 (增量式 + 位置式)
 * @author  dofarifa
 * @date    2026-05-08
 */

#ifndef PID_H
#define PID_H

typedef struct {
    float Kp;           /**< 比例系数 */
    float Ki;           /**< 积分系数 */
    float Kd;           /**< 微分系数 */
    float Error;        /**< 当前误差 */
    float Last_Error;   /**< 上一次误差 */
    float Integral;     /**< 积分累加值 */
    float Output;       /**< 当前输出值 */
    float Limit;        /**< 输出限幅 */
} PID_TypeDef;

void  PID_Init(PID_TypeDef *pid, float p, float i, float d, float limit);
float PID_Compute(PID_TypeDef *pid, float target, float measure);
float PID_Compute_Position(PID_TypeDef *pid, float target, float measure);
void  PID_Reset(PID_TypeDef *pid);

#endif //PID_H
