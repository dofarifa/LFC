/**
 * @file    car_sm.h
 * @brief   小车状态机模块 (整圈 + 8字 两种运行模式)
 * @author  dofarifa
 * @date    2026-05-29
 */

#ifndef __CAR_SM_H
#define __CAR_SM_H

#include "main.h"
#include "pid.h"

/** @brief 小车运行模式 */
typedef enum {
    MODE_WHOLE_CIRCLE = 0,  /**< 走整圈 A→C→B→D→A */
    MODE_FIGURE_8    = 1    /**< 走8字 */
} CarMode_t;

/** @brief 小车运行状态 */
typedef enum {
    STATE_IDLE = 0,         /**< 空闲 */
    STATE_ROTATE_TO_C,      /**< A点原地旋转对准C */
    STATE_GO_A_TO_C,        /**< A→C 对角线 */
    STATE_WAIT_STOP_AT_C,   /**< 到达C点, 停车 */
    STATE_RUN_TRACK_C_TO_B, /**< C→B 左转弯巡线 */
    STATE_WAIT_STOP_AT_B,   /**< 到达B点, 停车 */
    STATE_ROTATE_TO_D,      /**< B点原地旋转对准D */
    STATE_GO_B_TO_D,        /**< B→D 对角线 */
    STATE_WAIT_STOP_AT_D,   /**< 到达D点, 停车 */
    STATE_RUN_TRACK_D_TO_A, /**< D→A 右转弯巡线 */
    STATE_WAIT_STOP_AT_A,   /**< 到达A点, 停车 */
    STATE_TASK_FINISH,      /**< 任务完成 */
    STATE_FIG8_FOLLOW,      /**< 8字巡线中 */
    STATE_FIG8_FINISH       /**< 8字完成 */
} CarState_t;

/* --- 导出的全局变量 (供 VOFA 等其他模块使用) --- */
extern float  Kpl, Kil, Kdl;        /**< 左轮速度环 PID 参数 */
extern float  Kpr, Kir, Kdr;        /**< 右轮速度环 PID 参数 */
extern float  Angle_Kp, Angle_Ki, Angle_Kd; /**< 角度环 PID 参数 */
extern float  Track_Kp, Track_Ki, Track_Kd; /**< 巡线环 PID 参数 */
extern int    Base_Speed;           /**< 基础速度 */
extern uint8_t Is_Stop;            /**< 急停标志 */

extern float  Start_Rotate_Angle;   /**< A点原地旋转角度 (度) */
extern float  Rotate_At_B_Angle;    /**< B点原地旋转角度 (度) */
extern int    target_laps;         /**< 目标圈数 */

extern PID_TypeDef pid_speed_L, pid_speed_R; /**< 左右轮速度环 PID 对象 */
extern PID_TypeDef pid_angle;                /**< 角度环 PID 对象 */
extern PID_TypeDef pid_track;                /**< 巡线环 PID 对象 */

extern CarState_t car_state;  /**< 当前状态 */
extern CarMode_t  car_mode;   /**< 当前模式 */
extern int        lap_count;  /**< 当前已完成圈数 */
extern float      current_yaw; /**< 当前偏航角 (度) */

/* --- 公开接口 --- */
void Car_Init(void);
void Car_Update(void);
void Car_Start(CarMode_t mode);
void Car_Stop(void);

#endif /* __CAR_SM_H */
