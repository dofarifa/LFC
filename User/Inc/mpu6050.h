/**
 * @file    mpu6050.h
 * @brief   MPU6050 姿态传感器模块 (I2C + 卡尔曼滤波 + 动态零漂校准)
 * @author  dofarifa
 * @date    2026-05-08
 */

#ifndef __MPU6050_H
#define __MPU6050_H

#include "main.h"
#include <math.h>

/** @brief MPU6050 I2C 从机地址 */
#define MPU6050_ADDR         0xD0
/** @brief 采样率分频寄存器 */
#define SMPLRT_DIV           0x19
/** @brief 低通滤波配置寄存器 */
#define CONFIG               0x1A
/** @brief 陀螺仪量程配置寄存器 */
#define GYRO_CONFIG          0x1B
/** @brief 加速度计量程配置寄存器 */
#define ACCEL_CONFIG         0x1C
/** @brief 加速度计 X 轴高字节寄存器 (数据起始地址) */
#define ACCEL_XOUT_H         0x3B
/** @brief 电源管理寄存器 */
#define PWR_MGMT_1           0x6B
/** @brief 设备 ID 寄存器 */
#define WHO_AM_I             0x75

/** @brief 角度信息结构体 */
typedef struct {
    float pitch;    /**< 俯仰角 (度) */
    float roll;     /**< 横滚角 (度) */
    float yaw;      /**< 偏航角 (度), -180 ~ 180 */
    float gz_speed; /**< Z 轴角速度 (度/秒) */
} Angle_t;

extern Angle_t angle;
extern I2C_HandleTypeDef hi2c1;

void  MPU6050_Init(void);
void  MPU6050_ReadRaw(void);
void  MPU6050_Calibrate(void);
void  MPU6050_Update(float dt);
float MPU6050_Get_GZ(void);
void  MPU6050_Reset_Yaw(void);

#endif /* __MPU6050_H */
