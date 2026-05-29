/**
 * @file    mpu6050.c
 * @brief   MPU6050 姿态传感器实现 (卡尔曼滤波 + 动态零漂校准)
 * @author  dofarifa
 * @date    2026-05-08
 */

#include "mpu6050.h"

/** @brief 动态零漂校准采样次数 */
#define DRIFT_CALIB_CNT 500

/** @brief 卡尔曼滤波过程噪声协方差 */
#define KALMAN_Q_YAW  0.5f
/** @brief 卡尔曼滤波测量噪声协方差 */
#define KALMAN_R_YAW  0.03f

Angle_t angle;
short ax, ay, az, gx, gy, gz;
float gx_off, gy_off, gz_off;

static float    gz_drift = 0.0f;
static uint32_t drift_cnt = 0;
static float    yaw_total = 0;
static float    gyro_z = 0;

static float x_last_yaw = 0, p_last_yaw = 1;

/**
 * @brief  卡尔曼滤波单步更新
 * @param  input   观测值
 * @param  x_last  状态估计值 (输入/输出)
 * @param  p_last  协方差 (输入/输出)
 * @param  Q       过程噪声协方差
 * @param  R       测量噪声协方差
 * @return 滤波后的估计值
 */
static float Kalman_Calc(float input, float *x_last, float *p_last, float Q, float R)
{
    float x_mid = *x_last;
    float p_mid = *p_last + Q;
    float kg = p_mid / (p_mid + R);
    float x_now = x_mid + kg * (input - x_mid);
    float p_now = (1 - kg) * p_mid;

    *x_last = x_now;
    *p_last = p_now;
    return x_now;
}

/**
 * @brief  通过 I2C 读取 MPU6050 寄存器
 * @param  reg  寄存器地址
 * @param  data 数据缓冲区
 * @param  len  读取长度
 * @return HAL 状态
 */
static uint8_t MPU6050_ReadReg(uint8_t reg, uint8_t *data, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, reg, 1, data, len, 100);
}

/**
 * @brief  通过 I2C 写入 MPU6050 寄存器
 * @param  reg  寄存器地址
 * @param  data 写入值
 * @return HAL 状态
 */
static uint8_t MPU6050_WriteReg(uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, reg, 1, &data, 1, 100);
}

/**
 * @brief  读取 MPU6050 原始数据 (加速度 + 陀螺仪)
 */
void MPU6050_ReadRaw(void)
{
    uint8_t buf[14];
    MPU6050_ReadReg(ACCEL_XOUT_H, buf, 14);

    ax = (buf[0] << 8) | buf[1];
    ay = (buf[2] << 8) | buf[3];
    az = (buf[4] << 8) | buf[5];
    gx = (buf[8] << 8) | buf[9];
    gy = (buf[10] << 8) | buf[11];
    gz = (buf[12] << 8) | buf[13];
}

/**
 * @brief  开机陀螺仪零偏校准 (采样 500 次取均值, 需保持静止)
 */
void MPU6050_Calibrate(void)
{
    long gx_sum = 0, gy_sum = 0, gz_sum = 0;
    for (int i = 0; i < 500; i++)
    {
        MPU6050_ReadRaw();
        gx_sum += gx;
        gy_sum += gy;
        gz_sum += gz;
        HAL_Delay(1);
    }
    gx_off = gx_sum / 500.0f;
    gy_off = gy_sum / 500.0f;
    gz_off = gz_sum / 500.0f;
}

/**
 * @brief  动态零漂校准 (仅在静止时累计, 自动消除 yaw 漂移)
 */
static void MPU6050_Drift_Calib(void)
{
    static float gz_sum = 0;

    float gz_real = (gz - gz_off) / 131.0f;

    if (fabs(gz_real) < 0.01f)
    {
        gz_sum += gz_real;
        drift_cnt++;

        if (drift_cnt >= DRIFT_CALIB_CNT)
        {
            gz_drift = gz_sum / drift_cnt;
            gz_sum = 0;
            drift_cnt = 0;
        }
    }
    else
    {
        gz_sum = 0;
        drift_cnt = 0;
    }
}

/**
 * @brief  初始化 MPU6050 (寄存器配置 + 零偏校准 + 状态清零)
 */
void MPU6050_Init(void)
{
    MPU6050_WriteReg(0x6B, 0x00);
    MPU6050_WriteReg(0x19, 0x05);
    MPU6050_WriteReg(0x1C, 0x00);
    MPU6050_WriteReg(0x1B, 0x00);

    MPU6050_Calibrate();

    angle.yaw = 0.0f;
    yaw_total = 0.0f;

    x_last_yaw = 0.0f;
    p_last_yaw = 1.0f;

    gz_drift = 0.0f;
}

/**
 * @brief  更新姿态角度 (须在定时中断中以固定周期调用)
 * @param  dt  采样周期 (s), 如 10ms 传入 0.01f
 */
void MPU6050_Update(float dt)
{
    MPU6050_ReadRaw();

    float gz_real = (gz - gz_off) / 131.0f;

    MPU6050_Drift_Calib();

    gz_real -= gz_drift;

    if (fabsf(gz_real) < 0.05f)
        gz_real = 0.0f;

    angle.gz_speed = gz_real;
    yaw_total += gz_real * dt;

    angle.yaw = Kalman_Calc(yaw_total, &x_last_yaw, &p_last_yaw, KALMAN_Q_YAW, KALMAN_R_YAW);

    while (angle.yaw > 180.0f)  angle.yaw -= 360.0f;
    while (angle.yaw < -180.0f) angle.yaw += 360.0f;
}

/**
 * @brief  获取 Z 轴角速度
 * @return Z 轴角速度 (度/秒)
 */
float MPU6050_Get_GZ(void)
{
    return angle.gz_speed;
}

/**
 * @brief  重置偏航角 (消除累积漂移, 在每圈开始时调用)
 */
void MPU6050_Reset_Yaw(void)
{
    angle.yaw = 0.0f;
    yaw_total = 0.0f;
    x_last_yaw = 0.0f;
    p_last_yaw = 1.0f;
}
