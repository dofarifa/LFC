/**
 * @file    car_sm.c
 * @brief   小车状态机实现 (整圈模式 + 8字模式)
 * @author  dofarifa
 * @date    2026-05-29
 */

#include "car_sm.h"
#include "motor.h"
#include "mpu6050.h"
#include "encoder.h"
#include "track.h"
#include "VOFA.h"
#include "gpio.h"
#include <math.h>

/* ==================== PID 参数 ==================== */
float Kpl = 2.7f, Kil = 0.55f, Kdl = 0.01f;
float Kpr = 2.7f, Kir = 0.55f, Kdr = 0.01f;
float Angle_Kp = 2.5f, Angle_Ki = 0.0f, Angle_Kd = 10.0f;
float Track_Kp = 10.0f, Track_Ki = 0.0f, Track_Kd = 50.0f;

/* ==================== 运行参数 ==================== */
int    Base_Speed  = 15;
int    target_laps = 4;
float  Start_Rotate_Angle = -30.0f;
float  Rotate_At_B_Angle  = 30.0f;
uint8_t Is_Stop     = 0;

/* ==================== PID 对象 ==================== */
PID_TypeDef pid_speed_L, pid_speed_R;
PID_TypeDef pid_angle;
PID_TypeDef pid_track;

/* ==================== 状态变量 ==================== */
CarState_t car_state = STATE_IDLE;
CarMode_t  car_mode  = MODE_WHOLE_CIRCLE;
int        lap_count = 0;
float      current_yaw = 0.0f;

/* ==================== 内部变量 ==================== */
static float    Start_Yaw = 0.0f;
static uint32_t stop_timer = 0;
static int      turn_mode = 0;

/* --- 8字模式专用 --- */
static float   fig8_total_yaw  = 0.0f;
static float   fig8_last_yaw   = 0.0f;
static uint8_t fig8_yaw_inited = 0;

/** @brief 电机基准 PWM (占空比 0~7200) */
#define MOTOR_BASE_PWM   1200
/** @brief 原地旋转 PWM */
#define ROTATE_PWM        700
/** @brief 巡线基础速度 */
#define TRACK_BASE_SPEED 1400.0f

/* ==================== 内部辅助函数 ==================== */

/**
 * @brief  标准化角度到 [-180, 180] 区间
 * @param  a 原始角度 (度)
 * @return 标准化后的角度 (度)
 */
static float normalize_angle(float a)
{
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/**
 * @brief  计算两个角度的差值
 * @param  cur   当前角度 (度)
 * @param  start 起始角度 (度)
 * @return 差值 (度), [-180, 180]
 */
static float angle_diff(float cur, float start)
{
    float d = cur - start;
    return normalize_angle(d);
}

/**
 * @brief  停止电机并重置速度环 PID
 */
static void stop_and_reset(void)
{
    Set_Motor(0, 0);
    PID_Reset(&pid_speed_L);
    PID_Reset(&pid_speed_R);
}

/** @brief 蜂鸣器开 */
static void buzzer_on(void)  { HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET); }
/** @brief 蜂鸣器关 */
static void buzzer_off(void) { HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_RESET); }

/* ==================== 动作子函数 ==================== */

/**
 * @brief  原地旋转到指定角度
 * @param  target_angle 目标旋转角度 (度), 正=右转, 负=左转
 * @return 1=旋转完成, 0=旋转中
 */
static uint8_t rotate_to_angle(float target_angle)
{
    static float   rotate_start_yaw;
    static uint8_t first_rot = 1;

    if (first_rot) {
        rotate_start_yaw = current_yaw;
        stop_and_reset();
        buzzer_off();
        first_rot = 0;
    }

    float rotated = angle_diff(current_yaw, rotate_start_yaw);

    if (fabsf(rotated) >= fabsf(target_angle)) {
        Set_Motor(0, 0);
        first_rot = 1;
        return 1;
    }

    if (target_angle > 0) {
        Set_Motor(-ROTATE_PWM, ROTATE_PWM);
    } else {
        Set_Motor(ROTATE_PWM, -ROTATE_PWM);
    }
    return 0;
}

/**
 * @brief  对角线直行 (角度环保持方向 + 速度环控制前进)
 * @return 1=到达目标 (检测到黑线或超时), 0=行走中
 */
static uint8_t go_diagonal(void)
{
    static uint8_t  first_init = 1;
    static uint8_t  line_cnt   = 0;
    static uint32_t start_tick = 0;

    if (first_init) {
        Start_Yaw  = current_yaw;
        start_tick = HAL_GetTick();
        PID_Reset(&pid_angle);
        line_cnt   = 0;
        first_init = 0;
    }

    uint32_t elapsed = HAL_GetTick() - start_tick;
    float    a_err   = angle_diff(current_yaw, Start_Yaw);
    float    a_corr  = PID_Compute_Position(&pid_angle, 0, a_err);

    float tL = (float)Base_Speed - a_corr;
    float tR = (float)Base_Speed + a_corr;
    if (tL < 0) tL = 0;
    if (tR < 0) tR = 0;

    int curL = Read_Encoder(1);
    int curR = Read_Encoder(2);
    float spd_L = PID_Compute(&pid_speed_L, tL, (float)curL);
    float spd_R = PID_Compute(&pid_speed_R, tR, (float)curR);

    Set_Motor((int)(MOTOR_BASE_PWM + spd_L), (int)(MOTOR_BASE_PWM + spd_R));

    uint8_t data = Track_Read();

    if (elapsed > 1000 && data != 0x00) {
        line_cnt++;
        if (line_cnt >= 3) {
            first_init = 1;
            return 1;
        }
    } else if (data == 0x00) {
        line_cnt = 0;
    }

    if (elapsed > 5000) {
        first_init = 1;
        return 1;
    }
    return 0;
}

/**
 * @brief  定点停车等待 (停止电机 + 蜂鸣 + 延时 500ms)
 * @return 1=等待完成, 0=等待中
 */
static uint8_t wait_stop(void)
{
    stop_and_reset();
    buzzer_on();
    if (HAL_GetTick() - stop_timer > 500) return 1;
    return 0;
}

/**
 * @brief  弧线巡线 (带出口预判: 角度到位 + 连续丢线 → 自动退出)
 * @param  target_angle 目标旋转角度 (度)
 * @param  _turn_mode   转弯模式 (1=左转弯, 2=右转弯)
 * @return 1=到达出口, 0=巡线中
 */
static uint8_t track_curve(float target_angle, int _turn_mode)
{
    static uint8_t white_cnt = 0;

    float   a_diff = angle_diff(current_yaw, Start_Yaw);
    uint8_t data   = Track_Read();

    buzzer_off();
    Track_Control_Pro(data, TRACK_BASE_SPEED, _turn_mode);

    if (fabsf(a_diff) >= fabsf(target_angle) && data == 0x00) {
        white_cnt++;
        if (white_cnt >= 3) {
            Track_Reset_Internal_State();
            stop_and_reset();
            PID_Reset(&pid_angle);
            white_cnt = 0;
            return 1;
        }
    } else {
        white_cnt = 0;
    }

    if (fabsf(a_diff) >= fabsf(target_angle) + 20.0f) {
        Track_Reset_Internal_State();
        stop_and_reset();
        PID_Reset(&pid_angle);
        white_cnt = 0;
        return 1;
    }
    return 0;
}

/**
 * @brief  8字巡线 (纯巡线 + yaw 累计判断一圈完成)
 * @return 1=完成一圈, 0=巡线中
 */
static uint8_t fig8_follow_line(void)
{
    uint8_t data = Track_Read();
    buzzer_off();

    Track_Control_Pro(data, TRACK_BASE_SPEED, 1);

    if (!fig8_yaw_inited) {
        fig8_last_yaw  = current_yaw;
        fig8_total_yaw = 0.0f;
        fig8_yaw_inited = 1;
    }

    float dy = current_yaw - fig8_last_yaw;
    if (dy > 180.0f)       dy -= 360.0f;
    else if (dy < -180.0f) dy += 360.0f;
    fig8_total_yaw += fabsf(dy);
    fig8_last_yaw   = current_yaw;

    if (fig8_total_yaw >= 340.0f) {
        fig8_total_yaw  = 0.0f;
        fig8_yaw_inited = 0;
        return 1;
    }
    return 0;
}

/* ==================== 公共接口 ==================== */

/**
 * @brief  小车初始化 (PID + 电机 + VOFA)
 */
void Car_Init(void)
{
    PID_Init(&pid_speed_L, Kpl, Kil, Kdl, 500);
    PID_Init(&pid_speed_R, Kpr, Kir, Kdr, 500);
    PID_Init(&pid_angle,   Angle_Kp, Angle_Ki, Angle_Kd, 30.0f);
    PID_Init(&pid_track,   Track_Kp, Track_Ki, Track_Kd, 17.0f);
    Motor_Init();
    VOFA_Init();

    car_state   = STATE_IDLE;
    lap_count   = 0;
    Is_Stop     = 0;
    current_yaw = 0.0f;
}

/**
 * @brief  启动小车运行
 * @param  mode 运行模式 (MODE_WHOLE_CIRCLE 或 MODE_FIGURE_8)
 */
void Car_Start(CarMode_t mode)
{
    car_mode  = mode;
    lap_count = 0;
    Is_Stop   = 0;
    stop_and_reset();

    if (mode == MODE_WHOLE_CIRCLE) {
        car_state = STATE_ROTATE_TO_C;
    } else {
        car_state       = STATE_FIG8_FOLLOW;
        fig8_total_yaw  = 0.0f;
        fig8_yaw_inited = 0;
        Track_Reset_Internal_State();
        PID_Reset(&pid_track);
    }
}

/**
 * @brief  紧急停车
 */
void Car_Stop(void)
{
    Is_Stop   = 1;
    car_state = STATE_TASK_FINISH;
    stop_and_reset();
}

/**
 * @brief  状态机主更新函数 (由 TIM4 中断回调调用, 周期 5ms)
 */
void Car_Update(void)
{
    uint8_t data = Track_Read();
    current_yaw = angle.yaw;

    if (Is_Stop) {
        stop_and_reset();
        return;
    }

    /* ========== 整圈模式 ========== */
    if (car_mode == MODE_WHOLE_CIRCLE) {
        switch (car_state) {

        case STATE_IDLE:
            break;

        case STATE_ROTATE_TO_C:
            if (rotate_to_angle(Start_Rotate_Angle))
                car_state = STATE_GO_A_TO_C;
            break;

        case STATE_GO_A_TO_C:
            if (go_diagonal()) {
                car_state  = STATE_WAIT_STOP_AT_C;
                stop_timer = HAL_GetTick();
            }
            break;

        case STATE_WAIT_STOP_AT_C:
            if (wait_stop()) {
                car_state  = STATE_RUN_TRACK_C_TO_B;
                Start_Yaw  = current_yaw;
                turn_mode  = 1;
                Track_Reset_Internal_State();
            }
            break;

        case STATE_RUN_TRACK_C_TO_B:
            if (track_curve(165.0f, turn_mode)) {
                car_state  = STATE_WAIT_STOP_AT_B;
                stop_timer = HAL_GetTick();
            }
            break;

        case STATE_WAIT_STOP_AT_B:
            if (wait_stop()) {
                car_state = STATE_ROTATE_TO_D;
                Track_Reset_Internal_State();
            }
            break;

        case STATE_ROTATE_TO_D:
            if (rotate_to_angle(Rotate_At_B_Angle))
                car_state = STATE_GO_B_TO_D;
            break;

        case STATE_GO_B_TO_D:
            if (go_diagonal()) {
                car_state  = STATE_WAIT_STOP_AT_D;
                stop_timer = HAL_GetTick();
            }
            break;

        case STATE_WAIT_STOP_AT_D:
            if (wait_stop()) {
                car_state  = STATE_RUN_TRACK_D_TO_A;
                Start_Yaw  = current_yaw;
                turn_mode  = 2;
                stop_timer = HAL_GetTick();
            }
            break;

        case STATE_RUN_TRACK_D_TO_A:
            if (track_curve(165.0f, turn_mode)) {
                car_state  = STATE_WAIT_STOP_AT_A;
                stop_timer = HAL_GetTick();
            }
            break;

        case STATE_WAIT_STOP_AT_A:
            if (wait_stop()) {
                lap_count++;
                if (lap_count >= target_laps) {
                    car_state = STATE_TASK_FINISH;
                } else {
                    MPU6050_Reset_Yaw();
                    car_state = STATE_ROTATE_TO_C;
                }
            }
            break;

        case STATE_TASK_FINISH:
            stop_and_reset();
            buzzer_on();
            Is_Stop = 1;
            break;

        default:
            break;
        }
    }
    /* ========== 8字模式 ========== */
    else {
        switch (car_state) {

        case STATE_FIG8_FOLLOW:
            if (fig8_follow_line()) {
                lap_count++;
                if (lap_count >= target_laps) {
                    car_state = STATE_FIG8_FINISH;
                }
            }
            break;

        case STATE_FIG8_FINISH:
            stop_and_reset();
            buzzer_on();
            Is_Stop = 1;
            break;

        default:
            break;
        }
    }

    VOFA_Send_JustFloat(current_yaw, Start_Yaw,
                        (float)Read_Encoder(1), (float)Read_Encoder(2),
                        (float)data);
}
