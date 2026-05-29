# LFC — 基于 STM32F103 的循迹小车

## 项目简介

LFC (Line Following Car) 是一辆**闭环速度控制 + 姿态航向融合**的循迹竞速小车。使用 STM32F103C8T6 作为主控，搭载 MPU6050 六轴传感器、8 路红外循迹模块、双直流电机编码器，支持**走矩形赛道**和**8 字赛道**两种模式。

通过 VOFA+ 上位机可以实时查看传感器数据波形，并在运行时在线整定 PID 参数。

---

## 硬件配置

### 主控

| 项目 | 参数 |
|------|------|
| MCU | STM32F103C8T6 (LQFP48) |
| 主频 | 72 MHz (HSE 8MHz × 9 PLL) |
| APB1 | 36 MHz |
| APB2 | 72 MHz |

### 引脚分配

| 引脚 | 功能 | 说明 |
|------|------|------|
| **电机驱动** | | |
| PA8 | TIM1_CH1 | 电机 A PWM |
| PA9 | TIM1_CH2 | 电机 B PWM |
| PB12 | GPIO_Out | 电机 A IN1 (方向) |
| PB13 | GPIO_Out | 电机 A IN2 (方向) |
| PB14 | GPIO_Out | 电机 B IN1 (方向) |
| PB15 | GPIO_Out | 电机 B IN2 (方向) |
| **编码器** | | |
| PA0 | TIM2_CH1 | 左电机编码器 A 相 |
| PA1 | TIM2_CH2 | 左电机编码器 B 相 |
| PA6 | TIM3_CH1 | 右电机编码器 A 相 |
| PA7 | TIM3_CH2 | 右电机编码器 B 相 |
| **红外传感器** | | |
| PA2 | GPIO_In | 红外 OUT1 |
| PA3 | GPIO_In | 红外 OUT2 |
| PA4 | GPIO_In | 红外 OUT3 |
| PA5 | GPIO_In | 红外 OUT4 |
| PB10 | GPIO_In | 红外 OUT5 |
| PB11 | GPIO_In | 红外 OUT6 |
| PB1 | GPIO_In | 红外 OUT7 |
| PB0 | GPIO_In | 红外 OUT8 |
| **IMU** | | |
| PB8 | I2C1_SCL | MPU6050 时钟线 |
| PB9 | I2C1_SDA | MPU6050 数据线 |
| **串口** | | |
| PB6 | USART1_TX | VOFA 上位机通信 |
| PB7 | USART1_RX | VOFA 上位机通信 |
| **其他** | | |
| PA10 | GPIO_Out | 蜂鸣器 |
| PC13 | GPIO_Out | 板载 LED |

### 外设配置

| 外设 | 模式 | 参数 | 用途 |
|------|------|------|------|
| TIM1 | PWM CH1+CH2 | 10 kHz, 0-7200 占空比 | 双电机驱动 |
| TIM2 | 编码器接口 (TI12) | 四倍频, 16 位 | 左电机编码器 |
| TIM3 | 编码器接口 (TI12) | 四倍频, 16 位 | 右电机编码器 |
| TIM4 | 定时中断 | 5 ms (200 Hz), 优先级 0/0 | 主控制节拍 |
| I2C1 | 主机模式 | 100 kHz, 地址 0xD0 | MPU6050 通信 |
| USART1 | 异步串口 | 115200, 8N1 | VOFA 上位机 |

---

## 软件架构

```
控制流:
  TIM4 中断 (每 5ms)
    ├── MPU6050_Update(0.005f)   // 读取 IMU, 姿态解算, 卡尔曼滤波
    └── Car_Update()             // 状态机, 传感器处理, PID 控制, 电机输出, VOFA 发送

  USART1 中断
    └── VOFA_Receive_Handler()   // 接收上位机指令 (PID 调参 / 急停)

  main() while(1)
    └── (空循环, 所有逻辑在中断中执行)
```

### 目录结构

```
LFC/
├── Core/                        # CubeMX 生成的硬件驱动层
│   ├── Inc/                     # main.h, gpio.h, i2c.h, tim.h, usart.h, ...
│   └── Src/                     # main.c, gpio.c, i2c.c, tim.c, usart.c, ...
├── USER/                        # 用户应用层
│   ├── Inc/
│   │   ├── car_sm.h             # 状态机 & 全局参数声明
│   │   ├── encoder.h            # 编码器接口
│   │   ├── motor.h              # 电机驱动接口
│   │   ├── pid.h                # PID 控制器接口
│   │   ├── track.h              # 循迹传感器接口
│   │   ├── mpu6050.h            # MPU6050 & 卡尔曼滤波接口
│   │   └── VOFA.h               # VOFA 通信协议接口
│   └── Src/
│       ├── car_sm.c             # 状态机实现 (核心逻辑)
│       ├── encoder.c            # 编码器读取
│       ├── motor.c              # 电机 PWM + 方向控制
│       ├── pid.c                # 增量式 & 位置式 PID
│       ├── track.c              # 8 路红外循迹 + 查表 PID
│       ├── mpu6050.c            # MPU6050 驱动 + 卡尔曼 + 动态零漂校准
│       └── VOFA.c               # VOFA JustFloat 协议 + 在线调参
├── Drivers/                     # STM32Cube FW HAL 库
├── MDK-ARM/                     # Keil MDK 工程 & 启动文件
│   ├── LFC.uvprojx              # Keil uVision5 工程
│   ├── startup_stm32f103xb.s    # 启动汇编
│   └── LFC/                     # 编译输出目录
└── LFC.ioc                      # STM32CubeMX 项目配置
```

---

## 状态机

### 走矩形赛道 (`MODE_WHOLE_CIRCLE`)

```
        ┌──────────────────────────────────────┐
        │                                      │
        ▼                                      │
  STATE_ROTATE_TO_C    A 点原地左转 30°，对准 C 点
        │                                      │
        ▼                                      │
  STATE_GO_A_TO_C      A→C 对角直线，角度环锁定航向
        │                                      │
        ▼                                      │
  STATE_WAIT_STOP_AT_C  C 点停车 500ms
        │                                      │
        ▼                                      │
  STATE_RUN_TRACK_C_TO_B  C→B 左转弯循迹 (turn_mode=1)
        │                                      │
        ▼                                      │
  STATE_WAIT_STOP_AT_B  B 点停车 500ms
        │                                      │
        ▼                                      │
  STATE_ROTATE_TO_D    B 点原地右转 30°，对准 D 点
        │                                      │
        ▼                                      │
  STATE_GO_B_TO_D      B→D 对角直线
        │                                      │
        ▼                                      │
  STATE_WAIT_STOP_AT_D  D 点停车 500ms
        │                                      │
        ▼                                      │
  STATE_RUN_TRACK_D_TO_A  D→A 右转弯循迹 (turn_mode=2)
        │                                      │
        ▼                                      │
  STATE_WAIT_STOP_AT_A  A 点停车 500ms
        │                                      │
        │   ┌─── 圈数 < 目标圈数: 航向归零, 返回 STATE_ROTATE_TO_C
        ▼   │
  STATE_TASK_FINISH    停车, 任务完成
```

### 走 8 字赛道 (`MODE_FIGURE_8`)

```
  STATE_FIG8_FOLLOW    左偏置循迹, 累积航向变化
        │
        │  累计 |yaw| >= 340° 时, 一圈完成
        ▼
  STATE_FIG8_FINISH    判断圈数, 继续或停车
```

---

## PID 控制架构

四个 PID 控制器协同工作：

| PID 对象 | 类型 | Kp | Ki | Kd | 输出限幅 | 用途 |
|----------|------|----|----|----|---------|------|
| pid_speed_L | 增量式 | 2.7 | 0.55 | 0.01 | ±500 | 左轮速度环 |
| pid_speed_R | 增量式 | 2.7 | 0.55 | 0.01 | ±500 | 右轮速度环 |
| pid_angle | 位置式 | 2.5 | 0.0 | 10.0 | ±30 | 对角直线航向保持 |
| pid_track | 位置式 | 10.0 | 0.0 | 50.0 | ±17 | 红外传感器循迹纠偏 |

**增量式 PID** 用于速度环——天然抗积分饱和，切换目标速度时平滑过渡。
**位置式 PID** 用于角度环和循迹环——需要绝对输出量。

---

## MPU6050 姿态解算

### 传感器配置

- 采样率: ~167 Hz (1 kHz / (1+5))
- 陀螺仪量程: ±250 deg/s
- 加速度计量程: ±2g

### 解算流程 (每 5ms 调用一次)

```
读取原始数据 (14 字节, I2C)
  → 减去静态零偏 (初始化时 500 次采样平均)
  → 动态零漂校准 (陀螺静止时持续修正, 500 个样本窗口)
  → 去除动态漂移
  → 死区滤波 (|角速度| < 0.05 deg/s 强制置零)
  → 积分: yaw_total += gz_real × 0.005
  → 卡尔曼滤波 (Q=0.5, R=0.03)
  → 角度归化到 [-180°, 180°]
```

### 卡尔曼滤波

一维卡尔曼滤波器, 融合陀螺积分值与观测模型。过程噪声 Q=0.5 表征角速度的随机游走特性, 测量噪声 R=0.03 压制小幅抖动。

### 初始化要求

`MPU6050_Init()` 执行 500ms 的静态零偏校准, **小车在上电后必须保持静止**直到校准完成。

---

## 循迹算法

8 路红外传感器打包为一个字节 (bit0-bit7 对应 OUT1-OUT8), 黑线为 1, 白底为 0。

### 核心策略

1. **查表匹配**: 预定义了 6 种典型的黑线位置 bit 模式, 每种映射到 -90 ~ +90 的偏差值
2. **预判状态机**: 检测到线即将脱离视野时 (转弯预判), 维持上一拍方向持续 50 个周期, 避免急回
3. **丢线检测**: 连续 5 个周期无黑线视为丢线, 进入强制转弯模式, 差速 500 朝最后已知方向旋转
4. **转弯偏置**: 左转弯叠加 -20 偏差, 右转弯叠加 +20 偏差, 辅助过弯

偏差值送入 `pid_track` (位置式 PID), 输出作为左右轮差速量。

---

## VOFA 上位机通信

### 数据上行 (每 5ms 发送一帧)

VOFA+ JustFloat 协议, 5 通道浮点数据:

| 通道 | 数据 | 说明 |
|------|------|------|
| CH1 | current_yaw | 当前航向角 (°) |
| CH2 | Start_Yaw | 初始航向角 (°) |
| CH3 | encoder_L | 左轮编码器增量 |
| CH4 | encoder_R | 右轮编码器增量 |
| CH5 | line_data | 红外传感器原始字节 |

帧格式: 5 × float32 (20 bytes) + 尾部标记 `{0x00 0x00 0x80 0x7F}` = 24 字节/帧

### 指令下行 (串口接收, 换行符结尾)

| 指令 | 功能 |
|------|------|
| `1<值>\n` | 设置左轮 Kp |
| `2<值>\n` | 设置左轮 Ki (同时清零积分) |
| `3<值>\n` | 设置左轮 Kd |
| `4<值>\n` | 设置右轮 Kp |
| `5<值>\n` | 设置右轮 Ki (同时清零积分) |
| `6<值>\n` | 设置右轮 Kd |
| `X\n` | 紧急停车 |

---

## 运行参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| Base_Speed | 15 | 基础运行速度 |
| MOTOR_BASE_PWM | 1200 | 电机基础 PWM (占空比 1200/7200) |
| ROTATE_PWM | 700 | 原地旋转 PWM |
| TRACK_BASE_SPEED | 1400 | 循迹基础速度 |
| target_laps | 4 | 目标圈数 |
| Start_Rotate_Angle | -30° | A→C 旋转角度 (左转 30°) |
| Rotate_At_B_Angle | 30° | B→D 旋转角度 (右转 30°) |

---

## 开发环境

| 工具 | 版本 |
|------|------|
| IDE | Keil MDK uVision 5.32 |
| 编译器 | ARMCC V5.06 update 7 |
| CubeMX | 6.13.0 |
| HAL 库 | STM32Cube FW_F1 V1.8.7 |
| 上位机 | VOFA+ (JustFloat 协议) |
| 调试器 | ST-Link (SWD: PA13/PA14) |

---

## 编译与烧录

1. 用 Keil MDK 打开 `MDK-ARM/LFC.uvprojx`
2. 选择目标: STM32F103C8
3. 编译 (F7) → 生成 `MDK-ARM/LFC/LFC.hex`
4. 通过 Dap-Link 烧录 (F8)

---

## 使用说明

1. **上电**: 小车放置在赛道 A 点, 保持静止 1 秒等待 IMU 校准完成
2. **启动**: 校准完成后自动进入走矩形模式, 蜂鸣器响一声
3. **监控**: 用 VOFA+ 连接串口 (115200 8N1), 添加 JustFloat 控件即可查看实时波形
4. **调参**: 在 VOFA+ 发送指令实时调整 PID 参数, 小车立即生效
5. **停止**: 发送 `X` 指令或完成目标圈数后自动停车

### 切换赛道模式

修改 `main.c` 中 `Car_Start()` 的参数:
- `Car_Start(MODE_WHOLE_CIRCLE)` — 走矩形赛道
- `Car_Start(MODE_FIGURE_8)` — 走 8 字赛道
