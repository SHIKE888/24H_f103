# 🏎️ 24H — 双轮差速循迹小车

> 基于 STM32F103C8T6 | ICM42688 IMU | Mahony AHRS | 8路循迹 | 编码器速度闭环

<div align="center">

```mermaid
graph TD
    ICM[ICM42688<br/>6轴IMU] -->|SPI1| MCU[STM32F103C8T6<br/>72MHz ARM Cortex-M3]
    MCU -->|SPI1| ICM
    MCU -->|GPIO x8| TRACE[8路循迹传感器<br/>trace0~7]
    MCU -->|PWM+DIR| TB6612[TB6612 ×2<br/>双路电机驱动]
    MCU -->|I2C2| OLED[OLED 0.96<br/>SSD1306]
    TB6612 --> MA[电机A 左轮]
    TB6612 --> MB[电机B 右轮]
    MA --> ENCA[编码器A<br/>500线GMR]
    MB --> ENCB[编码器B<br/>500线GMR]
    ENCA -->|TIM3| MCU
    ENCB -->|TIM4| MCU
```

</div>

---

## 📋 目录

- [功能特性](#-功能特性)
- [运行模式](#-运行模式)
- [硬件架构](#-硬件架构)
- [引脚映射](#-引脚映射)
- [控制算法](#-控制算法)
- [按键操作](#-按键操作)
- [OLED 显示](#-oled-显示)
- [串口遥测](#-串口遥测)
- [项目结构](#-项目结构)
- [快速开始](#-快速开始)
- [调参指南](#-调参指南)

---

## 🚀 功能特性

| 特性 | 实现方式 | 频率 |
|------|----------|------|
| **IMU 姿态解算** | ICM42688 + Mahony AHRS | 100 Hz |
| **编码器速度闭环** | 500线 GMR × 4倍频 + 增量式 PID | 100 Hz |
| **Yaw 角闭环** | Mahony 欧拉角 + 增量式 PID | 100 Hz |
| **8路循迹** | 红外传感器 + 加权误差 PID | 100 Hz (10ms 主循环) |
| **融合模式** | 角度寻线 → 自动切入循迹 + 缓加速并线 | — |
| **OLED 实时显示** | SSD1306 I2C2, 5行参数刷新 | 20 Hz |
| **串口遥测** | USART2 输出调试数据 | 20 Hz |
| **按键交互** | 双按键, 支持短按/长按 | 轮询 |

---

## 🔄 运行模式

```mermaid
stateDiagram-v2
    [*] --> MODE_IDLE: 上电
    
    MODE_IDLE --> MODE_TRACK: 长按KEY2
    MODE_IDLE --> MODE_ANGLE: 长按KEY2
    
    MODE_TRACK --> MODE_TRACK: 短按KEY1 (启动/停止)
    MODE_TRACK --> MODE_ANGLE: 长按KEY2
    
    MODE_ANGLE --> MODE_ANGLE: 短按KEY1 (设定目标→出发)
    MODE_ANGLE --> MODE_HYBRID: 长按KEY2
    
    MODE_HYBRID --> MODE_HYBRID: 短按KEY1 (设定目标→融合模式)
    MODE_HYBRID --> MODE_TRACK: 长按KEY2
    
    state MODE_HYBRID {
        [*] --> 角度阶段: phase=0
        角度阶段 --> 预存反向角: 检测到黑线
        预存反向角 --> 循迹阶段: 500ms延迟 + 缓加速
        循迹阶段 --> 丢线直冲: 丢线800ms
        丢线直冲 --> 角度转向: 停车→Yaw闭环反向
        角度转向 --> 角度阶段: 同时重新寻线
    }
```

### 模式说明

| 模式 | 枚举值 | 说明 |
|------|--------|------|
| `MODE_IDLE` | 0 | 停机, 电机不转 |
| `MODE_TRACK` | 1 | 纯循迹模式, 8路传感器 PID 沿线行驶 |
| `MODE_ANGLE` | 2 | Yaw 角闭环直走, 保持设定方向 |
| `MODE_PENDING` | 3 | 角度模式待启动, 0.5s 倒计时 |
| `MODE_HYBRID` | 4 | 融合模式 (角度寻线 → 循迹 → Yaw反向寻线, 自动循环) |

### 融合模式生命周期

```mermaid
flowchart TD
    A[短按KEY1] --> B["设定前进方向 target_yaw"]
    B --> C["等待 500ms"]
    C --> D[/"Phase 0: 角度闭环寻线<br/>Yaw PID 保持方向<br/>监听8路循迹"/]
    D -->|检测到黑线| E["停车<br/>预存反向角<br/>saved_yaw = yaw + 180°"]
    E --> F["等待 500ms"]
    F --> G[/"Phase 1: 循迹阶段<br/>35%→100% 缓加速<br/>循迹 PID 沿线行驶"/]
    G -->|丢线| H["800ms 直冲"]
    H --> I["停车<br/>target_yaw = saved_yaw"]
    I --> D
```

---

## 🔧 硬件架构

### 主控

| 项目 | 参数 |
|------|------|
| MCU | STM32F103C8T6 (LQFP48) |
| 内核 | ARM Cortex-M3 |
| 主频 | 72 MHz (HSE 8MHz × PLL9) |
| Flash | 64 KB |
| SRAM | 20 KB |

### 传感器

| 传感器 | 型号 | 接口 | 量程 |
|--------|------|------|------|
| 6轴 IMU | ICM42688 | SPI1 (10MHz) | ±2000 dps / ±16g |
| 编码器 ×2 | 500线 GMR | TIM3/TIM4 编码器模式 | 2000 脉冲/转 (4倍频) |
| 循迹 ×8 | 红外反射式 | GPIO 输入 (经反相器) | 黑线=1, 白底=0 |

### 执行器

| 部件 | 型号 | 控制方式 |
|------|------|----------|
| 电机驱动 ×2 | TB6612FNG | PWM (TIM2, 0~7199) + 方向 GPIO |
| OLED 显示屏 | SSD1306 0.96" | I2C2 (PB10/PB11) |

---

## 📌 引脚映射

### 电机驱动

| 功能 | 信号 | 引脚 | 说明 |
|------|------|------|------|
| 左轮 PWM | MAPWM | **PA15** | TIM2_CH1 |
| 右轮 PWM | MBPWM | **PB3** | TIM2_CH2 (部分重映射) |
| 左轮 IN1 | MA1 | **PA1** | 方向控制 |
| 左轮 IN2 | MA2 | **PA4** | 方向控制 |
| 右轮 IN1 | MB1 | **PC14** | 方向控制 (反相) |
| 右轮 IN2 | MB2 | **PC15** | 方向控制 (反相) |

### 编码器

| 功能 | 信号 | 引脚 | 定时器 |
|------|------|------|--------|
| 左轮 A相 | MA_ENCODER_A | **PB4** | TIM3_CH1 |
| 左轮 B相 | MA_ENCODER_B | **PB5** | TIM3_CH2 |
| 右轮 A相 | MB_ENCODER_A | **PB6** | TIM4_CH1 |
| 右轮 B相 | MB_ENCODER_B | **PB7** | TIM4_CH2 |

### 循迹传感器

| 通道 | 引脚 | GPIO 位 | 物理位置 |
|------|------|---------|----------|
| trace0 | **PB12** | bit[0] | 最右侧 |
| trace1 | **PB13** | bit[1] | ↓ |
| trace2 | **PB14** | bit[2] | ↓ |
| trace3 | **PB15** | bit[3] | 中间偏右 |
| trace4 | **PA8** | bit[4] | 中间偏左 |
| trace5 | **PA9** | bit[5] | ↓ |
| trace6 | **PA10** | bit[6] | ↓ |
| trace7 | **PA11** | bit[7] | 最左侧 |

> **电平逻辑**: 传感器 → 反相器(NOT) → GPIO。黑线(反射弱) → 传感器输出高 → 反相器输出低 → 代码取反 → `黑线=1`

### IMU (SPI1)

| 功能 | 信号 | 引脚 |
|------|------|------|
| SPI 时钟 | ICM_SCK | **PA5** |
| SPI MISO | ICM_MISO | **PA6** |
| SPI MOSI | ICM_MOSI | **PA7** |
| SPI 片选 | ICM_CS | **PA0** (软件CS) |

### 显示与交互

| 功能 | 信号 | 引脚 | 接口 |
|------|------|------|------|
| OLED SCL | OLED_SCL | **PB10** | I2C2 |
| OLED SDA | OLED_SDA | **PB11** | I2C2 |
| 按键1 (启动/急停) | KEY1 | **PA12** | 上拉输入 |
| 按键2 (模式/速度) | KEY2 | **PA15** | 上拉输入 |

### 串口

| 功能 | 信号 | 引脚 | 用途 |
|------|------|------|------|
| USART2 TX | — | **PA2** | 遥测数据输出 |
| USART2 RX | — | **PA3** | 保留 |

### 定时器分配

| 定时器 | 功能 | 频率 |
|--------|------|------|
| **TIM1** | 主控制中断 (编码器+PID+IMU+AHRS+Yaw) | 100 Hz |
| **TIM2** | 电机 PWM (CH1/CH2) | Period=7199 |
| **TIM3** | 左轮编码器 (TI12 模式) | 4倍频 |
| **TIM4** | 右轮编码器 (TI12 模式) | 4倍频 |

---

## 🧠 控制算法

### 控制架构

```mermaid
graph TD
    subgraph TIM1_INT[TIM1 中断 100Hz]
        ENC[编码器脉冲采集] --> SPD[速度闭环 PID×2]
        IMU[ICM42688 SPI读取] --> AHRS[Mahony AHRS 姿态解算]
        AHRS --> YAW[Yaw角闭环 PID]
        SPD --> DIFF[差速合成]
        YAW --> DIFF
        DIFF --> PWM[PWM输出<br/>MotorA=base+turn / MotorB=base-turn]
    end

    subgraph MAIN[主循环 10ms]
        KEY[Key_Tick 按键扫描]
        TR[Trace_ReadAll 8路循迹] --> TRACK[Track_Process 循迹PID]
    end

    PWM -->|速度目标| MOTOR[电机A/B]
    TRACK -->|速度目标| MOTOR
```

### PID 参数

| PID | Kp | Ki | Kd | 输出限幅 | 平滑系数 | 用途 |
|-----|----|----|-----|----------|----------|------|
| 速度环 A | 3.0 | 0.5 | 0.2 | ±7199 | 0.3 | 左轮速度闭环 |
| 速度环 B | 3.0 | 0.5 | 0.2 | ±7199 | 0.3 | 右轮速度闭环 |
| Yaw 角 | 10.0 | 0.0 | 0.0 | ±1500 | 0.2 | 航向角闭环 |
| 循迹 | 0.035 | 0.006 | 0.0 | ±800 | 0.0 | 8路线偏差纠正 |

### 循迹算法详解

8 路传感器按等间距权重计算偏差：

| 通道 | trace0 | trace1 | trace2 | trace3 | trace4 | trace5 | trace6 | trace7 |
|------|--------|--------|--------|--------|--------|--------|--------|--------|
| 位置 | 最右 | → | → | 中右 | 中左 | → | → | 最左 |
| 权重 | +3000 | +1500 | +1000 | +250 | -250 | -1000 | -1500 | -3000 |

```
偏差 = Σ(权重 × 黑线检测) / 黑线数量
     负值 = 偏左 → 右转
     正值 = 偏右 → 左转
```

### 融合模式缓加速

从角度阶段切入循迹时，避免大角度高速冲出：

```mermaid
xychart-beta
    title "缓加速斜坡 (35% → 100%, 500ms)"
    x-axis "时间 (ms)" [0, 100, 200, 300, 400, 500]
    y-axis "速度比例 (%)" 0 --> 100
    line [35, 48, 61, 74, 87, 100]
```

---

## 🎮 按键操作

| 按键 | 操作 | 功能 |
|------|------|------|
| **KEY1** | 短按 | 启动/停止 (角度:设定Yaw并出发, 融合:设定目标出发, 循迹:启停切换) |
| **KEY1** | 长按 2s | **急停** — 关闭电机, 保持当前模式和目标方向 |
| **KEY2** | 短按 | **速度档** — 循环切换 500 → 750 → 1000 (编码器目标速度) |
| **KEY2** | 长按 2s | **模式切换** — IDLE → ANGLE → HYBRID → TRACK → IDLE |

---

## 📺 OLED 显示

```
┌──────────────────────────────┐
│ HYB ANGLE S0750             │ 第0行: 模式 + 阶段 + 基准速度
│ L:+0750/+00749/03500        │ 第1行: 左轮 目标/实际/PWM
│ R:+0750/+00751/03520        │ 第2行: 右轮 目标/实际/PWM
│ E+00000/-00001 BS0750       │ 第3行: 速度误差 + 基准速度
│ R+2 P-3 Y+45.2             │ 第4行: Roll/Pitch/Yaw
└──────────────────────────────┘
```

| 行 | 内容 | 说明 |
|----|------|------|
| 0 | `MODE PHASE SPEED` | ANG=角度, HYB=融合, TRACK=循迹 / 阶段 / 速度档 |
| 1 | `L:target/actual/pwm` | 左电机A 编码器目标/快照/PWM输出 |
| 2 | `R:target/actual/pwm` | 右电机B 编码器目标/快照/PWM输出 |
| 3 | `E:err_a/err_b BS:speed` | 左右轮速度误差 + 基准速度 |
| 4 | `R/P/Y` | Roll/Pitch/Yaw 欧拉角 |

在非融合模式时，第0行显示 8 路循迹传感器位图：

```
11100110 RUN    ← trace0~7 + 状态 (RUN/LST/IDL)
```

---

## 📡 串口遥测

USART2 以 20Hz 输出调试数据，格式：

```
debug:目标A,目标B,快照A,快照B,PWM_A,PWM_B,误差A,误差B,循迹状态,基准速度,目标Yaw,当前Yaw
```

示例：
```
debug:750,750,749,751,3500,3520,1,-1,1,750,45.2,45.3
```

| 字段 | 说明 |
|------|------|
| 目标A/B | 编码器速度目标值 |
| 快照A/B | 当前编码器瞬时速度 |
| PWM_A/B | 实际 PWM 占空比输出 |
| 误差A/B | 目标-实际 速度差 |
| 循迹状态 | 0=IDLE, 1=RUN, 2=LOST |
| Yaw | 目标Yaw角 / 当前Yaw角 (度) |

---

## 📁 项目结构

```
24H/
├── Core/
│   ├── Inc/
│   │   ├── main.h              # CubeMX 生成: 引脚定义, 外设句柄
│   │   ├── gpio.h / dma.h / i2c.h / spi.h / tim.h / usart.h
│   │   └── stm32f1xx_hal_conf.h
│   └── Src/
│       ├── main.c              # 主程序: 初始化 + 主循环 + TIM1 中断回调
│       ├── gpio.c / dma.c / i2c.c / spi.c / tim.c / usart.c
│       └── stm32f1xx_it.c      # 中断服务函数
│
├── User/
│   ├── AHRS/
│   │   ├── MahonyAHRS.h        # Mahony 姿态解算 (欧拉角输出)
│   │   └── MahonyAHRS.c
│   ├── Control/
│   │   ├── pid.h / pid.c       # 增量式 PID 控制器 (通用)
│   │   ├── track.h / track.c   # 8路循迹控制 (加权误差 PID)
│   │   └── yaw_ctrl.h / yaw_ctrl.c  # Yaw角度闭环 + 融合模式状态机
│   ├── delay/                  # 微秒延迟
│   ├── Encoder/
│   │   ├── encoder.h / encoder.c   # 编码器脉冲采集 (防溢出)
│   ├── ICM42688/
│   │   ├── icm42688_driver.h / icm42688_driver.c  # ICM42688 SPI驱动
│   ├── Key/
│   │   ├── key.h / key.c       # 按键驱动 (短按/长按检测)
│   ├── Motor/
│   │   ├── motor.h / motor.c   # TB6612 电机驱动 + 速度闭环
│   ├── OLED/
│   │   ├── OLED.h / OLED.c     # SSD1306 OLED 驱动 (I2C2)
│   │   └── oledfont.h / oledfont.c  # 字库
│   └── Trace/
│       ├── trace.h / trace.c   # 8路循迹传感器底层读取
│
├── Drivers/                    # HAL 库 (STM32F1xx)
├── MDK-ARM/                    # Keil MDK 工程文件
├── example/                    # 参考示例 (ICM42688 + MMC5603 9轴)
└── 24H.ioc                     # STM32CubeMX 配置文件
```

---

## 🚀 快速开始

### 环境要求

- **IDE**: Keil MDK-ARM v5 或更高
- **工具链**: ARM Compiler v5/v6
- **硬件**: STM32F103C8T6 核心板
- **烧录器**: ST-Link / J-Link / DAP-Link

### 编译与烧录

1. 打开 `MDK-ARM/24H.uvprojx`
2. 确认器件选择 STM32F103C8
3. 编译: <kbd>F7</kbd> (Build)
4. 烧录: <kbd>F8</kbd> (Download)

### 首次使用

```
1. 上电 → OLED 显示 "24H Init"
2. 等待 IMU 初始化完成 → "ICM42688 OK" / "Calib done"
3. 放置小车在平面上完成校准

操作流程:
┌─ 模式切换 ────────────────────────┐
│ 长按 KEY2 → 切换到 ANGLE 模式     │
│ 短按 KEY2 → 选择速度档 (500/750/1000) │
│ 短按 KEY1 → 小车出发!              │
└──────────────────────────────────┘
```

---

## 🎛️ 调参指南

### 速度档位

在 `main.c` 中修改速度表：

```c
const int32_t speed_table[] = {500, 750, 1000};
// 可改为: {300, 500, 700, 900, 1100}
```

### Yaw 角 PID (直走稳定性)

位置: `yaw_ctrl.c` 宏定义

```c
#define YAW_KP_DEFAULT 10.0f   // P: 增大=更强纠偏, 过大=振荡
#define YAW_KI_DEFAULT 0.00f   // I: 消除稳态误差
#define YAW_KD_DEFAULT 0.0f    // D: 抑制超调
#define YAW_OUT_MAX    1500.0f // 差速输出上限 (0~7199)
```

### 循迹 PID (沿线精度)

位置: `track.c` 宏定义

```c
#define TRACK_LINE_KP_DEFAULT 0.035f  // P: 增大=更快纠偏, 过大=蛇形
#define TRACK_LINE_KI_DEFAULT 0.006f  // I: 消除稳态偏距
#define TRACK_LINE_KD_DEFAULT 0.00f   // D: 抑制振荡
#define TRACK_TURN_LIMIT_DEFAULT 800  // 转弯差速上限
```

### 速度闭环 PID

位置: `main.c` 初始化代码

```c
PID_Init(&g_speed_pid_a, 3.0f, 0.5f, 0.2f, (float)PWM_MAX_DUTY);
PID_SetAlpha(&g_speed_pid_a, 0.3f);  // 输出平滑
```

### 融合模式缓加速

位置: `yaw_ctrl.h` 宏定义

```c
#define HYBRID_ENTRY_CYCLES      50    // 500ms, 增大=更平稳更慢
#define HYBRID_ENTRY_SPEED_MIN   0.35f // 35%起始, 减小=更稳更慢
```

### 丢线直冲时间

位置: `yaw_ctrl.c` 宏定义 `COAST_MS`

```c
#define COAST_MS 800  // 丢线后直冲等待时间(ms), 按赛道间隙调整
```

---

## 📐 坐标约定

```mermaid
graph LR
    subgraph 坐标约定
        direction TB
        CAR["🚗 车头 → +Y"]
    end
    X["+X Roll 右倾 →"]
    Y["+Y Pitch 抬头 →"]
    Z["+Z Yaw 顺时针俯视 →"]
```

- **Roll**: 绕 Y 轴 (左右倾斜)
- **Pitch**: 绕 X 轴 (前后俯仰)
- **Yaw**: 绕 Z 轴 (航向角, 0~±180°, 正=顺时针)

---

## 📝 开发日志

### 最近更新

| 日期 | 更新内容 |
|------|----------|
| 2026-07-15 | 修复融合模式切换后自动启动的 Bug (auto_restart 检查) |
| 2026-07-15 | 新增融合模式进入循迹缓加速 (35%→100%, 500ms) |
| — | 速度闭环从 PWM 直驱改为编码器反馈 PID |
| — | Yaw 角度闭环完成, 支持 MODE_ANGLE / MODE_HYBRID |
| — | 8路循迹 PID + 加权误差算法 |

---

## 📄 许可

本项目基于 STM32 HAL 库开发，用户代码部分遵循 [MIT License](LICENSE)。

> Copyright (c) 2026 shike888 — 详见 [LICENSE](LICENSE) 文件。

---

<div align="center">

**🏁 24H — Keep Racing! 🏁**

</div>
