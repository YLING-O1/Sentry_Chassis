# Sentry_Chassis

> 基于 **STM32G474RBT3** 的四轮 X 型全向哨兵底盘固件，面向 RoboMaster 机器人平台设计，采用四层模块化 C 架构、CMake + Ninja 现代构建体系与双 FDCAN 总线架构。

![MCU](https://img.shields.io/badge/MCU-STM32G474RBT3-03234B?logo=stmicroelectronics)
![Core](https://img.shields.io/badge/Core-Cortex--M4F%20%40%20144MHz-blue)
![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake)
![Language](https://img.shields.io/badge/Language-C11-A8B9CC?logo=c)
![Version](https://img.shields.io/badge/Version-v2.2.1-brightgreen)
![License](https://img.shields.io/badge/License-MIT-yellow)

---

## 目录

- [核心特性](#核心特性)
- [软件架构](#软件架构)
- [硬件平台与引脚分配](#硬件平台与引脚分配)
- [任务调度与控制算法](#任务调度与控制算法)
- [CAN 通信协议](#can-通信协议)
- [遥控器通道映射与安全保护](#遥控器通道映射与安全保护)
- [目录结构](#目录结构)
- [编译、烧录与调试](#编译烧录与调试)
- [关键调参入口](#关键调参入口)
- [已内置可扩展算法库](#已内置可扩展算法库)
- [开源协议](#开源协议)

---

## 核心特性

- **四轮 X 型全向轮运动学 / 动力学解算**：支持云台坐标系速度指令旋转变换、四轮等比例防饱和缩放，避免单轮限幅导致运动轨迹畸变。
- **双环底盘跟随 + 陀螺仪打滑补偿**：外环基于云台相对偏航角（支持连续死区与积分分离）+ `CH4` 角速度前馈，内环融合底盘 BMI088 `Gyro_Z` 闭环 PI 抑制全向轮打滑稳态误差。
- **小陀螺模式**：支持恒定自转角速度叠加云台方向平移，预留相位延迟前馈补偿项（$\theta_{\text{comp}} = \theta + k \cdot \omega$）。
- **板载 BMI088 恒温控制与六轴姿态解算**：通过 `HRTIM1` 输出 1 kHz PWM 驱动加热电阻实现 40 ℃ PID 恒温控制；1 kHz 采样结合静态零偏补偿与 Mahony 互补滤波解算连续多圈 Yaw/Pitch/Roll，并以 500 Hz 回传云台。
- **双 FDCAN 总线隔离**：
  - `FDCAN2`：底盘 4× DJI M3508（C620 电调）1 kHz 闭环控制 + INA228 CAN 功率计（`power_meter_V3.0`）实时功率/电压/电流/能量监测。
  - `FDCAN3`：底盘 ↔ 云台双向板间通信（遥控器 8 通道转发、云台 Yaw 编码器与 IMU 反馈、底盘 IMU 与状态回传）。
- **多级安全与失效保护**：遥控 100 ms 超时/越界自动卸力、云台失联自动锁死底盘、电机 100 ms 在线检测、静止零转矩防啸叫、独立看门狗（IWDG）跨 TIM6 心跳联动喂狗。

---

## 软件架构

工程用户代码位于 `HLY/` 目录下，严格遵循 **驱动层（Driver）→ 设备层（Device）→ 算法层（Algorithm）→ 应用层（Application）** 四层解耦设计：

```mermaid
flowchart TB
    subgraph APP["Application 应用层 (HLY/application)"]
        RC["app_remote_control<br/>遥控解析 / 模式调度 / 失联保护"]
        CH["app_chassis<br/>跟随双环 / 小陀螺 / 逆运动学分发"]
        IMU["app_IMU<br/>恒温调度 / 零偏校正 / Mahony AHRS"]
        MOT["app_motor<br/>四轮 M3508 管理 / FDCAN2 分发"]
        DEX["app_data_exchange<br/>FDCAN3 云台-底盘双板通信"]
    end

    subgraph ALG["Algorithm 算法层 (HLY/algorithm)"]
        A1["alg_omni_wheel_chassis<br/>四轮全向逆运动学 & 逆动力学"]
        A2["alg_chassis_following / alg_spin_top<br/>底盘跟随 & 小陀螺坐标变换"]
        A3["alg_PID / alg_rotation_matrix / alg_timer<br/>增强 PID / 旋转矩阵 / 软定时器"]
        A4["扩展算法库<br/>Maclaurin 功率控制 / 坡道阻力补偿<br/>斜坡规划 / Kalman & FIR 滤波 / FSM"]
    end

    subgraph DVC["Device 设备层 (HLY/device)"]
        D1["dvc_DJI_M3508<br/>C620 反馈解析 / 跨圈计数 / 速度环"]
        D2["dvc_BMI088<br/>六轴 SPI 驱动 / 温控 PID / DMA 状态机"]
        D3["dvc_power_meter<br/>INA228 功率计 0x401~0x404 解码"]
    end

    subgraph DRV["Driver 驱动层 (HLY/driver) & STM32 HAL (Core)"]
        R1["drv_can (FDCAN2 / FDCAN3)"]
        R2["drv_spi (SPI1 + DMA1)"]
        R3["drv_pwm (HRTIM1_CHC1)"]
        R4["drv_wdg (IWDG) / drv_math"]
    end

    RC --> CH
    RC --> DEX
    CH --> A1 & A2 & A3
    CH --> MOT
    IMU --> D2
    DEX --> IMU
    MOT --> D1 & D3
    D1 & D3 --> R1
    DEX --> R1
    D2 --> R2 & R3
```

---

## 硬件平台与引脚分配

### 主控与时钟配置

| 参数 | 配置 |
| :--- | :--- |
| **MCU** | STM32G474RBT3（LQFP64，Cortex-M4F，硬件单精度 FPU `fpv4-sp-d16`） |
| **外部晶振 (HSE)** | 8 MHz（`PF0` / `PF1`） |
| **系统主频 (SYSCLK)** | **144 MHz**（PLL：`PLLM=1, PLLN=36, PLLR=2`，AHB/APB1/APB2 均为 144 MHz） |
| **HAL 固件库** | STM32Cube FW_G4 V1.6.3（STM32CubeMX 6.18.1） |
| **独立看门狗 (IWDG)** | LSI 32 kHz，Prescaler 4，Reload 4095（超时约 **512 ms**） |

### 外设与 GPIO 引脚表

| 功能模块 | 外设 | 引脚 | 标签 / 复用功能 | 参数说明 |
| :--- | :--- | :--- | :--- | :--- |
| **底盘执行总线** | `FDCAN2` | `PB5` / `PB6` | `FDCAN2_RX` / `FDCAN2_TX` | 经典 CAN，**1 Mbps**（4× M3508 + CAN 功率计） |
| **FDCAN2 使能** | GPIO | `PC1` | `CAN2_STB` | 推挽输出，默认拉低（Normal 模式） |
| **板间通信总线** | `FDCAN3` | `PB3` / `PB4` | `FDCAN3_RX` / `FDCAN3_TX` | 经典 CAN，**1 Mbps**（连接云台主控） |
| **FDCAN3 使能** | GPIO | `PB10` | `CAN3_STB` | 推挽输出，默认拉低（Normal 模式） |
| **板载 IMU 总线** | `SPI1` | `PA5` / `PA6` / `PA7` | `SCK` / `MISO` / `MOSI` | 主机全双工，**4.5 Mbit/s**，绑定 `DMA1_Ch1(RX)` / `DMA1_Ch2(TX)` |
| **IMU 片选** | GPIO | `PC4` / `PA4` | `CS_Accel` / `CS_Gyro` | 软件低有效片选，默认拉高 |
| **IMU 数据就绪中断** | EXTI | `PB0` / `PB1` | `INT_Accel` / `INT_Gyro` | 上升沿触发（`EXTI1` 已使能，优先级 2） |
| **IMU 恒温加热** | `HRTIM1` | `PB12` | `HRTIM1_CHC1` | Timer C，DIV4，Period=36000，**1 kHz PWM**（最大占空比限制 50%） |
| **运行指示灯** | GPIO | `PA15` | `LED` | 由 `TIM3` 每 1 s 翻转一次 |
| **调试接口** | SWD | `PA13` / `PA14` | `SWDIO` / `SWCLK` | 支持 DAPLink / CMSIS-DAP（最高 10 MHz） |

---

## 任务调度与控制算法

### 时基与中断优先级分配

| 调度源 | 周期 / 频率 | NVIC 抢占优先级 | 核心职责 |
| :--- | :--- | :---: | :--- |
| `FDCAN2 / FDCAN3` Rx | 事件驱动 | `0` | 排空 FIFO0/FIFO1，分发 M3508 反馈、功率计报文、云台遥控与反馈帧 |
| `DMA1_Ch1 / Ch2` | 事件驱动 | `0` | SPI1 DMA 收发完成中断 |
| `TIM6` | **1 ms (1 kHz)** | `1` | 四轮 M3508 PID 计算、CAN 电机控制帧下发、`tim6_heartbeat` 心跳计数 |
| `TIM7` | **100 ms (10 Hz)** | `2` | 四轮 M3508 在线状态检测（离线自动清零输出与积分） |
| `EXTI1` | 事件驱动 | `2` | BMI088 陀螺仪 DRDY 中断（预留给 DMA 状态机模式） |
| `TIM3` | **1 s (1 Hz)** | `3` | 板载 `LED` 运行心跳翻转 |
| `main()` 主循环 | 前台轮询 + SysTick | — | 1 kHz IMU 采样与 Mahony 姿态解算、1 kHz 遥控解析与底盘逆解、500 Hz 底盘 IMU 回传、功率计快照读取、50 ms 看门狗心跳校验喂狗 |

### 核心控制逻辑

1. **底盘坐标系与四轮 X 型全向轮逆运动学**（`alg_omni_wheel_chassis.c`）
   - 坐标系定义：`+vx` 向右，`+vy` 向前，`+omega` 俯视逆时针（CCW）。
   - 轮位与电机 ID 映射：`LF (0x201)`、`LB (0x202)`、`RB (0x203)`、`RF (0x204)`，原装减速比 `3591/187 ≈ 19.2:1`，轮心距 $r_{\text{center}} = 0.25495\text{ m}$，轮半径 $R = 0.07674\text{ m}$。
   - 任一轮解算角速度超出 `CHASSIS_MAX_OMEGA`（`45.0 rad/s`）时，四轮按同一比例系数整体缩小，保持平移与旋转比例不变。
2. **底盘跟随双闭环**（`app_chassis.c`）
   - **角度外环**：以云台相对偏航角取反并归一化至 $(-\pi, \pi]$ 作为反馈，结合连续死区（`0.02 rad`）、积分分离（`0.35 rad`）并叠加左摇杆 `CH4` 旋转速度前馈，输出期望自转角速度 $\omega_{\text{follow}}$。
   - **角速度内环**：以底盘 BMI088 `Gyro_Z` 为实际自转角速度反馈，通过 PI 补偿全向轮侧向打滑带来的稳态跟随滞后；若底盘 IMU 异常，自动退回开环并清零内环积分。
3. **小陀螺模式**（`alg_spin_top.c`）
   - 将云台坐标系平移速度按补偿后偏航角 $\theta_{\text{comp}} = \theta_{\text{yaw}} + k_{\text{ff}} \cdot \omega_z$ 旋转至底盘坐标系，同时叠加设定自转角速度 `CHASSIS_SPIN_OMEGA`（默认 `7.0 rad/s`）。
4. **BMI088 恒温与姿态解算**（`app_IMU.c` / `dvc_BMI088.c`）
   - 加速度计量程 `±6 g`（400 Hz），陀螺仪量程 `±2000 °/s`（1000 Hz），采样扣除实测三轴静态零偏。
   - 每 1.5 s 更新一次恒温 PID（目标 `40 ℃`，`Kp=80, Ki=20, Kd=0`）；温度或通信异常时立即关闭加热但不阻断传感器读取。
   - Mahony 六轴互补滤波（`2*Kp = 1.0, 2*Ki = 0.01`）仅在加速度模长处于 `6 ~ 14 m/s²` 时融合重力修正水平姿态，并对 Yaw 角做跨 $\pm\pi$ 连续多圈解缠。

---

## CAN 通信协议

所有 CAN 报文均为 **8 字节经典 CAN 标准数据帧（1 Mbps）**；多字节整数默认**大端序（Big-Endian）**，IEEE-754 单精度浮点数为 STM32 原生**小端序（Little-Endian）**。

### 1. `FDCAN2` — 底盘执行器与功率计

| 方向 | CAN ID | 周期 | 帧内容说明 |
| :--- | :---: | :---: | :--- |
| Chassis → ESC | `0x200`（槽位分配） | 1 kHz | 四轮 M3508 控制电流（`int16_t` 大端，依次对应 `LF / LB / RB / RF`） |
| ESC → Chassis | `0x201 ~ 0x204` | 1 kHz | C620 电调反馈：机械角度（0~8191）、转速（RPM）、转矩电流、温度（℃） |
| PowerMeter → Chassis | `0x401` | 200 Hz | `float` 母线电压 `bus_voltage` (V) + `float` 电流 `current` (A) |
| PowerMeter → Chassis | `0x402` | 200 Hz | `float` 瞬时功率 `power` (W) + `float` 累计能量 `energy` (J) |
| PowerMeter → Chassis | `0x403` | 200 Hz | `float` 累计电荷 `charge` (C) + `float` INA228 芯片温度 `die_temp` (℃) |
| PowerMeter → Chassis | `0x404` | 200 Hz | 状态帧：`D0=version(1)`, `D1=seq`, `D2=flags(bit0:VI, bit1:PE, bit2:QT, bit3:ALERT)`, `D3~D6=uptime_ms(大端)`, `D7=diag_flags` |
| Chassis → PowerMeter | `0x410` | 按需 | 控制帧：`D0=version(1)`, `D1=cmd(0x01: 清零能量/电荷累计值)`, `D2~D7=0` |

> **功率计整组提交机制**：`0x401 ~ 0x403` 按严格顺序写入中断暂存区，全部有限性校验通过且收到版本号匹配的 `0x404` 后原子提交；超时 `100 ms` 判定离线。

### 2. `FDCAN3` — 云台 ↔ 底盘板间通信

#### 云台 → 底盘（接收）

| CAN ID | 数据格式 | 字段说明 |
| :---: | :--- | :--- |
| `0x302` | `4 × uint16_t`（大端） | 遥控器 `CH1 ~ CH4` 脉宽（有效范围 `1000 ~ 2000 µs`） |
| `0x303` | `4 × uint16_t`（大端） | 遥控器 `CH5 ~ CH8` 脉宽（有效范围 `1000 ~ 2000 µs`） |
| `0x304` | `2 × float`（小端） | 云台 Yaw 相对底盘机械角 `yaw_angle` (`[-π, π] rad`) + `yaw_omega` (`rad/s`) |
| `0x305` | `2 × float`（小端） | 云台 IMU `Accel_X`, `Accel_Y` (`m/s²`) |
| `0x306` | `2 × float`（小端） | 云台 IMU `Accel_Z` (`m/s²`), `Gyro_X` (`rad/s`) |
| `0x307` | `2 × float`（小端） | 云台 IMU `Gyro_Y`, `Gyro_Z` (`rad/s`) |
| `0x308` | `2 × float`（小端） | 云台 IMU `Roll`, `Pitch` (`rad`) |
| `0x309` | `2 × float`（小端） | 云台 IMU `Yaw` (`rad`), `temperature` (`℃`) |
| `0x301` | 状态帧（收尾提交） | `D0=version(1)`, `D1=seq`, `D2=flags(bit0:yaw_motor_valid, bit1:imu_valid, bit2:attitude_valid)`, `D3~D6=uptime_ms(大端)`, `D7=0` |

#### 底盘 → 云台（发送，500 Hz / 2 ms 周期）

| CAN ID | 数据格式 | 字段说明 |
| :---: | :--- | :--- |
| `0x101` | `2 × float`（小端） | 底盘 IMU `Accel_X`, `Accel_Y` (`m/s²`) |
| `0x102` | `2 × float`（小端） | 底盘 IMU `Accel_Z` (`m/s²`), `Gyro_X` (`rad/s`) |
| `0x103` | `2 × float`（小端） | 底盘 IMU `Gyro_Y`, `Gyro_Z` (`rad/s`) |
| `0x104` | `2 × float`（小端） | 底盘 IMU `Roll`, `Pitch` (`rad`) |
| `0x105` | `2 × float`（小端） | 底盘 IMU `Yaw` (连续多圈 `rad`), `temperature` (`℃`) |
| `0x106` | 状态帧 | `D0=version(1)`, `D1=seq`, `D2=flags(bit0:imu_valid, bit1:solved_valid)`, `D3~D6=uptime_ms(大端)`, `D7=0` |

---

## 遥控器通道映射与安全保护

### 通道定义（脉宽 1000 ~ 2000 µs，中位 1500 µs，死区 ±20 µs）

| 通道 | 控件 | 映射功能 | 档位 / 范围说明 |
| :---: | :---: | :--- | :--- |
| `CH1` | 右摇杆左右 | 云台系横向平移 `vx` | 归一化至 `[-1, 1]`，满速 `1.5 m/s`（与 `CH2` 联合圆形合速度限幅） |
| `CH2` | 右摇杆前后 | 云台系纵向平移 `vy` | 归一化至 `[-1, 1]`，满速 `1.5 m/s` |
| `CH4` | 左摇杆左右 | 跟随模式自转角速度前馈 | 仅在 `CHASSIS_FOLLOW` 生效，增益 `CHASSIS_FOLLOW_FF_KX = -0.006` |
| `CH5` | 开关 `SA`（两段） | 整机总使能 | `< 1250 µs`：`Robot_Enable`；`≥ 1250 µs`：`Robot_Disable`（安全卸力） |
| `CH6` | 开关 `SB`（三段） | 底盘运动模式 | `< 1250 µs`：锁定（`CHASSIS_LOCK`）；`1250~1750 µs`：跟随（`CHASSIS_FOLLOW`）；`> 1750 µs`：小陀螺（`CHASSIS_SPIN`） |
| `CH7` | 开关 `SC`（三段） | 发射状态同步 | `< 1250 µs`：`SHOOT_STOP`；`1250~1750 µs`：`SHOOT_READY`；`> 1750 µs`：`SHOOT_FIRE` |
| `CH8` | 开关 `SD`（两段） | 云台模式同步 | `< 1250 µs`：`GIMBAL_STABILIZATION`；`> 1750 µs`：`GIMBAL_MANUAL` |

### 多级安全防护机制

- **上电默认失能**：`SA_State` 初始值为 `Robot_Disable`，避免上电未收到遥控信号时意外动作。
- **遥控失联 / 越界保护**：`0x302` 或 `0x303` 任一组超过 `100 ms` 未更新或任一通道超出 `[1000, 2000] µs`，立即触发 `App_Chassis_Disable()`，将四轮切至 `Control_Method_TORQUE`（目标转矩 `0`）并复位速度环 PID，避免主动刹车顶手。
- **静止零转矩卸力**：当目标轮速 `≤ 1e-4 rad/s` 且实测轮速 `< 0.05 rad/s` 时，自动切为零转矩模式并复位速度环积分，消除静止抖动与积分蠕变。
- **云台反馈异常降级**：云台 `0x301` 链路超时 `100 ms` 或 `yaw_motor_valid` 为假时，跟随和小陀螺模式自动切入 `App_Chassis_Lock()`。
- **心跳联动看门狗**：主循环每 `50 ms` 检查一次 `TIM6` 中断维护的 `tim6_heartbeat`，仅当主循环与 `1 kHz` 中断同时正常运行时才刷新 `IWDG`。

---

## 目录结构

```text
Sentry_Chassis/
├── CMakeLists.txt               # 顶层 CMake 构建脚本
├── CMakePresets.json            # Ninja + arm-none-eabi-gcc Debug/Release 预设
├── MicroLink_G4.cfg             # OpenOCD CMSIS-DAP (SWD) 烧录与调试配置
├── Sentry_Chassis.ioc           # STM32CubeMX 工程配置文件
├── STM32G474xx_FLASH.ld         # 链接脚本
├── startup_stm32g474xx.s        # 启动汇编文件
├── cmake/                       # 工具链文件与 CubeMX 自动生成的 CMake 子配置
├── Core/                        # STM32CubeMX 生成的 HAL 初始化、中断与 main.c
├── Drivers/                     # STM32G4 HAL 驱动库与 CMSIS
└── HLY/                         # 用户核心业务代码（四层架构）
    ├── driver/                  # 驱动层：drv_can / drv_spi / drv_pwm / drv_wdg / drv_math
    ├── device/                  # 设备层：dvc_DJI_M3508 / dvc_BMI088 / dvc_power_meter
    ├── algorithm/               # 算法层：全向轮解算 / 跟随 / 小陀螺 / PID / 功率管理 / 滤波等
    └── application/             # 应用层：app_chassis / app_motor / app_IMU / app_data_exchange / app_remote_control
```

---

## 编译、烧录与调试

### 环境依赖

- **CMake** `>= 3.22`
- **Ninja** 构建工具
- **Arm GNU Toolchain**（`arm-none-eabi-gcc` 并加入系统 `PATH`）
- **OpenOCD**（用于 CMSIS-DAP / DAPLink 烧录与调试）
- 推荐 IDE：**CLion**（已内置 `CMakePresets.json` 支持）或 **VS Code + CMake Tools**

### 命令行编译

```bash
# 1. 克隆仓库
git clone https://github.com/YLING-O1/Sentry_Chassis.git
cd Sentry_Chassis

# 2. 配置并编译 Debug 版本
cmake --preset Debug
cmake --build --preset Debug

# 或编译 Release 版本（-Os）
cmake --preset Release
cmake --build --preset Release
```

编译产物位于 `build/Debug/Sentry_Chassis.elf`（或 `build/Release/Sentry_Chassis.elf`），链接时会自动打印 Flash / RAM 内存占用并生成 `.map` 文件。

### 使用 OpenOCD 烧录（CMSIS-DAP / MicroLink）

工程根目录已提供 `MicroLink_G4.cfg`（SWD 模式，默认 10 MHz；如走线较长连接不稳定，可将 `adapter speed` 调低至 `2000` 或 `1000`）：

```bash
openocd -f MicroLink_G4.cfg -c "program build/Debug/Sentry_Chassis.elf verify reset exit"
```

---

## 关键调参入口

| 调参类别 | 所在文件 | 关键宏 / 参数 | 当前默认值 |
| :--- | :--- | :--- | :--- |
| **底盘机械尺寸** | `HLY/application/Inc/app_chassis.h` | `CHASSIS_R_CENTER` / `CHASSIS_WHEEL_RADIUS` | `0.25495 m` / `0.07674 m` |
| **轮速与扭矩限幅** | `HLY/application/Inc/app_chassis.h` | `CHASSIS_MAX_OMEGA` / `CHASSIS_MAX_TORQUE` | `45.0 rad/s` / `2.5 N·m` |
| **跟随角度外环** | `HLY/application/Inc/app_chassis.h` | `CHASSIS_FOLLOW_KP` / `KI` / `I_SEP` / `OUT_MAX` | `6.5` / `2.0` / `0.35 rad` / `6.0 rad/s` |
| **跟随自转内环** | `HLY/application/Inc/app_chassis.h` | `CHASSIS_YAW_OMEGA_KP` / `KI` / `GYRO_DIR` / `CMD_MAX` | `0.4` / `4.0` / `+1.0` / `8.0 rad/s` |
| **小陀螺参数** | `HLY/application/Inc/app_chassis.h` | `CHASSIS_SPIN_OMEGA` / `CHASSIS_FEEDFORWARD_K` | `7.0 rad/s` / `0.0 s` |
| **遥控速度与方向** | `HLY/application/Inc/app_remote_control.h` | `CHASSIS_RC_MAX_SPEED_MPS` / `VX_DIR` / `VY_DIR` / `FOLLOW_FF_KX` | `1.5 m/s` / `+1.0` / `+1.0` / `-0.006` |
| **四轮速度环 PID** | `HLY/application/Src/app_motor.c` | `LF / LB / RB / RF` `PID_Omega`（`Kp`, `Ki`, `Out_Max=10000`） | 按单轮实测标定 |
| **IMU 零偏与恒温** | `HLY/application/Src/app_IMU.c`<br/>`HLY/application/Src/app_chassis.c` | `BMI088_GYRO_BIAS_X/Y/Z`<br/>`App_IMU_Init(kp, ki, kd, target_c)` | `(-0.002448, -0.001605, +0.001793) rad/s`<br/>`(80, 20, 0, 40 ℃)` |

---

## 已内置可扩展算法库

以下模块已完整实现并加入 `CMakeLists.txt` 编译，可直接用于后续裁判系统功率控制、坡道补偿与状态估计等进阶功能开发：

- **`alg_power_management`**：基础电机功率模型与二阶 Maclaurin 功率估计模型（$P = k_0 + k_1 I + k_2 \omega + k_3 I \omega + k_4 I^2 + k_5 \omega^2$），支持正功率衰减、全电流统一衰减以及保留补偿电流的动力学分量衰减，与 `dvc_power_meter` 无缝衔接。
- **`alg_torque_compensation`**：基于底盘姿态旋转矩阵的坡面重力前馈（含常规版与重心投影加权版）及低速线性过渡/二次曲线阻力补偿。
- **`alg_slope_constrained_planner`**：支持实测值优先 / 目标值优先、非对称加减速步长的斜坡规划器。
- **`alg_kalman_filter` & `alg_fourier_filter`**：标量与完整 1D 卡尔曼滤波器（含预测步与控制输入），以及支持低通/高通/带通/带阻的 FIR 傅里叶卷积滤波器。
- **`alg_finite_state_machine` & `alg_queue`**：带状态驻留计数的通用有限状态机与动态循环队列。
- **`dvc_BMI088` DMA 模式**：已内置基于 `EXTI1 + SPI1 DMA` 的非阻塞链式采样状态机与超时自恢复看门狗接口，可按需从轮询切换至全异步采样。

---

## 开源协议

本项目用户代码（`HLY/` 及工程配置）基于 [MIT License](LICENSE) 开源。`Drivers/` 与 `Core/` 中由 STM32CubeMX 自动生成的 HAL/CMSIS 代码仍遵循 STMicroelectronics 与 ARM 的原始许可条款。
