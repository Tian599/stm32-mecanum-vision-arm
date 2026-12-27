# 麦克纳姆轮视觉对准与夹取小车

**STM32F103ZET6 · OpenMV · 四轮全向底盘 · 视觉伺服 · 机械臂取放**

![MCU](https://img.shields.io/badge/MCU-STM32F103ZET6-03234B)
![Vision](https://img.shields.io/badge/Vision-OpenMV-4CAF50)
![IDE](https://img.shields.io/badge/IDE-Keil%20MDK-0091BD)
![Language](https://img.shields.io/badge/Language-C%20%2F%20MicroPython-orange)
![License](https://img.shields.io/badge/License-MIT-yellow)

> 一台以 **STM32F103ZET6** 为主控的麦克纳姆轮移动机器人。OpenMV 负责识别目标色块并回传像素坐标，STM32 以双轴视觉伺服闭环驱动底盘对准目标，随后可通过蓝牙串口指令触发机械臂的夹取与自动取放流程。项目还包含编码器测速 PID、航向与位置闭环、蓝牙遥控、串口 IMU、步进升降机构及 TFT 调试界面。

**English summary** — A four-wheeled mecanum robot built around an STM32F103ZET6. An OpenMV camera detects a colour-coded target and streams image coordinates over UART; the STM32 closes a dual-axis visual-servo loop to centre the chassis, after which a servo/stepper arm executes a pick-and-place sequence. The project also covers Bluetooth teleoperation, encoder-based PID speed control, IMU heading control, an Emm_V5 lift stepper and a TFT debug display.

---

## 演示与实物

<p align="center">
  <img src="docs/images/robot-demo.jpg" alt="实物小车与夹爪抓取" width="48%">
  <img src="docs/images/cad-assembly.jpg" alt="SolidWorks 装配模型" width="48%">
</p>

<p align="center"><em>左：实物与夹爪夹取状态；右：SolidWorks 装配模型</em></p>

## 项目简介

麦克纳姆轮底盘可以独立控制 `vx / vy / ω` 三个自由度，适合在狭窄场地内做平移对准。本项目将“看—想—动”串成一个闭环：

1. **感知**：OpenMV 以 QVGA（320×240）采集图像，用 LAB 颜色阈值寻找最大色块，通过 UART 回传色块中心坐标 `A<cx>X<cy>Y`；目标丢失时发送 `Q`。
2. **决策**：STM32 解析视觉帧，计算色块中心与画面中心 `(160, 120)` 的偏差，在死区内保持静止，偏差较大时按比例输出 `vx / vy` 指令。
3. **执行**：麦克纳姆轮逆运动学把 `vx / vy / ω` 分配到四个车轮，编码器速度环与增量式 PID 驱动电机；底盘在视觉引导下完成对准。
4. **操作**：蓝牙串口接收遥控指令；`m` 指令启动自动取放任务——升降台下降、夹爪闭合、抬升、转台旋转 180°、下降、松开、抬升、转台复位。

项目同时保留了位置/航向闭环、串口 IMU、Emm_V5 步进控制器和 TFT LCD 状态显示，便于调参与扩展。

## 能力清单

- **全向移动**：四轮麦克纳姆轮，支持前后、左右平移与原地旋转。
- **速度闭环**：四路编码器测速，增量式 PID 速度环，PWM 输出限幅。
- **姿态/位置控制**：串口 IMU 航向反馈 + 位置 PID + 航向 PID，可切换遥控模式与位置闭环模式。
- **双轴视觉伺服**：图像平面 X/Y 双轴对准，带死区、最低/最高速度限制、稳定判据和丢目标超时。
- **机械臂与升降**：3 路舵机（夹爪、转台、平台）+ Emm_V5 步进升降；自动取放流程由状态变量驱动。
- **蓝牙遥控**：速度档位、按一下/松开的按键语义、心跳包、超时自动停车。
- **调试能力**：TFT LCD 实时显示四轮编码器、速度、目标速度、位置/航向、视觉坐标与任务阶段。
- **可调参数**：视觉阈值在 OpenMV 脚本顶部；图像中心、死区、Kp、限幅、稳定/丢失周期数等集中在 `firmware/USER/main.c` 顶部宏定义中。

## 系统结构

```mermaid
flowchart LR
  CAM["OpenMV<br/>LAB 色块检测"] -->|UART4 115200<br/>A&lt;cx&gt;X&lt;cy&gt;Y / Q| MCU["STM32F103ZET6<br/>主控"]
  BT["蓝牙串口模块"] <-->|UART5 9600<br/>遥控指令 / 心跳| MCU
  IMU["串口 IMU"] -->|USART3 9600<br/>航向角| MCU
  MCU -->|USART2 115200| LIFT["Emm_V5 步进<br/>升降台"]
  MCU -->|PWM| SERVO["3 路舵机<br/>夹爪 / 转台 / 平台"]
  MCU -->|PWM| DRV["TB6612 驱动"] --> MOT["4 路编码器电机"]
  MOT -->|正交编码器| MCU
  MCU -->|SPI| LCD["TFT LCD<br/>调试显示"]
```

- **控制节拍**：TIM6 定时中断约 100 Hz，执行编码器采样、运动学解算、PID 与视觉对准；TIM7 约 10 Hz，执行蓝牙超时/心跳、夹爪缓动与自动任务时序。
- **模式**：`bt_drive_mode = 1` 时由蓝牙速度指令接管；`bt_drive_mode = 0` 时运行位置/航向闭环，可在该模式叠加视觉对准。

## 视觉对准流程

```text
OpenMV 循环（约 40 ms/帧）
  ├─ 查找最大色块
  ├─ 有目标 → UART: A<cx>X<cy>Y
  └─ 无目标 → UART: Q

STM32 UART4 中断解析
  ├─ 收到 A<cx>X<cy>Y → 更新 opemv_X / opemv_Y，标记 openmv_has_target
  └─ 收到 Q            → 清除目标标记

TIM6 控制循环
  ├─ 计算 err_x = cx - 160, err_y = cy - 120
  ├─ |err_x|≤8 且 |err_y|≤8：进入死区，停止平移
  │    └─ 连续 10 个控制周期满足 → 输出 ALIGN OK 并退出对准
  ├─ 否则：vx = clip(err_x × Kp_x), vy = clip(err_y × Kp_y)
  │    └─ 速度限制在 12 ~ 45 之间
  └─ 连续 25 个周期没有新帧 → 输出 ALIGN LOST 并停车
```

- 默认参数：画面中心 `(160, 120)`，X/Y 死区均为 `8 px`，`Kp_x = -0.28`、`Kp_y = -0.20`，速度限幅 `12 ~ 45`。
- 负的 Kp 用于匹配当前电机安装方向；换电机/改接线后需要重新确认方向与增益。
- 对准完成后不会自动触发夹取，需要上层发送 `m`（或自行扩展状态机/上位机脚本）。这样可以把“视觉对准”和“机械臂动作”分开调试。

## 自动取放流程

蓝牙发送 `m` 后，`flag_do_task` 依次经历 `-3 → 5`，在 TIM7 节拍下执行：

| 阶段 | 动作 |
| --- | --- |
| 下降 | Emm_V5 步进向下 |
| 夹紧 | 夹爪舵机闭合 |
| 抬升 | 步进向上 |
| 转台 | 转台旋转到后方（约 180°） |
| 下降 | 步进向下到放料位 |
| 松开 | 夹爪张开 |
| 抬升 | 步进向上 |
| 复位 | 转台回到前方 |

任务时序是固定流程，不包含抓取成功检测；详见 `firmware/USER/main.c` 中 `TIM7_IRQHandler` 的 `flag_do_task` 分支。

## 硬件配置

| 模块 | 说明 | 作用 |
| --- | --- | --- |
| 主控 | STM32F103ZET6，Cortex-M3，72 MHz | 运动控制、视觉解析、任务调度 |
| 视觉 | OpenMV（QVGA 320×240） | 色块检测、坐标回传 |
| 底盘 | 4× 麦克纳姆轮 + 编码器直流电机 | 全向移动 |
| 驱动 | TB6612 H 桥驱动 | 四路电机 PWM |
| 姿态 | 串口 IMU（HWT 协议） | 航向角反馈 |
| 机械 | 夹爪/转台/平台 3 路舵机 + Emm_V5 步进升降 | 夹取与取放 |
| 通信 | 蓝牙串口模块 | 遥控与指令下发 |
| 显示 | SPI TFT LCD | 调试状态显示 |
| 电源 | 12 V 电池 | 电机与驱动供电 |

机械参数定义在 `firmware/HARDWARE/Motor_control.h`：车身长 20 cm、宽 22 cm、轮径 7.5 cm（以实物和代码常量为准，修改底盘后应同步更新）。

## 通信接口

| 链路 | 引脚 | 参数 | 说明 |
| --- | --- | --- | --- |
| UART4 | TX=PC10，RX=PC11 | 115200 | OpenMV 视觉帧；OpenMV UART3 TX(P4) 接 STM32 RX(PC11)，共地 |
| UART5 | TX=PC12，RX=PD2 | 9600 | 默认蓝牙遥控（`BT_USE_UART5 = 1`） |
| USART1 | TX=PA9，RX=PA10 | 9600 | 可选蓝牙口；将 `BT_USE_UART5` 改为 0 后启用 |
| USART2 | TX=PA2，RX=PA3 | 115200 | Emm_V5 步进升降 |
| USART3 | TX=PB10，RX=PB11 | 9600 | 串口 IMU |

接线细节、OpenMV 具体连线与蓝牙命令表见 [`docs/hardware.md`](docs/hardware.md) 和 [`docs/command-reference.md`](docs/command-reference.md)。

## 代码结构

```text
.
├─ README.md
├─ LICENSE
├─ .gitignore
├─ docs/
│  ├─ images/
│  │  ├─ robot-demo.jpg        # 实物与夹取状态
│  │  └─ cad-assembly.jpg      # SolidWorks 装配模型
│  ├─ hardware.md              # 硬件接口与接线
│  └─ command-reference.md     # 蓝牙/视觉/串口指令说明
├─ firmware/                   # Keil MDK 工程与 STM32 源码
│  ├─ PROJECT/
│  │  ├─ TOUCH.uvprojx         # Keil 工程文件
│  │  └─ RTE/                  # CMSIS 运行环境文件
│  ├─ USER/                    # main.c、中断向量、时钟配置
│  ├─ HARDWARE/                # 电机、PID、舵机、步进、串口、显示驱动
│  ├─ SYSTEM/                  # delay/sys 基础支持
│  ├─ CORE/                    # CMSIS Core 与启动文件
│  └─ STM32F10x_FWLib/         # STM32F10x 标准外设库
└─ vision/
   └─ openmv_auto_align.py     # OpenMV 色块识别与坐标回传
```

- `firmware/USER/main.c` 是控制核心：命令解析、主循环、TIM6/TIM7 中断、视觉帧解析、自动任务时序。
- `firmware/HARDWARE/Motor_control.c`：编码器采样、麦轮运动学、速度/位置 PID。
- `firmware/HARDWARE/Servo_control.c` / `Emm_V5.c`：舵机 PWM 与步进控制。
- `vision/openmv_auto_align.py`：OpenMV 端脚本，可直接在 OpenMV IDE 中打开运行。

## 编译与运行

### 固件

1. 安装 **Keil MDK 5**，并安装 STM32F1 系列设备支持包。
2. 打开 `firmware/PROJECT/TOUCH.uvprojx`，目标选择 `QD-TFT`（器件 `STM32F103ZE`）。
3. 编译并下载到 STM32F103ZET6；下载前确认目标板供电与串口、电机、舵机接线。
4. 若使用 ST-Link/J-Link，按实际调试器选择下载方式；工程中保留的 RTE 目录用于 CMSIS 启动与设备配置。

### 视觉

1. 用 OpenMV IDE 打开 `vision/openmv_auto_align.py`，连接 OpenMV（UART3，115200）。
2. 先把 OpenMV 的 UART3 TX（P4）接到 STM32 的 UART4 RX（PC11），并连接 GND。
3. 打开脚本顶部的 `TARGET_THRESHOLD`，根据实际目标颜色和光照重新采集 LAB 阈值——默认阈值只对应实验时的目标，不是通用颜色。
4. OpenMV 上电运行脚本后，STM32 即可在串口/ LCD 看到 `opemv_X / opemv_Y`；需要时可先用 `w` 指令做摄像头测试。

### 操作流程

1. 蓝牙模块默认接 UART5，波特率 9600，连上后可用 `f` / `b` / `l` / `r` / `a` / `d` 手动运动，用 `1`~`5` 调速。
2. 发送 `h` 启动视觉对准；底盘会向色块中心平移，LCD/串口反馈对准状态。
3. 看到 `ALIGN OK` 后发送 `m` 执行自动取放；或使用完整命令表手动控制夹爪、转台、升降台。
4. 若目标丢失或需要急停，发送 `s` / `x`（或 `z` 停升降），系统会清除对准状态并停车。

## 已知限制与后续方向

- **颜色阈值的鲁棒性**：当前视觉检测依赖手工设置的 LAB 阈值，光照、背景、目标颜色变化都会影响检测；需要现场标定，后续可加入自动阈值/色块分类。
- **二维视觉伺服**：只使用图像平面像素偏差，不估计目标深度与三维位姿；距离变化时需要重新整定 `Kp` 或做增益调度。
- **固定动作时序**：自动取放是固定流程，没有抓取成功检测、力反馈或目标位姿闭环；后续可加入抓取检测和状态机。
- **导航能力**：目前以蓝牙遥控与短距离对准为主，没有建图、路径规划与避障；可作为后续接入 SLAM/导航或仿真的方向。
- **代码整理**：本仓库保留了课程/实验工程的外设驱动结构；进一步可抽象出视觉、运动、机械臂三层接口，减少模块耦合。

这些限制不影响项目作为“感知—决策—执行”闭环原型的展示：它涵盖了视觉反馈、嵌入式实时控制、运动学、电机闭环和执行器时序等多个具身智能相关的基础环节。

## 说明与许可

- 仓库内 `STM32F10x_FWLib/`、CMSIS 以及部分通用外设驱动来自 ST/公开例程，版权归原项目所有，遵循其各自的许可；**MIT 许可仅覆盖本项目自研的控制逻辑、视觉脚本与文档**。
- 为减小仓库体积，未包含 OpenMV 厂商自带例程、Keil 构建产物、`build/`、调试缓存等；OpenMV 实际使用的脚本保留在 `vision/`。
- 若用于复现，请根据实物检查 12 V 电源、共地、电机方向、舵机连杆与夹爪行程；首次上电建议架空底盘并先做低速测试。

---

如果这个项目对你有帮助，欢迎在仓库中提交 Issue 或分享改进思路。项目中的视觉伺服参数、目标颜色与机械结构有关，复用时请以实物调试为准。
