# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

RCS_H7: 2026 RoboMaster 厦门大学RCS战队空中机器人(无人机)电控系统. Target: 达妙MC-02开发板 (STM32H723VGT6, Cortex-M7, ARMv7E-M with FPU). Based on 辽宁科技大学COD H7 BSP, restructured following 湖南大学跃鹿战队 software architecture.

工程由厦门大学 RCS 战队开发维护；战队贡献与上游版权边界见 `NOTICE.md`。统一工程名不意味着第三方代码转为战队原创，不改上游作者/许可证、MCU 绑定、链接布局、协议或工具 GUID。新入口及历史缓存保留规则见 `Project_Naming.md`。

## Build

```bash
# Configure (out-of-source, from repo root)
cmake -B build -G "Unix Makefiles" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=<path-to-arm-none-eabi-toolchain>.cmake

# Build
cmake --build build -j$(nproc)

# Outputs: build/RCS_H7.elf, build/RCS_H7.hex
```

Cross-compiler: `arm-none-eabi-gcc` (GNU Arm GCC, distinct from Keil ARM Compiler). Keil project: `MDK-ARM/RCS_H7.uvprojx` (configured for ARM Compiler 6.22). VisualGDB solution: `RCS_H7/RCS_H7.sln`. CubeMX project file: `RCS_H7.ioc`.

## Architecture

```
main.c (HAL init → RobotInit → MCU_Init → MX_FREERTOS_Init → osKernelStart)
  └── FreeRTOS (CMSIS-OS v2 wrapper, static allocation, 6 tasks)
        ├── INS_Task        (osPriorityHigh, 1kHz) — BMI088 IMU read → EKF quaternion → Euler angles
        ├── CAN_Task        (osPriorityNormal, 2kHz) — DM motor control + DJI motor control
        ├── Control_Task    (osPriorityAboveNormal) — high-level control logic
        ├── Robot_Task      (osPriorityNormal) — GimbalTask + ShootTask dispatch
        ├── Detect_Task     (osPriorityBelowNormal) — detection/vision processing
        └── Referee_Task    (osPriorityNormal) — referee system communication
```

### Layer stack

| Layer | Path | Role |
|-------|------|------|
| BSP | `USER/BSP/` | HAL peripheral wrappers: CAN/FDCAN, UART, SPI, PWM, ADC, GPIO, DWT (cycle-accurate timing) |
| Components/Device | `USER/Components/Device/` | Device drivers: DJI smart motors, DM (达妙) motors, BMI088 IMU, MiniPC, VT03, WS2812B, Remote Control, Referee System |
| Components/Algorithm | `USER/Components/Algorithm/` | EKF quaternion attitude, Kalman filter, 1p/2p low-pass filters, Ramp generator, RLS, CRC, general controller |
| Components/Controller | `USER/Components/Controller/` | PID controller (position/velocity, cascaded loops, integral clamping, anti-windup) |
| Components/Message | `USER/Components/Message/` | Pub-sub message center (topic-based, FIFO queues per subscriber), referee protocol, referee UI |
| Application | `USER/Application/Task/` | FreeRTOS tasks + `gimbal/` + `shoot/`; `chassis/` is an inactive parameter/interface template |

### Motor ecosystem

Two motor families unified under `Motor_Control_Setting_s` + `Motor_Controller_s` (`USER/Components/Device/Inc/motor_def.h`):
- **DJI smart motors**: GM6020, M3508, M2006 — CAN-based, identified by CAN ID. Managed via `DJIMotorInstance` (`dji_motor.h`).
- **DM (达妙) motors**: DM3507, DM4310, DM8009, DM6006 — managed via `dm_motor.c/h`.

Each motor supports cascaded PID (angle → speed → current), with feedforward options and configurable feedback sources (motor encoder or external like IMU).

### Pub-sub message center

`message_center.h` — lightweight intra-application communication. Publishers register topics by name; subscribers receive via FIFO queues. Used to decouple CMD (commander), gimbal, chassis, and shoot applications. Each module owns its modes, command and upload feedback structs in `gimbal.h`, `shoot.h`, or `chassis.h`; consumers include these headers explicitly. Preserve the existing enum values and packed message layout unless changing the contract deliberately.

### Board configuration

In `robot_def.h`, exactly one of these must be defined:
- `ONE_BOARD` — single MCU controls entire robot (current config)
- `CHASSIS_BOARD` — chassis-only MCU
- `GIMBAL_BOARD` — gimbal-only MCU

机械/控制参数、模式及命令/反馈类型由模块维护：云台在 `gimbal.h`，发射在 `shoot.h`，底盘在 `chassis.h`。`robot_def.h` 只保留板型和整机状态 `Robot_Status_e`。IMU 轴映射在 `INS_Task.h`，重力模型在 `Quaternion.c`，公共数学在 `math_utils.h`；`Config.h` 和 `general_def.h` 已删除。完整参数索引见 `Robot_Parameters.md`。

`chassis.c` 没有实现 `ChassisInit/ChassisTask`，不创建对象、注册消息或输出控制，Robot 中对应调用仍注释。不要把模板编译通过当作已经支持底盘，不能直接取消调用注释。

视觉以当前 MiniPC/USB CDC 配套链路为唯一有效方案，完整调用链、模式实际含义和清理边界见 `Vision_Link.md`。VT03、Detect 和 VOFA 不属于可删除的旧视觉实现。文档已记录接收新鲜度/并发、发送缓冲生命周期及开火语义问题，不应在结构整理中夹带控制行为修改。

DR16接收机以 `Device/Inc/DR16.h` 和 `Device/Src/DR16.c` 为唯一设备实现，使用18字节DBUS，旧Remote_Control_COD文件/接口已删除。BSP UART5负责DMA/IDLE/缓存维护；DR16_ParseFrame候选校验后提交私有dr16_info，DR16_GetInfo为const实时视图（非快照），Detect调用DR16_Monitor。满帧读取CT相反缓冲，不再人为重复切换CT；短帧丢弃重装。不要把32字节分配跨度改成18。当前仍无DR16整机控制消费者，VT03及控制业务保持不变；上板观察与验证边界见Remote_Control_Link.md。

无消费者的 `robot_soft_task.h` 已删除，当前任务创建仍以 `Core/Src/freertos.c` 为准。INS 内部状态私有，云台通过 `INS_GetOutput()` 取得稳定反馈地址；getter 不代表就绪或一致快照，不移动实际初始化。

controller 用于电机及 UART 调参，PID 用于 INS 温控，二者因上层移植到稳定底层而同时保留，不是上下层包装。用户要求保留学习价值，当前不合并、不迁移目录或互换参数。IMU 算法优化留待有测试条件时实施，不恢复温控积分、不改变 EKF 参数/坐标/采样时序。仅已修正卡方残差转置源及非负有限 PWM，两项有独立离线测试但未上板验收；待办与验证边界见 README 的 IMU ToDoList 和 `INS_PID_Analysis.md`。

### Key initialization sequence

1. `main()`: HAL init, clock config (PLL from HSE), MPU config (512KB non-cacheable region at 0x24000000), I/D-Cache enable
2. `RobotInit()`: `GimbalInit()` + `ShootInit()` (for ONE_BOARD)
3. `MCU_Init()`: DWT → PWM → GPIO → CAN → UART → ADC → USB VCP → BMI088
4. `MX_FREERTOS_Init()`: static thread creation, then `osKernelStart()`

### Peripherals in use

- FDCAN1/2/3: DJI motors, DM motors, remote control receiver
- SPI2: BMI088 IMU
- UART5/7, USART1/2/3/10: VT03 vision, referee system, MiniPC, debug (Vofa firewater protocol)
- USB VCP: vision data to host
- ADC1/3: analog inputs
- TIM1/3: PWM output (friction wheels, heater)

## Coding conventions

- All user code lives under `USER/` (CubeMX generates into `Core/`, `Drivers/`, `Middlewares/`)
- BSP functions are prefixed `BSP_` (e.g., `BSP_PWM_Init`)
- 烧录前检查 `robot_def.h` 的板型及各模块/INS 参数，不把机械参数重新集中到 robot_def
- `#pragma pack(1)` for structs that go over CAN/UART; `#pragma pack()` restores alignment
- Static memory allocation preferred (FreeRTOS `osThreadStaticDef`, fixed buffers)
- Float constants use `f` suffix (e.g., `9.7887f`)
