<p align="center">
  <img src="Picture/rcs-rm-banner.png" alt="厦门大学 RCS 战队与 RoboMaster 标志" width="484">
</p>

# 2026RoboMaster厦门大学RCS战队空中机器人电控控制系统(达妙MC02 STM32H723VGT6)

这里是RCS战队空中机器人电控控制系统(达妙MC02 STM32H723VGT6)的代码仓库。
**代码开源**，并提供**开发环境配置与部署教学**。

## 简介

- **硬件**：达妙 MC-02，STM32H723VGT6。
- **开发环境**：Windows 11，Keil V5.40、STM32CubeMX、Visual Studio 2026 + VisualGDB。
- **编译器**：Keil 使用 Arm Compiler V6.22，CMake 使用 GNU Arm 工具链。

---

- 最大特点为RCS队内推行的 **Visual Studio + VisualGDB** 开发，自动化配置补全工具，通过daplink或stlink（其他或也支持）进入**硬件实时调试**，可波形化显示所有参数。即无需串口发送，也无需Jlink，不同于vscode配置较麻烦，同时vsGDB相比半年前Clion的功能更加完善。

- 其次为 **CMake 与 Keil 两套工程**相互兼容，支持cubemx修改配置，keil进行正常开发，有利于习惯于keil开发的同学或新人过渡。

- 代码分层与存放较为清晰，FreeRTOS设计将底层保障与机器人逻辑应用分离开，各个模块之间通过**消息机制解耦**，以面向对象编程思想模块化，不将所有参数放在一个参数文件中，**参数从属明确**。如云台只需专注于gimbal.c/h，从底层任务中调取控制状态信息，传感器数据信息。

- 经**区域赛实战**，通讯自动重连机制有效，机器人稳定运行。简单高效的架构有利于在AI的帮助下，能够快速排查问题解决问题。


## 架构介绍

工程采用**基于 C 的分层、模块化设计**，以 STM32 HAL 和 FreeRTOS 为基础，将外设访问、设备驱动、控制算法与机器人业务分开组织。设计重点是**明确职责和接口**：底层提供可复用的能力，上层根据机器人的实际需求组合使用。

### 分层与职责

| 层次 | 主要目录 | 职责 |
|---|---|---|
| **平台与外设配置** | `Core/`、`Drivers/` | 系统启动、时钟、引脚、外设和 RTOS 配置，以及 HAL、CMSIS 支持 |
| **板级支持（BSP）** | `USER/BSP/` | 封装 CAN、串口、SPI、PWM 等硬件操作，处理 DMA、缓存维护和底层通信恢复 |
| **通用组件** | `USER/Components/` | 提供设备驱动、协议解析、控制算法和消息机制，不承担整机操作策略 |
| **应用** | `USER/Application/Task/` | 处理操作输入、模式切换、机构控制与状态显示，组织各组件完成机器人功能 |

组件层按用途分为 `Device`、`Algorithm`、`Controller` 和 `Message`。例如，电机组件负责反馈解析与闭环计算，云台模块负责选择控制模式和设定目标；裁判组件负责协议解析与 UI 编码，裁判任务负责界面布局和显示内容。

### 任务与运行流程

FreeRTOS 任务在 `Core/Src/freertos.c` 中创建，实际任务逻辑位于应用层。**任务负责周期调度，机构模块负责自身的控制逻辑**，两者并不一一对应。

| 任务 | 主要职责 |
|---|---|
| `INS_Task` | 读取 IMU，执行姿态解算与温度控制，提供姿态反馈 |
| `Control_Task` | 根据操作输入、视觉数据和模块反馈，生成云台、发射控制命令 |
| `Robot_Task` | 顺序调用 `GimbalTask()` 和 `ShootTask()`，执行机构逻辑 |
| `CAN_Task` | 周期执行电机闭环计算与 CAN 控制发送 |
| `Detect_Task` | 更新接收设备在线状态，执行串口通信监测与恢复 |
| `Referee_Task` | 根据裁判身份和机器人状态，调度 UI 绘制与刷新 |

串口、CAN 和 USB 的接收通过中断及 HAL、USB 协议栈回调进入 BSP 或设备组件，不必等待应用任务轮询后才解析。应用任务消费解析结果，再生成控制目标或显示内容。

### 模块接口与数据传递

云台、发射分别组织在 `gimbal/`、`shoot/` 中，通过 `Init` 和 `Task` 接口完成初始化与周期执行。模块头文件定义自身的模式、命令、反馈结构和参数，源文件维护控制状态与执行逻辑。这是以 C 接口实现的模块封装，当前云台和发射仍采用单实例实现。

`Control_Task` 与机构模块通过 `message_center` 交换数据：

```text
Control_Task -- gimbal_cmd / shoot_cmd --> GimbalTask / ShootTask
Control_Task <-- gimbal_feed / shoot_feed -- GimbalTask / ShootTask
```

消息按话题注册，通过结构体复制传递，避免控制任务直接改写模块内部状态。当前每个订阅者**只保留一条消息**，新消息覆盖尚未消费的旧消息，适合传递最新控制目标，不用于保证每条事件都被处理。

设备反馈不全部经过消息机制，例如云台通过 `INS_GetOutput()` 获取姿态数据。消息传递与设备接口各有用途；现有消息组件和共享数据接口也不能直接视为线程安全的快照。

**参数按职责归属**：云台限位在云台模块，发射机构参数在发射模块，IMU 配置在相应任务或算法中，公共数学常量由算法组件维护。`robot_def.h` 仅保留板型选择与整机状态，不集中存放各机构参数。

当前工程运行于**单板空中机器人**。`chassis/` 已预留参数与接口模板，但**尚未实现底盘控制**；双板宏也不代表双板通信和控制链路已经完整。扩展新机构时，应补齐模块实现、命令与反馈接口，并明确由哪个任务调用，而不是仅增加文件或切换宏。

## 部署教学

打开以下飞书文档链接

[开发环境部署与使用](https://xmurcsrobot.feishu.cn/wiki/Fcf8wtRrjieQ5nkUoMUcyZltnld?from=from_copylink)

## 待办

- [ ] 完善底盘控制模块。
- [ ] 升级裁判系统，适应 27 赛季。
- [ ] 梳理 `INS_Task` 的温控 PID 与相关算法文件，修改后验证并重新标定，改善温漂。标定教学可参考 [COD README](Document/README.pdf)。

## 致谢

本工程以辽宁科技大学 COD 战队的 H7 底层模板为基础，参考湖南大学跃鹿战队的软件架构，结合队内需求进行开发。

- [COD H7 模板](https://github.com/GrassFanWang/COD-H7-Template/tree/main)
- [跃鹿战队 basic_framework](https://github.com/HNUYueLuRM/basic_framework)
- [哈工程嵌入式开源](https://github.com/RichJ233/Embedded-Code-of-HEU-in-2019)

感谢 2025–2026 赛季 RCS 战队空中组的成员

工程由**厦门大学 RCS 战队**开发维护，原作者版权与第三方许可继续保留，详见 [归属声明](NOTICE.md) 和 [许可证](LICENSE)。
