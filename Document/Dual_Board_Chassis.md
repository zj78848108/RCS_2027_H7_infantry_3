# H7 × F405 舵轮底盘双板控制交接说明

> 基线：H7 `RCS_2027_H7_infantry_3`（`RCS_2027_Infantry_3_Control` 分支，`7cca8ed`）；F405 `Embedded-Jelly`（`master`，`2829784`）。
> 状态：**源码实现、主机回归测试、两侧 ARM 交叉编译通过；未连接实车、未烧录、未做电机标定。**
> 安全默认：F405 `BOARD_ZERO_OUTPUT_TEST = 1`，CAN1 两类电机命令字节始终为 0；此时只验证链路、目标值与保护状态，不会输出电机电流。

---

## 1. 改动边界

### 1.1 云台原有代码

H7 既有云台控制算法、PID/前馈参数、云台状态机、DR16 云台摇杆映射、拨弹 jog、摩擦轮、自瞄逻辑**均未改动**。`DR16_SetLoaderJogCommand()` 等原函数保持原样。

H7 原有文件中只做了双板通信/初始化和“新增底盘指令输出”所必需的挂钩：

| 文件 | 改动 |
|---|---|
| `USER/Application/Task/Inc/robot_def.h` | 板型由 `ONE_BOARD` 切为 `GIMBAL_BOARD`（H7=云台板）。云台 `GimbalInit/ShootInit/GimbalTask/ShootTask` 在两宏下原本都参与编译，行为不变。 |
| `USER/Application/Task/Src/Robot_Task.c` | `RobotInit()` 在 `GimbalInit(); ShootInit();` 之后调用 `BoardCommInit()` 在共享的 FDCAN1 上注册 0x311/0x315 接收过滤器。 |
| `USER/Application/Task/Src/Control_Task.c` | 删除原先未完成的 `can_comm.h/CANComm*` 占位（缺头文件、用了不存在的 `hcan1`）；原位置新增 `BoardComm_UpdateDriveCommand()` 及其每周期调用。既有云台/发射控制行未改。 |
| `USER/BSP/Inc/bsp_can.h`、`Src/bsp_can.c` | 接收回调额外记录实际经典帧长度 `rx_len` 与 `rx_is_fd`；原电机回调仍收到同样的 8 字节，行为不变。 |
| `USER/Application/Task/chassis/` 新增 | `board_comm_protocol.h`、`board_comm_config.h`、`board_comm.h/.c`、`chassis_command.h/.c`。原 `chassis.c/h` 模板保持未用。 |
| `tests/` 新增 | H7 主机测试 `board_comm_host_test.c`、`run_host_tests.ps1`。 |

### 1.2 F405 底盘工程

以 Embedded-Jelly 的既有舵轮运动学、电机闭环、保护为基础：

| 文件 | 改动 |
|---|---|
| `STM32F405/board_comm_protocol.h` | 与 H7 同名文件**逐字节一致**的共享协议（H7 测试脚本会比较 SHA-256）。 |
| `STM32F405/board_comm_config.h` | 链路超时、跟随 PID、限幅、零输出测试开关等初始参数。 |
| `STM32F405/board_comm_core.h/.cpp` | 纯逻辑接收状态机、配对、超时锁存/解锁、坐标系转换、跟随 PID；不依赖 HAL/RTOS。 |
| `STM32F405/board_comm.h/.cpp` | CAN1/CAN2 之外的硬件胶水：CAN2 中断入队、ControlTask 轮询、0x311/0x315 周期发送、电机在线/过温统计。 |
| `STM32F405/can.cpp`、`can.h` | CAN2 与 H7 的 Yaw/拨弹共享总线：保持原 Jelly 全收滤波，回调软件分流 0x312/0x313/0x314/0x316 到环形队列，其余帧在双板模式直接忽略、不落入旧 DM 解析；发送改为非阻塞直写空邮箱+TXRQ，保留硬件自动重传，并用 5 ms 邮箱超时 `ABRQ` 回收防止无 ACK 死锁（见 7.4 补充）。 |
| `STM32F405/STM32F405.cpp` | 启动时在 `can1.Init/can2.Init` 之前调用 `BoardComm_Init()`。 |
| `STM32F405/control.h/.cpp` | 仅新增 `CONTROL::CHASSIS::UpdateFromBoard()`；旧 `Update()`（SBUS）未改，既有 71 项底盘测试全部通过。 |
| `STM32F405/taskslist.cpp` | `ControlTask` 双板模式调用 `BoardComm_Poll()` + `UpdateFromBoard()`；`CanTransimtTask` 增加 `BoardComm_OutputInhibited()` 门控和 `BoardComm_ServiceTx()`；CAN2 上的旧 DM 使能发送在双板模式下禁用。 |
| `STM32F405/STM32F405.vcxproj(.filters)` | 加入 2 个新 .cpp 与 4 个新头文件，VisualGDB 工程可直接编译。 |
| `tests/` | 新增 `board_comm_test.cpp`（24 项）；`chassis_control_test.cpp` 加 6 项双板集成测试；`can1_transmit_task_test.cpp` 加 1 项；脚本支持 `-OutputDirectory` 和 BSP `3.6` 目录。 |

---

## 2. 硬件与 CAN 分配

| 板 | 总线/引脚 | 用途 | 参数 |
|---|---|---|---|
| H7 STM32H723 | **FDCAN1：PD0=RX，PD1=TX，AF9（现有第二路 CAN）** | 与 F405 通信，**同一对线还挂 Yaw 电机与拨弹轮电机**（原 `gimbal.h`/`shoot.c` 接线不变） | 经典 CAN、标准帧、8 字节、**1 Mbps**；`BOARD_COMM_H7_CAN_HANDLE=&hfdcan1` |
| H7 STM32H723 | FDCAN2（原工程） | 大/小 Pitch、摩擦轮 | 不动 |
| H7 STM32H723 | FDCAN3（原工程） | 本版未使用（保留原配置） | 不动 |
| F405 STM32F405 | **CAN2：PB12/PB13，AF9** | 与 H7 FDCAN1 相连，接入含 Yaw/拨弹电机的同一条板间总线；F405 只收/发板间帧 | 经典 CAN、标准帧、8 字节、1 Mbps |
| F405 STM32F405 | CAN1（PA11/PA12） | 4×M3508 驱动 + 4×GM6020 转向 | 原有配置保持 |

**实车总线拓扑（按你现在的接线）**：H7 原有的一路 CAN 已连好；第二路 **FDCAN1** 上除了 Yaw 达妙电机（原 `hfdcan1`、tx 0x0A / rx 0x01）和拨弹轮达妙电机（原 `hfdcan1`、tx/rx 0x09），现在再并联 **F405 CAN2** 收发器。所有节点 CAN_H 对 CAN_H、CAN_L 对 CAN_L、共地；同一物理总线只在最远两个节点各接一个 120 Ω 终端，不是每个板都加一个。F405 的加入不改动 H7 原有 Yaw/拨弹电机接线与 ID。板间帧 ID `0x311~0x316` 与电机/旧总线 ID（DM `0x01/0x09/0x0A` 等、电机 `0x1FF/0x200/0x201+`）不重叠；F405 CAN2 仅作为共享总线上的一个普通节点参与仲裁/应答，不发送任何电机命令。

H7 FDCAN1 外设虽按原工程配置为 FD_NO_BRS 模式初始化，但 `BoardComm_TxClassic()` 每帧显式 `FDFormat = FDCAN_CLASSIC_CAN`、`BRS = OFF`，线上是经典 CAN，与 F405 普通 CAN2 及原 DM 电机兼容。`BoardComm_SendCommand()` 每 5 ms 发三帧（0x312/0x313/0x316，约增加 7~8% 总线负载），与 DM 电机命令共用 FDCAN1 的 32 深度发送 FIFO；DM 发送走原 BSP 路径/原代码，不修改其周期、ID、参数。F405 CAN2 保持原 Jelly 全收滤波，收到 H7 发给 Yaw/拨弹的电机命令时只在软件回调最前面直接忽略（不进入旧 DM 反馈解析），F405 不消费这些电机帧；这不影响 CAN 控制器对它们的 ACK。首次上电建议用 CAN 分析仪同时确认：DM 电机原有帧仍在、板间 `0x311/0x312/0x313/0x315/0x316` 正常、错误计数器不增长。

H7 负责云台/发射/DR16/整车模式；F405 只负责底盘执行与保护。原 F405 本地 SBUS 路径仅在 `BOARD_COMM_ENABLED = 0` 时使用，双板模式下不参与底盘控制。

---

## 3. 双板协议（版本 1）

共享定义：`USER/Application/Task/chassis/board_comm_protocol.h` ↔ `STM32F405/board_comm_protocol.h`。
多字节整数一律**大端**；有符号数为二进制补码；所有帧 DLC=8，标准标识符，经典 CAN。

| CAN ID | 方向 | 内容 | 周期 | 实现状态 |
|---:|---|---|---|---|
| `0x312` | H7 → F405 | 底盘运动与模式指令 | 200 Hz（每 5 ms） | 已启用 |
| `0x313` | H7 → F405 | 云台相对角与状态 | 200 Hz，与 0x312 同一 `sequence` | 已启用 |
| `0x316` | H7 → F405 | **DR16 四路原始摇杆值 `ch[0..3]`** | 200 Hz（每 5 ms），始终发送 | 最终版新增并启用 |
| `0x314` | H7 → F405 | 裁判系统功率 | 50 Hz（预留） | 仅定义编解码，未发送 |
| `0x311` | F405 → H7 | 底盘状态/心跳 | 100 Hz（每 10 ms） | 已启用 |
| `0x315` | F405 → H7 | 功率/温度详情 | 50 Hz（每 20 ms） | 已启用，部分字段标记无效 |

### 3.1 `0x312` 运动指令

| 字节 | 字段 | 类型 | 含义/单位 |
|---:|---|---|---|
| 0–1 | `vx` | int16 大端 | 云台系前后速度，mm/s，向前为正（BODY_DEBUG 时直接为底盘系） |
| 2–3 | `vy` | int16 大端 | 云台系左右速度，mm/s，向左为正 |
| 4–5 | `wz` | int16 大端 | rad/s × 1000；ROTATE/NO_FOLLOW/BODY_DEBUG 使用，FOLLOW 下 F405 忽略 |
| 6 | `mode_flags` | uint8 | 见下 |
| 7 | `sequence` | uint8 | H7 每周期自增，0x312/0x313 共用 |

`mode_flags`：bit0–2 模式，bit3 ENABLE，bit4 ESTOP，bit5 RC_ONLINE，bit6 INTERLOCK，bit7 保留必须 0。

| 模式值 | 名称 | 行为 |
|---:|---|---|
| 0 | ZERO_FORCE | 失能，F405 强制零输出；与 ENABLE 互斥，同时置位算非法帧 |
| 1 | ROTATE | 小陀螺：平移按云台系解释，`wz` 直接作为底盘自旋角速度 |
| 2 | NO_FOLLOW | 不自动跟随：平移按云台系解释，`wz` 为手动旋转 |
| 3 | FOLLOW | 跟随云台：平移按云台系解释，`wz` 由 F405 跟随 PID 产生 |
| 4 | BODY_DEBUG | 底盘系直接调试：`vx/vy/wz` 不再按 Yaw 旋转 |

约定示例（与测试一致）：`vx=1000, vy=-500, wz=2.0 rad/s, mode=ROTATE, ENABLE/RC_ONLINE/INTERLOCK=1, seq=10` → `03 E8 FE 0C 07 D0 69 0A`。

### 3.2 `0x313` 云台相对角与状态

| 字节 | 字段 | 类型 | 含义 |
|---:|---|---|---|
| 0–1 | `yaw_offset` | int16 | 云台相对底盘角，度 × 100，归一化到 [-180.00°, +180.00°]；云台在底盘左侧为正 |
| 2–3 | `yaw_rel_speed` | int16 | Yaw 电机反馈的云台相对底盘角速度，rad/s × 1000（当前仅预留/记录，F405 第一版未用其做预测） |
| 4–5 | `yaw_imu_speed` | int16 | 云台 IMU 惯性 Yaw 角速度，rad/s × 1000 |
| 6 | `gimbal_flags` | uint8 | bit0 YAW_VALID，bit1 IMU_VALID，bit2 AUTO_AIM，bit3–7 保留必须 0 |
| 7 | `sequence` | uint8 | 与同周期 0x312 相同 |

H7 计算：`yaw_offset = wrap_pi(g_board_yaw_sign * (yaw_dm_motor->Data.Position - g_board_yaw_zero_rad))`。
默认零点/方向宏为 `BOARD_YAW_OFFSET_ZERO_RAD=0.0f`、`BOARD_YAW_OFFSET_SIGN=1.0f`，**尚未实车标定**；可在调试器直接改 `g_board_yaw_zero_rad` / `g_board_yaw_sign`（`Watch` 可见）。H7 仅当 Yaw 反馈新鲜（≤30 ms）、`State==1`、数值有限时置 YAW_VALID；CH010 新鲜且有限时置 IMU_VALID。

### 3.3 `0x311` F405 状态反馈

| 字节 | 字段 | 说明 |
|---:|---|---|
| 0 | `chassis_mode` | F405 当前实际模式（失能/停车窗口时为 0） |
| 1 | `status_flags` | 见下 |
| 2 | `motor_online_mask` | bit0..7 依次 LF/RF/RB/LB 驱动（0x201–0x204）、LF/RF/RB/LB 舵向（0x205–0x208）；50 ms 内有反馈为 1 |
| 3 | `motor_overtemp_mask` | 同 bit 映射，温度 >70 ℃ 为 1 |
| 4 | `fault_code` | 见下 |
| 5 | `last_cmd_seq` | 最近一次完整配对的 H7 序号 |
| 6 | `protocol_version` | 1 |
| 7 | `sequence` | F405 心跳自增序号 |

`status_flags`：bit0 INITIALIZED；bit1 ENABLED（逻辑允许力矩，不代表零输出测试已关闭）；bit2 MOTORS_OK（0xFF 在线且无过温）；bit3 LINK_TIMEOUT（当前锁存原因为链路超时）；bit4 ZERO_TEST；bit5 POWER_LIMITED（未接入恒 0）；bit6 CMD_APPLIED（本周期有效完整运动指令已生效）；bit7 保留。

`fault_code`：0 NONE；1 LINK_TIMEOUT；2 ESTOP；3 MOTOR_OFFLINE；4 MOTOR_OVERTEMP；5 GIMBAL_FEEDBACK（云台系运动但 YAW_VALID=0，非锁存）；6 保留。

### 3.4 `0x315` 详细反馈与 `0x314` 预留

`0x315`：Byte0–1 `chassis_power_dw`（W×10，当前无效置0）；Byte2–3 `cap_voltage_cv`（V×100，当前无效置0）；Byte4–5 `actual_wz_mrad_s`（rad/s×1000，**暂无测速来源，标记无效，不用目标值冒充**）；Byte6 `max_temp_c`（最高电机温度，℃）；Byte7 `valid_mask`（bit0 功率、bit1 电容电压、bit2 实际角速度、bit3 最高温度）。当前只置 bit3 有效（至少有在线电机时）。

`0x314`：Byte0–1 `power_limit`，Byte2–3 `buffer_energy`，Byte4–5 `chassis_power`，Byte6 `flags`（bit0 VALID，bit1 SUPPLY_OK），Byte7 `sequence`。纯定义，未发送。裁判系统/超级电容/功率限制按约定暂不接入。

### 3.5 `0x316` DR16 原始摇杆帧（最终版新增）

| 字节 | 字段 | 类型 | 含义 |
|---:|---|---|---|
| 0–1 | `ch[0]` | int16 大端 | 右摇杆横向，向右为正，范围 -660..+660 |
| 2–3 | `ch[1]` | int16 大端 | 右摇杆纵向，向上为正，范围 -660..+660 |
| 4–5 | `ch[2]` | int16 大端 | 左摇杆横向，向右为正，范围 -660..+660 |
| 6–7 | `ch[3]` | int16 大端 | 左摇杆纵向，向上为正，范围 -660..+660 |

- **就是单纯的 `ch[0] ch[1] ch[2] ch[3]`**：H7 每个 5 ms 周期把 `DR16_GetInfo()->data.channel[0..3]`（解析后已减 1024 的原始值）只做 `[-660,+660]` 限幅，不改符号、不加死区、不换算成 mm/s 或 rad/s，编码成 8 字节大端帧从 FDCAN1 发出。
- DR16 离线时 H7 发全 0。该帧**不依赖当前云台/底盘控制模式**，只要 H7 ControlTask 在跑就每周期发送；因此 F405 在任意 H7 模式下都能读四路摇杆（包括右摇杆纵向 `ch[1]`）。
- F405 `BoardCommCore::OnFrame()` 解码后原样存入 `rc_raw_[0..3]`；四值任一超出 ±660 视为非法帧（`rejected_frames++`），不刷新新鲜度。新鲜门限 `BOARD_RC_RAW_TIMEOUT_MS=20 ms`。对应 Watch：`g_board_comm_rx.rc_ch[0..3]`、`rc_raw_valid`、`rc_raw_frames`（约 200/s）、`rc_raw_age_ms`。**`rc_ch[]` 是纯原始读数，死区/映射只在控制计算时使用，不会改写它。**
- 是否允许底盘运动仍由 0x312 的 `enable/mode`、0x313 的 `YAW_VALID` 和 F405 安全状态机决定；`0x316` 只传输入量，单独收到它不会解除失能。`0x312` 中的 `vx/vy/wz` 仍由 H7 按原映射生成并发送，仅在 0x316 未到/过期的兼容回退时由 F405 使用。

---

## 4. F405 接收与安全状态机

实现：`STM32F405/board_comm_core.cpp`（纯逻辑，可主机测试）；硬件胶水仅入队/发帧。

1. **接收**：CAN2 中断只把标准/数据/ID 匹配的 0x312/0x313/0x314/0x316 放入 16 项 SPSC 环形队列；`ControlTask` 每 2 ms `BoardComm_Poll()` 取出全部帧交给状态机。队列满丢新帧并计数，不刷新任何有效时间。
2. **合法性**：仅接受经典帧、DLC=8。0x312 模式 ≤4、保留位为 0、ZERO_FORCE 不可同时 ENABLE；0x313 保留位为 0、`yaw_offset` 在 ±18000 内。非法帧只增加 `RejectedFrames`，**不刷新**有效时间。
3. **配对**：最新 0x312 与最新 0x313 的 `sequence` 必须相等，且两帧到达时刻相差 ≤15 ms，才形成一组“完整新指令”。同序号 0x312 先到、0x313 后到可正常配对；错序/缺帧不会拼凑旧角度。
4. **失能/急停立即生效**：安全位以最近一帧有效 0x312 为准。收到 ENABLE=0 立即强制零输出并清运动意图，不必等 0x313；收到 ESTOP 位**仅凭 0x312 立即锁存** `FAULT_ESTOP`，即使序号未配对。持续的急停帧不算安全解锁帧。
5. **上电/故障后重新解锁**：初始 `armed=false`、`torque_inhibited=true`。必须连续收到 `BOARD_REARM_SAFE_FRAMES=3` 帧有效 0x312（ENABLE=0 且 ESTOP=0，约 15 ms）才 `armed=true` 并清除锁存故障；此前即使 H7 直接发 ENABLE=1 也不输出。故障恢复后若 H7 一直保持使能帧，F405 保持锁定；操作手需先回到安全失能状态再重新使能（H7 原状态机本来也要求先经过安全档）。
6. **超时边界（F405 本地毫秒时钟）**：
   - 使能状态下，距最后一组完整配对指令 **>20 ms 且 ≤50 ms**：`torque_inhibited=false`、`zero_drive=true`、输出模式 0；驱动轮目标转速 0（主动刹停），舵向保持，未锁存，新完整指令到达可继续。
   - **>50 ms**：`torque_inhibited=true`，CAN1 0x1FF/0x200 全部数据字节发 0，锁存 `FAULT_LINK_TIMEOUT`。
   - 最新有效 0x312 已失能时：立即零输出；若之后连有效 0x312 也超过 50 ms 未到达，则锁存链路故障（安全帧持续到达时不会因旧配对变旧而反复锁存）。
7. **F405 本地二次校验**：ENABLE=1 但 RC_ONLINE=0 或 INTERLOCK=0 → 输出禁止、不锁存；FOLLOW/ROTATE/NO_FOLLOW 需要 YAW_VALID=1，否则禁止力矩并报 `GIMBAL_FEEDBACK`（不锁存，反馈恢复即可用）；BODY_DEBUG 不依赖云台角。`UpdateFromBoard()` 再检查 8 电机指针非空、反馈 ≤50 ms、温度 ≤70 ℃、速度有限，否则驱动目标全 0；舵机 `CalculateTargets` 失败同样全停。
8. **限幅**：F405 将合成后的平移速度向量幅值限到 `BOARD_CHASSIS_MAX_LINEAR_MM_S = 2500 mm/s`（按向量幅值等比，不是各轴独立削顶），角速度限到 `±12 rad/s`。H7 侧平移默认满量程 1000 mm/s、手动旋转 3 rad/s、自旋 4 rad/s。

> 注：`>20 ms` 主动刹停与 `>50 ms` 零电流是两种不同状态；前者仍是使能控制（驱动目标 0），后者才彻底无电流并锁存。

---

## 5. 统一模式切换：云台控制模式 + 新增底盘控制模式（DR16）

模式切换层不只是底盘模式：它**显式覆盖 H7 原有的全部云台模式**，再加上新增的底盘控制模式，共 8 个整车状态。云台各模式的算法、PID、状态机、摇杆映射全部由原 `DR16_ControlSet()` 执行且一行未改；新增的 `BoardComm_ClassifyVehicleMode()` 只是读取原状态机最终结果 + 原始拨杆组合，为整车层提供统一的模式名/控制权归属，供底盘通信使能判断与调试器 Watch 使用，**不参与、不改变云台/发射任何输出**。

| `g_vehicle_control_mode` | 枚举名 | 拨杆组合（在线时） | 原有/新增行为 | 控制权 `g_vehicle_control_owner` | 底盘 CAN 输出 |
|---:|---|---|---|---|---|
| 0 | `VEHICLE_MODE_OFFLINE` | DR16 离线 | 原安全失能，云台/发射/底盘全停 | 0 `NONE` | `ZERO_FORCE enable=0` |
| 1 | `VEHICLE_MODE_ESTOP` | 左 DOWN（任意右），或 IMU 失效等原保护 | 原急停：云台失能、发射停止；F405 收到 ESTOP 立即锁存 | 0 `NONE` | `ZERO_FORCE`，ESTOP=1 |
| 2 | `VEHICLE_MODE_INTERLOCK` | 左 UP 但尚未经左 MID/DOWN 解锁 | 原开机防误触互锁，云台失能 | 0 `NONE` | `ZERO_FORCE enable=0` |
| 3 | `VEHICLE_MODE_GIMBAL_SAFE_HOLD` | 左 MID + 右 MID/UP | **原云台安全锁姿模式**（三轴陀螺锁姿、摩擦轮快速停、屏蔽云台摇杆/视觉） | 1 `GIMBAL` | `ZERO_FORCE enable=0` |
| 4 | `VEHICLE_MODE_GIMBAL_MANUAL_FOLD` | 左 UP + 右 DOWN | **原手动折叠模式**（Yaw 归中、大 Pitch 坐底、右摇杆纵向微调小 Pitch） | 1 `GIMBAL` | `ZERO_FORCE enable=0` |
| 5 | `VEHICLE_MODE_GIMBAL_MANUAL_DEPLOY` | 左 UP + 右 MID | **原手动云台模式**（右摇杆横向 Yaw 角速度 / 纵向 Pitch 角速度，大 Pitch 展开；左摇杆纵向仍为原拨弹 jog） | 1 `GIMBAL` | `ZERO_FORCE enable=0` |
| 6 | `VEHICLE_MODE_GIMBAL_AUTO_AIM` | 左 UP + 右 UP | **原视觉自瞄模式**（大 Pitch 展开、视觉目标驱动云台、展开后按原条件摩擦轮/拨弹） | 1 `GIMBAL` | `ZERO_FORCE enable=0` |
| **7** | **`VEHICLE_MODE_CHASSIS_DRIVE`** | **左 MID + 右 DOWN** | **新增底盘控制模式**：云台仍按原 `SAFE_HOLD` 分支原地陀螺锁姿、不拨弹；双摇杆/拨轮改由底盘通信模块采样 | **2 `CHASSIS`** | 有效时下发运动；反馈/联锁不到位时 enable=0 |

> 说明：`VEHICLE_MODE_CHASSIS_DRIVE` 是唯一 `g_vehicle_control_owner == VEHICLE_OWNER_CHASSIS (2)` 的模式，其他任何云台模式下 H7 的底盘命令都是 `ZERO_FORCE + enable=0`。模式切换由拨杆即时完成：例如从左 UP + 右 MID（手动云台）拨到左 MID + 右 DOWN 即切到底盘控制，原云台 `DR16_ControlSet()` 进入其原 SAFE_HOLD 锁姿；拨回左 UP + 右 MID 即切回手动云台，云台恢复控制、底盘下一周期立即失能。离线/急停/互锁优先于一切模式。调试器 Watch：`g_vehicle_control_mode`、`g_vehicle_control_owner`、`g_dr16_ctrl_state`。

原 `DR16_Ctrl_State_e` 与新 `VehicleMode_e` 的对应在 `Control_Task.c` 的 `BoardComm_ClassifyVehicleMode()`：`OFFLINE/ESTOP/INTERLOCK` 原样映射；原 `SAFE_HOLD` 在左 MID+右 DOWN 时归为底盘模式，其余归云台安全锁姿；原 `MANUAL_FOLD/MANUAL_DEPLOY/AUTO_AIM` 分别映射到同名的 `VEHICLE_MODE_GIMBAL_*`。因此模式表覆盖了 DR16 所有 3×3 拨杆组合 + 离线/互锁状态，云台模式没有缺失也没有被新代码取代。

**进入底盘控制模式：左拨杆 MID + 右拨杆 DOWN（同时满足）。** 该组合下既有云台分支仍按原 `SAFE_HOLD` 执行：三轴原地陀螺锁姿、摩擦轮保持停止、拨盘保持停止。底盘模块仅读取这个组合作为“现在由底盘接管左/右摇杆”的切换信号；**云台分支代码一行未改**。退出组合后下一控制周期立即发 ZERO_FORCE/失能，云台按原拨杆状态恢复。

### 5.1 最终信号流：H7 原始摇杆 -> 0x316 -> F405 再映射底盘

```text
H7 DR16 解析：rc->data.channel[0..3] 原始值（±660，右/上为正）
   │ 0x316 每 5 ms 原样发送（只限幅 ±660，无死区/无单位换算）
   ▼
F405 g_board_comm_rx.rc_ch[0..3]  ← 直接可读、保持原始值
   │ F405 BoardCommCore::Update() 用原始摇杆计算底盘目标（死区仅在这里用）
   ▼
g_board_comm_rx.chassis_vx_mm_s / chassis_vy_mm_s / chassis_wz_rad_s
   │ UpdateFromBoard() -> 舵轮运动学 -> 电机目标
```

在原有云台模式下同样发送 0x316，所以这四路值在 F405 始终可读；但只有 `VEHICLE_MODE_CHASSIS_DRIVE`（左 MID + 右 DOWN）且安全条件满足时，F405 才把它们施加到底盘运动学。

| `rc_ch[]` 原始量（右/上为正） | 读数示例 | F405 底盘控制层最终映射（仅底盘模式且安全使能） |
|---:|---|---|
| `rc_ch[0]` 右摇杆横向 | 右推 +660，左推 -660 | 先过 ±50 控制死区：回中(0) → `FOLLOW` 跟随 PID；非零 → `NO_FOLLOW` 手动旋转 `wz = -(ch0/660)*3.0 rad/s`（右推顺时针/负）；`ROTATE` 自旋时该项不改变固定自旋 |
| `rc_ch[1]` 右摇杆纵向 | 上推 +660，下拉 -660 | **原样读入并可 Watch；当前三自由度舵轮不使用此轴**（保留给后续扩展/原云台 Pitch 习惯），不会影响 vx/vy/wz |
| `rc_ch[2]` 左摇杆横向 | 右推 +660，左推 -660 | 云台系横移：死区后 `vy = -(ch2/660)*1000 mm/s`，右推为负（底盘向右） |
| `rc_ch[3]` 左摇杆纵向 | 上推 +660，下拉 -660 | 云台系前后：死区后 `vx = (ch3/660)*1000 mm/s`，上推为正（向前） |
| 拨轮 `channel[4]`（不经0x316） | `abs(wheel) ≥ 400` 锁存 / `≤250` 释放 | H7 判断小陀螺请求并通过 0x312 `mode=ROTATE, wz=+4 rad/s` 下发；F405 自旋时仍用 ch2/ch3 原始量平移 |

> `rc_ch[0..3]` 始终等于 H7 DR16 的原始四通道（限幅±660），**不套死区**。死区 `BOARD_RC_STICK_DEADBAND=50` 只作用在控制分支，例如原始 `rc_ch[3]=50` 仍显示 50，但用于控制时按0处理；`51` 才刚出死区。H7 `0x312` 里的 `remote_vx_mm_s/remote_vy_mm_s/remote_wz_mrad_s` 仍保留为 H7 端旧映射的预览/回退值，不是原始摇杆；读原始值请看 `g_board_comm_rx.rc_ch[]`。

说明：

- **云台/底盘两种控制可切换**：拨动拨杆从上面任意原云台模式切到“左 MID + 右 DOWN”即进入底盘控制；拨回原云台组合即退出，云台原有位置保持/恢复逻辑由原状态机处理。不是同时混用两套摇杆。
- 小陀螺时平移仍按云台系解释并由 F405 用实时 `yaw_offset` 旋转到底盘系；云台在 SAFE_HOLD 下保持惯性朝向，因此自旋时前后/左右摇杆方向相对云台（场地）保持稳定，这是实现“小陀螺平移”的关键。`ROTATE` 下右摇杆横向手动旋转被忽略，避免与固定 `wz` 冲突。
- 进入组合后的安全行为：
  - DR16 离线或左拨杆急停：H7 发 `ZERO_FORCE + enable=0 + vx=vy=wz=0`；急停档同时置 ESTOP 位，F405 立即锁存失能。
  - 已在专用模式内、但大 Pitch 未抬过 `GIMBAL_PITCH_BIG_YAW_UNLOCK_RAD = 0.85 rad` 或 Yaw/IMU/大 Pitch 反馈不新鲜/未使能：H7 仍把摇杆对应的 `vx/vy/wz/mode` **请求值**发出去（`yaw_valid/imu_valid/interlock` 标志如实），但 **enable=0**。F405 因此不会输出力矩/运动目标，但 `g_board_comm_rx.remote_*` 仍能读到这些请求值——这样台架上没接电机/传感器也能验证“遥控器→CAN→F405 读出控制信号”。只有三项反馈全部有效且 interlock 通过时 H7 才置 enable=1；F405 还会再独立校验。**实车要运动仍需先在各云台模式把大 Pitch 展开到正常高度并确认 `State==1`。**
- 原手动拨弹 jog 仍用 `channel[3]`，但它只在原云台/发射模式内被调用；新增底盘模式内 `SAFE_HOLD` 分支本来就不调用 `DR16_SetLoaderJogCommand`，所以没有同杆冲突，也没有改拨弹代码。
- 需要同时“云台持续手动瞄准 + 底盘行驶”时再另开输入方案（例如允许把拨弹 jog 移到别的通道）；本版按“新写一个可切换的底盘控制模式”实现，未擅自改云台/拨弹键位。

---

## 6. 坐标变换与跟随控制（F405 内）

记云台相对底盘角为 θ（云台在底盘左侧/逆时针为正），H7 下发的是云台系速度 `[vx_g, vy_g]`，F405 转换到底盘系：

```
vx_c = vx_g*cos θ - vy_g*sin θ
vy_c = vx_g*sin θ + vy_g*cos θ
```

验证向量：θ=90°、vx_g=1000 → vx_c≈0，vy_c≈+1000（底盘向左）；θ=-90° → vy_c≈-1000；θ=180° → vx_c≈-1000；θ=45° → 707/707。

| 模式 | 平移 | 角速度 |
|---|---|---|
| FOLLOW | 云台系 → 底盘系旋转 | `error = wrap(θ)`，位置式 PID：`wz = clamp(Kp*e + ∫Ki*e dt + Kd*filtered_de/dt, ±5 rad/s)`；默认 Kp=4.0、Ki=0、Kd=0（纯比例初始值），死区 0.5°，积分/微分限幅与低通已实现并可调 |
| ROTATE | 同上 | 直接使用 H7 的 `wz`（自旋固定值），本地限幅 ±12 rad/s |
| NO_FOLLOW | 同上 | 直接使用 H7 的手动 `wz` |
| BODY_DEBUG | 不旋转，直接用 `vx/vy` | 直接用 `wz` |

FOLLOW 符号：θ>0（云台偏左）→ wz>0 逆时针，底盘向左追；θ<0 → wz<0；误差 ±180° 走 wrap 短路径；`|e|≤0.5°` 输出 0 防抖。切出 FOLLOW 或失能/停车时积分、微分状态清零。参数在 `STM32F405/board_comm_config.h` 的 `BOARD_FOLLOW_*`，可在实车整定（Kp 先从 4.0 小心验证，注意 200 Hz 角度更新但 500 Hz PID 运行）。

---

## 7. 已验证内容与证据

> 全部在主机/交叉编译环境完成；未连接真实 CAN 收发器、电机或电池。

### 7.1 F405 主机回归（g++ 16.1.0，MSYS2；`-fpermissive` 仅用于兼容原工程 `usart.h` 的旧式指针转换）

命令（PowerShell 需允许执行脚本；输出目录用临时目录避免改动仓库内已跟踪的旧 `tests/build` 产物）：

```powershell
$env:PATH = 'C:\msys64\ucrt64\bin;' + $env:PATH
powershell.exe -NoProfile -ExecutionPolicy Bypass -File 'C:\Users\wu\Desktop\Embedded-Jelly\tests\run_swerve_tests.ps1' `
  -Compiler 'C:\msys64\ucrt64\bin\g++.exe' -OutputDirectory "$env:TEMP\jelly_tests_dual"
```

结果：

| 套件 | 结果 |
|---|---:|
| `swerve_kinematics_test`（原有运动学） | 25 passed, 0 failed |
| `chassis_control_test`（原有 + 6 项双板 `UpdateFromBoard` 集成） | 77 passed, 0 failed |
| `board_comm_test`（新增协议/配对/超时/锁存/PID/坐标变换/回绕/0x316原始摇杆） | 24 passed, 0 failed |
| `can1_transmit_task_test`（原有 + `BoardComm_OutputInhibited` 门控） | 10 passed, 0 failed |

`board_comm_test` 覆盖：协议黄金向量与 5 帧往返、长度/非经典/保留位/非法模式/越界角拒绝、错序号不配对、15 ms 偏斜拒绝、上电/故障后 3 帧安全解锁、20 ms/50 ms/51 ms 边界、停刹与锁存差异、恢复需安全帧、急停无配对立即锁存、持续急停不算解锁、失能/零速、RC/interlock 位缺失抑制、Yaw 无效时仅禁云台系模式、BODY_DEBUG 直通、“ENABLE=0 的非零遥控请求可读但不施加力矩”、90°/±45°/-90°/180° 坐标变换、限幅按向量幅值、FOLLOW 比例符号/死区/短路径/饱和、积分按 dt 累计且模式切换清零、32 位 tick 回绕；新增 **0x316 黄金字节、±660 范围校验/超范围拒绝/20 ms 新鲜度、未使能时也能读原始四轴、F405 用 ch3/ch2/ch0 原始值计算 vx/vy/手动wz/FOLLOW、死区只影响控制不改写 rc_ch、ROTATE 仍用 H7 +4 rad/s、ch1 不影响控制**。

### 7.2 H7 主机测试

```powershell
$env:PATH = 'C:\msys64\ucrt64\bin;' + $env:PATH
powershell.exe -NoProfile -ExecutionPolicy Bypass -File 'C:\Users\wu\Desktop\RCS_2027_H7_infantry_3\tests\run_host_tests.ps1' `
  -Compiler 'C:\msys64\ucrt64\bin\gcc.exe'
```

结果：`Summary: 104 checks, 0 failed`；同时校验 H7/F405 两份 `board_comm_protocol.h` SHA-256 一致（`DA8A02B321F1BF0023D7B87F65E5A95F37A27D5A1CE7ADB08746B938A7DD26A4`）。覆盖安全条件矩阵（包含“反馈缺失时请求值可读但 enable=0”）、死区/饱和、摇杆方向、FOLLOW/NO_FOLLOW/ROTATE 选择、拨轮滞回、**统一模式表控制权（云台各模式→GIMBAL、底盘模式→CHASSIS、离线/急停/互锁→NONE）**、**0x316 原始摇杆限幅±660/无死区直通/离线清零/反馈缺失仍可读**、0x312/0x313/0x316 黄金字节。`run_host_tests.ps1` 路径中包含 sibling `Embedded-Jelly` 时做哈希校验，否则只跑本侧测试。

### 7.3 H7 ARM 固件交叉编译

- 工具链：`C:/SysGCC/arm-eabi` GNU Arm Embedded 10.3.1；CMake（VisualGDB CMake）Debug；原工程工具链文件/链接脚本未改。
- 结果：**链接成功**，`FLASH 199108 B / 1 MB (18.99%)`，`DTCMRAM 84648 B / 128 KB (64.58%)`。新增 `Control_Task.c`、`board_comm.c`、`chassis_command.c` 在本项目 `-Wall` 下无新增错误；编译输出为临时构建目录中的 `RCS_H7.elf` / `RCS_H7.hex`（交付副本见第 10 节）。
- 说明：原工程推荐 VisualGDB 15.2.1；本次用本机已有 10.3.1 验证源码可编译链接，最终烧录仍建议用你 VisualGDB 15.2.1 重新 Build 一次生成与实际调试器配套的 ELF/HEX。构建未改动仓库 `build/`。

### 7.4 F405 ARM 固件交叉编译

- 按 `STM32F405.vcxproj` 的 99 个源码条目（含自写源与 BSP/HAL/FreeRTOS）使用 `arm-none-eabi-gcc/g++ 10.3.1` 全量编译；`.cpp` 用 `-std=gnu++17 -O0 -ggdb -fno-exceptions -fno-rtti -fno-threadsafe-statics`，`.c` 用 `-std=gnu11`，软浮点 `-mfloat-abi=soft -mfpu=fpv4-sp-d16 -mcpu=cortex-m4`，BSP 3.6 链接脚本，`--specs=nano.specs --specs=nosys.specs -Wl,--gc-sections`。
- 结果：**99 objects 全部编译、链接成功**，`FLASH 79456 B / 1 MB (7.58%)`，`SRAM 27112 B / 128 KB (20.68%)`；新增/修改源无新增告警（原有 `taskslist.cpp: Kp/Kd initialized and declared extern` 两条旧告警仍在）。产物：`STM32F405_dual.elf`、`.bin`、`.map`（交付副本见第 10 节）。
- 未用 VisualGDB GUI 进行构建；`.vcxproj/.filters` 已人工补充同样源条目。提示：本机脚本为了兼容 GCC16 才加 `-fpermissive`（仅主机测试）；ARM 端未加。

**参考《板间通信使用说明文档》后的加固（F405 `can.cpp` / `can.h`）**：该资料记录了一个真实故障——总线暂时没有节点回 ACK 时，旧 `HAL_CAN_Transmit()` 会阻塞并置 `hcan.State=TIMEOUT`，且自动重传使三个发送邮箱永久占满，后续连板间帧也发不出去；其失败前提 `CAN::Init()` 的 `NART=DISABLE` + 阻塞式 `HAL_CAN_Transmit(&hcan,10)` 与本工程原 Jelly 驱动完全一致。最终实现没有直接采用资料建议的 `NART=ENABLE`（共享总线后，F405 状态帧 ID `0x311/0x315` 比 DM 命令 `0x01/0x09/0x0A` 优先级低，关闭自动重传会让它在仲裁失败时被硬件直接丢弃），而是采用资料 §9 P2 的替代方案：

1. `CAN::Transmit()` 不再调用 `HAL_CAN_Transmit`，在 `TxMutex` 保护下选择空硬件邮箱（读 `TSR.TME0/1/2`），直接写 `TIR/TDTR/TDLR/TDHR` 后置 `TXRQ`；无空邮箱立即返回 `HAL_BUSY`，全程不阻塞、不修改 `hcan.State`。
2. `NART=DISABLE` 保留硬件自动重传，正常仲裁失败/误码由硬件重试，不丢 F405 状态帧。
3. `CAN` 对象为每个邮箱记录入队时刻与忙标志；每次 `Transmit()` 先检查 `TSR.TME`，已完成就清忙标志；若某邮箱持续未发出超过 **5 ms**（例如总线暂时无 ACK），向 `TSR.ABRQ0/1/2` 写 1 终止该旧请求、释放邮箱，并累加调试计数 `can1.tx_abort_count / can2.tx_abort_count`。这样只给 F405 供电、无任何 ACK 时也不会拖死 2 ms 发送任务或永久占满邮箱；H7/电机上电后新周期状态帧可继续排队发送。被回收的旧帧最多重试 5 ms 后丢弃，下一发送周期会重新生成最新状态/电机帧；失败或邮箱满仍计入原有 `fail_count`/`board_comm` 计数。

**该寄存器级改动已通过 ARM 编译链接（`CAN::Transmit` 保留、阻塞式 `HAL_CAN_Transmit` 已从成品 ELF 移除），但未上板实测；** 如实测在极端总线负载下 `tx_abort_count` 增长过多，可在 2~10 ms 范围调大邮箱超时或再评估给板间帧分配更小优先级 ID（需同步两端协议）；当前 `5 ms` 足够覆盖 1 Mbps 下几十个帧时间的重传等待。

**共享总线接收隔离（F405 `can.cpp`）**：曾尝试把 CAN2（bank 14，32 位掩码）硬件收窄到 `0x310~0x317`，但首次实板联调时 H7 的 `tx_motion_ok/tx_gimbal_ok` 持续增长、H7 也已收到 F405 的 `0x311/0x315`，F405 的 `g_board_comm_rx.accepted_pairs / rejected_frames` 却都是 0；为排除未上板验证过的过滤配置风险，**最终版将 `CAN::InitFilter()` 恢复为原 Jelly 的全收(mask=0)**。`HAL_CAN_RxCpltCallback` 的 CAN2 分支在双板模式下先分流 `0x312/0x313/0x314` 到环形队列，对任何其他帧直接重新使能 FMP0 并返回，不再执行原 `ResolveDmMotorId` 逻辑或旧 DM 解析。CAN1 滤波器保持原样全收以接收 8 路底盘电机反馈。F405 不主动发 DM 帧；`ArmTask/UiSendTask` 中旧 DM 使能发送已用 `BOARD_COMM_ENABLED` 条件编译关闭。此版新增 F405 原始接收计数 `rx_motion_frames / rx_gimbal_frames / pair_mismatch_events` 便于区分“没进回调”与“进了没配上对”。

### 7.5 没有验证的内容（必须知道）

- 未连接/烧录任何一块板，未实测共享的 **FDCAN1（Yaw+拨弹+F405）↔ CAN2** 波形、与 DM 电机同总线时的仲裁/负载、终端电阻、收发器方向、丢帧率、BUS-EDGE/ALST/ESR 错误计数或任意时刻的端到端延迟。
- 未实车验证舵轮：当前 F405 `control.cpp` 的 `steer_zero_counts = {0,0,0,0}`、`drive_signs/steer_signs = +1` 仍是占位；4 个 6020 的 PID 仍为全 0（无法完成转向闭环）。**因此现在绝对不能把 `BOARD_ZERO_OUTPUT_TEST` 改成 0 就上车推杆。**
- 未验证电机反馈方向/序号、舵向零点、跟随 PID 手感、自旋速度、电机过温等硬件行为。
- 第 9 节给出标定与架空测试顺序。

---

## 8. 关键参数与调参入口

### `Embedded-Jelly/STM32F405/board_comm_config.h`

| 宏 | 默认 | 说明 |
|---|---:|---|
| `BOARD_COMM_ENABLED` | 1 | 1 双板模式；0 退回原本地 SBUS 路径（新模块不运行） |
| `BOARD_LINK_STOP_TIMEOUT_MS` | 20 | 超时进入驱动零目标主动停车 |
| `BOARD_LINK_FAULT_TIMEOUT_MS` | 50 | 超时强制零输出并锁存 |
| `BOARD_PAIR_MAX_SKEW_MS` | 15 | 同序号两帧最大到达差 |
| `BOARD_REARM_SAFE_FRAMES` | 3 | 解锁所需连续安全帧 |
| `BOARD_CHASSIS_MAX_LINEAR_MM_S` | 2500 | 本地平移向量幅值上限 |
| `BOARD_CHASSIS_MAX_ANGULAR_RAD_S` | 12 | 本地角速度上限 |
| `BOARD_RC_RAW_TIMEOUT_MS` | 20 | 0x316 原始摇杆新鲜门限 |
| `BOARD_RC_RAW_LIMIT` | 660 | 0x316 合法范围 ±660，超范围拒绝 |
| `BOARD_RC_STICK_DEADBAND` | 50 | 仅 F405 控制映射使用，不改写 `rc_ch[]` 读数 |
| `BOARD_RC_STICK_FULL_SCALE` / `BOARD_RC_MAX_LINEAR_MM_S` | 660 / 1000 | 满杆原始值对应 ±1000 mm/s 云台系平移 |
| `BOARD_RC_MANUAL_WZ_RAD_S` | 3.0 | 右摇杆横向满杆手动旋转 rad/s（右推负） |
| `BOARD_FOLLOW_KP/KI/KD` | 4.0/0/0 | 跟随 PID 初始值，未实车整定 |
| `BOARD_FOLLOW_MAX_WZ_RAD_S` | 5.0 | 跟随输出限幅 |
| `BOARD_FOLLOW_DEADBAND_RAD` | 0.5° | 跟随死区 |
| `BOARD_FOLLOW_INTEGRAL_LIMIT`、`DERIV_ALPHA` | 1.0、0.25 | 积分贡献限幅、微分低通 |
| `BOARD_STATUS_PERIOD_MS` / `BOARD_DETAIL_PERIOD_MS` | 10 / 20 | 反馈周期 |
| `BOARD_DETAIL_FEEDBACK_ENABLE` | 1 | 0x315 开关 |
| `BOARD_ZERO_OUTPUT_TEST` | **1** | **1=零输出台架测试；标定/PID 完成前必须保持 1** |

运行时/调试器 Watch：

- H7：`g_board_comm_diag`/`g_board_comm_feedback`（`board_comm.c`）。
- F405 **原始四路摇杆读数（最直接）**：`g_board_comm_rx.rc_ch[0..3]`，顺序为 DR16 `ch[0]=右横, ch[1]=右纵, ch[2]=左横, ch[3]=左纵`，范围 ±660，右/上为正，**原样无死区**。配套：`rc_raw_valid`（0x316 在20 ms内到达为1）、`rc_raw_frames`（收到的有效0x316帧数，约200/s）、`rc_raw_age_ms`。例如右摇杆上推满杆应看到 `rc_ch[1]≈+660`、左摇杆上推 `rc_ch[3]≈+660`；这与是否在底盘模式无关。
- F405 **遥控器控制信号读数**：`g_board_comm_rx`（`board_comm.h/.cpp`，每 2 ms 更新）。其中 `remote_vx_mm_s / remote_vy_mm_s / remote_wz_mrad_s` 是 0x312 直接解出的 H7 控制量，`remote_yaw_offset_cdeg` 是 0x313 的相对角，`remote_mode / remote_flags / remote_sequence` 是模式/标志/序号；`chassis_vx_mm_s / chassis_vy_mm_s / chassis_wz_rad_s` 是经过云台系变换/FOLLOW PID 后、交给 F405 运动学的底盘系目标；`torque_inhibited / zero_drive / armed / latched / fault_code` 是安全状态，`accepted_pairs / rejected_frames / last_update_ms` 是链路计数，`rx_motion_frames / rx_gimbal_frames / pair_mismatch_events` 是原始帧接收/配对诊断（正常时前两者各约 200/s，配对错配为 0）。**该快照不受电机是否接线/反馈是否缺席影响**，台架上只接两块板和遥控器也能读出遥控器传到 F405 的值。
- F405 电机控制层：当 8 路电机反馈在线时，`ctrl.chassis.speedx/speedy/speedz` 等于上述底盘系目标，`can1_motor[0..3].setspeed` 是四个驱动轮目标 rpm，`can1_motor[4..7].setangle` 是四个舵向目标计数；无反馈时 `UpdateFromBoard()` 会按保护把这些目标清零，但 `g_board_comm_rx` 仍保留收到的遥控目标。`can1.temp_data` 是 PID 计算缓冲，零输出测试或 `BoardComm_OutputInhibited()` 时实际 CAN1 发送被清零（可对比 `ctrl.chassis`/`can1.temp_data` 与总线实际帧）。

### `RCS_2027_H7_infantry_3/USER/Application/Task/chassis/board_comm_config.h`

| 宏/变量 | 默认 | 说明 |
|---|---:|---|
| `BOARD_YAW_OFFSET_ZERO_RAD` / `g_board_yaw_zero_rad` | 0.0 | Yaw 机械对正零点（rad，需标定） |
| `BOARD_YAW_OFFSET_SIGN` / `g_board_yaw_sign` | +1.0 | 方向系数；云台左转时编码器 Position 增加则 +1，否则 -1 |
| `BOARD_YAW_FEEDBACK_TIMEOUT_MS` | 30 | Yaw 反馈新鲜门限 |
| `BOARD_BIG_PITCH_FEEDBACK_TIMEOUT_MS` | 30 | 大 Pitch 反馈门限 |
| `BOARD_CHASSIS_MAX_LINEAR_MM_S` | 1000 | H7 摇杆满量程平移速度 |
| `BOARD_CHASSIS_STICK_DEADBAND` | 50 | 摇杆死区（原始通道值） |
| `BOARD_CHASSIS_SPIN_WZ_RAD_S` | 4.0 | 小陀螺固定自旋 rad/s（正=逆时针） |
| `BOARD_CHASSIS_SPIN_ENGAGE/RELEASE` | 400 / 250 | 拨轮滞回阈值 |
| `BOARD_CHASSIS_MANUAL_WZ_RAD_S` | 3.0 | 右摇杆横向满杆手动旋转 rad/s |

H7 Watch 诊断：`g_board_comm_diag`（tx_motion_ok/fail、tx_gimbal_ok/fail、**tx_raw_ok/fail**、rx_status_frames/rx_detail_frames/rx_rejected_frames、last_tx_sequence、tx_inhibit_count），`g_board_comm_feedback`（0x311 解码），`g_board_comm_detail`（0x315）。正常时 `tx_raw_ok` 也约 200/s 增长。`tx_inhibit_count` 目前也用于记录“未收到 F405 心跳的周期数”，是诊断计数不是故障锁存。

---

## 9. 上车/台架调试顺序（必须按序）

1. **不接电机动力或架空底盘**，只给两块板逻辑供电，共地并接好 CAN_H/L、120 Ω。烧录本次交付固件（默认零输出）。
2. 用 CAN 分析仪或调试器确认：H7 `g_board_comm_feedback.rx_count` 持续增长、`g_board_comm_feedback.status.protocol_version==1`、F405→H7 `0x311` 约 100 Hz、H7→F405 `0x312/0x313` 约 200 Hz 且成对同序号；`g_board_comm_diag.tx_*_fail` 为 0/不增长。若电机未接，`motor_online_mask` 非全 1、`fault_code=3` 属正常反馈。
3. 保持零输出，按第 5 节进入/退出底盘模式，用调试器确认：
   - 原云台各模式行为与改前一致，退出底盘模式后 F405 `torque_inhibited=true`；
   - 在 F405 Watch `g_board_comm_rx`：先看 `rc_raw_frames`（0x316，约 200/s）、`rx_motion_frames / rx_gimbal_frames`（H7 每周期各发一帧，约 200/s 增长）和 `accepted_pairs`（约 200/s）。直接动遥控器四轴，`rc_ch[0..3]` 应原样变为右横/右纵/左横/左纵的 ±660 原始值（右/上为正、无死区，`rc_ch[1]` 右纵也必须有值），`rc_raw_valid=1`；这一步在任何 H7 模式都应有读数，不需要电机 ID/电机反馈。进入底盘模式并满足使能后，看 `chassis_vx_mm_s / chassis_vy_mm_s / chassis_wz_rad_s`：左纵上推→vx正、左横右推→vy负；右横右推→`active_mode=2(NO_FOLLOW)`、wz负约最大-3；右横回中→`active_mode=3(FOLLOW)`；拨轮自旋→`remote_mode=1(ROTATE)`、`chassis_wz_rad_s≈+4`。`remote_sequence` 持续递增，`remote_yaw_offset_cdeg` 随云台相对角变化。`remote_vx_mm_s/remote_vy_mm_s/remote_wz_mrad_s` 只是 H7 旧映射预览/兼容回退，原始读数以 `rc_ch[]` 为准；
   - 底盘模式左摇杆前/后/左/右 → `ctrl.chassis.speedx/speedy` 符号与大小正确（满杆 ±1000）；右遥杆横向 → `speedz`/NO_FOLLOW；拨轮跨越 400 → ROTATE；回中 → FOLLOW；检查四个 `setspeed/setangle` 目标变化但不发电流（`zero_output_test` 使实际帧全 0）。
4. **断链/急停注入（仍零输出或架空）**：运行中拔掉 H7→F405 的 CAN 线，F405 在 20 ms 后应进入零驱动目标，50 ms 后锁存；复核 `0x311.status_flags.LINK_TIMEOUT` 与 `fault_code=1`。恢复通信但 H7 仍使能时不得自动恢复；回到安全失能 ≥3 帧再重新使能才恢复。左拨杆 DOWN 急停应使 F405 立即锁存 `fault_code=2`。低优先级：让 H7 掉电/复位，F405 必须在无 H7 的情况下独立停转。
5. **标定（先不改零输出）**：确认 8 个电机物理 ID 与 Jelly 映射：LF 驱动0x201/舵向0x205、RF 0x202/0x206、RB 0x203/0x207、LB 0x204/0x208（Jelly README 的期望；你的实际 ID 需逐一核对）。逐轮把舵轮摆到“朝车体正前方”，读取对应 `can1_motor[4+i].angle[now]` 填入 `steer_zero_counts[i]`；按实际转动方向确定 `steer_signs[i]`、`drive_signs[i]`。重新整定 6020 速度内环/位置外环（当前全 0 不可用）和 3508 驱动环。将 `BOARD_ZERO_OUTPUT_TEST` 改为 0 重新编译 F405 前，必须完成零点、方向、PID 的架空验证并给足调试安全空间。
6. **Yaw 对正标定**：在云台与底盘机械正前对正时，从调试器读取 `yaw_dm_motor->Data.Position`（rad）写入 `g_board_yaw_zero_rad`（或改宏重编译）；手动把云台向左转，确认 F405 收到的 `yaw_offset_cdeg` 为正递增（可在 H7 `BoardComm_SendCommand()` 临时 Watch 局部变量 `gimbal.yaw_offset_cdeg`，或在调试器看 F405 已提交的云台角/控制效果）；若相反将 `g_board_yaw_sign` 改 -1。先用机身系 `BODY_DEBUG` 或小角 θ=0 检查平移方向，再验证 θ=+90° 时前进指令变成底盘左移。
7. **低增益跟随/小陀螺**：先架空，FOLLOW 暂以 Kp=4、max5 观察；若抖动降低 Kp 或加死区/滤波。确认 20 ms 失能刹车是“主动刹停”而非零电流滑行；确认急停/掉线锁存恢复需安全帧。最后落地测试并逐步调参。
8. 裁判/功率/电容按约定后置：本版未接，0x315 功率/实际角速度无效位必须保持无效，不能拿目标值冒充反馈。

---

## 10. 构建产物副本与复现

交付副本位于工作区 `D:\DSH工作区\项目入口\双板底盘交付\`（由本次实际构建复制）：

- H7：`RCS_H7_dual.elf`、`RCS_H7_dual.hex`、`RCS_H7_dual.map`（来自 `%TEMP%\h7review_21916` 的 Debug 构建；该构建目录指向你的 H7 源码，已成功重新链接）。
- F405：`STM32F405_dual.elf`、`STM32F405_dual.bin`、`STM32F405_dual.map`（来自 `%TEMP%\jelly_arm_build_dual`）。
- 本文副本：`双板底盘交接说明.md`。

复现主机测试见 7.1/7.2。复现 H7 ARM 构建：在已配置的 VisualGDB CMake 构建目录执行 `cmake --build <build_dir> --parallel 8`，或按项目原有 VisualGDB 工程重新生成；本机工具链 `C:\SysGCC\arm-eabi\bin`。F405 的 ARM 构建脚本是临时环境脚本（没有写入仓库）；需要长期使用时可按 7.4 参数用 VisualGDB 打开 `.sln` 选择 `Debug | VisualGDB` 构建 `STM32F405`，并确认新建的 `board_comm.cpp / board_comm_core.cpp` 已包含在工程中（`.vcxproj/.filters` 已加）。

---

## 11. 已知限制 / 后续可选工作

- 硬件联调、实车标定、PID 整定全部待做（这是当前最大风险，不是代码测试通过就等于能跑）。
- 新底盘模式是“切换式”：进入时云台按原 SAFE_HOLD 锁姿，不能同时手动云台瞄准+底盘行驶；如果需要同时进行，请确认可否把原拨弹 jog 输入从 `channel[3]` 移到别的空闲输入，再把底盘控制扩展到云台激活档。
- 0x314 裁判功率未发送；F405 功率限制器未接入（`PowerLimiter.ApplyToMotors` 上游本来注释）；超级电容/裁判/UI 未动。
- 0x315 只有最高温度有效位；实际底盘角速度需后续正向运动学或 IMU 提供，当前明确无效。
- F405 的旧 SBUS/云台追随/自瞄等非底盘功能在双板模式下不参与运行；若要单板调试，把 `BOARD_COMM_ENABLED` 改 0 回到原 Jelly 路径（仍需自行标定）。
- 未实现底盘调参上位机（Codex 对话中曾作为后续建议，不在本次约定 P0 内）。
- F405 使用本机 GCC10.3.1 全量构建验证；原工程 VisualGDB 配置为 15.2.1，建议最终用 VisualGDB 重编确认与调试符号一致。
