/**
 * @file board_comm.h
 * @brief F405 双板通信硬件胶水层（CAN2 中断入队 + ControlTask 轮询 + 状态帧发送）。
 *
 * 调用关系：
 *   - main() 在 CAN2 启动前调用 BoardComm_Init()；
 *   - CAN2 接收中断调用 BoardComm_OnRxFrame()（只入队，不解析）；
 *   - ControlTask 每 2 ms 调用 BoardComm_Poll(now)，取得 BoardComm_Output()；
 *   - CanTransimtTask 每 2 ms 调用 BoardComm_ServiceTx(now) 并发送 CAN1 电机命令；
 *     若 BoardComm_OutputInhibited() 为真，两类电机命令必须全零。
 */
#ifndef BOARD_COMM_H
#define BOARD_COMM_H

#include <stdint.h>
#include "board_comm_core.h"

/**
 * F405 可观测快照（调试器 Watch 直接查看，每 2 ms ControlTask 更新）。
 * 这是“遥控器 -> H7 -> CAN -> F405”链路在底盘控制层的读数，与电机是否接好无关；
 * 即使电机反馈缺失导致 UpdateFromBoard() 将电机目标清零，这里仍保留最近一帧有效遥控目标。
 */
typedef struct
{
    /* H7 0x312 解码出的原始控制量（云台系 / 按模式解释） */
    int16_t remote_vx_mm_s;
    int16_t remote_vy_mm_s;
    int16_t remote_wz_mrad_s;
    int16_t remote_yaw_offset_cdeg; /* 0x313 云台相对角 */
    int16_t remote_yaw_imu_mrad_s;  /* 0x313 云台 IMU Yaw 角速度 (mrad/s，左转为正) */
    uint8_t remote_mode;
    uint8_t remote_flags;
    uint8_t remote_sequence;
    /* 0x316：单纯的 DR16 四路摇杆原始值 ch[0..3]（右/上为正，范围 -660..+660，无死区）
     *   rc_ch[0]=右横  rc_ch[1]=右纵  rc_ch[2]=左横  rc_ch[3]=左纵 */
    int16_t rc_ch[4];
    uint8_t rc_raw_valid;      /* 0x316 帧在 20 ms 内到达过为 1 */
    uint32_t rc_raw_frames;    /* 已收到的有效 0x316 帧数（约 200/s） */
    uint32_t rc_raw_age_ms;    /* 距最近一帧 0x316 的毫秒数（无效时 0xFFFFFFFF） */
    /* 经坐标变换/跟随 PID 后，真正交给 F405 运动学的底盘系目标 */
    float chassis_vx_mm_s;
    float chassis_vy_mm_s;
    float chassis_wz_rad_s;
    float follow_ff_rad_s;     /* FOLLOW 前馈项当前输出 (rad/s) */
    uint8_t active_mode;
    /* 安全状态 */
    uint8_t torque_inhibited;
    uint8_t zero_drive;
    uint8_t armed;
    uint8_t latched;
    uint8_t fault_code;
    /* 链路计数 */
    uint32_t accepted_pairs;
    uint32_t rejected_frames;
    uint32_t last_update_ms;
    /* 原始接收诊断：判断是没进回调，还是进了但没配上对 */
    uint32_t rx_motion_frames;
    uint32_t rx_gimbal_frames;
    uint32_t pair_mismatch_events;
} BoardComm_RxView_t;

extern volatile BoardComm_RxView_t g_board_comm_rx;

void BoardComm_Init(void);

/** @brief CAN2 RX 中断上下文调用：只做单生产者入队。 */
void BoardComm_OnRxFrame(uint32_t id, const uint8_t *data, uint8_t len, bool is_classic_frame, uint32_t tick_ms);

/** @brief ControlTask 每周期调用：取出全部待处理帧并更新状态机。 */
void BoardComm_Poll(uint32_t now_ms);

const BoardControlOutput &BoardComm_Output(void);

/** @brief 中断安全只读标志：为真时 CAN1 电机电流必须强制为 0。 */
bool BoardComm_OutputInhibited(void);

/** @brief CanTransimtTask 每 2 ms 调用：按周期发送 0x311（及可选 0x315）。 */
void BoardComm_ServiceTx(uint32_t now_tick_ms);

/** @brief 调试统计。 */
uint32_t BoardComm_GetDroppedRxFrames(void);
uint32_t BoardComm_GetStatusTxFailures(void);
uint32_t BoardComm_GetDetailTxFailures(void);

#endif /* BOARD_COMM_H */
