/**
 * @file board_comm.h
 * @brief H7 云台板双板通信传输层：FDCAN1 共享经典 CAN（1 Mbps）收发 0x312/0x313/0x311/0x315。
 *        该总线同时挂有 Yaw、拨弹轮 DM 电机和 F405 CAN2；本模块只使用 0x311~0x315，与电机 ID 不冲突。
 */
#ifndef BOARD_COMM_H
#define BOARD_COMM_H

#include <stdbool.h>
#include <stdint.h>

#include "board_comm_protocol.h"
#include "board_comm_config.h"
#include "chassis_command.h"

typedef struct
{
    BoardStatusRaw_t status;
    uint8_t raw[BOARD_CAN_FRAME_BYTES];
    bool valid;
    uint32_t rx_count;
    uint32_t last_rx_ms;
} BoardComm_Feedback_t;

typedef struct
{
    BoardDetailRaw_t detail;
    bool valid;
    uint32_t rx_count;
    uint32_t last_rx_ms;
} BoardComm_DetailFeedback_t;

typedef struct
{
    volatile uint32_t tx_motion_ok;
    volatile uint32_t tx_motion_fail;
    volatile uint32_t tx_gimbal_ok;
    volatile uint32_t tx_gimbal_fail;
    volatile uint32_t tx_raw_ok;
    volatile uint32_t tx_raw_fail;
    volatile uint32_t rx_status_frames;
    volatile uint32_t rx_detail_frames;
    volatile uint32_t rx_rejected_frames;
    volatile uint32_t last_tx_sequence;
    volatile uint32_t tx_inhibit_count;
} BoardComm_Diag_t;

/* 可在调试器 Watch 中查看。 */
extern BoardComm_Feedback_t g_board_comm_feedback;
extern BoardComm_DetailFeedback_t g_board_comm_detail;
extern BoardComm_Diag_t g_board_comm_diag;

/* 统一模式切换状态（调试器 Watch）：数值见 VehicleMode_e / VehicleControlOwner_e。 */
extern volatile uint8_t g_vehicle_control_mode;
extern volatile uint8_t g_vehicle_control_owner;

/* 运行时标定量：调试器可直接修改；默认值来自 board_comm_config.h。 */
extern volatile float g_board_yaw_zero_rad;
extern volatile float g_board_yaw_sign;

/**
 * @brief 由 RobotInit() 在 MCU_Init()/CANServiceInit() 之前调用：注册 BOARD_COMM_H7_CAN_HANDLE 的 0x311/0x315 接收。
 */
void BoardCommInit(void);

/**
 * @brief 每个 Control_Task 周期（200 Hz）调用：编码并依次发送 0x312、0x313（同一帧序号）。
 * @note cmd 为 NULL 时发送安全失能帧。
 */
void BoardComm_SendCommand(const ChassisCommandOutput_t *cmd);

/** @brief 取得最近一次 0x311 的一致副本（关中断拷贝）。 */
void BoardComm_GetFeedback(BoardComm_Feedback_t *out);

/** @brief 取得最近一次 0x315 的一致副本。 */
void BoardComm_GetDetail(BoardComm_DetailFeedback_t *out);

/** @brief F405 状态帧是否在 timeout_ms 内到达过。 */
bool BoardComm_IsFeedbackOnline(uint32_t now_ms, uint32_t timeout_ms);

#endif /* BOARD_COMM_H */
