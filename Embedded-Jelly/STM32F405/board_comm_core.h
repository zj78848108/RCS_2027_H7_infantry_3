/**
 * @file board_comm_core.h
 * @brief F405 双板通信纯逻辑层（不依赖 HAL/RTOS，可在主机上完整测试）。
 *
 * 职责：
 *   - 校验并配对 0x312(运动) 与 0x313(云台姿态)；
 *   - 实现三层保护：20 ms 停车、50 ms 强制零输出并锁存、安全帧重新解锁；
 *   - 将云台系平移速度转换到底盘系，并计算底盘跟随云台角速度；
 *   - 输出给 CONTROL::CHASSIS::UpdateFromBoard() 的底盘系速度目标。
 *
 * 硬件层（board_comm.cpp）只负责把 CAN2 中断收到的原始帧放入环形队列，
 * 并在 ControlTask 上下文调用 OnFrame()/Update()，因此本类无需加锁。
 */
#ifndef BOARD_COMM_CORE_H
#define BOARD_COMM_CORE_H

#include <stdint.h>
#include "board_comm_protocol.h"
#include "board_comm_config.h"

struct BoardFollowConfig
{
    float kp = BOARD_FOLLOW_KP;
    float ki = BOARD_FOLLOW_KI;
    float kd = BOARD_FOLLOW_KD;
    float kff = BOARD_FOLLOW_KFF;
    float ff_deadband_rad_s = BOARD_FOLLOW_FF_DEADBAND_RAD_S;
    float ff_max_rad_s = BOARD_FOLLOW_FF_MAX_RAD_S;
    float max_output_rad_s = BOARD_FOLLOW_MAX_WZ_RAD_S;
    float deadband_rad = BOARD_FOLLOW_DEADBAND_RAD;
    float integral_limit_rad_s = BOARD_FOLLOW_INTEGRAL_LIMIT;
    float derivative_alpha = BOARD_FOLLOW_DERIV_ALPHA;
};

struct BoardControlOutput
{
    bool torque_inhibited = true; /* true: CAN1 两类电机命令字节全部发 0 */
    bool zero_drive = true;       /* true: 驱动轮目标转速 0；不要求清除转向目标 */
    uint8_t mode = BOARD_CHASSIS_MODE_ZERO_FORCE;
    float vx_mm_s = 0.0f;   /* 底盘系，向前为正 */
    float vy_mm_s = 0.0f;   /* 底盘系，向左为正 */
    float wz_rad_s = 0.0f;  /* 底盘系，从上看逆时针为正 */
};

class BoardCommCore
{
public:
    BoardCommCore();

    /** @brief 上电/重载初始化；初始为上锁状态，必须先收到安全帧才允许使能。 */
    void Reset(uint32_t now_ms);

    /** @brief 输入一帧 CAN2 收到的报文（任务上下文调用）。 */
    void OnFrame(uint32_t id, const uint8_t *data, uint8_t len, bool is_classic_frame, uint32_t now_ms);

    /** @brief 每周期调用：计算超时、锁存、跟随 PID 与最终底盘目标。 */
    void Update(uint32_t now_ms);

    const BoardControlOutput &Output() const { return output_; }
    bool IsLatched() const { return latched_; }
    bool IsArmed() const { return armed_ready_; }
    bool EverReceivedMotion() const { return ever_motion_; }
    uint8_t FaultCode() const;
    uint8_t LastCommittedSeq() const { return last_seq_; }
    uint8_t LastMotionFlags() const { return last_motion_.mode_flags; }
    const BoardMotionRaw_t &LastMotion() const { return last_motion_; }
    const BoardGimbalRaw_t &LastGimbal() const { return last_gimbal_; }
    uint32_t RejectedFrames() const { return rejected_frames_; }
    uint32_t AcceptedPairs() const { return accepted_pairs_; }
    uint32_t MotionFrames() const { return motion_frames_; }
    uint32_t GimbalFrames() const { return gimbal_frames_; }
    uint32_t PairMismatchEvents() const { return pair_mismatch_events_; }
    const int16_t *RawRc() const { return rc_raw_; }
    bool IsRawRcFresh(uint32_t now_ms) const;
    uint32_t RawRcFrames() const { return rc_raw_frames_; }
    uint32_t RawRcAgeMs(uint32_t now_ms) const;
    uint32_t LastPairAgeMs(uint32_t now_ms) const;
    float FollowFeedforward() const { return follow_ff_; }

    BoardFollowConfig follow;

private:
    void LatchFault(uint8_t fault);
    void TryCommitPair(uint32_t now_ms);
    void ResetFollow();
    float UpdateFollow(float error_rad, float ff_vel_rad_s, uint32_t now_ms);

    BoardControlOutput output_;

    bool ever_motion_;
    uint32_t last_motion_rx_ms_;

    bool motion_pending_;
    BoardMotionRaw_t pending_motion_;
    uint32_t pending_motion_ms_;

    bool gimbal_pending_;
    BoardGimbalRaw_t pending_gimbal_;
    uint32_t pending_gimbal_ms_;

    bool have_command_;
    BoardMotionRaw_t last_motion_;
    BoardGimbalRaw_t last_gimbal_;
    uint8_t latest_motion_flags_; /* 最近收到的有效 0x312 标志（安全失能立即生效，不等配对） */
    uint32_t last_pair_ms_;
    uint32_t last_seq_;

    bool armed_ready_;
    uint8_t safe_frames_;
    bool latched_;
    uint8_t fault_code_;
    uint8_t transient_fault_;

    bool follow_active_;
    uint32_t follow_last_ms_;
    float follow_integral_;
    float follow_prev_error_;
    float follow_derivative_;
    float follow_ff_;

    uint32_t rejected_frames_;
    uint32_t accepted_pairs_;
    uint32_t motion_frames_;        /* 通过合法性检查的 0x312 帧数（含未配对） */
    uint32_t gimbal_frames_;        /* 通过合法性检查的 0x313 帧数（含未配对） */
    uint32_t pair_mismatch_events_; /* 两帧均有效但序号/时间差导致未配对的次数 */

    int16_t rc_raw_[4];             /* 0x316 最近一次四路原始摇杆值，原样保存 */
    bool rc_raw_received_;
    uint32_t rc_raw_last_rx_ms_;
    uint32_t rc_raw_frames_;
};

#endif /* BOARD_COMM_CORE_H */
