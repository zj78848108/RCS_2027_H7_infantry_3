#include "board_comm_core.h"

#include <cmath>

namespace
{
constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kCdegToRad = 0.01f * kPi / 180.0f;
constexpr float kMradToRad = 0.001f;

uint32_t ElapsedMs(uint32_t now_ms, uint32_t since_ms)
{
    const int32_t delta = static_cast<int32_t>(now_ms - since_ms);
    return (delta > 0) ? static_cast<uint32_t>(delta) : 0U;
}

uint32_t AbsDiffMs(uint32_t a_ms, uint32_t b_ms)
{
    const int32_t delta = static_cast<int32_t>(a_ms - b_ms);
    if (delta >= 0)
    {
        return static_cast<uint32_t>(delta);
    }
    return static_cast<uint32_t>(-static_cast<int64_t>(delta));
}

float ClampFloat(float value, float limit)
{
    if (!(limit > 0.0f))
    {
        return 0.0f;
    }
    if (value > limit)
    {
        return limit;
    }
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

float ApplyStickDeadband(int16_t raw, int16_t deadband)
{
    const int32_t value = raw;
    const int32_t zone = (deadband > 0) ? deadband : 0;
    if ((value >= -zone) && (value <= zone))
    {
        return 0.0f;
    }
    return static_cast<float>(value);
}

float ClampMagnitude(float &x, float &y, float limit)
{
    const float magnitude = std::sqrt(x * x + y * y);
    if (!std::isfinite(magnitude))
    {
        x = 0.0f;
        y = 0.0f;
        return 0.0f;
    }
    if (magnitude > limit && magnitude > 0.0f)
    {
        const float scale = limit / magnitude;
        x *= scale;
        y *= scale;
        return limit;
    }
    return magnitude;
}

float WrapPi(float angle_rad)
{
    while (angle_rad > kPi)
    {
        angle_rad -= kTwoPi;
    }
    while (angle_rad < -kPi)
    {
        angle_rad += kTwoPi;
    }
    return angle_rad;
}
} // namespace

BoardCommCore::BoardCommCore()
{
    Reset(0U);
}

void BoardCommCore::Reset(uint32_t now_ms)
{
    (void)now_ms;
    output_ = BoardControlOutput{};

    ever_motion_ = false;
    last_motion_rx_ms_ = 0U;

    motion_pending_ = false;
    pending_motion_ = BoardMotionRaw_t{};
    pending_motion_ms_ = 0U;

    gimbal_pending_ = false;
    pending_gimbal_ = BoardGimbalRaw_t{};
    pending_gimbal_ms_ = 0U;

    have_command_ = false;
    last_motion_ = BoardMotionRaw_t{};
    last_gimbal_ = BoardGimbalRaw_t{};
    latest_motion_flags_ = 0U;
    last_pair_ms_ = 0U;
    last_seq_ = 0U;

    armed_ready_ = false;
    safe_frames_ = 0U;
    latched_ = false;
    fault_code_ = BOARD_FAULT_NONE;
    transient_fault_ = BOARD_FAULT_NONE;

    ResetFollow();
    rejected_frames_ = 0U;
    accepted_pairs_ = 0U;
    motion_frames_ = 0U;
    gimbal_frames_ = 0U;
    pair_mismatch_events_ = 0U;
    for (unsigned int i = 0U; i < 4U; ++i)
    {
        rc_raw_[i] = 0;
    }
    rc_raw_received_ = false;
    rc_raw_last_rx_ms_ = 0U;
    rc_raw_frames_ = 0U;
}

void BoardCommCore::LatchFault(uint8_t fault)
{
    if (!latched_)
    {
        latched_ = true;
        fault_code_ = fault;
        armed_ready_ = false;
        safe_frames_ = 0U;
    }
    else if (fault == BOARD_FAULT_ESTOP && fault_code_ != BOARD_FAULT_ESTOP)
    {
        fault_code_ = fault; /* 急停优先于链路超时显示 */
        armed_ready_ = false;
        safe_frames_ = 0U;
    }
    ResetFollow();
}

void BoardCommCore::OnFrame(uint32_t id, const uint8_t *data, uint8_t len, bool is_classic_frame, uint32_t now_ms)
{
    if (data == nullptr || len != BOARD_CAN_FRAME_BYTES || !is_classic_frame)
    {
        ++rejected_frames_;
        return;
    }

    if (id == BOARD_CAN_ID_CHASSIS_MOTION)
    {
        BoardMotionRaw_t raw{};
        if (!BoardProto_DecodeMotion(data, len, &raw) || !BoardProto_IsValidMotionFlags(raw.mode_flags))
        {
            ++rejected_frames_;
            return;
        }

        ever_motion_ = true;
        last_motion_rx_ms_ = now_ms;
        latest_motion_flags_ = raw.mode_flags;

        const bool enable = (raw.mode_flags & BOARD_MOTION_FLAG_ENABLE) != 0U;
        const bool estop = (raw.mode_flags & BOARD_MOTION_FLAG_ESTOP) != 0U;

        /* 急停只依赖有效的 0x312 本身，立即锁存，不等待 0x313 配对。 */
        if (estop)
        {
            LatchFault(BOARD_FAULT_ESTOP);
        }
        else if (!enable)
        {
            if (safe_frames_ < 0xFFU)
            {
                ++safe_frames_;
            }
            if (safe_frames_ >= BOARD_REARM_SAFE_FRAMES)
            {
                armed_ready_ = true;
                if (latched_)
                {
                    latched_ = false;
                    fault_code_ = BOARD_FAULT_NONE;
                    transient_fault_ = BOARD_FAULT_NONE;
                }
            }
        }
        else
        {
            safe_frames_ = 0U;
        }

        pending_motion_ = raw;
        pending_motion_ms_ = now_ms;
        motion_pending_ = true;
        ++motion_frames_;
        TryCommitPair(now_ms);
        return;
    }

    if (id == BOARD_CAN_ID_GIMBAL_STATE)
    {
        BoardGimbalRaw_t raw{};
        if (!BoardProto_DecodeGimbal(data, len, &raw) || !BoardProto_IsValidGimbalFlags(raw.gimbal_flags))
        {
            ++rejected_frames_;
            return;
        }
        /* 协议角度必须已归一化到 [-180.00 deg, +180.00 deg]。 */
        if (raw.yaw_offset_cdeg < -18000 || raw.yaw_offset_cdeg > 18000)
        {
            ++rejected_frames_;
            return;
        }
        pending_gimbal_ = raw;
        pending_gimbal_ms_ = now_ms;
        gimbal_pending_ = true;
        ++gimbal_frames_;
        TryCommitPair(now_ms);
        return;
    }

    if (id == BOARD_CAN_ID_RC_RAW)
    {
        BoardRcRaw_t raw{};
        if (!BoardProto_DecodeRcRaw(data, len, &raw))
        {
            ++rejected_frames_;
            return;
        }
        for (unsigned int i = 0U; i < 4U; ++i)
        {
            if ((raw.ch[i] < -BOARD_RC_RAW_LIMIT) || (raw.ch[i] > BOARD_RC_RAW_LIMIT))
            {
                ++rejected_frames_;
                return;
            }
        }
        for (unsigned int i = 0U; i < 4U; ++i)
        {
            rc_raw_[i] = raw.ch[i];
        }
        rc_raw_received_ = true;
        rc_raw_last_rx_ms_ = now_ms;
        ++rc_raw_frames_;
        return;
    }

    /* 其他 ID 不属于本板下行帧，直接忽略且不计入协议错误。 */
}

void BoardCommCore::TryCommitPair(uint32_t now_ms)
{
    if (!motion_pending_ || !gimbal_pending_)
    {
        return;
    }
    if (pending_motion_.sequence != pending_gimbal_.sequence)
    {
        ++pair_mismatch_events_;
        return;
    }
    if (AbsDiffMs(pending_motion_ms_, pending_gimbal_ms_) > BOARD_PAIR_MAX_SKEW_MS)
    {
        ++pair_mismatch_events_;
        return;
    }

    last_motion_ = pending_motion_;
    last_gimbal_ = pending_gimbal_;
    last_pair_ms_ = now_ms;
    last_seq_ = pending_motion_.sequence;
    have_command_ = true;
    ++accepted_pairs_;
}

void BoardCommCore::ResetFollow()
{
    follow_active_ = false;
    follow_last_ms_ = 0U;
    follow_integral_ = 0.0f;
    follow_prev_error_ = 0.0f;
    follow_derivative_ = 0.0f;
    follow_ff_ = 0.0f;
}

float BoardCommCore::UpdateFollow(float error_rad, float ff_vel_rad_s, uint32_t now_ms)
{
    if (!follow_active_)
    {
        follow_active_ = true;
        follow_last_ms_ = now_ms;
        follow_prev_error_ = error_rad;
        follow_integral_ = 0.0f;
        follow_derivative_ = 0.0f;
        follow_ff_ = 0.0f;
    }

    float ff_out = 0.0f;
    if (std::isfinite(ff_vel_rad_s) && std::isfinite(follow.kff) && (follow.kff != 0.0f))
    {
        const float ff_deadband = std::isfinite(follow.ff_deadband_rad_s)
            ? std::fabs(follow.ff_deadband_rad_s) : 0.0f;
        const float abs_vel = std::fabs(ff_vel_rad_s);
        if (abs_vel > ff_deadband)
        {
            const float eff_vel = (ff_vel_rad_s > 0.0f)
                ? (abs_vel - ff_deadband) : -(abs_vel - ff_deadband);
            const float ff_limit = std::isfinite(follow.ff_max_rad_s)
                ? std::fabs(follow.ff_max_rad_s) : 0.0f;
            ff_out = ClampFloat(follow.kff * eff_vel, ff_limit);
        }
    }
    follow_ff_ = ff_out;

    const float deadband = std::fabs(follow.deadband_rad);
    float pid_out = 0.0f;
    if (std::fabs(error_rad) <= deadband)
    {
        follow_integral_ = 0.0f;
        follow_derivative_ = 0.0f;
        follow_prev_error_ = error_rad;
        follow_last_ms_ = now_ms;
    }
    else
    {
        const uint32_t elapsed_ms = ElapsedMs(now_ms, follow_last_ms_);
        if (elapsed_ms > 0U)
        {
            const float dt_s = static_cast<float>(elapsed_ms > 50U ? 50U : elapsed_ms) * 0.001f;
            follow_integral_ += follow.ki * error_rad * dt_s;
            const float integral_limit = std::fabs(follow.integral_limit_rad_s);
            follow_integral_ = ClampFloat(follow_integral_, integral_limit);

            const float raw_derivative = (error_rad - follow_prev_error_) / dt_s;
            float alpha = follow.derivative_alpha;
            if (alpha < 0.0f)
            {
                alpha = 0.0f;
            }
            else if (alpha > 1.0f)
            {
                alpha = 1.0f;
            }
            follow_derivative_ = alpha * raw_derivative + (1.0f - alpha) * follow_derivative_;
            follow_prev_error_ = error_rad;
            follow_last_ms_ = now_ms;
        }

        pid_out = follow.kp * error_rad + follow_integral_ + follow.kd * follow_derivative_;
    }

    return ClampFloat(pid_out + ff_out, std::fabs(follow.max_output_rad_s));
}

void BoardCommCore::Update(uint32_t now_ms)
{
    transient_fault_ = BOARD_FAULT_NONE;

    /*
     * 第一层：只在“最新有效 0x312 请求使能运动”时，对完整配对指令做 50 ms 超时锁存。
     *   - 超时从最后一组完整配对指令到达时刻起算（0x312/0x313 相差 1 ms 不影响 50 ms 边界）；
     *   - 已显式失能/急停时输出本就为零，不再因旧配对变旧而重复锁存，也不清掉安全帧解锁进度；
     *   - 使能请求到达但 0x313 一直缺失/序号不匹配时，旧配对超过 50 ms 同样会触发锁存。
     */
    uint32_t pair_age_ms = 0xFFFFFFFFU;
    const bool command_requests_motion = (latest_motion_flags_ & BOARD_MOTION_FLAG_ENABLE) != 0U;
    const bool command_estop = (latest_motion_flags_ & BOARD_MOTION_FLAG_ESTOP) != 0U;
    if (have_command_)
    {
        pair_age_ms = ElapsedMs(now_ms, last_pair_ms_);
        /*
         * 安全/失能位以“最近一帧有效 0x312”为准：收到 disable 或急停后立即撤销运动意图，
         * 不必等一帧可能永远不会到达的 0x313；具体速度/角度仍只用已配对的完整指令。
         */
        if (!latched_ && armed_ready_ && command_requests_motion && !command_estop)
        {
            /* 第二层：使能状态下 50 ms 没有新的完整配对指令 -> 强制零输出并锁存。 */
            if (pair_age_ms > BOARD_LINK_FAULT_TIMEOUT_MS)
            {
                LatchFault(BOARD_FAULT_LINK_TIMEOUT);
            }
        }
    }
    if (!latched_ && armed_ready_ && !command_requests_motion && !command_estop &&
        ever_motion_ && ElapsedMs(now_ms, last_motion_rx_ms_) > BOARD_LINK_FAULT_TIMEOUT_MS)
    {
        /* 失能/安全帧也应持续到达；原始有效 0x312 断了超过 50 ms，同样锁存链路故障。 */
        LatchFault(BOARD_FAULT_LINK_TIMEOUT);
    }

    /* 默认：强制零输出。 */
    output_.torque_inhibited = true;
    output_.zero_drive = true;
    output_.mode = BOARD_CHASSIS_MODE_ZERO_FORCE;
    output_.vx_mm_s = 0.0f;
    output_.vy_mm_s = 0.0f;
    output_.wz_rad_s = 0.0f;

    if (latched_)
    {
        ResetFollow();
        return;
    }
    if (!have_command_ || !command_requests_motion || command_estop)
    {
        ResetFollow();
        return;
    }
    if (!armed_ready_)
    {
        ResetFollow();
        return;
    }
    if (pair_age_ms > BOARD_LINK_FAULT_TIMEOUT_MS)
    {
        LatchFault(BOARD_FAULT_LINK_TIMEOUT);
        ResetFollow();
        return;
    }
    if (pair_age_ms > BOARD_LINK_STOP_TIMEOUT_MS)
    {
        /* 20~50 ms 停车窗口：驱动目标 0（主动刹停），但暂不锁存，通信恢复可继续。 */
        output_.torque_inhibited = false;
        output_.zero_drive = true;
        output_.mode = BOARD_CHASSIS_MODE_ZERO_FORCE;
        ResetFollow();
        return;
    }

    /* 安全遥测位缺失时由 F405 本地再次拒绝运动。 */
    if ((last_motion_.mode_flags & BOARD_MOTION_FLAG_RC_ONLINE) == 0U ||
        (last_motion_.mode_flags & BOARD_MOTION_FLAG_INTERLOCK) == 0U)
    {
        ResetFollow();
        return;
    }

    const uint8_t mode = static_cast<uint8_t>(last_motion_.mode_flags & BOARD_CHASSIS_MODE_MASK);
    uint8_t effective_mode = mode;
    if (mode == BOARD_CHASSIS_MODE_ZERO_FORCE || mode > BOARD_CHASSIS_MODE_MAX)
    {
        ResetFollow();
        return;
    }

    const bool needs_yaw = (mode != BOARD_CHASSIS_MODE_BODY_DEBUG);
    if (needs_yaw && (last_gimbal_.gimbal_flags & BOARD_GIMBAL_FLAG_YAW_VALID) == 0U)
    {
        /* 云台相对角不可信，不能做坐标变换；立即撤回力矩输出但不锁存，反馈恢复后自动可用。 */
        transient_fault_ = BOARD_FAULT_GIMBAL_FEEDBACK;
        ResetFollow();
        return;
    }

    const float linear_limit = BOARD_CHASSIS_MAX_LINEAR_MM_S > 0.0f ? BOARD_CHASSIS_MAX_LINEAR_MM_S : 0.0f;
    const float angular_limit = BOARD_CHASSIS_MAX_ANGULAR_RAD_S > 0.0f ? BOARD_CHASSIS_MAX_ANGULAR_RAD_S : 0.0f;

    float vx_input = 0.0f;
    float vy_input = 0.0f;
    float wz_cmd = 0.0f;

    /*
     * 优先使用 H7 的 0x316 原始摇杆值，在 F405 本地完成底盘映射：
     *   ch[3] 左纵 -> vx，ch[2] 左横 -> vy（右为负），ch[0] 右横 -> 手动旋转/回中跟随。
     *   ch[1] 右纵只原样保存在 rc_raw_[] 供读取，当前三自由度底盘不使用。
     * 若 0x316 未到达/超过 20 ms（例如只烧了新 F405、H7 仍是旧固件），退回 0x312 的 H7 预换算值。
     */
    // 联动档只用同序号的速度和相对角，0x316 仍供 Watch 观察。
    // 右杆控制云台，不能再次解释为底盘手动旋转。
    const bool linked = (last_gimbal_.gimbal_flags & BOARD_GIMBAL_FLAG_LINKED) != 0U;
    if (linked && ((mode != BOARD_CHASSIS_MODE_FOLLOW &&
                    mode != BOARD_CHASSIS_MODE_ROTATE &&
                    mode != BOARD_CHASSIS_MODE_NO_FOLLOW) ||
                   (last_gimbal_.gimbal_flags & BOARD_GIMBAL_FLAG_IMU_VALID) == 0U))
    {
        ResetFollow();
        return;
    }
    const bool raw_control = !linked && IsRawRcFresh(now_ms) && (mode != BOARD_CHASSIS_MODE_BODY_DEBUG);
    if (raw_control)
    {
        const float full_scale = (BOARD_RC_STICK_FULL_SCALE > 0.0f) ? BOARD_RC_STICK_FULL_SCALE : 1.0f;
        const float rc_linear_limit = (BOARD_RC_MAX_LINEAR_MM_S > 0.0f) ? BOARD_RC_MAX_LINEAR_MM_S : 0.0f;
        const float stick_y = ApplyStickDeadband(rc_raw_[3], BOARD_RC_STICK_DEADBAND) / full_scale;
        const float stick_x = ApplyStickDeadband(rc_raw_[2], BOARD_RC_STICK_DEADBAND) / full_scale;
        vx_input = stick_y * rc_linear_limit;   /* 左摇杆向上：云台系前方 +vx */
        vy_input = -stick_x * rc_linear_limit;  /* 左摇杆向右：底盘右移，vy 为负 */

        if (mode != BOARD_CHASSIS_MODE_ROTATE)
        {
            const float right_x = ApplyStickDeadband(rc_raw_[0], BOARD_RC_STICK_DEADBAND) / full_scale;
            if (right_x != 0.0f)
            {
                effective_mode = BOARD_CHASSIS_MODE_NO_FOLLOW;
                wz_cmd = ClampFloat(-right_x * BOARD_RC_MANUAL_WZ_RAD_S, angular_limit);
            }
            else
            {
                effective_mode = BOARD_CHASSIS_MODE_FOLLOW;
                wz_cmd = 0.0f;
            }
        }
        else
        {
            /* 小陀螺由 H7 拨轮锁存，继续保持 0x312 下发的固定自旋角速度。 */
            wz_cmd = ClampFloat(static_cast<float>(last_motion_.wz_mrad_s) * 0.001f, angular_limit);
        }
    }
    else
    {
        vx_input = static_cast<float>(last_motion_.vx_mm_s);
        vy_input = static_cast<float>(last_motion_.vy_mm_s);
        wz_cmd = ClampFloat(static_cast<float>(last_motion_.wz_mrad_s) * 0.001f, angular_limit);
    }
    ClampMagnitude(vx_input, vy_input, linear_limit);

    float vx = vx_input;
    float vy = vy_input;
    float wz = wz_cmd;

    if (needs_yaw)
    {
        const float theta = static_cast<float>(last_gimbal_.yaw_offset_cdeg) * kCdegToRad;
        const float c = std::cos(theta);
        const float s = std::sin(theta);
        /* 云台系 -> 底盘系：将云台系下的平移向量按相对角旋转。 */
        vx = vx_input * c - vy_input * s;
        vy = vx_input * s + vy_input * c;

        if (effective_mode == BOARD_CHASSIS_MODE_FOLLOW)
        {
            const float error = WrapPi(theta);
            const float yaw_imu_rad_s = ((last_gimbal_.gimbal_flags & BOARD_GIMBAL_FLAG_IMU_VALID) != 0U)
                ? (static_cast<float>(last_gimbal_.yaw_imu_mrad_s) * kMradToRad)
                : 0.0f;
            wz = UpdateFollow(error, yaw_imu_rad_s, now_ms);
        }
        else
        {
            ResetFollow();
        }
    }
    else
    {
        ResetFollow();
    }

    ClampMagnitude(vx, vy, linear_limit);

    output_.torque_inhibited = false;
    output_.zero_drive = false;
    output_.mode = effective_mode;
    output_.vx_mm_s = vx;
    output_.vy_mm_s = vy;
    output_.wz_rad_s = wz;
}

uint8_t BoardCommCore::FaultCode() const
{
    return latched_ ? fault_code_ : transient_fault_;
}

uint32_t BoardCommCore::LastPairAgeMs(uint32_t now_ms) const
{
    if (!have_command_)
    {
        return 0xFFFFFFFFU;
    }
    return ElapsedMs(now_ms, last_pair_ms_);
}

uint32_t BoardCommCore::RawRcAgeMs(uint32_t now_ms) const
{
    if (!rc_raw_received_)
    {
        return 0xFFFFFFFFU;
    }
    return ElapsedMs(now_ms, rc_raw_last_rx_ms_);
}

bool BoardCommCore::IsRawRcFresh(uint32_t now_ms) const
{
    return rc_raw_received_ && (RawRcAgeMs(now_ms) <= BOARD_RC_RAW_TIMEOUT_MS);
}
