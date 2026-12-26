#include "board_comm.h"

#include "can.h"
#include "motor.h"
#include "FreeRTOS.h"
#include "task.h"

#include <cstring>

/* 全局可观测快照：外部调试器/其他模块按头文件声明访问。 */
volatile BoardComm_RxView_t g_board_comm_rx{};

namespace
{
constexpr uint8_t kRxRingSize = 16U;

struct RxRingEntry
{
    uint32_t id;
    uint32_t tick_ms;
    uint8_t len;
    bool classic;
    uint8_t data[BOARD_CAN_FRAME_BYTES];
};

RxRingEntry s_rx_ring[kRxRingSize]{};
volatile uint8_t s_rx_head = 0U;
volatile uint8_t s_rx_tail = 0U;
volatile uint32_t s_rx_dropped = 0U;

BoardCommCore s_core;
volatile bool s_initialized = false;
volatile bool s_output_inhibited = true;

uint32_t s_next_status_tick = 0U;
uint32_t s_next_detail_tick = 0U;
uint8_t s_status_sequence = 0U;
uint32_t s_status_tx_failures = 0U;
uint32_t s_detail_tx_failures = 0U;

bool PeriodicDue(uint32_t now_ms, uint32_t &next_ms, uint32_t period_ms)
{
    if (static_cast<int32_t>(now_ms - next_ms) < 0)
    {
        return false;
    }
    next_ms += period_ms;
    if (static_cast<int32_t>(now_ms - next_ms) >= 0)
    {
        next_ms = now_ms + period_ms; /* 落后超过一个周期时重新对齐，避免补发突发 */
    }
    return true;
}

void SnapshotMotorHealth(uint32_t now_tick_ms, uint8_t &online_mask, uint8_t &overtemp_mask, uint8_t &max_temp_c)
{
    online_mask = 0U;
    overtemp_mask = 0U;
    max_temp_c = 0U;
    const TickType_t now_tick = static_cast<TickType_t>(now_tick_ms);
    const TickType_t timeout_ticks = pdMS_TO_TICKS(50);
    int max_temperature = 0;

    taskENTER_CRITICAL();
    for (unsigned int i = 0U; i < CAN1_MOTOR_NUM; ++i)
    {
        if (can1.feedback_received[i] &&
            static_cast<TickType_t>(now_tick - can1.feedback_tick[i]) <= timeout_ticks)
        {
            online_mask = static_cast<uint8_t>(online_mask | (1U << i));
        }
        const int temperature = can1_motor[i].temperature;
        if (temperature > 70)
        {
            overtemp_mask = static_cast<uint8_t>(overtemp_mask | (1U << i));
        }
        if (temperature > max_temperature)
        {
            max_temperature = temperature;
        }
    }
    taskEXIT_CRITICAL();

    if (max_temperature > 255)
    {
        max_temperature = 255;
    }
    max_temp_c = static_cast<uint8_t>(max_temperature < 0 ? 0 : max_temperature);
}

void BuildStatusFrame(uint32_t now_tick_ms, uint8_t frame[BOARD_CAN_FRAME_BYTES])
{
    uint8_t online_mask = 0U;
    uint8_t overtemp_mask = 0U;
    uint8_t max_temp_c = 0U;
    BoardStatusRaw_t raw{};

    taskENTER_CRITICAL();

    SnapshotMotorHealth(now_tick_ms, online_mask, overtemp_mask, max_temp_c);
    const BoardControlOutput &output = s_core.Output();
    const bool latched_link_timeout = s_core.IsLatched() && s_core.FaultCode() == BOARD_FAULT_LINK_TIMEOUT;

    raw.chassis_mode = output.mode;
    raw.motor_online_mask = online_mask;
    raw.motor_overtemp_mask = overtemp_mask;
    raw.last_cmd_seq = s_core.LastCommittedSeq();
    raw.protocol_version = BOARD_PROTOCOL_VERSION;
    raw.sequence = s_status_sequence++;

    uint8_t fault = s_core.FaultCode();
    if (fault == BOARD_FAULT_NONE)
    {
        if (overtemp_mask != 0U)
        {
            fault = BOARD_FAULT_MOTOR_OVERTEMP;
        }
        else if (online_mask != 0xFFU)
        {
            fault = BOARD_FAULT_MOTOR_OFFLINE;
        }
    }
    raw.fault_code = fault;

    uint8_t flags = BOARD_STATUS_FLAG_INITIALIZED;
    if (!output.torque_inhibited)
    {
        flags = static_cast<uint8_t>(flags | BOARD_STATUS_FLAG_ENABLED);
    }
    if ((online_mask == 0xFFU) && (overtemp_mask == 0U))
    {
        flags = static_cast<uint8_t>(flags | BOARD_STATUS_FLAG_MOTORS_OK);
    }
    if (latched_link_timeout)
    {
        flags = static_cast<uint8_t>(flags | BOARD_STATUS_FLAG_LINK_TIMEOUT);
    }
    if (BOARD_ZERO_OUTPUT_TEST != 0)
    {
        flags = static_cast<uint8_t>(flags | BOARD_STATUS_FLAG_ZERO_TEST);
    }
    if (!output.torque_inhibited && !output.zero_drive &&
        output.mode != BOARD_CHASSIS_MODE_ZERO_FORCE &&
        s_core.IsArmed() && !s_core.IsLatched())
    {
        flags = static_cast<uint8_t>(flags | BOARD_STATUS_FLAG_CMD_APPLIED);
    }
    raw.status_flags = flags;

    taskEXIT_CRITICAL();

    BoardProto_EncodeStatus(&raw, frame);
}

void BuildDetailFrame(uint32_t now_tick_ms, uint8_t frame[BOARD_CAN_FRAME_BYTES])
{
    uint8_t online_mask = 0U;
    uint8_t overtemp_mask = 0U;
    uint8_t max_temp_c = 0U;
    SnapshotMotorHealth(now_tick_ms, online_mask, overtemp_mask, max_temp_c);

    BoardDetailRaw_t raw{};
    raw.chassis_power_dw = 0U;   /* 功率计/裁判系统未接入，标记无效 */
    raw.cap_voltage_cv = 0U;     /* 超级电容未接入，标记无效 */
    raw.actual_wz_mrad_s = 0;    /* 尚无权底盘实际角速度来源，不能拿目标值冒充反馈 */
    raw.max_temp_c = max_temp_c;
    raw.valid_mask = static_cast<uint8_t>((online_mask != 0U) ? BOARD_DETAIL_VALID_MAX_TEMP : 0U);
    BoardProto_EncodeDetail(&raw, frame);
}
} // namespace

void BoardComm_Init(void)
{
    std::memset(s_rx_ring, 0, sizeof(s_rx_ring));
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_rx_dropped = 0U;
    s_core.Reset(0U);
    std::memset((void *)&g_board_comm_rx, 0, sizeof(g_board_comm_rx));
    s_next_status_tick = 0U;
    s_next_detail_tick = 0U;
    s_status_sequence = 0U;
    s_status_tx_failures = 0U;
    s_detail_tx_failures = 0U;
    s_output_inhibited = true;
    s_initialized = true;
}

void BoardComm_OnRxFrame(uint32_t id, const uint8_t *data, uint8_t len, bool is_classic_frame, uint32_t tick_ms)
{
    if (data == nullptr)
    {
        return;
    }
    const uint8_t head = s_rx_head;
    const uint8_t next = static_cast<uint8_t>((head + 1U) % kRxRingSize);
    if (next == s_rx_tail)
    {
        ++s_rx_dropped;
        return;
    }

    RxRingEntry &entry = s_rx_ring[head];
    entry.id = id;
    entry.tick_ms = tick_ms;
    entry.len = len;
    entry.classic = is_classic_frame;
    std::memset(entry.data, 0, sizeof(entry.data));
    const uint8_t copy_len = (len < BOARD_CAN_FRAME_BYTES) ? len : BOARD_CAN_FRAME_BYTES;
    std::memcpy(entry.data, data, copy_len);

    __DMB();
    s_rx_head = next;
}

void BoardComm_Poll(uint32_t now_ms)
{
    while (s_rx_tail != s_rx_head)
    {
        const uint8_t tail = s_rx_tail;
        const RxRingEntry entry = s_rx_ring[tail];
        __DMB();
        s_rx_tail = static_cast<uint8_t>((tail + 1U) % kRxRingSize);
        s_core.OnFrame(entry.id, entry.data, entry.len, entry.classic, entry.tick_ms);
    }
    s_core.Update(now_ms);
    s_output_inhibited = s_core.Output().torque_inhibited;

    /* 调试器可读快照：无论电机是否在线，都能看到 F405 收到的遥控目标与最终底盘系目标。 */
    const BoardControlOutput &output = s_core.Output();
    const BoardMotionRaw_t &motion = s_core.LastMotion();
    const BoardGimbalRaw_t &gimbal = s_core.LastGimbal();
    g_board_comm_rx.remote_vx_mm_s = motion.vx_mm_s;
    g_board_comm_rx.remote_vy_mm_s = motion.vy_mm_s;
    g_board_comm_rx.remote_wz_mrad_s = motion.wz_mrad_s;
    g_board_comm_rx.remote_yaw_offset_cdeg = gimbal.yaw_offset_cdeg;
    g_board_comm_rx.remote_yaw_imu_mrad_s = gimbal.yaw_imu_mrad_s;
    g_board_comm_rx.remote_mode = static_cast<uint8_t>(motion.mode_flags & BOARD_CHASSIS_MODE_MASK);
    g_board_comm_rx.remote_flags = motion.mode_flags;
    g_board_comm_rx.remote_sequence = s_core.LastCommittedSeq();
    const int16_t *raw_rc = s_core.RawRc();
    for (unsigned int i = 0U; i < 4U; ++i)
    {
        g_board_comm_rx.rc_ch[i] = raw_rc[i];
    }
    g_board_comm_rx.rc_raw_valid = s_core.IsRawRcFresh(now_ms) ? 1U : 0U;
    g_board_comm_rx.rc_raw_frames = s_core.RawRcFrames();
    g_board_comm_rx.rc_raw_age_ms = s_core.RawRcAgeMs(now_ms);
    g_board_comm_rx.chassis_vx_mm_s = output.vx_mm_s;
    g_board_comm_rx.chassis_vy_mm_s = output.vy_mm_s;
    g_board_comm_rx.chassis_wz_rad_s = output.wz_rad_s;
    g_board_comm_rx.follow_ff_rad_s = s_core.FollowFeedforward();
    g_board_comm_rx.active_mode = output.mode;
    g_board_comm_rx.torque_inhibited = output.torque_inhibited ? 1U : 0U;
    g_board_comm_rx.zero_drive = output.zero_drive ? 1U : 0U;
    g_board_comm_rx.armed = s_core.IsArmed() ? 1U : 0U;
    g_board_comm_rx.latched = s_core.IsLatched() ? 1U : 0U;
    g_board_comm_rx.fault_code = s_core.FaultCode();
    g_board_comm_rx.accepted_pairs = s_core.AcceptedPairs();
    g_board_comm_rx.rejected_frames = s_core.RejectedFrames();
    g_board_comm_rx.last_update_ms = now_ms;
    g_board_comm_rx.rx_motion_frames = s_core.MotionFrames();
    g_board_comm_rx.rx_gimbal_frames = s_core.GimbalFrames();
    g_board_comm_rx.pair_mismatch_events = s_core.PairMismatchEvents();
}

const BoardControlOutput &BoardComm_Output(void)
{
    return s_core.Output();
}

bool BoardComm_OutputInhibited(void)
{
    return s_output_inhibited;
}

void BoardComm_ServiceTx(uint32_t now_tick_ms)
{
    if (!s_initialized)
    {
        return;
    }

    if (PeriodicDue(now_tick_ms, s_next_status_tick, BOARD_STATUS_PERIOD_MS))
    {
        uint8_t frame[BOARD_CAN_FRAME_BYTES]{};
        BuildStatusFrame(now_tick_ms, frame);
        if (can2.Transmit(BOARD_CAN_ID_CHASSIS_STATUS, frame, BOARD_CAN_FRAME_BYTES) != HAL_OK)
        {
            ++s_status_tx_failures;
        }
    }

#if (BOARD_DETAIL_FEEDBACK_ENABLE != 0)
    if (PeriodicDue(now_tick_ms, s_next_detail_tick, BOARD_DETAIL_PERIOD_MS))
    {
        uint8_t frame[BOARD_CAN_FRAME_BYTES]{};
        BuildDetailFrame(now_tick_ms, frame);
        if (can2.Transmit(BOARD_CAN_ID_CHASSIS_DETAIL, frame, BOARD_CAN_FRAME_BYTES) != HAL_OK)
        {
            ++s_detail_tx_failures;
        }
    }
#endif
}

uint32_t BoardComm_GetDroppedRxFrames(void)
{
    return s_rx_dropped;
}

uint32_t BoardComm_GetStatusTxFailures(void)
{
    return s_status_tx_failures;
}

uint32_t BoardComm_GetDetailTxFailures(void)
{
    return s_detail_tx_failures;
}
