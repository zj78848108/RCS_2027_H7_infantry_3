#include "board_comm.h"

#include "bsp_can.h"
#include "fdcan.h"

#include <math.h>
#include <string.h>

BoardComm_Feedback_t g_board_comm_feedback;
BoardComm_DetailFeedback_t g_board_comm_detail;
BoardComm_Diag_t g_board_comm_diag;

volatile uint8_t g_vehicle_control_mode = VEHICLE_MODE_OFFLINE;
volatile uint8_t g_vehicle_control_owner = VEHICLE_OWNER_NONE;

volatile float g_board_yaw_zero_rad = BOARD_YAW_OFFSET_ZERO_RAD;
volatile float g_board_yaw_sign = BOARD_YAW_OFFSET_SIGN;

static uint8_t s_tx_sequence = 0U;

static int16_t BoardComm_ClampRoundI16(float value)
{
    if (!isfinite(value))
    {
        return 0;
    }
    long rounded = lroundf(value);
    if (rounded > 32767L)
    {
        rounded = 32767L;
    }
    else if (rounded < -32768L)
    {
        rounded = -32768L;
    }
    return (int16_t)rounded;
}

static uint8_t BoardComm_TxClassic(uint32_t id, const uint8_t data[BOARD_CAN_FRAME_BYTES])
{
    FDCAN_TxHeaderTypeDef header;
    memset(&header, 0, sizeof(header));
    header.Identifier = id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN; /* 即使外设按 FD 模式初始化，线上也必须是经典 CAN 帧 */
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(BOARD_COMM_H7_CAN_HANDLE, &header, (uint8_t *)data);
    __set_PRIMASK(primask);
    return (status == HAL_OK) ? 1U : 0U;
}

static void BoardComm_RxCallback(CANInstance *instance)
{
    if (instance == NULL || instance->can_handle != BOARD_COMM_H7_CAN_HANDLE)
    {
        return;
    }
    if (instance->rx_len != BOARD_CAN_FRAME_BYTES || instance->rx_is_fd != 0U)
    {
        g_board_comm_diag.rx_rejected_frames++;
        return;
    }

    if (instance->rx_id == BOARD_CAN_ID_CHASSIS_STATUS)
    {
        BoardStatusRaw_t raw;
        if (!BoardProto_DecodeStatus(instance->rx_buff, BOARD_CAN_FRAME_BYTES, &raw) ||
            raw.protocol_version != BOARD_PROTOCOL_VERSION ||
            raw.chassis_mode > BOARD_CHASSIS_MODE_MAX)
        {
            g_board_comm_diag.rx_rejected_frames++;
            return;
        }
        g_board_comm_feedback.status = raw;
        memcpy(g_board_comm_feedback.raw, instance->rx_buff, BOARD_CAN_FRAME_BYTES);
        g_board_comm_feedback.valid = true;
        g_board_comm_feedback.rx_count++;
        g_board_comm_feedback.last_rx_ms = HAL_GetTick();
        g_board_comm_diag.rx_status_frames++;
        return;
    }

    if (instance->rx_id == BOARD_CAN_ID_CHASSIS_DETAIL)
    {
        BoardDetailRaw_t raw;
        if (!BoardProto_DecodeDetail(instance->rx_buff, BOARD_CAN_FRAME_BYTES, &raw))
        {
            g_board_comm_diag.rx_rejected_frames++;
            return;
        }
        g_board_comm_detail.detail = raw;
        g_board_comm_detail.valid = true;
        g_board_comm_detail.rx_count++;
        g_board_comm_detail.last_rx_ms = HAL_GetTick();
        g_board_comm_diag.rx_detail_frames++;
    }
}

void BoardCommInit(void)
{
    memset(&g_board_comm_feedback, 0, sizeof(g_board_comm_feedback));
    memset(&g_board_comm_detail, 0, sizeof(g_board_comm_detail));
    memset((void *)&g_board_comm_diag, 0, sizeof(g_board_comm_diag));
    s_tx_sequence = 0U;
    g_vehicle_control_mode = VEHICLE_MODE_OFFLINE;
    g_vehicle_control_owner = VEHICLE_OWNER_NONE;

    CAN_Init_Config_s config;
    memset(&config, 0, sizeof(config));
    config.can_handle = BOARD_COMM_H7_CAN_HANDLE;
    config.tx_id = BOARD_CAN_ID_CHASSIS_MOTION;
    config.rx_id = BOARD_CAN_ID_CHASSIS_STATUS;
    config.can_module_callback = BoardComm_RxCallback;
    config.id = NULL;
    (void)CANRegister(&config);

    config.tx_id = BOARD_CAN_ID_CHASSIS_DETAIL;
    config.rx_id = BOARD_CAN_ID_CHASSIS_DETAIL;
    (void)CANRegister(&config);
}

void BoardComm_SendCommand(const ChassisCommandOutput_t *cmd)
{
    ChassisCommandOutput_t safe = {0};
    safe.mode = BOARD_CHASSIS_MODE_ZERO_FORCE;

    BoardMotionRaw_t motion;
    memset(&motion, 0, sizeof(motion));
    BoardGimbalRaw_t gimbal;
    memset(&gimbal, 0, sizeof(gimbal));

    if (cmd == NULL)
    {
        g_board_comm_diag.tx_inhibit_count++;
    }
    else
    {
        safe = *cmd;
    }

    uint8_t mode = (uint8_t)(safe.mode & BOARD_CHASSIS_MODE_MASK);
    bool enable = (safe.enable != 0U);
    if (mode > BOARD_CHASSIS_MODE_MAX || (enable && mode == BOARD_CHASSIS_MODE_ZERO_FORCE))
    {
        mode = BOARD_CHASSIS_MODE_ZERO_FORCE;
        enable = false;
    }

    uint8_t mode_flags = mode;
    if (enable) mode_flags |= BOARD_MOTION_FLAG_ENABLE;
    if (safe.estop) mode_flags |= BOARD_MOTION_FLAG_ESTOP;
    if (safe.rc_online) mode_flags |= BOARD_MOTION_FLAG_RC_ONLINE;
    if (safe.interlock) mode_flags |= BOARD_MOTION_FLAG_INTERLOCK;

    motion.vx_mm_s = BoardComm_ClampRoundI16(safe.vx_mm_s);
    motion.vy_mm_s = BoardComm_ClampRoundI16(safe.vy_mm_s);
    motion.wz_mrad_s = BoardComm_ClampRoundI16(safe.wz_rad_s * 1000.0f);
    motion.mode_flags = mode_flags;
    motion.sequence = s_tx_sequence;

    uint8_t gimbal_flags = safe.linked ? BOARD_GIMBAL_FLAG_LINKED : 0U;
    if (safe.yaw_valid)
    {
        gimbal_flags |= BOARD_GIMBAL_FLAG_YAW_VALID;
        float offset_rad = safe.yaw_offset_rad;
        if (!isfinite(offset_rad))
        {
            offset_rad = 0.0f;
        }
        /* 归一化到 [-pi, pi)，再换算为 0.01 deg。 */
        offset_rad = atan2f(sinf(offset_rad), cosf(offset_rad));
        gimbal.yaw_offset_cdeg = BoardComm_ClampRoundI16(offset_rad * (180.0f / 3.14159265358979323846f) * 100.0f);
        gimbal.yaw_rel_mrad_s = BoardComm_ClampRoundI16(safe.yaw_rel_speed_rad_s * 1000.0f);
    }
    if (safe.imu_valid)
    {
        gimbal_flags |= BOARD_GIMBAL_FLAG_IMU_VALID;
        gimbal.yaw_imu_mrad_s = BoardComm_ClampRoundI16(safe.yaw_imu_speed_rad_s * 1000.0f);
    }
    if (safe.auto_aim)
    {
        gimbal_flags |= BOARD_GIMBAL_FLAG_AUTO_AIM;
    }
    gimbal.gimbal_flags = gimbal_flags;
    gimbal.sequence = s_tx_sequence;

    uint8_t motion_frame[BOARD_CAN_FRAME_BYTES];
    uint8_t gimbal_frame[BOARD_CAN_FRAME_BYTES];
    BoardProto_EncodeMotion(&motion, motion_frame);
    BoardProto_EncodeGimbal(&gimbal, gimbal_frame);

    if (BoardComm_TxClassic(BOARD_CAN_ID_CHASSIS_MOTION, motion_frame))
    {
        g_board_comm_diag.tx_motion_ok++;
    }
    else
    {
        g_board_comm_diag.tx_motion_fail++;
    }
    if (BoardComm_TxClassic(BOARD_CAN_ID_GIMBAL_STATE, gimbal_frame))
    {
        g_board_comm_diag.tx_gimbal_ok++;
    }
    else
    {
        g_board_comm_diag.tx_gimbal_fail++;
    }

    /*
     * 0x316：每个控制周期都把 DR16 四路原始摇杆值(已限幅±660)送给 F405。
     * 不依赖当前是否处于底盘模式；F405 始终可在 g_board_comm_rx.rc_ch[0..3] 读出。
     */
    BoardRcRaw_t raw_rc;
    memset(&raw_rc, 0, sizeof(raw_rc));
    for (unsigned int i = 0U; i < 4U; ++i)
    {
        raw_rc.ch[i] = safe.raw_ch[i];
    }
    uint8_t raw_frame[BOARD_CAN_FRAME_BYTES];
    BoardProto_EncodeRcRaw(&raw_rc, raw_frame);
    if (BoardComm_TxClassic(BOARD_CAN_ID_RC_RAW, raw_frame))
    {
        g_board_comm_diag.tx_raw_ok++;
    }
    else
    {
        g_board_comm_diag.tx_raw_fail++;
    }

    g_board_comm_diag.last_tx_sequence = s_tx_sequence;
    s_tx_sequence++;
}

void BoardComm_GetFeedback(BoardComm_Feedback_t *out)
{
    if (out == NULL)
    {
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = g_board_comm_feedback;
    __set_PRIMASK(primask);
}

void BoardComm_GetDetail(BoardComm_DetailFeedback_t *out)
{
    if (out == NULL)
    {
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = g_board_comm_detail;
    __set_PRIMASK(primask);
}

bool BoardComm_IsFeedbackOnline(uint32_t now_ms, uint32_t timeout_ms)
{
    BoardComm_Feedback_t snapshot;
    BoardComm_GetFeedback(&snapshot);
    if (!snapshot.valid || snapshot.rx_count == 0U)
    {
        return false;
    }
    return (uint32_t)(now_ms - snapshot.last_rx_ms) <= timeout_ms;
}
