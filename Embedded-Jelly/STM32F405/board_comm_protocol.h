/**
 * @file board_comm_protocol.h
 * @brief H7 云台板 <-> F405 底盘板 双板经典 CAN 协议（逐字节定义）。
 *
 * 约定：
 *   - 经典 CAN、标准帧（11 位 ID）、数据帧、DLC = 8、1 Mbps；
 *   - 多字节整数一律大端（高字节在前），有符号量为二进制补码；
 *   - 本文件是纯 C 头文件，H7 与 F405 两个工程中的副本必须逐字节一致；
 *   - 第一版固件实际周期发送 0x312 / 0x313 / 0x311（以及扩展 0x315），
 *     0x314 只定义编解码，等裁判系统接线确定后再启用。
 */
#ifndef BOARD_COMM_PROTOCOL_H
#define BOARD_COMM_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_PROTOCOL_VERSION          (1U)
#define BOARD_CAN_FRAME_BYTES           (8U)

/* CAN 标识符分配 */
#define BOARD_CAN_ID_CHASSIS_STATUS     (0x311U) /* F405 -> H7 : 底盘状态/心跳 */
#define BOARD_CAN_ID_CHASSIS_MOTION     (0x312U) /* H7 -> F405 : 运动指令与模式 */
#define BOARD_CAN_ID_GIMBAL_STATE       (0x313U) /* H7 -> F405 : 云台相对角与状态 */
#define BOARD_CAN_ID_REFEREE_POWER      (0x314U) /* H7 -> F405 : 裁判系统功率（预留） */
#define BOARD_CAN_ID_CHASSIS_DETAIL     (0x315U) /* F405 -> H7 : 底盘功率/温度详情 */
#define BOARD_CAN_ID_RC_RAW             (0x316U) /* H7 -> F405 : DR16 四路原始摇杆量 */

/* ------------------------------ 0x312 运动指令 ------------------------------ */

/* mode_flags[2:0] 底盘模式编号（与 H7 chassis_mode_e 前四项一致） */
#define BOARD_CHASSIS_MODE_ZERO_FORCE   (0U) /* 失能，F405 强制零输出 */
#define BOARD_CHASSIS_MODE_ROTATE       (1U) /* 小陀螺：平移按云台系解释，wz 直接给定 */
#define BOARD_CHASSIS_MODE_NO_FOLLOW    (2U) /* 不跟随：平移按云台系解释，wz 手动给定 */
#define BOARD_CHASSIS_MODE_FOLLOW       (3U) /* 跟随云台：F405 跟随 PID 产生 wz */
#define BOARD_CHASSIS_MODE_BODY_DEBUG   (4U) /* 底盘系直接调试：vx/vy/wz 均按底盘系 */
#define BOARD_CHASSIS_MODE_MAX          BOARD_CHASSIS_MODE_BODY_DEBUG

#define BOARD_CHASSIS_MODE_MASK         (0x07U)
#define BOARD_MOTION_FLAG_ENABLE        (1U << 3) /* 1: 允许输出，F405 还要求先完成安全帧解锁 */
#define BOARD_MOTION_FLAG_ESTOP         (1U << 4) /* 1: 遥控急停，立即失能并锁存故障 */
#define BOARD_MOTION_FLAG_RC_ONLINE     (1U << 5) /* 1: H7 的 DR16 在线 */
#define BOARD_MOTION_FLAG_INTERLOCK     (1U << 6) /* 1: 大 Pitch 机械联锁允许底盘运动 */
#define BOARD_MOTION_FLAG_RESERVED      (1U << 7) /* 必须为 0 */

#define BOARD_GIMBAL_FLAG_YAW_VALID     (1U << 0) /* Yaw 电机反馈新鲜有效 */
#define BOARD_GIMBAL_FLAG_IMU_VALID     (1U << 1) /* CH010 姿态反馈新鲜有效 */
#define BOARD_GIMBAL_FLAG_AUTO_AIM      (1U << 2) /* H7 处于视觉自瞄档 */
#define BOARD_GIMBAL_FLAG_LINKED        (1U << 4) /* 联动档：右杆归云台，使用配对帧速度 */
#define BOARD_GIMBAL_FLAG_RESERVED      (0xE8U)   /* 必须为 0 */

/* ------------------------------ 0x311 状态反馈 ------------------------------ */

#define BOARD_STATUS_FLAG_INITIALIZED   (1U << 0)
#define BOARD_STATUS_FLAG_ENABLED       (1U << 1) /* 当前允许电机力矩输出 */
#define BOARD_STATUS_FLAG_MOTORS_OK     (1U << 2) /* 八路电机在线、无过温 */
#define BOARD_STATUS_FLAG_LINK_TIMEOUT  (1U << 3) /* 板间链路超时/锁存 */
#define BOARD_STATUS_FLAG_ZERO_TEST     (1U << 4) /* 仍处于零输出台架测试 */
#define BOARD_STATUS_FLAG_POWER_LIMITED (1U << 5) /* 功率受限（当前未接入，恒 0） */
#define BOARD_STATUS_FLAG_CMD_APPLIED   (1U << 6) /* 本周期接受了完整有效的运动指令 */
#define BOARD_STATUS_FLAG_RESERVED      (1U << 7)

#define BOARD_FAULT_NONE                (0U)
#define BOARD_FAULT_LINK_TIMEOUT        (1U) /* 超过 50 ms 无完整新指令，已锁存 */
#define BOARD_FAULT_ESTOP               (2U) /* 收到 H7 明确急停，已锁存 */
#define BOARD_FAULT_MOTOR_OFFLINE       (3U) /* 至少一路电机反馈超时/缺失 */
#define BOARD_FAULT_MOTOR_OVERTEMP      (4U) /* 至少一路电机温度 > 70℃ */
#define BOARD_FAULT_GIMBAL_FEEDBACK     (5U) /* 云台系运动但 Yaw 反馈无效 */
#define BOARD_FAULT_RESERVED            (6U)

/* ------------------------------ 0x315 详细反馈 ------------------------------ */

#define BOARD_DETAIL_VALID_POWER        (1U << 0) /* Byte0~1 底盘功率有效 */
#define BOARD_DETAIL_VALID_CAP_VOLTAGE  (1U << 1) /* Byte2~3 超级电容电压有效 */
#define BOARD_DETAIL_VALID_ACTUAL_WZ    (1U << 2) /* Byte4~5 实际底盘角速度有效 */
#define BOARD_DETAIL_VALID_MAX_TEMP     (1U << 3) /* Byte6 最高电机温度有效 */

/* ------------------------------ 0x314 裁判功率 ------------------------------ */

#define BOARD_POWER_FLAG_VALID          (1U << 0) /* 功率数据有效 */
#define BOARD_POWER_FLAG_SUPPLY_OK      (1U << 1) /* 底盘供电许可 */
#define BOARD_POWER_FLAG_RESERVED       (0xFCU)

/* ------------------------------ 原始报文结构 ------------------------------ */

/* 0x312：int16 vx(mm/s) | int16 vy(mm/s) | int16 wz(mrad/s) | mode_flags | sequence */
typedef struct
{
    int16_t vx_mm_s;
    int16_t vy_mm_s;
    int16_t wz_mrad_s;
    uint8_t mode_flags;
    uint8_t sequence;
} BoardMotionRaw_t;

/* 0x313：int16 yaw_offset(0.01 deg) | int16 yaw_rel(mrad/s) | int16 imu_yaw(mrad/s) | gimbal_flags | sequence */
typedef struct
{
    int16_t yaw_offset_cdeg;
    int16_t yaw_rel_mrad_s;
    int16_t yaw_imu_mrad_s;
    uint8_t gimbal_flags;
    uint8_t sequence;
} BoardGimbalRaw_t;

/* 0x311：mode | status_flags | online_mask | overtemp_mask | fault | last_cmd_seq | version | sequence */
typedef struct
{
    uint8_t chassis_mode;
    uint8_t status_flags;
    uint8_t motor_online_mask;
    uint8_t motor_overtemp_mask;
    uint8_t fault_code;
    uint8_t last_cmd_seq;
    uint8_t protocol_version;
    uint8_t sequence;
} BoardStatusRaw_t;

/* 0x314：uint16 power_limit | uint16 buffer_energy | uint16 chassis_power | flags | sequence（原始计数，单位由后续接入确定） */
typedef struct
{
    uint16_t power_limit;
    uint16_t buffer_energy;
    uint16_t chassis_power;
    uint8_t flags;
    uint8_t sequence;
} BoardPowerRaw_t;

/* 0x315：uint16 power(W*10) | uint16 cap(V*100) | int16 actual_wz(mrad/s) | max_temp(degC) | valid_mask */
typedef struct
{
    uint16_t chassis_power_dw;
    uint16_t cap_voltage_cv;
    int16_t actual_wz_mrad_s;
    uint8_t max_temp_c;
    uint8_t valid_mask;
} BoardDetailRaw_t;

/*
 * 0x316：四路 DR16 原始摇杆量，每个 int16 大端，单位就是 DBUS 原始通道值（已减 1024）。
 * 顺序固定 ch[0]=右摇杆横向，ch[1]=右摇杆纵向，ch[2]=左摇杆横向，ch[3]=左摇杆纵向；
 * 向右为正、向上为正，H7 端已钳位到 [-660, +660] 并原样发送，不做死区/速度换算。
 */
typedef struct
{
    int16_t ch[4];
} BoardRcRaw_t;

/* ------------------------------ 基础编解码 ------------------------------ */

static inline void BoardProto_PutU16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)(value >> 8);
    p[1] = (uint8_t)(value & 0xFFU);
}

static inline uint16_t BoardProto_GetU16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline int16_t BoardProto_FromU16(uint16_t raw)
{
    return (raw & 0x8000U) ? (int16_t)((int32_t)raw - 65536) : (int16_t)raw;
}

static inline void BoardProto_PutI16(uint8_t *p, int16_t value)
{
    BoardProto_PutU16(p, (uint16_t)value);
}

static inline int16_t BoardProto_GetI16(const uint8_t *p)
{
    return BoardProto_FromU16(BoardProto_GetU16(p));
}

static inline bool BoardProto_IsValidMotionFlags(uint8_t mode_flags)
{
    const uint8_t mode = (uint8_t)(mode_flags & BOARD_CHASSIS_MODE_MASK);
    if ((mode_flags & BOARD_MOTION_FLAG_RESERVED) != 0U)
    {
        return false;
    }
    if (mode > BOARD_CHASSIS_MODE_MAX)
    {
        return false;
    }
    /* ZERO_FORCE 与 ENABLE 互斥；ESTOP 可以覆盖其他位。 */
    if ((mode == BOARD_CHASSIS_MODE_ZERO_FORCE) && ((mode_flags & BOARD_MOTION_FLAG_ENABLE) != 0U))
    {
        return false;
    }
    return true;
}

static inline bool BoardProto_IsValidGimbalFlags(uint8_t gimbal_flags)
{
    return (gimbal_flags & BOARD_GIMBAL_FLAG_RESERVED) == 0U;
}

/* ------------------------------ 0x312 编解码 ------------------------------ */

static inline void BoardProto_EncodeMotion(const BoardMotionRaw_t *raw, uint8_t data[BOARD_CAN_FRAME_BYTES])
{
    if (raw == NULL || data == NULL)
    {
        return;
    }
    BoardProto_PutI16(&data[0], raw->vx_mm_s);
    BoardProto_PutI16(&data[2], raw->vy_mm_s);
    BoardProto_PutI16(&data[4], raw->wz_mrad_s);
    data[6] = raw->mode_flags;
    data[7] = raw->sequence;
}

static inline bool BoardProto_DecodeMotion(const uint8_t *data, uint8_t len, BoardMotionRaw_t *out)
{
    if (data == NULL || out == NULL || len != BOARD_CAN_FRAME_BYTES)
    {
        return false;
    }
    out->vx_mm_s = BoardProto_GetI16(&data[0]);
    out->vy_mm_s = BoardProto_GetI16(&data[2]);
    out->wz_mrad_s = BoardProto_GetI16(&data[4]);
    out->mode_flags = data[6];
    out->sequence = data[7];
    return true;
}

/* ------------------------------ 0x313 编解码 ------------------------------ */

static inline void BoardProto_EncodeGimbal(const BoardGimbalRaw_t *raw, uint8_t data[BOARD_CAN_FRAME_BYTES])
{
    if (raw == NULL || data == NULL)
    {
        return;
    }
    BoardProto_PutI16(&data[0], raw->yaw_offset_cdeg);
    BoardProto_PutI16(&data[2], raw->yaw_rel_mrad_s);
    BoardProto_PutI16(&data[4], raw->yaw_imu_mrad_s);
    data[6] = raw->gimbal_flags;
    data[7] = raw->sequence;
}

static inline bool BoardProto_DecodeGimbal(const uint8_t *data, uint8_t len, BoardGimbalRaw_t *out)
{
    if (data == NULL || out == NULL || len != BOARD_CAN_FRAME_BYTES)
    {
        return false;
    }
    out->yaw_offset_cdeg = BoardProto_GetI16(&data[0]);
    out->yaw_rel_mrad_s = BoardProto_GetI16(&data[2]);
    out->yaw_imu_mrad_s = BoardProto_GetI16(&data[4]);
    out->gimbal_flags = data[6];
    out->sequence = data[7];
    return true;
}

/* ------------------------------ 0x311 编解码 ------------------------------ */

static inline void BoardProto_EncodeStatus(const BoardStatusRaw_t *raw, uint8_t data[BOARD_CAN_FRAME_BYTES])
{
    if (raw == NULL || data == NULL)
    {
        return;
    }
    data[0] = raw->chassis_mode;
    data[1] = raw->status_flags;
    data[2] = raw->motor_online_mask;
    data[3] = raw->motor_overtemp_mask;
    data[4] = raw->fault_code;
    data[5] = raw->last_cmd_seq;
    data[6] = raw->protocol_version;
    data[7] = raw->sequence;
}

static inline bool BoardProto_DecodeStatus(const uint8_t *data, uint8_t len, BoardStatusRaw_t *out)
{
    if (data == NULL || out == NULL || len != BOARD_CAN_FRAME_BYTES)
    {
        return false;
    }
    out->chassis_mode = data[0];
    out->status_flags = data[1];
    out->motor_online_mask = data[2];
    out->motor_overtemp_mask = data[3];
    out->fault_code = data[4];
    out->last_cmd_seq = data[5];
    out->protocol_version = data[6];
    out->sequence = data[7];
    return true;
}

/* ------------------------------ 0x314 编解码（预留） ------------------------------ */

static inline void BoardProto_EncodePower(const BoardPowerRaw_t *raw, uint8_t data[BOARD_CAN_FRAME_BYTES])
{
    if (raw == NULL || data == NULL)
    {
        return;
    }
    BoardProto_PutU16(&data[0], raw->power_limit);
    BoardProto_PutU16(&data[2], raw->buffer_energy);
    BoardProto_PutU16(&data[4], raw->chassis_power);
    data[6] = raw->flags;
    data[7] = raw->sequence;
}

static inline bool BoardProto_DecodePower(const uint8_t *data, uint8_t len, BoardPowerRaw_t *out)
{
    if (data == NULL || out == NULL || len != BOARD_CAN_FRAME_BYTES)
    {
        return false;
    }
    out->power_limit = BoardProto_GetU16(&data[0]);
    out->buffer_energy = BoardProto_GetU16(&data[2]);
    out->chassis_power = BoardProto_GetU16(&data[4]);
    out->flags = data[6];
    out->sequence = data[7];
    return true;
}

/* ------------------------------ 0x315 编解码 ------------------------------ */

static inline void BoardProto_EncodeDetail(const BoardDetailRaw_t *raw, uint8_t data[BOARD_CAN_FRAME_BYTES])
{
    if (raw == NULL || data == NULL)
    {
        return;
    }
    BoardProto_PutU16(&data[0], raw->chassis_power_dw);
    BoardProto_PutU16(&data[2], raw->cap_voltage_cv);
    BoardProto_PutI16(&data[4], raw->actual_wz_mrad_s);
    data[6] = raw->max_temp_c;
    data[7] = raw->valid_mask;
}

static inline bool BoardProto_DecodeDetail(const uint8_t *data, uint8_t len, BoardDetailRaw_t *out)
{
    if (data == NULL || out == NULL || len != BOARD_CAN_FRAME_BYTES)
    {
        return false;
    }
    out->chassis_power_dw = BoardProto_GetU16(&data[0]);
    out->cap_voltage_cv = BoardProto_GetU16(&data[2]);
    out->actual_wz_mrad_s = BoardProto_GetI16(&data[4]);
    out->max_temp_c = data[6];
    out->valid_mask = data[7];
    return true;
}

/* ------------------------------ 0x316 原始摇杆编解码 ------------------------------ */

static inline void BoardProto_EncodeRcRaw(const BoardRcRaw_t *raw, uint8_t data[BOARD_CAN_FRAME_BYTES])
{
    if (raw == NULL || data == NULL)
    {
        return;
    }
    BoardProto_PutI16(&data[0], raw->ch[0]);
    BoardProto_PutI16(&data[2], raw->ch[1]);
    BoardProto_PutI16(&data[4], raw->ch[2]);
    BoardProto_PutI16(&data[6], raw->ch[3]);
}

static inline bool BoardProto_DecodeRcRaw(const uint8_t *data, uint8_t len, BoardRcRaw_t *out)
{
    if (data == NULL || out == NULL || len != BOARD_CAN_FRAME_BYTES)
    {
        return false;
    }
    out->ch[0] = BoardProto_GetI16(&data[0]);
    out->ch[1] = BoardProto_GetI16(&data[2]);
    out->ch[2] = BoardProto_GetI16(&data[4]);
    out->ch[3] = BoardProto_GetI16(&data[6]);
    return true;
}

#ifdef __cplusplus
}
#endif

#endif /* BOARD_COMM_PROTOCOL_H */
