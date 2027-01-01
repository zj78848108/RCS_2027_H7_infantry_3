/**
 * @file CH010.c
 * @brief HiPNUC CH010 串口 IMU 协议解析、CRC-16/XMODEM 校验、多圈 Yaw 展开与在线监控。
 * @note 协议格式（小端序）：
 *       [0..1]  0x5A 0xA5 帧头
 *       [2..3]  uint16_t data_len（载荷长度）
 *       [4..5]  uint16_t frame_crc（CRC-16/XMODEM，覆盖 [0..3] 与 [6..6+data_len-1]）
 *       [6]     uint8_t  packet_type（0x91 姿态数据包）
 *       0x91 载荷内偏移（相对 frame[6]）：
 *         +12/+16/+20: acc  x / y / z (float)
 *         +24/+28/+32: gyro pitch / roll / yaw (float)
 *         +48/+52/+56: angle pitch / roll / yaw (float)
 *         +60/+64/+68/+72: quat w / x / y / z (float，可选，当 data_len >= 76)
 */
#include "CH010.h"
#include "stm32h7xx_hal.h"
#include <string.h>

/* 0x91 帧内绝对字节偏移（相对帧头 frame[0]） */
#define CH010_OFF_TYPE         6U
#define CH010_OFF_ACC_X        (CH010_OFF_TYPE + 12U)
#define CH010_OFF_ACC_Y        (CH010_OFF_TYPE + 16U)
#define CH010_OFF_ACC_Z        (CH010_OFF_TYPE + 20U)
#define CH010_OFF_GYRO_PITCH   (CH010_OFF_TYPE + 24U)
#define CH010_OFF_GYRO_ROLL    (CH010_OFF_TYPE + 28U)
#define CH010_OFF_GYRO_YAW     (CH010_OFF_TYPE + 32U)
#define CH010_OFF_ANGLE_PITCH  (CH010_OFF_TYPE + 48U)
#define CH010_OFF_ANGLE_ROLL   (CH010_OFF_TYPE + 52U)
#define CH010_OFF_ANGLE_YAW    (CH010_OFF_TYPE + 56U)
#define CH010_OFF_QUAT_W       (CH010_OFF_TYPE + 60U)
#define CH010_OFF_QUAT_X       (CH010_OFF_TYPE + 64U)
#define CH010_OFF_QUAT_Y       (CH010_OFF_TYPE + 68U)
#define CH010_OFF_QUAT_Z       (CH010_OFF_TYPE + 72U)

#define CH010_FLOAT_ABS_LIMIT  1e6f
#define CH010_YAW_WRAP_HALF    180.0f
#define CH010_YAW_WRAP_FULL    360.0f

__attribute__((section(".AXI_SRAM"), aligned(32)))
uint8_t CH010_RxDMABuffer[2][CH010_RX_BUFFER_SIZE];

CH010_Info_t ch010_info;

static bool CH010_ReadFloatLE(const uint8_t *frame, uint32_t frame_len, uint16_t offset, float *out)
{
    float value = 0.0f;

    if ((frame == NULL) || (out == NULL) || (((uint32_t)offset + 4U) > frame_len))
    {
        return false;
    }

    memcpy(&value, frame + offset, sizeof(float));
    /* 同时滤掉 NaN / Inf 与明显越界的损坏浮点值 */
    if (!(value > -CH010_FLOAT_ABS_LIMIT && value < CH010_FLOAT_ABS_LIMIT))
    {
        return false;
    }

    *out = value;
    return true;
}

uint16_t CH010_CRC16_Update(uint16_t crc, const uint8_t *data, uint16_t len)
{
    uint32_t reg = (uint32_t)crc;

    if (data == NULL)
    {
        return (uint16_t)reg;
    }

    for (uint16_t j = 0U; j < len; ++j)
    {
        reg ^= ((uint32_t)data[j] << 8);
        for (uint8_t i = 0U; i < 8U; ++i)
        {
            uint32_t temp = reg << 1;
            if ((reg & 0x8000U) != 0U)
            {
                temp ^= 0x1021U;
            }
            reg = temp & 0xFFFFU;
        }
    }

    return (uint16_t)reg;
}

void CH010_Init(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memset(&ch010_info, 0, sizeof(ch010_info));
    __set_PRIMASK(primask);
}

bool CH010_ParseBuffer(const uint8_t *buf, uint16_t len)
{
    bool header_found = false;
    bool parsed_any = false;
    uint16_t offset = 0U;

    ch010_info.rx_event_count++;
    ch010_info.last_rx_len = len;
    memset(ch010_info.last_raw_head, 0, sizeof(ch010_info.last_raw_head));
    if ((buf != NULL) && (len > 0U))
    {
        uint16_t head_len = (len < (uint16_t)sizeof(ch010_info.last_raw_head))
                                ? len
                                : (uint16_t)sizeof(ch010_info.last_raw_head);
        memcpy(ch010_info.last_raw_head, buf, head_len);
    }

    if ((buf == NULL) || (len < CH010_FRAME_HEADER_LEN))
    {
        ch010_info.err_count++;
        return false;
    }

    while (((uint32_t)offset + CH010_FRAME_HEADER_LEN) <= (uint32_t)len)
    {
        if ((buf[offset] != CH010_FRAME_HEADER_0) || (buf[offset + 1U] != CH010_FRAME_HEADER_1))
        {
            offset++;
            continue;
        }

        header_found = true;

        const uint8_t *frame = buf + offset;
        const uint16_t data_len = (uint16_t)((uint16_t)frame[2] | ((uint16_t)frame[3] << 8));
        const uint16_t frame_crc = (uint16_t)((uint16_t)frame[4] | ((uint16_t)frame[5] << 8));
        const uint32_t total_len = (uint32_t)data_len + CH010_FRAME_HEADER_LEN;

        if ((data_len < CH010_PAYLOAD_MIN_LEN) ||
            (total_len > CH010_RX_MAX_FRAME_LEN) ||
            (((uint32_t)offset + total_len) > (uint32_t)len))
        {
            offset++;
            continue;
        }

        /* HiPNUC CRC-16 覆盖帧头+长度([0..3])与载荷([6..6+data_len-1])，跳过 CRC 字段([4..5]) */
        uint16_t crc = CH010_CRC16_Update(0U, frame, 4U);
        crc = CH010_CRC16_Update(crc, frame + CH010_FRAME_HEADER_LEN, data_len);

        ch010_info.last_crc_calc = crc;
        ch010_info.last_crc_recv = frame_crc;

        if (crc != frame_crc)
        {
            ch010_info.err_count++;
            offset++;
            continue;
        }

        if (frame[CH010_OFF_TYPE] == CH010_PACKET_TYPE_91)
        {
            CH010_Accel_t accel = {0};
            CH010_Gyro_t gyro = {0};
            CH010_Euler_t angle = {0};
            float quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
            bool has_quat = false;

            bool fields_ok = CH010_ReadFloatLE(frame, total_len, CH010_OFF_ACC_X, &accel.x) &&
                             CH010_ReadFloatLE(frame, total_len, CH010_OFF_ACC_Y, &accel.y) &&
                             CH010_ReadFloatLE(frame, total_len, CH010_OFF_ACC_Z, &accel.z) &&
                             CH010_ReadFloatLE(frame, total_len, CH010_OFF_GYRO_PITCH, &gyro.pitch) &&
                             CH010_ReadFloatLE(frame, total_len, CH010_OFF_GYRO_ROLL, &gyro.roll) &&
                             CH010_ReadFloatLE(frame, total_len, CH010_OFF_GYRO_YAW, &gyro.yaw) &&
                             CH010_ReadFloatLE(frame, total_len, CH010_OFF_ANGLE_PITCH, &angle.pitch) &&
                             CH010_ReadFloatLE(frame, total_len, CH010_OFF_ANGLE_ROLL, &angle.roll) &&
                             CH010_ReadFloatLE(frame, total_len, CH010_OFF_ANGLE_YAW, &angle.yaw);

            if (!fields_ok)
            {
                ch010_info.err_count++;
                offset += (uint16_t)total_len;
                continue;
            }

            if (data_len >= CH010_PAYLOAD_QUAT_LEN)
            {
                has_quat = CH010_ReadFloatLE(frame, total_len, CH010_OFF_QUAT_W, &quat[0]) &&
                           CH010_ReadFloatLE(frame, total_len, CH010_OFF_QUAT_X, &quat[1]) &&
                           CH010_ReadFloatLE(frame, total_len, CH010_OFF_QUAT_Y, &quat[2]) &&
                           CH010_ReadFloatLE(frame, total_len, CH010_OFF_QUAT_Z, &quat[3]);
            }

            uint32_t now_ms = HAL_GetTick();
            uint32_t primask = __get_PRIMASK();
            __disable_irq();

            if (ch010_info.frame_count == 0U)
            {
                ch010_info.data.yaw_round = 0;
            }
            else
            {
                float yaw_delta = angle.yaw - ch010_info.data.angle.yaw;
                if (yaw_delta > CH010_YAW_WRAP_HALF)
                {
                    ch010_info.data.yaw_round--;
                }
                else if (yaw_delta < -CH010_YAW_WRAP_HALF)
                {
                    ch010_info.data.yaw_round++;
                }
            }

            ch010_info.data.accel = accel;
            ch010_info.data.gyro = gyro;
            ch010_info.data.angle = angle;
            ch010_info.data.accel_xyz[0] = accel.x;
            ch010_info.data.accel_xyz[1] = accel.y;
            ch010_info.data.accel_xyz[2] = accel.z;
            ch010_info.data.gyro_xyz[0] = gyro.pitch; /* offset +24: Gx */
            ch010_info.data.gyro_xyz[1] = gyro.roll;  /* offset +28: Gy */
            ch010_info.data.gyro_xyz[2] = gyro.yaw;   /* offset +32: Gz */
            ch010_info.data.yaw_total = (float)ch010_info.data.yaw_round * CH010_YAW_WRAP_FULL + angle.yaw;

            ch010_info.payload_len = data_len;
            ch010_info.frame_has_quat = has_quat;
            if (has_quat)
            {
                if (ch010_info.data.has_quat &&
                    memcmp(ch010_info.data.quat, quat, sizeof(quat)) != 0)
                {
                    ch010_info.quat_changes++;
                }
                ch010_info.quat_frames++;
                ch010_info.last_quat_ms = now_ms;
                memcpy(ch010_info.data.quat, quat, sizeof(quat));
                ch010_info.data.has_quat = true;
            }

            ch010_info.last_rx_ms = now_ms;
            ch010_info.frame_count++;
            ch010_info.is_online = true;

            __set_PRIMASK(primask);
            parsed_any = true;
        }

        offset += (uint16_t)total_len;
    }

    if (!header_found)
    {
        ch010_info.err_count++;
    }

    return parsed_any;
}

void CH010_Monitor(void)
{
    uint32_t now_ms = HAL_GetTick();
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if ((ch010_info.frame_count == 0U) ||
        ((now_ms - ch010_info.last_rx_ms) > CH010_DEFAULT_TIMEOUT_MS))
    {
        ch010_info.is_online = false;
    }

    __set_PRIMASK(primask);
}

bool CH010_IsOnline(void)
{
    return ch010_info.is_online;
}

bool CH010_IsFresh(uint32_t timeout_ms)
{
    uint32_t frame_count;
    uint32_t last_rx_ms;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    frame_count = ch010_info.frame_count;
    last_rx_ms = ch010_info.last_rx_ms;
    __set_PRIMASK(primask);

    return (frame_count != 0U) && ((HAL_GetTick() - last_rx_ms) <= timeout_ms);
}

bool CH010_ReadSample(CH010_Sample_t *sample)
{
    uint32_t last_rx_ms;

    if (sample == NULL)
    {
        return false;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    sample->angle = ch010_info.data.angle;
    sample->gyro = ch010_info.data.gyro;
    sample->accel = ch010_info.data.accel;
    memcpy(sample->gyro_xyz, ch010_info.data.gyro_xyz, sizeof(sample->gyro_xyz));
    memcpy(sample->accel_xyz, ch010_info.data.accel_xyz, sizeof(sample->accel_xyz));
    sample->yaw_total = ch010_info.data.yaw_total;
    memcpy(sample->quat, ch010_info.data.quat, sizeof(sample->quat));
    sample->has_quat = ch010_info.data.has_quat;
    sample->is_online = ch010_info.is_online;
    sample->frame_count = ch010_info.frame_count;
    sample->quat_frames = ch010_info.quat_frames;
    sample->quat_changes = ch010_info.quat_changes;
    sample->err_count = ch010_info.err_count;
    sample->payload_len = ch010_info.payload_len;
    sample->frame_has_quat = ch010_info.frame_has_quat;
    const uint32_t last_quat_ms = ch010_info.last_quat_ms;
    last_rx_ms = ch010_info.last_rx_ms;
    __set_PRIMASK(primask);

    if (sample->frame_count == 0U)
    {
        sample->age_ms = UINT32_MAX;
        return false;
    }

    const uint32_t now_ms = HAL_GetTick();
    sample->age_ms = now_ms - last_rx_ms;
    sample->quat_age_ms = sample->has_quat ? now_ms - last_quat_ms : UINT32_MAX;
    return true;
}

const CH010_Info_t *CH010_GetInfo(void)
{
    return &ch010_info;
}

CH010_Data_t *CH010_GetOutput(void)
{
    return &ch010_info.data;
}

void CH010_SetYawZero(float zero_yaw)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ch010_info.data.yaw_zero = zero_yaw;
    __set_PRIMASK(primask);
}

void CH010_SetYawZeroCurrent(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ch010_info.data.yaw_zero = ch010_info.data.angle.yaw;
    __set_PRIMASK(primask);
}

float CH010_GetYawRelative(void)
{
    float yaw;
    float yaw_zero;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    yaw = ch010_info.data.angle.yaw;
    yaw_zero = ch010_info.data.yaw_zero;
    __set_PRIMASK(primask);

    return yaw - yaw_zero;
}
