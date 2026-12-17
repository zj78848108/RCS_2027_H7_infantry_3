/**
 * @file DR16.c
 * @brief DR16 DBUS 帧解析；候选校验通过后才提交，业务决策由应用层完成。
 * @author Original implementation: Yan Yuanbin
 */
#include "DR16.h"
#include <string.h>

#define DR16_ONLINE_RELOAD 250U
#define DR16_OFFLINE_THRESHOLD 50U

DR16_Info_t dr16_info = {
    .is_online = false,
    .online_count = DR16_ONLINE_RELOAD,
};

__attribute__((section(".AXI_SRAM"), aligned(32)))
uint8_t DR16_RxDMABuffer[2][DR16_RX_BUFFER_SIZE];

static int16_t DR16_ReadSigned16(const uint8_t *bytes)
{
    uint16_t value = (uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8);
    /* 显式符号扩展，避免超范围 unsigned -> signed 转换依赖编译器行为。 */
    return (int16_t)((value & 0x8000U) ? (int32_t)value - 65536 : (int32_t)value);
}

bool DR16_ParseFrame(const uint8_t *frame, uint16_t length)
{
    DR16_Data_t candidate = {0};
    if (frame == NULL || length != DR16_RX_FRAME_LEN)
    {
        dr16_info.rejected_frame_count++;
        return false;
    }

    candidate.channel[0] = (int16_t)((frame[0] | (frame[1] << 8)) & 0x07ff);
    candidate.channel[1] = (int16_t)(((frame[1] >> 3) | (frame[2] << 5)) & 0x07ff);
    candidate.channel[2] = (int16_t)(((frame[2] >> 6) | (frame[3] << 2) | (frame[4] << 10)) & 0x07ff);
    candidate.channel[3] = (int16_t)(((frame[4] >> 1) | (frame[5] << 7)) & 0x07ff);
    candidate.channel[4] = (int16_t)((frame[16] | (frame[17] << 8)) & 0x07ff);
    for (uint8_t i = 0; i < 5U; ++i)
    {
        candidate.channel[i] -= DR16_CHANNEL_OFFSET;
    }
    candidate.switch_value[0] = (frame[5] >> 4) & 0x03U;
    candidate.switch_value[1] = (frame[5] >> 6) & 0x03U;
    candidate.mouse.x = DR16_ReadSigned16(&frame[6]);
    candidate.mouse.y = DR16_ReadSigned16(&frame[8]);
    candidate.mouse.z = DR16_ReadSigned16(&frame[10]);
    candidate.mouse.left_button = frame[12];
    candidate.mouse.right_button = frame[13];
    candidate.keys = (uint16_t)frame[14] | ((uint16_t)frame[15] << 8);

    for (uint8_t i = 0; i < 4U; ++i)
    {
        if (candidate.channel[i] < -DR16_STICK_MAX_ABS ||
            candidate.channel[i] > DR16_STICK_MAX_ABS)
        {
            dr16_info.rejected_frame_count++;
            return false;
        }
    }
    if (candidate.switch_value[0] == 0U || candidate.switch_value[1] == 0U ||
        candidate.mouse.left_button > 1U || candidate.mouse.right_button > 1U)
    {
        dr16_info.rejected_frame_count++;
        return false;
    }

    dr16_info.data = candidate;
    dr16_info.valid_frame_count++;
    dr16_info.online_count = DR16_ONLINE_RELOAD;
    dr16_info.is_online = true;
    return true;
}

void DR16_Monitor(void)
{
    if (dr16_info.online_count <= DR16_OFFLINE_THRESHOLD)
    {
        memset(&dr16_info.data, 0, sizeof(dr16_info.data));
        dr16_info.online_count = 0U;
        dr16_info.is_online = false;
    }
    else
    {
        dr16_info.online_count--;
    }
}

bool DR16_IsOnline(void)
{
    return dr16_info.is_online;
}

const DR16_Info_t *DR16_GetInfo(void)
{
    return &dr16_info;
}
