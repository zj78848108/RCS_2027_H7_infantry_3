/**
 * @file DR16.h
 * @brief DJI DR16 接收机的 18 字节 DBUS 解码与在线监控。
 * @author Original implementation: Yan Yuanbin
 * @note 单实例设备，不实现机器人模式、组合键历史或操作源切换。
 *       不是通用 25 字节 SBUS 解码器；UART/DMA 初始化由 BSP 负责。
 */
#ifndef DR16_H
#define DR16_H

#include <stdbool.h>
#include <stdint.h>

#define DR16_RX_FRAME_LEN 18U
#define DR16_RX_BUFFER_SIZE 32U
#define DR16_CHANNEL_OFFSET 1024
/* 摇杆标称约 +/-660，允许少量端点偏差；拨轮的实际范围留待接收机测试。 */
#define DR16_STICK_MAX_ABS 700

typedef enum
{
    DR16_SWITCH_UP = 1,
    DR16_SWITCH_DOWN = 2,
    DR16_SWITCH_MIDDLE = 3,
} DR16_Switch_e;

/* 使用显式掩码，不依赖编译器位域布局。保留原主输出的 W/S/A/D 位序。 */
typedef enum
{
    DR16_KEY_W = 1U << 0,
    DR16_KEY_S = 1U << 1,
    DR16_KEY_A = 1U << 2,
    DR16_KEY_D = 1U << 3,
    DR16_KEY_SHIFT = 1U << 4,
    DR16_KEY_CTRL = 1U << 5,
    DR16_KEY_Q = 1U << 6,
    DR16_KEY_E = 1U << 7,
    DR16_KEY_R = 1U << 8,
    DR16_KEY_F = 1U << 9,
    DR16_KEY_G = 1U << 10,
    DR16_KEY_Z = 1U << 11,
    DR16_KEY_X = 1U << 12,
    DR16_KEY_C = 1U << 13,
    DR16_KEY_V = 1U << 14,
    DR16_KEY_B = 1U << 15,
} DR16_KeyMask_e;

typedef struct
{
    int16_t channel[5];       /* 原协议通道0..4，减1024；channel[4]为拨轮。 */
    uint8_t switch_value[2];  /* [0]=byte5 bits4/5，[1]=bits6/7；物理左右待实测。 */
    struct
    {
        int16_t x;
        int16_t y;
        int16_t z;           /* 原始有符号鼠标增量，不作人为限速。 */
        uint8_t left_button;
        uint8_t right_button;
    } mouse;
    uint16_t keys;
} DR16_Data_t;

typedef struct
{
    DR16_Data_t data;
    bool is_online;
    uint8_t online_count;     /* 保留原250重装、<=50离线的监控调用计数。 */
    uint32_t valid_frame_count;
    uint32_t rejected_frame_count;
} DR16_Info_t;

/* BSP专用DMA缓冲，保持原段属性与缓存行跨度，不作为应用数据接口。 */
extern uint8_t DR16_RxDMABuffer[2][DR16_RX_BUFFER_SIZE];

/* 无效帧不覆盖上一有效输出，也不刷新在线计数；协议本身不带CRC。 */
bool DR16_ParseFrame(const uint8_t *frame, uint16_t length);
void DR16_Monitor(void);
bool DR16_IsOnline(void);
/* 地址稳定的实时只读视图，不保证IRQ/任务并发时多字段快照一致。 */
const DR16_Info_t *DR16_GetInfo(void);

#endif
