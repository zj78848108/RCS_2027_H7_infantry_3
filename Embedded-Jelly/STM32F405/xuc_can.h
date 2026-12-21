#pragma once

#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "usart.h"
#include <stddef.h>

// 上下位机串口通信协议
#pragma pack(push, 1)
struct TxPacket_TJ   // 下位机发出的数据
{
    uint8_t head[2] = { 'S', 'P' };
    uint8_t mode_TJ = 0;            // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
    uint8_t robot_id = 0;           // 3为红方，103为蓝方
    float bullet_speed_TJ = 0.0f;
    uint16_t bullet_count_TJ = 0;   // 子弹累计发送次数
    uint16_t crc16_TJ = 0;
};

struct RxPacket_TJ   // 下位机接收的数据
{
    uint8_t head[2] = { 'S', 'P' };
    uint8_t control_TJ = 0;         // 是否控制云台
    uint8_t shoot_TJ = 0;           // 是否开火
    float imu_pitch_TJ = 0.0f;      // IMU 俯仰角(rad)
    float imu_yaw_TJ = 0.0f;        // IMU 航向角(rad)
    float yaw_TJ = 0.0f;            // 目标 yaw 绝对角(rad)
    float pitch_TJ = 0.0f;          // 目标 pitch 绝对角(rad)
    uint16_t crc16_TJ = 0;
};
#pragma pack(pop)

static_assert(sizeof(TxPacket_TJ) == 12, "TxPacket_TJ wire size must be 12 bytes");
static_assert(offsetof(TxPacket_TJ, bullet_speed_TJ) == 4, "TxPacket_TJ bullet speed offset changed");
static_assert(offsetof(TxPacket_TJ, bullet_count_TJ) == 8, "TxPacket_TJ bullet count offset changed");
static_assert(offsetof(TxPacket_TJ, crc16_TJ) == 10, "TxPacket_TJ CRC offset changed");

static_assert(sizeof(RxPacket_TJ) == 22, "RxPacket_TJ wire size must be 22 bytes");
static_assert(offsetof(RxPacket_TJ, imu_pitch_TJ) == 4, "RxPacket_TJ IMU pitch offset changed");
static_assert(offsetof(RxPacket_TJ, imu_yaw_TJ) == 8, "RxPacket_TJ IMU yaw offset changed");
static_assert(offsetof(RxPacket_TJ, yaw_TJ) == 12, "RxPacket_TJ target yaw offset changed");
static_assert(offsetof(RxPacket_TJ, pitch_TJ) == 16, "RxPacket_TJ target pitch offset changed");
static_assert(offsetof(RxPacket_TJ, crc16_TJ) == 20, "RxPacket_TJ CRC offset changed");

class XUC
{
public:
    TxPacket_TJ Tx_TJ{};
    RxPacket_TJ Rx_TJ{};

    void Init(UART* huart, USART_TypeDef* Instance, uint32_t BaudRate);
    void Decode();
    void Encode();

    float GetImuYawRad() const { return Rx_TJ.imu_yaw_TJ; }
    float GetImuPitchRad() const { return Rx_TJ.imu_pitch_TJ; }
    float GetTargetYawRad() const { return Rx_TJ.yaw_TJ; }
    float GetTargetPitchRad() const { return Rx_TJ.pitch_TJ; }

    float GetImuYawDeg() const { return Rx_TJ.imu_yaw_TJ * 57.2957795f; }
    float GetImuPitchDeg() const { return Rx_TJ.imu_pitch_TJ * 57.2957795f; }
    float GetTargetYawDeg() const { return Rx_TJ.yaw_TJ * 57.2957795f; }
    float GetTargetPitchDeg() const { return Rx_TJ.pitch_TJ * 57.2957795f; }

    bool IMUDataValid() const;
    bool ControlEnabled() const;

    uint8_t fire_auto = 0;
    uint8_t tx_data[sizeof(TxPacket_TJ)]{};

private:
    uint8_t frame[UART_MAX_LEN]{};
    UART* m_uart = nullptr;
    QueueHandle_t* queueHandler = NULL;
    TickType_t m_lastRxTick = 0;
    bool m_dataValid = false;

    bool RxTimedOut() const;
    void HandleRxTimeout();
    static bool PacketAnglesValid(const RxPacket_TJ& packet);
};

extern XUC xuc;
