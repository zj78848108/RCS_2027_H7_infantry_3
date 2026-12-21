#include "xuc_can.h"
#include "control.h"
#include "judgement.h"
#include "CRC.h"
#include <cmath>
#include <string.h>

namespace
{
constexpr uint32_t RX_TIMEOUT_MS = 200U;

void EnterImuYawControl(float currentImuYawDeg)
{
    Motor* yaw = ctrl.pantile_motor[CONTROL::PANTILE::YAW];
    if(yaw == nullptr) return;

    yaw->setangle = currentImuYawDeg;
    yaw->mode = POS_IMU;
}

void ExitImuYawControl()
{
    Motor* yaw = ctrl.pantile_motor[CONTROL::PANTILE::YAW];
    if (yaw == nullptr) return;

    const float currentMechanicalAngle = yaw->angle[now];
    yaw->setangle = currentMechanicalAngle;
    ctrl.pantile.mark_yaw = currentMechanicalAngle;
    yaw->mode = POS;
}
}

void XUC::Init(UART* huart, USART_TypeDef* Instance, uint32_t BaudRate)
{
    m_uart = huart;
    queueHandler = NULL;
    m_lastRxTick = 0;
    m_dataValid = false;
    fire_auto = 0;
    Tx_TJ = {};
    Rx_TJ = {};

    if (m_uart != nullptr) {
        m_uart->Init(Instance, BaudRate).DMARxInit(nullptr);
        queueHandler = &m_uart->UartQueueHandler;
    }
}

bool XUC::RxTimedOut() const
{
    return xTaskGetTickCount() - m_lastRxTick > pdMS_TO_TICKS(RX_TIMEOUT_MS);
}

void XUC::HandleRxTimeout()
{
    if (!m_dataValid || !RxTimedOut()) {
        return;
    }

    m_dataValid = false;
    fire_auto = 0;

    Motor* yaw = ctrl.pantile_motor[CONTROL::PANTILE::YAW];
	if (yaw == nullptr) return;
    
    if (yaw->mode == POS_IMU) {
        ExitImuYawControl();
    }
}

bool XUC::PacketAnglesValid(const RxPacket_TJ& packet)
{
    return std::isfinite(packet.imu_pitch_TJ) &&
           std::isfinite(packet.imu_yaw_TJ) &&
           std::isfinite(packet.yaw_TJ) &&
           std::isfinite(packet.pitch_TJ);
}

void XUC::Decode()
{
    HandleRxTimeout();

    if (queueHandler == NULL || *queueHandler == NULL) {
        return;
    }

    if (xQueueReceive(*queueHandler, frame, 0) != pdPASS) {
        return;
    }

    const uint32_t packetSize = static_cast<uint32_t>(sizeof(RxPacket_TJ));
    for (uint32_t offset = 0; offset + packetSize <= UART_MAX_LEN; ++offset) {
        if (frame[offset] != 'S' || frame[offset + 1] != 'P') {
            continue;
        }

        uint8_t packetBytes[sizeof(RxPacket_TJ)]{};
        memcpy(packetBytes, &frame[offset], sizeof(packetBytes));
        if (!VerifyCRC16CheckSum(packetBytes, packetSize)) {
            continue;
        }

        RxPacket_TJ packet{};
        memcpy(&packet, packetBytes, sizeof(packet));
        if (!PacketAnglesValid(packet)) {
            continue;
        }

        Rx_TJ = packet;
        m_lastRxTick = xTaskGetTickCount();
        m_dataValid = true;

        Motor* yaw = ctrl.pantile_motor[CONTROL::PANTILE::YAW];
		if (yaw == nullptr){ 
			fire_auto = 0;
            return; 
        }

        if (packet.control_TJ != 0U) {
            fire_auto = packet.shoot_TJ;
            if (yaw->mode != POS_IMU) {
                EnterImuYawControl(GetImuYawDeg());
            }
        }
        else {
            fire_auto = 0;
            if (yaw->mode == POS_IMU) {
                ExitImuYawControl();
            }
        }
        return;
    }
}

bool XUC::IMUDataValid() const
{
    return m_dataValid && !RxTimedOut();
}

bool XUC::ControlEnabled() const
{
    return IMUDataValid() && Rx_TJ.control_TJ != 0U;
}

void XUC::Encode()
{
    if (m_uart == nullptr) {
        return;
    }

    static uint16_t bulletCount = 0;

    Tx_TJ = {};
    Tx_TJ.head[0] = 'S';
    Tx_TJ.head[1] = 'P';
    Tx_TJ.mode_TJ = (ctrl.mode == CONTROL::AUTOAIM) ? 1U : 0U;
    Tx_TJ.robot_id = judgement.data.robot_status_t.robot_id;

    const float bulletSpeed = judgement.data.shoot_data_t.bullet_speed;
    Tx_TJ.bullet_speed_TJ = std::isfinite(bulletSpeed) ? bulletSpeed : 0.0f;
    Tx_TJ.bullet_count_TJ = bulletCount++;

    const uint32_t packetSize = static_cast<uint32_t>(sizeof(TxPacket_TJ));
    memcpy(tx_data, &Tx_TJ, packetSize);
    AppendCRC16CheckSum(tx_data, packetSize);
    memcpy(&Tx_TJ, tx_data, packetSize);

    m_uart->UARTTransmit(tx_data, packetSize);
}
