#include "imu.h"
#include "label.h"
#include "task.h"
#include <cstring>

void IMU::Init(UART* huart, USART_TypeDef* Instance, const uint32_t BaudRate, IMU_TYPE type)
{
    this->type = type;
    m_uart = huart;
    if (m_uart != nullptr) {
        m_uart->Init(Instance, BaudRate).DMARxInit(nullptr);
        queueHandler = &m_uart->UartQueueHandler;
    }
    else {
        queueHandler = NULL;
    }

    m_canQueue = NULL;
    m_lastRxTick = 0;
    ClearData();
}

void IMU::InitCAN(QueueHandle_t canQueue, uint16_t can_id, float scale, IMU_TYPE type)
{
    this->type = type;
    this->m_canQueue = canQueue;
    this->m_can_id = can_id;
    this->m_scale = (scale > 0.0f) ? scale : 100.0f;

    m_uart = nullptr;
    queueHandler = NULL;
    m_lastRxTick = 0;
    ClearData();
}

void IMU::Decode()
{
    if (type != CH010 || queueHandler == NULL || *queueHandler == NULL) {
        pd_Rx = pdFALSE;
        (void)IsDataValid();
        return;
    }

    if (xQueueReceive(*queueHandler, uartRawData, 0) != pdTRUE) {
        pd_Rx = pdFALSE;
        (void)IsDataValid();
        return;
    }

    uint16_t frameOffset = 0;
    uint16_t frameSize = 0;
    if (!FindValidHI91Frame(frameOffset, frameSize)) {
        pd_Rx = pdFALSE;
        (void)IsDataValid();
        return;
    }

    memset(rxData, 0, sizeof(rxData));
    memcpy(rxData, &uartRawData[frameOffset], frameSize);
    len = frameSize;

    if (!DecodeHI91()) {
        pd_Rx = pdFALSE;
        (void)IsDataValid();
        return;
    }

    m_lastRxTick = xTaskGetTickCount();
    m_dataValid = true;
    pd_Rx = pdTRUE;
}

bool IMU::FindValidHI91Frame(uint16_t& frameOffset, uint16_t& frameSize) const
{
    for (uint16_t offset = 0; offset + HI91_FRAME_SIZE <= UART_MAX_LEN; ++offset) {
        if (uartRawData[offset] != 0x5A || uartRawData[offset + 1] != 0xA5) {
            continue;
        }
        if (ReadU16(&uartRawData[offset + 2]) != HI91_PAYLOAD_SIZE ||
            uartRawData[offset + HI91_HEADER_SIZE] != 0x91) {
            continue;
        }

        uint16_t calculatedCrc = UpdateCrc16(0, &uartRawData[offset], 4);
        calculatedCrc = UpdateCrc16(calculatedCrc,
                                    &uartRawData[offset + HI91_HEADER_SIZE],
                                    HI91_PAYLOAD_SIZE);
        if (calculatedCrc != ReadU16(&uartRawData[offset + 4])) {
            continue;
        }

        frameOffset = offset;
        frameSize = HI91_FRAME_SIZE;
        return true;
    }

    return false;
}

bool IMU::DecodeHI91()
{
    if (len != HI91_FRAME_SIZE || rxData[HI91_HEADER_SIZE] != 0x91) {
        return false;
    }

    const uint8_t* payload = &rxData[HI91_HEADER_SIZE];
    acceleration.x = ReadFloat(&payload[12]);
    acceleration.y = ReadFloat(&payload[16]);
    acceleration.z = ReadFloat(&payload[20]);
    angularvelocity.roll = ReadFloat(&payload[24]);
    angularvelocity.pitch = ReadFloat(&payload[28]);
    angularvelocity.yaw = ReadFloat(&payload[32]);
    angle.roll = ReadFloat(&payload[48]);
    angle.pitch = ReadFloat(&payload[52]);
    angle.yaw = ReadFloat(&payload[56]);
    return true;
}

uint16_t IMU::UpdateCrc16(uint16_t initial, const uint8_t* data, uint32_t size)
{
    uint16_t crcValue = initial;
    for (uint32_t byteIndex = 0; byteIndex < size; ++byteIndex) {
        crcValue ^= (uint16_t)data[byteIndex] << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crcValue = (crcValue & 0x8000U) != 0U
                ? (uint16_t)((crcValue << 1) ^ 0x1021U)
                : (uint16_t)(crcValue << 1);
        }
    }
    return crcValue;
}

uint16_t IMU::ReadU16(const uint8_t* data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

float IMU::ReadFloat(const uint8_t* data)
{
    float value;
    memcpy(&value, data, sizeof(value));
    return value;
}

bool IMU::Check(uint8_t* pdata, uint8_t len, uint32_t com)
{
    (void)pdata; (void)len; (void)com;
    return true;
}

int16_t IMU::getword(uint8_t HighBit, uint8_t LowBits)
{
    return (int16_t)((HighBit << 8) | LowBits);
}

bool IMU::IsDataValid()
{
    if (!m_dataValid) {
        return false;
    }

    if ((TickType_t)(xTaskGetTickCount() - m_lastRxTick) > m_timeoutTicks) {
        ClearData();
        return false;
    }

    return true;
}

void IMU::ClearData()
{
    angle = {};
    angularvelocity = {};
    acceleration = {};
    m_dataValid = false;
    pd_Rx = pdFALSE;
}

float IMU::GetAngleYaw() { return IsDataValid() ? angle.yaw : 0.0f; }
float IMU::GetAnglePitch() { return IsDataValid() ? angle.pitch : 0.0f; }
float IMU::GetAngleRoll() { return IsDataValid() ? angle.roll : 0.0f; }
float IMU::getangularvelocitypitch() { return IsDataValid() ? angularvelocity.pitch : 0.0f; }

float* IMU::GetAcceleration()
{
    static float temp[3];
    if (!IsDataValid()) {
        temp[0] = 0.0f;
        temp[1] = 0.0f;
        temp[2] = 0.0f;
        return temp;
    }

    temp[0] = acceleration.x;
    temp[1] = acceleration.y;
    temp[2] = acceleration.z;
    return temp;
}
