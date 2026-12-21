#include "label.h"
#include "RC.h"
#include "UI.h"
#include "control.h"
#include "HTmotor.h"

namespace
{
constexpr uint32_t sbus_frame_size = 25;
constexpr int16_t sbus_center = 1000;
constexpr int16_t sbus_travel = 800;
constexpr int16_t sbus_deadzone = 24;
constexpr uint16_t sbus_enable_threshold = 1500;

int16_t NormalizeSbusChannel(uint16_t raw)
{
    const int16_t offset = static_cast<int16_t>(raw) - sbus_center;
    if (offset >= -sbus_deadzone && offset <= sbus_deadzone) return 0;
    if (offset <= -sbus_travel) return -660;
    if (offset >= sbus_travel) return 660;
    return offset * 660 / sbus_travel;
}

float GetChassisSpeedScale(uint8_t modeFlag)
{
    switch (modeFlag)
    {
    case 1:
        return 1.5f;   // aggressive
    case 2:
        return 0.9f;  // conservative
    default:
        return 0.9f;   // normal
    }
}
}
void RC::Decode()
{
    if (m_uart == nullptr || queueHandler == nullptr || *queueHandler == nullptr) return; 

    TickType_t received_tick = 0;
    uint32_t received_size = 0;
    BaseType_t receive_result = pdFAIL;

    taskENTER_CRITICAL();

    receive_result = xQueueReceive(*queueHandler, m_frame, 0);
    if (receive_result == pdPASS)
    {
        received_tick = m_uart->last_rx_tick;
        received_size = m_uart->last_rx_size;
    }

    taskEXIT_CRITICAL();

    if (receive_result != pdPASS) return;
    if (protocol_ == PROTOCOL::SBUS)
    {
        DecodeSbus(received_size, received_tick);
        return;
    }
    if (received_size != 18U) return;
    
    if ((m_frame[0] | m_frame[1] | m_frame[2] | m_frame[3] | m_frame[4] | m_frame[5]) == 0)return;

    int16_t channels[4]{};

    channels[0] = ((m_frame[0] | m_frame[1] << 8) & 0x07FF) - 1024;
    channels[1] = ((m_frame[1] >> 3 | m_frame[2] << 5) & 0x07FF) - 1024;
    channels[2] = ((m_frame[2] >> 6 | m_frame[3] << 2 | m_frame[4] << 10) & 0x07FF) - 1024;
    channels[3] = ((m_frame[4] >> 1 | m_frame[5] << 7) & 0x07FF) - 1024;

    const uint8_t switch0 = (m_frame[5] >> 6) & 0x03;
    const uint8_t switch1 = (m_frame[5] >> 4) & 0x03;

    for (unsigned int i = 0; i < 4; ++i)
        if (channels[i] < -660 || channels[i] > 660) return;
    if (switch0 < 1 || switch0 > 3 || switch1 < 1 || switch1 > 3) return;

    for (unsigned int i = 0; i < 4; ++i)
        rc.ch[i] = (channels[i] >= -8 && channels[i] <= 8) ? 0 : channels[i];
    pre_rc.s[0] = rc.s[0];
    pre_rc.s[1] = rc.s[1];
    rc.s[0] = switch0;
    rc.s[1] = switch1;

    pc.x = m_frame[6] | (m_frame[7] << 8);
    pc.y = m_frame[8] | (m_frame[9] << 8);
    pc.z = m_frame[10] | (m_frame[11] << 8);
    pc.press_l = m_frame[12];
    pc.press_r = m_frame[13];
    pc.key_h = m_frame[15];//按键高 8 位：R F G Z X C
    pc.key_l = m_frame[14];//按键低 8 位：W S A D SHIFT CTRL Q E   

    last_valid_rx_tick_ = received_tick;
    valid_frame_received_ = true;
}

void RC::DecodeSbus(uint32_t received_size, TickType_t received_tick)
{
    // Byte 23 的 bit2 为丢帧，bit3 为失控保护，bit4~7 为保留位。
    if (received_size != sbus_frame_size || m_frame[0] != 0x0F ||
        m_frame[24] != 0x00 || (m_frame[23] & 0xFC) != 0U)
    {
        valid_frame_received_ = false;
        return;
    }

    uint16_t channels[16]{};
    for (unsigned int i = 0; i < 16; ++i)
    {
        const unsigned int bit = i * 11;
        const uint8_t* data = m_frame + 1 + bit / 8;
        uint32_t packed = data[0] | (data[1] << 8);
        if (bit % 8 > 5) packed |= static_cast<uint32_t>(data[2]) << 16;
        channels[i] = (packed >> (bit % 8)) & 0x07FF;
    }

    // 厂商标称约 200~1800，留出端点偏差。未使用的通道允许为零。
    const uint16_t chassis_channels[] = { channels[0], channels[1], channels[3], channels[4] };
    for (const uint16_t channel : chassis_channels)
    {
        if (channel < 100 || channel > 1900)
        {
            valid_frame_received_ = false;
            return;
        }
    }

    for (unsigned int i = 0; i < 16; ++i)
        sbus_channels[i] = channels[i];

    // 转为 BuildChassisVelocity 使用的通道顺序。
    rc.ch[0] = NormalizeSbusChannel(channels[3]); // CH4 左摇杆横向，旋转
    rc.ch[1] = NormalizeSbusChannel(channels[2]); // CH3 左摇杆纵向
    rc.ch[2] = NormalizeSbusChannel(channels[0]); // CH1 右摇杆横向，横移
    rc.ch[3] = NormalizeSbusChannel(channels[1]); // CH2 右摇杆纵向，前后
    pre_rc.s[0] = rc.s[0];
    pre_rc.s[1] = rc.s[1];
    rc.s[0] = channels[4] >= sbus_enable_threshold ? MID : DOWN; // CH5 SWA
    rc.s[1] = DOWN;
    rc.pause_key = 0;

    last_valid_rx_tick_ = received_tick;
    valid_frame_received_ = true;
}

int start_time = 0;
uint8_t go_up_lock = 0;
extern uint8_t flag_shoot;

void RC::OnRC()
{
    SWERVE_KINEMATICS::CHASSIS_VELOCITY velocity{};
    constexpr float max_axis_speed_mm_s = 1000.f;
    constexpr float max_angular_speed_rad_s = 1.f;
    if (!BuildChassisVelocity(rc.ch, max_axis_speed_mm_s, max_angular_speed_rad_s, velocity))
        velocity = SWERVE_KINEMATICS::CHASSIS_VELOCITY{};

    ctrl.shooter.auto_shoot = IsAutoShootGear(rc.s[0], rc.s[1]);
    ctrl.shooter.openRub = false;

    if (IsAutoAimGear(rc.s[0], rc.s[1]))
    {
        ctrl.mode = CONTROL::AUTOAIM;
    }
    else switch (RC_STATE(rc.s[0], rc.s[1]))
    {
    case RC_STATE(UP, MID):
        ctrl.mode = CONTROL::ROTATION;
        break;

    case RC_STATE(UP, DOWN):
        ctrl.mode = CONTROL::SPINNING;
        break;

    case RC_STATE(MID, UP):
        ctrl.mode = CONTROL::FOLLOW;
        break;

    case RC_STATE(MID, MID):
        ctrl.mode = CONTROL::RESET;
        break;

    case RC_STATE(MID, DOWN):
        ctrl.mode = CONTROL::SEPARATE;
        break;

    case RC_STATE(DOWN, MID):
        ctrl.mode = CONTROL::FIRE;
        break;

    case RC_STATE(DOWN, DOWN):
        ctrl.mode = CONTROL::STOP;
        break;

    default:
        break;
    }

    if (ctrl.mode != CONTROL::RESET)
    {

        switch (ctrl.mode)
        {
        case CONTROL::ROTATION:
            break;

        case CONTROL::FOLLOW:
            break;

        case CONTROL::SEPARATE:
            ctrl.Control_Chassis(velocity);
            break;

        case CONTROL::AUTOAIM:
            break;

        case CONTROL::FIRE:
            break;

        case CONTROL::STOP:
            break;

        case CONTROL::SPINNING:
            break;

        default:
            break;
        }
    }
    else {
    }
    if (Shift_mode())
    {
    }

}
extern uint8_t flag_shoot;
void RC::OnPC()
{
    
}

void RC::Update()
{
    const SWERVE_KINEMATICS::CHASSIS_VELOCITY zero_velocity{};
    ctrl.Control_Chassis(zero_velocity);

    ctrl.mode = CONTROL::STOP;
    ctrl.shooter.openRub = false;
    ctrl.shooter.auto_shoot = false;
    //input_source_ = INPUT_SOURCE::DISABLED;

    const TickType_t current_tick = xTaskGetTickCount();
    const TickType_t timeout_ticks = pdMS_TO_TICKS(50);

    if (!HasFreshInput(current_tick, timeout_ticks) || rc.pause_key != 0) return;

    OnRC();

    /*switch (RC_STATE(rc.s[0], rc.s[1])){
    case RC_STATE(MID, DOWN):
        input_source_ = INPUT_SOURCE::RC;
        break;

    case RC_STATE(DOWN, MID):
        input_source_ = INPUT_SOURCE::PC;
        break;

    default:
        break;
    }

    switch (input_source_){
    case INPUT_SOURCE::RC:
        OnRC();
        break;

    case INPUT_SOURCE::PC:
        OnPC();
        break;

    default:
        break;
    }*/
}


void RC::Init(UART* huart, USART_TypeDef* Instance, const uint32_t BaudRate, PROTOCOL protocol)
{
    const auto format = protocol == PROTOCOL::SBUS ? UART::FRAME_FORMAT::UART_8E2 : UART::FRAME_FORMAT::UART_8N1;
    huart->Init(Instance, BaudRate, format).DMARxInit(nullptr);
    protocol_ = protocol;
    valid_frame_received_ = false;
    m_uart = huart;
    queueHandler = &huart->UartQueueHandler;
}

bool RC::Shift_mode()
{
    if (rc.s[0] != pre_rc.s[0] || rc.s[1] != pre_rc.s[1])
    {
        return true;
    }
    return false;
}
void RC::Decode_NEW()
{
    // 0~1: 帧头(0xA9 0x53)
    // 2~18: 数据区
    // 19~20: CRC16
    constexpr size_t FRAME_LEN = 21;

    if (queueHandler == NULL || *queueHandler == NULL) return;

    if (xQueueReceive(*queueHandler, m_frame, 0) != pdTRUE) return;

    // 帧头校验
    if (m_frame[0] != 0xA9 || m_frame[1] != 0x53) return;

    // CRC16 校验
    if (!RC::verify_crc16_check_sum(m_frame, FRAME_LEN)) return;

    // ---------------- 通道数据 ----------------
    rc.ch[0] = (int16_t)(((m_frame[2] | ((uint16_t)m_frame[3] << 8)) & 0x07FF) - 1024);
    rc.ch[1] = (int16_t)((((m_frame[3] >> 3) | ((uint16_t)m_frame[4] << 5)) & 0x07FF) - 1024);
    rc.ch[2] = (int16_t)((((m_frame[4] >> 6) | ((uint16_t)m_frame[5] << 2) | ((uint16_t)m_frame[6] << 10)) & 0x07FF) - 1024);
    rc.ch[3] = (int16_t)((((m_frame[6] >> 1) | ((uint16_t)m_frame[7] << 7)) & 0x07FF) - 1024);

    // 死区处理
    if (rc.ch[0] <= 8 && rc.ch[0] >= -8) rc.ch[0] = 0;
    if (rc.ch[1] <= 8 && rc.ch[1] >= -8) rc.ch[1] = 0;
    if (rc.ch[2] <= 8 && rc.ch[2] >= -8) rc.ch[2] = 0;
    if (rc.ch[3] <= 8 && rc.ch[3] >= -8) rc.ch[3] = 0;

    // ---------------- 开关/功能/拨轮 ----------------
    pre_rc.s[0] = rc.s[0];
    pre_rc.s[1] = rc.s[1];

    rc.s[0] = (uint8_t)((m_frame[7] >> 4) & 0x03);   // C:0 N:1 S:2
    rc.s[1] = 0;                                     // 本协议没有第二档开关，默认置 0

    rc.pause_key = (uint8_t)((m_frame[7] >> 6) & 0x01);
    rc.custom_key_l = (uint8_t)((m_frame[7] >> 7) & 0x01);
    rc.custom_key_r = (uint8_t)((m_frame[8] >> 0) & 0x01);
    rc.go_up = (uint8_t)((m_frame[9] >> 4) & 0x01);

    const uint16_t wheel_raw = (uint16_t)((((uint16_t)m_frame[8] >> 1) | ((uint16_t)m_frame[9] << 7)) & 0x07FF);
    rc.wheel = (int16_t)wheel_raw - 1024;
    if (rc.wheel <= 8 && rc.wheel >= -8) rc.wheel = 0;

    // ---------------- 鼠标数据 ----------------
    pc.x = (int16_t)(m_frame[10] | ((uint16_t)m_frame[11] << 8));
    pc.y = (int16_t)(m_frame[12] | ((uint16_t)m_frame[13] << 8));
    pc.z = (int16_t)(m_frame[14] | ((uint16_t)m_frame[15] << 8));

    const uint8_t mb = m_frame[16];
    const uint8_t m_left = (uint8_t)((mb >> 0) & 0x03);
    const uint8_t m_right = (uint8_t)((mb >> 2) & 0x03);
    const uint8_t m_mid = (uint8_t)((mb >> 4) & 0x03);

    pc.press_l = (m_left == 1) ? 1 : 0;
    pc.press_r = (m_right == 1) ? 1 : 0;
    pc.press_m = (m_mid == 1) ? 1 : 0;

    // ---------------- 键盘数据 ----------------
    const uint16_t key = (uint16_t)(m_frame[17] | ((uint16_t)m_frame[18] << 8));

    // 键盘原始值
    //pc.key_l = (uint8_t)(key & 0xFF);
    //pc.key_h = (uint8_t)((key >> 8) & 0xFF);

    // 按键映射：按下=1，未按=0
    pc.W = (key >> 0) & 0x01;
    pc.S = (key >> 1) & 0x01;
    pc.A = (key >> 2) & 0x01;
    pc.D = (key >> 3) & 0x01;
    pc.SHIFT = (key >> 4) & 0x01;
    pc.CTRL = (key >> 5) & 0x01;
    pc.Q = (key >> 6) & 0x01;
    pc.E = (key >> 7) & 0x01;

    pc.R = (key >> 8) & 0x01;
    pc.F = (key >> 9) & 0x01;
    pc.G = (key >> 10) & 0x01;
    pc.Z = (key >> 11) & 0x01;
    pc.X = (key >> 12) & 0x01;
    pc.C = (key >> 13) & 0x01;
    pc.V = (key >> 14) & 0x01;
    pc.B = (key >> 15) & 0x01;
}

bool RC::NormalizeChannel(int16_t channel, float& normalized)
{
    normalized = 0.f;
    if (channel < -660 || channel > 660) return false;
    if (channel >= -8 && channel <= 8)
    {
        normalized = 0.f;
        return true;
    }
    normalized = static_cast<float>(channel) / 660.0f;
    return true;
}

bool RC::BuildChassisVelocity(const int16_t(&channels)[4], float max_axis_speed_mm_s,
    float max_angular_speed_rad_s, SWERVE_KINEMATICS::CHASSIS_VELOCITY& velocity)
{
    velocity = SWERVE_KINEMATICS::CHASSIS_VELOCITY{};

    if (!std::isfinite(max_axis_speed_mm_s) || max_axis_speed_mm_s <= 0.f ||
        !std::isfinite(max_angular_speed_rad_s) || max_angular_speed_rad_s <= 0.f)
    {
        return false;
    }

    float norm_x = 0.f, norm_y = 0.f, norm_wz = 0.f;
    if (!NormalizeChannel(channels[3], norm_x) ||
        !NormalizeChannel(channels[2], norm_y) ||
        !NormalizeChannel(channels[0], norm_wz))
    {
        return false;
    }
    velocity.vx = norm_x * max_axis_speed_mm_s;
    velocity.vy = -norm_y * max_axis_speed_mm_s;
    velocity.wz = -norm_wz * max_angular_speed_rad_s;
    return true;
}

bool RC::HasFreshInput(TickType_t current_tick, TickType_t timeout_ticks) const
{
    if (!valid_frame_received_) return false;

    const TickType_t elapsed_ticks = current_tick - last_valid_rx_tick_;

    return elapsed_ticks <= timeout_ticks;
}
