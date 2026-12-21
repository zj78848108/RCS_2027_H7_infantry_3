#pragma once
#include "usart.h"
#include "FreeRTOS.h"
#include "swerve_kinematics.h"
#include <cmath>
#include <cinttypes>

#define RC_STATE(s0, s1) (((s0) << 2) | (s1))

extern int CNT_1;

enum POSITION : uint8_t
{
    UP = 1,
    DOWN = 2,
    MID = 3
};

class RC
{
public:
    enum class PROTOCOL { DBUS, SBUS };

    int gear;
    bool top_mode = true;
    bool fix = false;
    uint8_t r_last = 0;
    uint8_t r_toggle = 0;
    uint8_t f_last = 0;
    uint8_t f_toggle = 0;
    uint8_t x_last = 0;
    uint8_t x_toggle = 0;
    uint8_t v_last = 0;
    uint8_t v_toggle = 0;
    uint8_t g_last = 0;
    uint8_t g_toggle = 0;
    uint8_t key_l_toggle = 0;
	uint8_t key_l_last = 0;
    uint8_t key_r_toggle = 0;
    uint8_t key_r_last = 0;
    struct
    {
        int16_t ch[4];
        uint8_t s[2];          // 原来是 s[1]，这里改成 s[2]

        uint8_t gear_sw;
        uint8_t pause_key;
        uint8_t custom_key_l;
        uint8_t custom_key_r;
        uint8_t go_up;
        int16_t wheel;
    } rc, pre_rc;

    uint16_t sbus_channels[16]{}; // 最近一帧有效的 SBUS 原始通道，CH1 从下标 0 开始

    struct PC
    {
        int16_t x, y, z;
        uint8_t press_l, press_r, press_m;

        uint8_t key_h, key_l;

        // 按协议逐键映射，按下=1，未按=0
        uint8_t W, S, A, D;
        uint8_t SHIFT, CTRL, Q, E;
        uint8_t R, F, G, Z, X, C, V, B;

        const float spdratio = 1.f;
    } pc;

    uint8_t* GetDMARx(void) { return m_frame; }

    bool judement_start = false;
    void Decode();
    void Decode_NEW();
    void OnRC();
    void OnPC();
    void Update();
    void Init(UART* huart, USART_TypeDef* Instance, uint32_t BaudRate, PROTOCOL protocol = PROTOCOL::DBUS);
    bool Shift_mode();
    static constexpr bool IsAutoAimGear(uint8_t s0, uint8_t s1)
    {
        return s1 == UP && (s0 == UP || s0 == DOWN);
    }
    static constexpr bool IsAutoShootGear(uint8_t s0, uint8_t s1)
    {
        return s0 == UP && s1 == UP;
    }
    static bool NormalizeChannel(int16_t channel, float& normalized);
    static bool BuildChassisVelocity(const int16_t(&channels)[4], float max_axis_speed_mm_s, 
        float max_angular_speed_rad_s, SWERVE_KINEMATICS::CHASSIS_VELOCITY& velocity);
    bool HasFreshInput(TickType_t current_tick, TickType_t timeout_ticks) const;

private:
    static constexpr uint16_t crc16_init = 0xFFFF;

    static uint16_t get_crc16_check_sum(uint8_t* p_msg, uint16_t len, uint16_t crc16)
    {
        static const uint16_t crc16_tab[256] =
        {
            0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
            0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
            0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
            0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
            0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
            0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
            0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
            0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
            0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
            0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
            0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
            0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
            0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
            0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
            0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
            0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
            0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
            0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
            0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
            0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
            0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
            0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
            0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
            0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
            0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
            0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
            0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
            0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
            0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
            0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
            0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
            0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78
        };

        if (p_msg == NULL) return 0xFFFF;

        while (len--)
        {
            uint8_t data = *p_msg++;
            crc16 = ((uint16_t)crc16 >> 8) ^ crc16_tab[((uint16_t)crc16 ^ (uint16_t)data) & 0x00FF];
        }

        return crc16;
    }

    static bool verify_crc16_check_sum(uint8_t* p_msg, uint16_t len)
    {
        if ((p_msg == NULL) || (len <= 2)) return false;

        uint16_t w_expected = get_crc16_check_sum(p_msg, len - 2, crc16_init);

        return ((w_expected & 0xFF) == p_msg[len - 2]) &&
            (((w_expected >> 8) & 0xFF) == p_msg[len - 1]);
    }

private:
    void DecodeSbus(uint32_t received_size, TickType_t received_tick);
    PROTOCOL protocol_ = PROTOCOL::DBUS;
    QueueHandle_t* queueHandler = NULL;
    BaseType_t pd_Rx, pd_Tx;
    UART* m_uart = nullptr;
    uint8_t m_frame[UART_MAX_LEN]{};
    TickType_t last_valid_rx_tick_ = 0;
    bool valid_frame_received_ = false;
    enum class INPUT_SOURCE{DISABLED, RC, PC };
    INPUT_SOURCE input_source_ = INPUT_SOURCE::DISABLED;
};

extern RC rc;

static_assert(RC::IsAutoAimGear(1, 1), "UP+UP must enable auto aim");
static_assert(RC::IsAutoAimGear(2, 1), "DOWN+UP must enable auto aim");
static_assert(RC::IsAutoShootGear(1, 1), "UP+UP must enable auto shoot");
static_assert(!RC::IsAutoShootGear(2, 1), "DOWN+UP must not enable auto shoot");
