// 双板协议 + F405 接收状态机纯逻辑测试（不依赖 HAL/RTOS）。
#include "../STM32F405/board_comm_core.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace
{
void Check(bool condition, const char* expression, int line)
{
    if (!condition)
    {
        std::ostringstream error;
        error << "line " << line << ": " << expression;
        throw std::runtime_error(error.str());
    }
}
#define CHECK(expression) Check((expression), #expression, __LINE__)

void Near(float actual, float expected, float tolerance = 0.02f)
{
    if (!std::isfinite(actual) || std::fabs(actual - expected) > tolerance)
    {
        std::ostringstream error;
        error << "expected " << expected << " +/- " << tolerance << ", got " << actual;
        throw std::runtime_error(error.str());
    }
}

uint8_t MotionFlags(uint8_t mode, bool enable, bool estop = false, bool rc_online = true, bool interlock = true)
{
    uint8_t flags = mode;
    if (enable) flags |= BOARD_MOTION_FLAG_ENABLE;
    if (estop) flags |= BOARD_MOTION_FLAG_ESTOP;
    if (rc_online) flags |= BOARD_MOTION_FLAG_RC_ONLINE;
    if (interlock) flags |= BOARD_MOTION_FLAG_INTERLOCK;
    return flags;
}

void SendMotionRaw(BoardCommCore &core, uint32_t tick, uint8_t sequence, uint8_t mode_flags,
                   int16_t vx = 0, int16_t vy = 0, int16_t wz_mrad = 0)
{
    BoardMotionRaw_t raw{};
    raw.vx_mm_s = vx;
    raw.vy_mm_s = vy;
    raw.wz_mrad_s = wz_mrad;
    raw.mode_flags = mode_flags;
    raw.sequence = sequence;
    uint8_t data[BOARD_CAN_FRAME_BYTES]{};
    BoardProto_EncodeMotion(&raw, data);
    core.OnFrame(BOARD_CAN_ID_CHASSIS_MOTION, data, BOARD_CAN_FRAME_BYTES, true, tick);
}

void SendGimbalRaw(BoardCommCore &core, uint32_t tick, uint8_t sequence, int16_t offset_cdeg,
                   uint8_t flags = BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_IMU_VALID,
                   int16_t rel_mrad = 0, int16_t imu_mrad = 0)
{
    BoardGimbalRaw_t raw{};
    raw.yaw_offset_cdeg = offset_cdeg;
    raw.yaw_rel_mrad_s = rel_mrad;
    raw.yaw_imu_mrad_s = imu_mrad;
    raw.gimbal_flags = flags;
    raw.sequence = sequence;
    uint8_t data[BOARD_CAN_FRAME_BYTES]{};
    BoardProto_EncodeGimbal(&raw, data);
    core.OnFrame(BOARD_CAN_ID_GIMBAL_STATE, data, BOARD_CAN_FRAME_BYTES, true, tick);
}

void SendRawRc(BoardCommCore &core, uint32_t tick, int16_t ch0, int16_t ch1, int16_t ch2, int16_t ch3)
{
    BoardRcRaw_t raw{};
    raw.ch[0] = ch0;
    raw.ch[1] = ch1;
    raw.ch[2] = ch2;
    raw.ch[3] = ch3;
    uint8_t data[BOARD_CAN_FRAME_BYTES]{};
    BoardProto_EncodeRcRaw(&raw, data);
    core.OnFrame(BOARD_CAN_ID_RC_RAW, data, BOARD_CAN_FRAME_BYTES, true, tick);
}

void SendSafeFrames(BoardCommCore &core, uint32_t start_tick, uint8_t &sequence, uint8_t count = BOARD_REARM_SAFE_FRAMES)
{
    for (uint8_t i = 0; i < count; ++i)
    {
        SendMotionRaw(core, start_tick + 5U * i, sequence++, MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, false));
    }
}

void SendPaired(BoardCommCore &core, uint32_t tick, uint8_t sequence, uint8_t mode,
                int16_t vx = 0, int16_t vy = 0, int16_t wz_mrad = 0, int16_t offset_cdeg = 0,
                uint8_t gimbal_flags = BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_IMU_VALID,
                bool enable = true, bool rc_online = true, bool interlock = true, bool estop = false)
{
    SendMotionRaw(core, tick, sequence, MotionFlags(mode, enable, estop, rc_online, interlock), vx, vy, wz_mrad);
    SendGimbalRaw(core, tick + 1U, sequence, offset_cdeg, gimbal_flags);
    core.Update(tick + 1U);
}

struct ArmedFixture
{
    BoardCommCore core;
    uint32_t now = 1000U;
    uint8_t seq = 0U;

    ArmedFixture()
    {
        core.Reset(now);
        SendSafeFrames(core, now, seq);
        now += 10U;
        core.Update(now);
        CHECK(core.IsArmed());
        CHECK(!core.IsLatched());
        CHECK(core.Output().torque_inhibited);
    }
};

void TestMotionGoldenVectorMatchesAgreedProtocol()
{
    BoardMotionRaw_t raw{};
    raw.vx_mm_s = 1000;
    raw.vy_mm_s = -500;
    raw.wz_mrad_s = 2000;
    raw.mode_flags = MotionFlags(BOARD_CHASSIS_MODE_ROTATE, true); /* 0x69 */
    raw.sequence = 10;
    uint8_t data[8]{};
    BoardProto_EncodeMotion(&raw, data);
    const uint8_t expected[8] = {0x03, 0xE8, 0xFE, 0x0C, 0x07, 0xD0, 0x69, 0x0A};
    CHECK(std::memcmp(data, expected, 8) == 0);

    BoardMotionRaw_t decoded{};
    CHECK(BoardProto_DecodeMotion(data, 8, &decoded));
    CHECK(decoded.vx_mm_s == 1000 && decoded.vy_mm_s == -500 && decoded.wz_mrad_s == 2000);
    CHECK(decoded.mode_flags == 0x69 && decoded.sequence == 10);
}

void TestProtocolRoundTripsAndLengthChecks()
{
    BoardGimbalRaw_t gimbal{};
    gimbal.yaw_offset_cdeg = -9000;
    gimbal.yaw_rel_mrad_s = -1234;
    gimbal.yaw_imu_mrad_s = 4567;
    gimbal.gimbal_flags = BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_AUTO_AIM;
    gimbal.sequence = 250;
    uint8_t buffer[8]{};
    BoardProto_EncodeGimbal(&gimbal, buffer);
    BoardGimbalRaw_t decoded_gimbal{};
    CHECK(BoardProto_DecodeGimbal(buffer, 8, &decoded_gimbal));
    CHECK(decoded_gimbal.yaw_offset_cdeg == -9000 && decoded_gimbal.yaw_rel_mrad_s == -1234 &&
          decoded_gimbal.yaw_imu_mrad_s == 4567 && decoded_gimbal.gimbal_flags == gimbal.gimbal_flags &&
          decoded_gimbal.sequence == 250);

    BoardStatusRaw_t status{};
    status.chassis_mode = BOARD_CHASSIS_MODE_FOLLOW;
    status.status_flags = BOARD_STATUS_FLAG_INITIALIZED | BOARD_STATUS_FLAG_ENABLED | BOARD_STATUS_FLAG_MOTORS_OK;
    status.motor_online_mask = 0xFF;
    status.motor_overtemp_mask = 0x00;
    status.fault_code = BOARD_FAULT_NONE;
    status.last_cmd_seq = 77;
    status.protocol_version = BOARD_PROTOCOL_VERSION;
    status.sequence = 5;
    BoardProto_EncodeStatus(&status, buffer);
    BoardStatusRaw_t decoded_status{};
    CHECK(BoardProto_DecodeStatus(buffer, 8, &decoded_status));
    CHECK(decoded_status.chassis_mode == status.chassis_mode && decoded_status.status_flags == status.status_flags &&
          decoded_status.motor_online_mask == 0xFF && decoded_status.last_cmd_seq == 77 &&
          decoded_status.protocol_version == BOARD_PROTOCOL_VERSION && decoded_status.sequence == 5);

    BoardPowerRaw_t power{};
    power.power_limit = 0x1234;
    power.buffer_energy = 0xABCD;
    power.chassis_power = 0x00FF;
    power.flags = BOARD_POWER_FLAG_VALID | BOARD_POWER_FLAG_SUPPLY_OK;
    power.sequence = 9;
    BoardProto_EncodePower(&power, buffer);
    BoardPowerRaw_t decoded_power{};
    CHECK(BoardProto_DecodePower(buffer, 8, &decoded_power));
    CHECK(decoded_power.power_limit == 0x1234 && decoded_power.buffer_energy == 0xABCD &&
          decoded_power.chassis_power == 0x00FF && decoded_power.flags == power.flags && decoded_power.sequence == 9);

    BoardDetailRaw_t detail{};
    detail.chassis_power_dw = 1234;
    detail.cap_voltage_cv = 2456;
    detail.actual_wz_mrad_s = -1500;
    detail.max_temp_c = 45;
    detail.valid_mask = BOARD_DETAIL_VALID_POWER | BOARD_DETAIL_VALID_ACTUAL_WZ | BOARD_DETAIL_VALID_MAX_TEMP;
    BoardProto_EncodeDetail(&detail, buffer);
    BoardDetailRaw_t decoded_detail{};
    CHECK(BoardProto_DecodeDetail(buffer, 8, &decoded_detail));
    CHECK(decoded_detail.chassis_power_dw == 1234 && decoded_detail.cap_voltage_cv == 2456 &&
          decoded_detail.actual_wz_mrad_s == -1500 && decoded_detail.max_temp_c == 45 &&
          decoded_detail.valid_mask == detail.valid_mask);

    BoardMotionRaw_t motion{};
    CHECK(!BoardProto_DecodeMotion(buffer, 7, &motion));
    CHECK(!BoardProto_DecodeMotion(nullptr, 8, &motion));
    CHECK(!BoardProto_DecodeStatus(buffer, 7, &decoded_status));
    CHECK(!BoardProto_DecodeGimbal(buffer, 9, &decoded_gimbal));

    BoardRcRaw_t raw_rc{};
    raw_rc.ch[0] = 660;
    raw_rc.ch[1] = -660;
    raw_rc.ch[2] = 1;
    raw_rc.ch[3] = -1;
    BoardProto_EncodeRcRaw(&raw_rc, buffer);
    const uint8_t expected_rc_raw[8] = {0x02, 0x94, 0xFD, 0x6C, 0x00, 0x01, 0xFF, 0xFF};
    CHECK(std::memcmp(buffer, expected_rc_raw, 8) == 0);
    BoardRcRaw_t decoded_rc_raw{};
    CHECK(BoardProto_DecodeRcRaw(buffer, 8, &decoded_rc_raw));
    CHECK(decoded_rc_raw.ch[0] == 660 && decoded_rc_raw.ch[1] == -660 &&
          decoded_rc_raw.ch[2] == 1 && decoded_rc_raw.ch[3] == -1);
    CHECK(!BoardProto_DecodeRcRaw(buffer, 7, &decoded_rc_raw));

    CHECK(BoardProto_IsValidMotionFlags(MotionFlags(BOARD_CHASSIS_MODE_FOLLOW, true)));
    CHECK(BoardProto_IsValidMotionFlags(MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, false, true)));
    CHECK(!BoardProto_IsValidMotionFlags(MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, true)));
    CHECK(!BoardProto_IsValidMotionFlags((uint8_t)(BOARD_CHASSIS_MODE_FOLLOW | 0x80U)));
    CHECK(!BoardProto_IsValidMotionFlags(MotionFlags(5U, true)));
    CHECK(BoardProto_IsValidGimbalFlags(BOARD_GIMBAL_FLAG_YAW_VALID));
    CHECK(!BoardProto_IsValidGimbalFlags(BOARD_GIMBAL_FLAG_YAW_VALID | 0x08U));
}

void TestStartsLatchedUntilSafeFramesDisarm()
{
    BoardCommCore core;
    core.Reset(500U);
    CHECK(core.Output().torque_inhibited);
    CHECK(!core.IsArmed());

    uint8_t seq = 1U;
    SendPaired(core, 1000U, seq++, BOARD_CHASSIS_MODE_FOLLOW, 1000, 0, 0);
    CHECK(core.Output().torque_inhibited);
    CHECK(!core.IsArmed());

    /* 两个安全帧还不够，第三个才解锁。 */
    SendMotionRaw(core, 1010U, seq++, MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, false));
    SendMotionRaw(core, 1015U, seq++, MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, false));
    CHECK(!core.IsArmed());
    SendMotionRaw(core, 1020U, seq++, MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, false));
    CHECK(core.IsArmed());
    CHECK(!core.IsLatched());

    SendPaired(core, 1025U, seq++, BOARD_CHASSIS_MODE_FOLLOW, 1000, 0, 0);
    CHECK(!core.Output().torque_inhibited);
    Near(core.Output().vx_mm_s, 1000.f);
}

void TestFirstEnabledCommandThenSafeFramesUnlock()
{
    BoardCommCore core;
    core.Reset(100U);
    SendPaired(core, 1000U, 7U, BOARD_CHASSIS_MODE_NO_FOLLOW, 500, 0, 0);
    CHECK(core.Output().torque_inhibited);
    CHECK(!core.IsArmed());
    uint8_t seq = 8U;
    SendSafeFrames(core, 1010U, seq);
    CHECK(core.IsArmed());
    SendPaired(core, 1030U, seq++, BOARD_CHASSIS_MODE_NO_FOLLOW, 500, 0, 0);
    CHECK(!core.Output().torque_inhibited);
    Near(core.Output().vx_mm_s, 500.f);
}

void TestPairingNeedsSameSequenceAndArrivalOrderTolerance()
{
    ArmedFixture f;
    /* 新运动帧 + 旧云台帧：不更新指令，保持上一帧状态（这里尚无上一帧）。 */
    SendMotionRaw(f.core, 1100U, 20U, MotionFlags(BOARD_CHASSIS_MODE_NO_FOLLOW, true), 800, 0, 0);
    SendGimbalRaw(f.core, 1101U, 19U, 0);
    f.core.Update(1101U);
    CHECK(f.core.Output().torque_inhibited);
    CHECK(f.core.LastCommittedSeq() == 0U);

    /* 下一周期正确序号的云台帧到达，与已缓存的运动帧配对成功。 */
    SendGimbalRaw(f.core, 1105U, 20U, 0);
    f.core.Update(1105U);
    CHECK(!f.core.Output().torque_inhibited);
    CHECK(f.core.LastCommittedSeq() == 20U);
    Near(f.core.Output().vx_mm_s, 800.f);
    CHECK(f.core.AcceptedPairs() == 1U);
}

void TestPairingRejectsSkewBeyondLimit()
{
    ArmedFixture f;
    SendMotionRaw(f.core, 1100U, 30U, MotionFlags(BOARD_CHASSIS_MODE_NO_FOLLOW, true), 700, 0, 0);
    SendGimbalRaw(f.core, 1100U + BOARD_PAIR_MAX_SKEW_MS + 1U, 30U, 0);
    f.core.Update(1116U);
    CHECK(f.core.Output().torque_inhibited);
    CHECK(f.core.LastCommittedSeq() == 0U);

    /* 边界 15 ms 仍可配对。 */
    SendMotionRaw(f.core, 1200U, 31U, MotionFlags(BOARD_CHASSIS_MODE_NO_FOLLOW, true), 600, 0, 0);
    SendGimbalRaw(f.core, 1200U + BOARD_PAIR_MAX_SKEW_MS, 31U, 0);
    f.core.Update(1215U);
    CHECK(!f.core.Output().torque_inhibited);
    CHECK(f.core.LastCommittedSeq() == 31U);
}

void TestInvalidFramesAreRejectedAndDoNotRefreshLiveness()
{
    BoardCommCore core;
    core.Reset(0U);
    uint8_t seq = 1U;
    SendSafeFrames(core, 1000U, seq);
    core.Update(1010U);
    CHECK(core.IsArmed());

    const uint8_t motion[8] = {0x03, 0xE8, 0, 0, 0, 0, (uint8_t)MotionFlags(BOARD_CHASSIS_MODE_FOLLOW, true), 50};
    const uint32_t rejected_before = core.RejectedFrames();
    core.OnFrame(BOARD_CAN_ID_CHASSIS_MOTION, motion, 7, true, 1100U);            /* 长度错 */
    core.OnFrame(BOARD_CAN_ID_CHASSIS_MOTION, motion, 8, false, 1100U);          /* FD/非经典帧 */
    uint8_t bad_flags[8];
    std::memcpy(bad_flags, motion, 8);
    bad_flags[6] = MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, true);             /* ZERO_FORCE+ENABLE */
    core.OnFrame(BOARD_CAN_ID_CHASSIS_MOTION, bad_flags, 8, true, 1100U);
    bad_flags[6] = MotionFlags(5U, true);                                         /* 非法模式 */
    core.OnFrame(BOARD_CAN_ID_CHASSIS_MOTION, bad_flags, 8, true, 1100U);
    bad_flags[6] = (uint8_t)(MotionFlags(BOARD_CHASSIS_MODE_FOLLOW, true) | 0x80U); /* 保留位 */
    core.OnFrame(BOARD_CAN_ID_CHASSIS_MOTION, bad_flags, 8, true, 1100U);

    uint8_t gimbal[8]{};
    BoardGimbalRaw_t raw{};
    raw.yaw_offset_cdeg = 19000; /* 超范围 */
    raw.gimbal_flags = BOARD_GIMBAL_FLAG_YAW_VALID;
    raw.sequence = 60;
    BoardProto_EncodeGimbal(&raw, gimbal);
    core.OnFrame(BOARD_CAN_ID_GIMBAL_STATE, gimbal, 8, true, 1100U);
    raw.yaw_offset_cdeg = 0;
    raw.gimbal_flags = BOARD_GIMBAL_FLAG_YAW_VALID | 0x08U; /* 保留位 */
    BoardProto_EncodeGimbal(&raw, gimbal);
    core.OnFrame(BOARD_CAN_ID_GIMBAL_STATE, gimbal, 8, true, 1100U);
    CHECK(core.RejectedFrames() == rejected_before + 7U);

    /* 这些非法帧都没有刷新 last_motion_rx；到 1050 后仍按原始有效帧计时锁存。 */
    core.Update(1061U);
    CHECK(core.IsLatched());
    CHECK(core.FaultCode() == BOARD_FAULT_LINK_TIMEOUT);
}

void TestTimeoutBoundariesBrakeThenLatch()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 40U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 500, 0);
    CHECK(!f.core.Output().torque_inhibited);
    CHECK(!f.core.Output().zero_drive);

    /* 配对在第二帧到达时（2001 ms）完成，因此时间边界以 2001 起算。 */
    f.core.Update(2021U); /* 恰好 20 ms：仍正常 */
    CHECK(!f.core.Output().torque_inhibited);
    CHECK(!f.core.Output().zero_drive);
    Near(f.core.Output().vx_mm_s, 1000.f);
    Near(f.core.Output().vy_mm_s, 500.f);

    f.core.Update(2022U); /* >20 ms 且 <=50 ms：驱动目标 0，但仍有刹车力矩 */
    CHECK(!f.core.Output().torque_inhibited);
    CHECK(f.core.Output().zero_drive);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_ZERO_FORCE);
    Near(f.core.Output().vx_mm_s, 0.f);
    CHECK(!f.core.IsLatched());

    f.core.Update(2051U); /* 恰好 50 ms：尚未锁存，仍处停车窗口 */
    CHECK(!f.core.Output().torque_inhibited);
    CHECK(f.core.Output().zero_drive);
    CHECK(!f.core.IsLatched());

    f.core.Update(2052U); /* >50 ms：强制零输出 + 锁存 */
    CHECK(f.core.Output().torque_inhibited);
    CHECK(f.core.Output().zero_drive);
    CHECK(f.core.IsLatched());
    CHECK(f.core.FaultCode() == BOARD_FAULT_LINK_TIMEOUT);

    /* 连续使能帧恢复也不能自动复活。 */
    SendPaired(f.core, 2060U, 41U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0);
    CHECK(f.core.Output().torque_inhibited);
    CHECK(f.core.IsLatched());
    CHECK(!f.core.IsArmed());
}

void TestRecoveryNeedsThreeSafeFramesThenNewEnabledPair()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 50U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0);
    f.core.Update(2052U);
    CHECK(f.core.IsLatched());

    uint8_t seq = 51U;
    SendMotionRaw(f.core, 2100U, seq++, MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, false));
    SendMotionRaw(f.core, 2105U, seq++, MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, false));
    CHECK(f.core.IsLatched());
    f.core.Update(2105U);
    CHECK(f.core.Output().torque_inhibited);
    SendMotionRaw(f.core, 2110U, seq++, MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, false));
    CHECK(!f.core.IsLatched());
    CHECK(f.core.IsArmed());
    CHECK(f.core.FaultCode() == BOARD_FAULT_NONE);
    f.core.Update(2111U);
    CHECK(f.core.Output().torque_inhibited); /* 还没收到新的使能配对帧 */

    SendPaired(f.core, 2120U, seq++, BOARD_CHASSIS_MODE_FOLLOW, 400, 0, 0);
    CHECK(!f.core.Output().torque_inhibited);
    Near(f.core.Output().vx_mm_s, 400.f);
}

void TestEstopActsImmediatelyWithoutPairingAndLatches()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 60U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0);
    CHECK(!f.core.Output().torque_inhibited);

    /* 仅一帧 0x312 急停，序号故意与上一组不同、没有 0x313 配对，也必须立即锁存。 */
    SendMotionRaw(f.core, 2010U, 61U, MotionFlags(BOARD_CHASSIS_MODE_NO_FOLLOW, true, true), 1000, 0, 0);
    CHECK(f.core.IsLatched());
    CHECK(f.core.FaultCode() == BOARD_FAULT_ESTOP);
    f.core.Update(2010U);
    CHECK(f.core.Output().torque_inhibited);

    /* 急停位持续的帧不算安全帧。 */
    for (uint8_t i = 0; i < 5U; ++i)
    {
        SendMotionRaw(f.core, 2020U + 5U * i, static_cast<uint8_t>(62U + i),
                      MotionFlags(BOARD_CHASSIS_MODE_ZERO_FORCE, false, true));
    }
    CHECK(f.core.IsLatched());
    CHECK(!f.core.IsArmed());

    uint8_t seq = 70U;
    SendSafeFrames(f.core, 2040U, seq);
    CHECK(!f.core.IsLatched());
    CHECK(f.core.IsArmed());
    CHECK(f.core.FaultCode() == BOARD_FAULT_NONE);
}

void TestDisabledZeroForceCommandInhibitsTorque()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 80U, BOARD_CHASSIS_MODE_ZERO_FORCE, 0, 0, 0,
               0, BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_IMU_VALID, false);
    CHECK(f.core.Output().torque_inhibited);
    CHECK(f.core.Output().zero_drive);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_ZERO_FORCE);
    CHECK(!f.core.IsLatched());
    /* 暂停期间安全帧继续累计，使能帧会重新把计数清零。 */
    SendPaired(f.core, 2010U, 81U, BOARD_CHASSIS_MODE_NO_FOLLOW, 300, 0, 0);
    CHECK(!f.core.Output().torque_inhibited);
    Near(f.core.Output().vx_mm_s, 300.f);
}

void TestMissingTelemetrySafetyBitsInhibitWithoutLatch()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 90U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0, 0,
               BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_IMU_VALID, true, false, true);
    CHECK(f.core.Output().torque_inhibited);
    CHECK(!f.core.IsLatched());
    SendPaired(f.core, 2010U, 91U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0, 0,
               BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_IMU_VALID, true, true, false);
    CHECK(f.core.Output().torque_inhibited);
    CHECK(!f.core.IsLatched());
    SendPaired(f.core, 2020U, 92U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0, 0,
               BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_IMU_VALID, true, true, true);
    CHECK(!f.core.Output().torque_inhibited);
}

void TestDisabledNonZeroRequestIsObservableButNotApplied()
{
    /* H7 台架模式：反馈未就绪时仍下发摇杆请求值，但 ENABLE=0；F405 可读出请求，不得输出力矩。 */
    ArmedFixture f;
    SendPaired(f.core, 2000U, 95U, BOARD_CHASSIS_MODE_FOLLOW, 500, -300, 2500, 4500,
               BOARD_GIMBAL_FLAG_IMU_VALID /* 无 YAW_VALID */, false, true, true);
    CHECK(f.core.Output().torque_inhibited);
    CHECK(f.core.Output().zero_drive);
    Near(f.core.Output().vx_mm_s, 0.f);
    Near(f.core.Output().wz_rad_s, 0.f);
    CHECK(!f.core.IsLatched());

    const BoardMotionRaw_t &raw_motion = f.core.LastMotion();
    const BoardGimbalRaw_t &raw_gimbal = f.core.LastGimbal();
    CHECK(raw_motion.vx_mm_s == 500 && raw_motion.vy_mm_s == -300 && raw_motion.wz_mrad_s == 2500);
    CHECK(raw_motion.mode_flags == (BOARD_CHASSIS_MODE_FOLLOW | BOARD_MOTION_FLAG_RC_ONLINE | BOARD_MOTION_FLAG_INTERLOCK));
    CHECK(raw_motion.sequence == 95U && f.core.LastCommittedSeq() == 95U);
    CHECK(raw_gimbal.yaw_offset_cdeg == 4500);
    CHECK((raw_gimbal.gimbal_flags & BOARD_GIMBAL_FLAG_YAW_VALID) == 0U);
}

void TestGimbalFrameTransformMatchesAgreedTable()
{
    ArmedFixture f;
    /* 云台相对底盘 90°（左转），云台系向前 1000 -> 底盘系向左 1000。 */
    SendPaired(f.core, 2000U, 100U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0, 9000);
    Near(f.core.Output().vx_mm_s, 0.f);
    Near(f.core.Output().vy_mm_s, 1000.f);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_NO_FOLLOW);

    SendPaired(f.core, 2010U, 101U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0, 4500);
    Near(f.core.Output().vx_mm_s, 707.1068f);
    Near(f.core.Output().vy_mm_s, 707.1068f);

    SendPaired(f.core, 2020U, 102U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0, 9000 - 18000);
    Near(f.core.Output().vx_mm_s, 0.f);
    Near(f.core.Output().vy_mm_s, -1000.f);

    SendPaired(f.core, 2030U, 103U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 0, 0, 18000);
    Near(f.core.Output().vx_mm_s, -1000.f);
    Near(f.core.Output().vy_mm_s, 0.f);

    /* 云台系带横向速度的旋转：R(90°)*(1000,1000)=(-1000,1000)。 */
    SendPaired(f.core, 2040U, 104U, BOARD_CHASSIS_MODE_NO_FOLLOW, 1000, 1000, 0, 9000);
    Near(f.core.Output().vx_mm_s, -1000.f);
    Near(f.core.Output().vy_mm_s, 1000.f);
}

void TestRotateModeUsesCommandAngularVelocityIncludingClamp()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 110U, BOARD_CHASSIS_MODE_ROTATE, 0, 0, 6000, 0);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_ROTATE);
    Near(f.core.Output().wz_rad_s, 6.0f);
    SendPaired(f.core, 2010U, 111U, BOARD_CHASSIS_MODE_ROTATE, 0, 0, 30000, 0);
    Near(f.core.Output().wz_rad_s, BOARD_CHASSIS_MAX_ANGULAR_RAD_S);
    SendPaired(f.core, 2020U, 112U, BOARD_CHASSIS_MODE_NO_FOLLOW, 0, 0, -1500, 0);
    Near(f.core.Output().wz_rad_s, -1.5f);
}

void TestLinearVelocityClampedByMagnitudeNotPerAxis()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 120U, BOARD_CHASSIS_MODE_NO_FOLLOW, 32767, 0, 0, 0);
    Near(f.core.Output().vx_mm_s, BOARD_CHASSIS_MAX_LINEAR_MM_S);
    Near(f.core.Output().vy_mm_s, 0.f);
    SendPaired(f.core, 2010U, 121U, BOARD_CHASSIS_MODE_NO_FOLLOW, 30000, 30000, 0, 0);
    Near(std::sqrt(f.core.Output().vx_mm_s * f.core.Output().vx_mm_s +
                   f.core.Output().vy_mm_s * f.core.Output().vy_mm_s), BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.05f);
    Near(f.core.Output().vx_mm_s, f.core.Output().vy_mm_s);
}

void TestFollowModeIsPureProportionalWithClampAndSign()
{
    ArmedFixture f;
    f.core.follow.kp = 4.0f;
    f.core.follow.ki = 0.0f;
    f.core.follow.kd = 0.0f;
    f.core.follow.deadband_rad = 0.008726646f;
    f.core.follow.max_output_rad_s = 5.0f;

    SendPaired(f.core, 2000U, 130U, BOARD_CHASSIS_MODE_FOLLOW, 0, 0, 9000 /* 应被忽略 */, 3000 /* 30 deg */);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_FOLLOW);
    Near(f.core.Output().wz_rad_s, 4.0f * 30.0f * 3.14159265358979323846f / 180.0f, 0.01f);
    Near(f.core.Output().vx_mm_s, 0.f);

    SendPaired(f.core, 2010U, 131U, BOARD_CHASSIS_MODE_FOLLOW, 0, 0, 0, -3000);
    Near(f.core.Output().wz_rad_s, -2.094395f, 0.01f);

    SendPaired(f.core, 2020U, 132U, BOARD_CHASSIS_MODE_FOLLOW, 0, 0, 0, 12000 /* 120 deg */);
    Near(f.core.Output().wz_rad_s, 5.0f, 0.001f);

    SendPaired(f.core, 2030U, 133U, BOARD_CHASSIS_MODE_FOLLOW, 0, 0, 0, 40 /* 0.4 deg，死区内 */);
    Near(f.core.Output().wz_rad_s, 0.f);

    SendPaired(f.core, 2040U, 134U, BOARD_CHASSIS_MODE_FOLLOW, 0, 0, 0, -17900 /* 走短路径 */);
    Near(f.core.Output().wz_rad_s, -5.0f, 0.001f);
}

void TestFollowModeUsesDtForIntegralAndResetsOnModeSwitch()
{
    ArmedFixture f;
    f.core.follow.kp = 0.0f;
    f.core.follow.ki = 2.0f;
    f.core.follow.kd = 0.0f;
    f.core.follow.deadband_rad = 0.0f;
    f.core.follow.integral_limit_rad_s = 0.1f;
    f.core.follow.max_output_rad_s = 5.0f;

    SendPaired(f.core, 2000U, 140U, BOARD_CHASSIS_MODE_FOLLOW, 0, 0, 0, 1000 /* ~0.1745 rad */);
    const float error = 1000.0f * 0.01f * 3.14159265358979323846f / 180.0f;
    f.core.Update(2002U); /* 距发送内首拍 2001 过去 1 ms -> 积分增量 ki*e*dt ≈ 0.000349 */
    Near(f.core.Output().wz_rad_s, 2.0f * error * 0.001f, 0.0002f);
    f.core.Update(2012U); /* 距上次 10 ms -> 累计 0.000349 + 0.00349 = 0.00384 */
    Near(f.core.Output().wz_rad_s, 2.0f * error * 0.011f, 0.0005f);

    /* 切到 NO_FOLLOW 再切回 FOLLOW，积分必须清零。 */
    SendPaired(f.core, 2015U, 141U, BOARD_CHASSIS_MODE_NO_FOLLOW, 0, 0, 0, 1000);
    CHECK(!f.core.Output().torque_inhibited);
    SendPaired(f.core, 2020U, 142U, BOARD_CHASSIS_MODE_FOLLOW, 0, 0, 0, 1000);
    Near(f.core.Output().wz_rad_s, 0.f, 0.0001f); /* dt=0 首拍，无积分贡献 */
    f.core.Update(2022U); /* SendPaired(2020) 内部首拍为 2021，再等 1 ms */
    Near(f.core.Output().wz_rad_s, 2.0f * error * 0.001f, 0.0002f);
}

void TestFollowModeFeedforwardDeadbandClampAndImuGate()
{
    ArmedFixture f;
    f.core.follow.kp = 4.0f;
    f.core.follow.ki = 0.0f;
    f.core.follow.kd = 0.0f;
    f.core.follow.kff = 0.7f;
    f.core.follow.ff_deadband_rad_s = 0.05f;
    f.core.follow.ff_max_rad_s = 2.0f;
    f.core.follow.deadband_rad = 0.02617994f;
    f.core.follow.max_output_rad_s = 3.5f;

    const uint8_t valid_flags = BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_IMU_VALID;
    /* 1. 角度和角速度均在死区内：前馈与总输出必须精确为 0 */
    SendMotionRaw(f.core, 2000U, 145U, MotionFlags(BOARD_CHASSIS_MODE_FOLLOW, true));
    SendGimbalRaw(f.core, 2001U, 145U, 50 /* 0.5 deg */, valid_flags, 0, 50 /* 0.05 rad/s 死区边界 */);
    f.core.Update(2001U);
    Near(f.core.FollowFeedforward(), 0.0f, 0.0001f);
    Near(f.core.Output().wz_rad_s, 0.0f, 0.0001f);

    /* 2. 角度在死区内，但云台已开始左转 2.05 rad/s：前馈立即输出 0.7*(2.05-0.05)=1.40 rad/s */
    SendMotionRaw(f.core, 2005U, 146U, MotionFlags(BOARD_CHASSIS_MODE_FOLLOW, true));
    SendGimbalRaw(f.core, 2006U, 146U, 0, valid_flags, 0, 2050);
    f.core.Update(2006U);
    Near(f.core.FollowFeedforward(), 1.40f, 0.001f);
    Near(f.core.Output().wz_rad_s, 1.40f, 0.001f);

    /* 3. 右转大角速度触发前馈单项限幅 (-2.0 rad/s) */
    SendMotionRaw(f.core, 2010U, 147U, MotionFlags(BOARD_CHASSIS_MODE_FOLLOW, true));
    SendGimbalRaw(f.core, 2011U, 147U, 0, valid_flags, 0, -5000);
    f.core.Update(2011U);
    Near(f.core.FollowFeedforward(), -2.0f, 0.001f);
    Near(f.core.Output().wz_rad_s, -2.0f, 0.001f);

    /* 4. 角度误差 + 前馈叠加，受总输出 max_output_rad_s (3.5 rad/s) 限幅 */
    SendMotionRaw(f.core, 2015U, 148U, MotionFlags(BOARD_CHASSIS_MODE_FOLLOW, true));
    SendGimbalRaw(f.core, 2016U, 148U, 3000 /* 30 deg -> P=2.094 */, valid_flags, 0, 3500 /* FF=2.0 */);
    f.core.Update(2016U);
    Near(f.core.FollowFeedforward(), 2.0f, 0.001f);
    Near(f.core.Output().wz_rad_s, 3.5f, 0.001f);

    /* 5. IMU_VALID 缺失时必须关闭前馈，仅保留角度 PID */
    SendMotionRaw(f.core, 2020U, 149U, MotionFlags(BOARD_CHASSIS_MODE_FOLLOW, true));
    SendGimbalRaw(f.core, 2021U, 149U, 3000, BOARD_GIMBAL_FLAG_YAW_VALID, 0, 2050);
    f.core.Update(2021U);
    Near(f.core.FollowFeedforward(), 0.0f, 0.0001f);
    Near(f.core.Output().wz_rad_s, 2.094395f, 0.005f);

    /* 6. 切出 FOLLOW 模式后前馈状态复位为 0 */
    SendPaired(f.core, 2025U, 150U, BOARD_CHASSIS_MODE_NO_FOLLOW, 0, 0, 0, 0, valid_flags);
    Near(f.core.FollowFeedforward(), 0.0f, 0.0001f);
}

void TestGimbalInvalidBlocksOnlyYawDependentModes()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 150U, BOARD_CHASSIS_MODE_FOLLOW, 1000, 0, 0, 0,
               BOARD_GIMBAL_FLAG_IMU_VALID /* 无 YAW_VALID */);
    CHECK(f.core.Output().torque_inhibited);
    CHECK(f.core.FaultCode() == BOARD_FAULT_GIMBAL_FEEDBACK);
    CHECK(!f.core.IsLatched());

    SendPaired(f.core, 2010U, 151U, BOARD_CHASSIS_MODE_ROTATE, 1000, 0, 4000, 0, BOARD_GIMBAL_FLAG_IMU_VALID);
    CHECK(f.core.Output().torque_inhibited);
    CHECK(f.core.FaultCode() == BOARD_FAULT_GIMBAL_FEEDBACK);

    /* BODY_DEBUG 不依赖云台姿态，允许在台架上直接给定底盘系速度。 */
    SendPaired(f.core, 2020U, 152U, BOARD_CHASSIS_MODE_BODY_DEBUG, 800, -300, 2500, 9000, 0);
    CHECK(!f.core.Output().torque_inhibited);
    CHECK(f.core.FaultCode() == BOARD_FAULT_NONE);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_BODY_DEBUG);
    Near(f.core.Output().vx_mm_s, 800.f);   /* 不做云台系旋转 */
    Near(f.core.Output().vy_mm_s, -300.f);
    Near(f.core.Output().wz_rad_s, 2.5f);
}

void TestRawRcFrameIsStoredVerbatimAndValidated()
{
    BoardCommCore core;
    core.Reset(0U);
    /* 未使能时也能读原始摇杆：0x316 独立于运动状态机。 */
    SendRawRc(core, 1000U, 660, -660, 51, -50);
    core.Update(1001U);
    const int16_t *raw = core.RawRc();
    CHECK(raw[0] == 660 && raw[1] == -660 && raw[2] == 51 && raw[3] == -50);
    CHECK(core.IsRawRcFresh(1001U));
    CHECK(core.RawRcFrames() == 1U);
    CHECK(core.RawRcAgeMs(1010U) == 10U);
    CHECK(core.Output().torque_inhibited); /* 仅读摇杆，不解除安全失能 */

    /* 超时后不再 fresh，但最后读到的原始值仍保留。 */
    CHECK(!core.IsRawRcFresh(1000U + BOARD_RC_RAW_TIMEOUT_MS + 1U));
    Near(core.Output().vx_mm_s, 0.f);

    /* 超出 ±660 的 0x316 被拒绝且不刷新时间戳。 */
    const uint32_t rejected_before = core.RejectedFrames();
    SendRawRc(core, 1025U, 661, 0, 0, 0);
    core.Update(1025U);
    CHECK(core.RejectedFrames() == rejected_before + 1U);
    CHECK(core.RawRcFrames() == 1U);
    CHECK(!core.IsRawRcFresh(1021U));
    CHECK(!core.IsRawRcFresh(1025U));
}

void TestChassisControlIsComputedOnF405FromRawChannels()
{
    ArmedFixture f;
    /* 0x312 的预换算值故意给得很离谱，F405 有新鲜 0x316 时必须只采用原始摇杆映射。 */
    SendPaired(f.core, 2000U, 160U, BOARD_CHASSIS_MODE_FOLLOW, 1234, -1234, 9000, 0);
    SendRawRc(f.core, 2001U, 0 /* ch0 右横回中 */, -660 /* ch1 右纵：当前不参与控制 */,
               -330 /* ch2 左横：左推 */, 330 /* ch3 左纵：上推 */);
    f.core.Update(2002U);
    CHECK(!f.core.Output().torque_inhibited);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_FOLLOW); /* ch0 在死区内 -> 跟随 */
    Near(f.core.Output().vx_mm_s, 500.f);
    Near(f.core.Output().vy_mm_s, 500.f);
    Near(f.core.Output().wz_rad_s, 0.f);

    /* ch0 右推 330 -> NO_FOLLOW，手动 wz = -(330/660)*3 = -1.5 rad/s。 */
    SendRawRc(f.core, 2006U, 330, 0, 0, 0);
    f.core.Update(2007U);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_NO_FOLLOW);
    Near(f.core.Output().vx_mm_s, 0.f);
    Near(f.core.Output().vy_mm_s, 0.f);
    Near(f.core.Output().wz_rad_s, -1.5f);

    /* ch0 左推满杆 -660 -> +3 rad/s；ch3/ch2 的反向满杆映射到云台系前后/左右。 */
    SendRawRc(f.core, 2010U, -660, 660, 660, -660);
    f.core.Update(2011U);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_NO_FOLLOW);
    Near(f.core.Output().vx_mm_s, -1000.f);
    Near(f.core.Output().vy_mm_s, -1000.f); /* 左横右推 -> vy 负 */
    /* 24° 相对角旋转后幅值仍受限，方向由后续运动学处理；这里检查 F405 原始映射确实生效 */
    Near(f.core.Output().wz_rad_s, 3.0f);
}

void TestRawRcDeadbandOnlyAffectsControlNotReadback()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 165U, BOARD_CHASSIS_MODE_NO_FOLLOW, 0, 0, 0, 0);
    SendRawRc(f.core, 2001U, 50, -49, -50, 50); /* 全部落在 ±50 死区边界(含) */
    f.core.Update(2002U);
    const int16_t *raw = f.core.RawRc();
    CHECK(raw[0] == 50 && raw[1] == -49 && raw[2] == -50 && raw[3] == 50);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_FOLLOW); /* ch0 死区 -> 回中跟随 */
    Near(f.core.Output().vx_mm_s, 0.f);
    Near(f.core.Output().vy_mm_s, 0.f);
    Near(f.core.Output().wz_rad_s, 0.f);

    /* 51 刚出死区即参与控制。 */
    SendRawRc(f.core, 2005U, 51, 0, -51, 51);
    f.core.Update(2006U);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_NO_FOLLOW);
    Near(f.core.Output().vx_mm_s, 51.0f / 660.0f * BOARD_RC_MAX_LINEAR_MM_S, 0.05f);
    Near(f.core.Output().vy_mm_s, 51.0f / 660.0f * BOARD_RC_MAX_LINEAR_MM_S, 0.05f);
    Near(f.core.Output().wz_rad_s, -(51.0f / 660.0f) * BOARD_RC_MANUAL_WZ_RAD_S, 0.001f);
}

void TestRawRcRotateStillUsesSpinRateFromH7()
{
    ArmedFixture f;
    SendPaired(f.core, 2000U, 170U, BOARD_CHASSIS_MODE_ROTATE, 0, 0, 4000, 0);
    /* 自旋时右摇杆横向不改变固定自旋，但仍可平移。 */
    SendRawRc(f.core, 2001U, 660, 0, 0, 660);
    f.core.Update(2002U);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_ROTATE);
    Near(f.core.Output().vx_mm_s, 1000.f);
    Near(f.core.Output().vy_mm_s, 0.f);
    Near(f.core.Output().wz_rad_s, 4.0f);
}

void TestLinkedDrive()
{
    ArmedFixture f;
    f.core.follow.kp = 4.0f;
    f.core.follow.ki = 0.0f;
    f.core.follow.kd = 0.0f;
    f.core.follow.kff = 0.0f;
    f.core.follow.max_output_rad_s = 5.0f;
    const uint8_t flags = BOARD_GIMBAL_FLAG_LINKED | BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_IMU_VALID;
    SendRawRc(f.core, 2000U, 660, 0, 0, -660);
    SendPaired(f.core, 2000U, 180U, BOARD_CHASSIS_MODE_FOLLOW, 500, 0, 0, 3000, flags);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_FOLLOW);
    Near(f.core.Output().wz_rad_s, 2.094395f, 0.001f);
    Near(f.core.Output().vy_mm_s, 250.f, 0.01f);
    SendPaired(f.core, 2005U, 181U, BOARD_CHASSIS_MODE_ROTATE, 500, 0, 4000, 9000, flags);
    Near(f.core.Output().wz_rad_s, 4.f);
    Near(f.core.Output().vy_mm_s, 500.f);
    SendPaired(f.core, 2010U, 182U, BOARD_CHASSIS_MODE_FOLLOW, 500, 0, 0, 0, flags);
    Near(f.core.Output().wz_rad_s, 0.f);
    SendPaired(f.core, 2015U, 183U, BOARD_CHASSIS_MODE_ROTATE, 0, 0, 4000, 0,
               BOARD_GIMBAL_FLAG_LINKED | BOARD_GIMBAL_FLAG_YAW_VALID);
    CHECK(f.core.Output().torque_inhibited);
    /* 独立测试档：LINKED + NO_FOLLOW 纯平移 (wz=0)，不能因为 LINKED 或 0x316 右杆被拒或旋转。 */
    SendRawRc(f.core, 2020U, 660, 0, 0, -660);
    SendPaired(f.core, 2020U, 184U, BOARD_CHASSIS_MODE_NO_FOLLOW, 500, 0, 0, 9000, flags);
    CHECK(!f.core.Output().torque_inhibited);
    CHECK(f.core.Output().mode == BOARD_CHASSIS_MODE_NO_FOLLOW);
    Near(f.core.Output().vy_mm_s, 500.f);
    Near(f.core.Output().wz_rad_s, 0.f);
}

void TestTickWrapAroundKeepsTimeoutsCorrect()
{
    BoardCommCore core;
    const uint32_t start = 0xFFFFFFF0U;
    core.Reset(start);
    uint8_t seq = 1U;
    SendSafeFrames(core, 0xFFFFFFF0U, seq);
    core.Update(0xFFFFFFFAU);
    CHECK(core.IsArmed());
    SendPaired(core, 0xFFFFFFFCU, 20U, BOARD_CHASSIS_MODE_NO_FOLLOW, 500, 0, 0);
    CHECK(!core.Output().torque_inhibited);
    /* 配对完成于 0xFFFFFFFD。 */
    core.Update(0x0000000CU); /* 回绕后 15 ms */
    CHECK(!core.Output().zero_drive);
    Near(core.Output().vx_mm_s, 500.f);
    core.Update(0x00000011U); /* 恰好 20 ms：仍正常 */
    CHECK(!core.Output().zero_drive);
    core.Update(0x00000012U); /* 21 ms -> 停车窗口 */
    CHECK(!core.Output().torque_inhibited);
    CHECK(core.Output().zero_drive);
    core.Update(0x0000002FU); /* 恰好 50 ms -> 尚未锁存 */
    CHECK(!core.IsLatched());
    core.Update(0x00000030U); /* 51 ms -> 锁存 */
    CHECK(core.IsLatched());
    CHECK(core.FaultCode() == BOARD_FAULT_LINK_TIMEOUT);
}
} // namespace

int main()
{
    const struct Test { const char* name; void (*run)(); } tests[] = {
        {"protocol_motion_golden_vector", TestMotionGoldenVectorMatchesAgreedProtocol},
        {"protocol_roundtrips_and_validation", TestProtocolRoundTripsAndLengthChecks},
        {"starts_latched_until_three_safe_frames", TestStartsLatchedUntilSafeFramesDisarm},
        {"first_enabled_then_safe_unlock", TestFirstEnabledCommandThenSafeFramesUnlock},
        {"pairing_same_sequence_and_order", TestPairingNeedsSameSequenceAndArrivalOrderTolerance},
        {"pairing_rejects_skew_beyond_limit", TestPairingRejectsSkewBeyondLimit},
        {"invalid_frames_rejected_without_refresh", TestInvalidFramesAreRejectedAndDoNotRefreshLiveness},
        {"timeout_boundaries_brake_then_latch", TestTimeoutBoundariesBrakeThenLatch},
        {"recovery_three_safe_then_enabled_pair", TestRecoveryNeedsThreeSafeFramesThenNewEnabledPair},
        {"estop_immediate_unpaired_and_latched", TestEstopActsImmediatelyWithoutPairingAndLatches},
        {"disabled_zero_force_command_inhibits", TestDisabledZeroForceCommandInhibitsTorque},
        {"missing_telemetry_safety_bits_inhibit", TestMissingTelemetrySafetyBitsInhibitWithoutLatch},
        {"disabled_nonzero_request_observable_not_applied", TestDisabledNonZeroRequestIsObservableButNotApplied},
        {"gimbal_transform_matches_table", TestGimbalFrameTransformMatchesAgreedTable},
        {"rotate_mode_wz_and_clamp", TestRotateModeUsesCommandAngularVelocityIncludingClamp},
        {"linear_velocity_magnitude_clamp", TestLinearVelocityClampedByMagnitudeNotPerAxis},
        {"follow_mode_p_sign_clamp_deadband", TestFollowModeIsPureProportionalWithClampAndSign},
        {"follow_mode_integral_dt_and_reset", TestFollowModeUsesDtForIntegralAndResetsOnModeSwitch},
        {"follow_mode_feedforward_deadband_clamp_imu_gate", TestFollowModeFeedforwardDeadbandClampAndImuGate},
        {"gimbal_invalid_blocks_yaw_dependent_only", TestGimbalInvalidBlocksOnlyYawDependentModes},
        {"raw_rc_frame_verbatim_validation_and_freshness", TestRawRcFrameIsStoredVerbatimAndValidated},
        {"raw_rc_drives_f405_chassis_mapping", TestChassisControlIsComputedOnF405FromRawChannels},
        {"raw_rc_deadband_control_only_not_readback", TestRawRcDeadbandOnlyAffectsControlNotReadback},
        {"linked_drive", TestLinkedDrive},
        {"raw_rc_rotate_keeps_h7_spin_rate", TestRawRcRotateStillUsesSpinRateFromH7},
        {"tick_wraparound_timeouts", TestTickWrapAroundKeepsTimeoutsCorrect}
    };

    unsigned int passed = 0U, failed = 0U;
    for (const auto &test : tests)
    {
        try
        {
            test.run();
            ++passed;
            std::cout << "[PASS] " << test.name << '\n';
        }
        catch (const std::exception &error)
        {
            ++failed;
            std::cerr << "[FAIL] " << test.name << ": " << error.what() << '\n';
        }
    }
    std::cout << "Summary: " << passed << " passed, " << failed << " failed\n";
    return failed == 0U ? 0 : 1;
}
