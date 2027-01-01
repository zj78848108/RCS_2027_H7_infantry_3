/* H7 侧底盘指令映射与共享协议的主机测试（不依赖 HAL）。 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../USER/Application/Task/chassis/board_comm_protocol.h"
#include "../USER/Application/Task/chassis/chassis_command.h"
#include "../USER/Application/Task/chassis/board_comm_config.h"
#include "../USER/Application/Task/Inc/vt03_control.h"
#include "../USER/Application/Task/Inc/fold_yaw.h"
#include "../USER/Application/Task/Inc/loader_step.h"

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(expr) do { \
    ++g_checks; \
    if (!(expr)) { \
        ++g_failures; \
        printf("[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #expr); \
    } \
} while (0)

static int Near(float actual, float expected, float tolerance)
{
    return isfinite(actual) && fabsf(actual - expected) <= tolerance;
}

static ChassisCommandInputs_t ValidInputs(void)
{
    ChassisCommandInputs_t in;
    memset(&in, 0, sizeof(in));
    in.rc_online = 1U;
    in.gimbal_ready = 1U;
    in.yaw_valid = 1U;
    in.imu_valid = 1U;
    in.interlock_ok = 1U;
    return in;
}

static void TestInactiveOrUnsafeMatrix(void)
{
    ChassisCommandOutput_t out;
    for (unsigned int mask = 1U; mask < 4U; ++mask)
    {
        ChassisCommandInputs_t in = ValidInputs();
        in.left_x = 330;
        in.left_y = 330;
        in.spin_request = 1U;
        if (mask & 1U) in.rc_online = 0U;
        if (mask & 2U) in.gimbal_ready = 0U;
        ChassisCommand_Build(&in, &out);
        CHECK(out.mode == BOARD_CHASSIS_MODE_ZERO_FORCE);
        CHECK(out.enable == 0U);
        CHECK(out.vx_mm_s == 0.0f && out.vy_mm_s == 0.0f && out.wz_rad_s == 0.0f);
    }
    /* 反馈/联锁未就绪：仍输出遥控器请求值供 F405 Watch 读取，但必须 enable=0。 */
    for (unsigned int mask = 1U; mask < 8U; ++mask)
    {
        ChassisCommandInputs_t in = ValidInputs();
        in.left_x = 330;
        in.left_y = 330;
        if (mask & 1U) in.yaw_valid = 0U;
        if (mask & 2U) in.imu_valid = 0U;
        if (mask & 4U) in.interlock_ok = 0U;
        ChassisCommand_Build(&in, &out);
        CHECK(out.mode == BOARD_CHASSIS_MODE_FOLLOW);
        CHECK(out.enable == 0U);
        CHECK(Near(out.vx_mm_s, 0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f) && Near(out.vy_mm_s, -0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));
        CHECK(out.wz_rad_s == 0.0f);
    }
    ChassisCommandInputs_t in = ValidInputs();
    in.rc_estop = 1U;
    in.left_y = 330;
    ChassisCommand_Build(&in, &out);
    CHECK(out.mode == BOARD_CHASSIS_MODE_ZERO_FORCE && out.enable == 0U);
    CHECK(out.estop == 1U && out.rc_online == 1U);
    CHECK(out.vx_mm_s == 0.0f && out.vy_mm_s == 0.0f);

    /* 离线时不把旧急停位当成在线急停上报。 */
    in.rc_online = 0U;
    ChassisCommand_Build(&in, &out);
    CHECK(out.estop == 0U && out.rc_online == 0U && out.enable == 0U);
}

static void TestStickMappingDeadbandAndSaturation(void)
{
    ChassisCommandInputs_t in = ValidInputs();
    ChassisCommandOutput_t out;
    in.left_y = 330;
    in.left_x = 330;
    ChassisCommand_Build(&in, &out);
    CHECK(out.enable == 1U);
    CHECK(out.mode == BOARD_CHASSIS_MODE_FOLLOW);
    CHECK(out.rc_online == 1U && out.interlock == 1U && out.yaw_valid == 1U && out.imu_valid == 1U);
    CHECK(out.estop == 0U);
    CHECK(Near(out.vx_mm_s, 0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));   /* 左摇杆向上 -> 云台系前方 +vx */
    CHECK(Near(out.vy_mm_s, -0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));  /* 左摇杆向右 -> 底盘右侧，vy 为负 */
    CHECK(out.wz_rad_s == 0.0f);

    in.left_x = -660;
    in.left_y = 660;
    ChassisCommand_Build(&in, &out);
    CHECK(Near(out.vx_mm_s, BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));
    CHECK(Near(out.vy_mm_s, BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));

    in.left_x = 700; /* 超范围按满量程限幅 */
    in.left_y = 700;
    ChassisCommand_Build(&in, &out);
    CHECK(Near(out.vx_mm_s, BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));
    CHECK(Near(out.vy_mm_s, -BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));

    in.left_x = 50; /* 死区边界（含）为 0 */
    in.left_y = -50;
    ChassisCommand_Build(&in, &out);
    CHECK(out.vx_mm_s == 0.0f && out.vy_mm_s == 0.0f);
    in.left_y = 51;
    ChassisCommand_Build(&in, &out);
    CHECK(Near(out.vx_mm_s, 51.0f / 660.0f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));
}

static void TestModeSelectionFollowManualAndSpin(void)
{
    ChassisCommandInputs_t in = ValidInputs();
    in.left_y = 330;
    ChassisCommandOutput_t out;

    in.right_x = 0;
    ChassisCommand_Build(&in, &out);
    CHECK(out.mode == BOARD_CHASSIS_MODE_FOLLOW && out.wz_rad_s == 0.0f);

    in.right_x = 330; /* 右推 -> 底盘顺时针（wz 负） */
    ChassisCommand_Build(&in, &out);
    CHECK(out.mode == BOARD_CHASSIS_MODE_NO_FOLLOW);
    CHECK(Near(out.wz_rad_s, -1.5f, 0.001f));
    CHECK(Near(out.vx_mm_s, 0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f)); /* 平移仍是云台系输入 */

    in.right_x = -660;
    ChassisCommand_Build(&in, &out);
    CHECK(out.mode == BOARD_CHASSIS_MODE_NO_FOLLOW);
    CHECK(Near(out.wz_rad_s, 3.0f, 0.001f));

    in.right_x = 50; /* 右摇杆死区 -> FOLLOW */
    ChassisCommand_Build(&in, &out);
    CHECK(out.mode == BOARD_CHASSIS_MODE_FOLLOW && out.wz_rad_s == 0.0f);

    in.right_x = 330;
    in.spin_request = 1U;
    ChassisCommand_Build(&in, &out);
    CHECK(out.mode == BOARD_CHASSIS_MODE_ROTATE);
    CHECK(Near(out.wz_rad_s, BOARD_CHASSIS_SPIN_WZ_RAD_S, 0.001f));
    CHECK(Near(out.vx_mm_s, 0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f)); /* 自旋时仍可平移 */

    in.right_x = 0;
    in.auto_aim = 1U;
    ChassisCommand_Build(&in, &out);
    CHECK(out.auto_aim == 1U);
    in.gimbal_ready = 0U;
    ChassisCommand_Build(&in, &out);
    CHECK(out.auto_aim == 0U && out.enable == 0U);
}

static void TestSpinLatchHysteresis(void)
{
    CHECK(ChassisCommand_UpdateSpinLatch(0U, 399, 1U) == 0U);
    CHECK(ChassisCommand_UpdateSpinLatch(0U, 400, 1U) == 1U);
    CHECK(ChassisCommand_UpdateSpinLatch(0U, -400, 1U) == 1U);
    CHECK(ChassisCommand_UpdateSpinLatch(1U, 300, 1U) == 1U);
    CHECK(ChassisCommand_UpdateSpinLatch(1U, 251, 1U) == 1U);
    CHECK(ChassisCommand_UpdateSpinLatch(1U, 250, 1U) == 0U);
    CHECK(ChassisCommand_UpdateSpinLatch(1U, -250, 1U) == 0U);
    CHECK(ChassisCommand_UpdateSpinLatch(1U, 0, 1U) == 0U);
    CHECK(ChassisCommand_UpdateSpinLatch(1U, 660, 0U) == 0U);
    CHECK(ChassisCommand_UpdateSpinLatch(0U, -32768, 1U) == 1U);
}

static void TestUnifiedVehicleModeOwnership(void)
{
    /* 安全锁姿待命：归云台控制权，底盘零输出。 */
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_GIMBAL_SAFE_HOLD) == VEHICLE_OWNER_GIMBAL);
    /* 折叠趴下车体系底盘驾驶：归底盘控制权，允许右摇杆横向旋转。 */
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_GIMBAL_MANUAL_FOLD) == VEHICLE_OWNER_CHASSIS);
    /* 联动及独立测试档：左杆底盘、右杆(或视觉)云台。 */
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_GIMBAL_MANUAL_DEPLOY) == VEHICLE_OWNER_LINKED);
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_LINKED_ROTATE) == VEHICLE_OWNER_LINKED);
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_GIMBAL_FRICTION_DEPLOY) == VEHICLE_OWNER_LINKED);
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_GIMBAL_AUTO_AIM) == VEHICLE_OWNER_LINKED);
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_CHASSIS_DRIVE) == VEHICLE_OWNER_LINKED);
    /* 离线/急停/开机互锁：无控制权。 */
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_OFFLINE) == VEHICLE_OWNER_NONE);
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_ESTOP) == VEHICLE_OWNER_NONE);
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_INTERLOCK) == VEHICLE_OWNER_NONE);
    CHECK(ChassisCommand_GetVehicleOwner((VehicleMode_e)200) == VEHICLE_OWNER_NONE);
}

static void TestRawRcPassthroughClampAndNoDeadband(void)
{
    ChassisCommandInputs_t in = ValidInputs();
    ChassisCommandOutput_t out;
    in.raw_ch[0] = 660;
    in.raw_ch[1] = -660;
    in.raw_ch[2] = 700;  /* H7 仅限幅到 +660 */
    in.raw_ch[3] = -700; /* H7 仅限幅到 -660 */
    ChassisCommand_Build(&in, &out);
    CHECK(out.raw_valid == 1U);
    CHECK(out.raw_ch[0] == 660 && out.raw_ch[1] == -660);
    CHECK(out.raw_ch[2] == 660 && out.raw_ch[3] == -660);

    /* 原始摇杆读数不套用控制死区：30/-49/50/51 原样保留。 */
    in.raw_ch[0] = 30;
    in.raw_ch[1] = -49;
    in.raw_ch[2] = 50;
    in.raw_ch[3] = 51;
    ChassisCommand_Build(&in, &out);
    CHECK(out.raw_ch[0] == 30 && out.raw_ch[1] == -49 && out.raw_ch[2] == 50 && out.raw_ch[3] == 51);

    /* 即使云台反馈未就绪导致 enable=0，0x316 原始摇杆仍照常有效可读。 */
    in.yaw_valid = 0U;
    in.raw_ch[0] = 123;
    ChassisCommand_Build(&in, &out);
    CHECK(out.enable == 0U && out.raw_valid == 1U && out.raw_ch[0] == 123);

    /* DR16 离线：原始值清零且 raw_valid=0。 */
    in.rc_online = 0U;
    ChassisCommand_Build(&in, &out);
    CHECK(out.raw_valid == 0U);
    CHECK(out.raw_ch[0] == 0 && out.raw_ch[1] == 0 && out.raw_ch[2] == 0 && out.raw_ch[3] == 0);
}

static void TestProtocolGoldenVectorsFromBothSides(void)
{
    BoardMotionRaw_t motion;
    memset(&motion, 0, sizeof(motion));
    motion.vx_mm_s = 1000;
    motion.vy_mm_s = -500;
    motion.wz_mrad_s = 2000;
    motion.mode_flags = BOARD_CHASSIS_MODE_ROTATE | BOARD_MOTION_FLAG_ENABLE |
                        BOARD_MOTION_FLAG_RC_ONLINE | BOARD_MOTION_FLAG_INTERLOCK;
    motion.sequence = 10U;
    uint8_t frame[BOARD_CAN_FRAME_BYTES];
    BoardProto_EncodeMotion(&motion, frame);
    const uint8_t expected_motion[8] = {0x03, 0xE8, 0xFE, 0x0C, 0x07, 0xD0, 0x69, 0x0A};
    CHECK(memcmp(frame, expected_motion, 8) == 0);
    CHECK(BoardProto_IsValidMotionFlags(motion.mode_flags));

    BoardGimbalRaw_t gimbal;
    memset(&gimbal, 0, sizeof(gimbal));
    gimbal.yaw_offset_cdeg = -9000;
    gimbal.yaw_rel_mrad_s = -1250;
    gimbal.yaw_imu_mrad_s = 2500;
    gimbal.gimbal_flags = BOARD_GIMBAL_FLAG_YAW_VALID | BOARD_GIMBAL_FLAG_IMU_VALID | BOARD_GIMBAL_FLAG_AUTO_AIM;
    gimbal.sequence = 10U;
    BoardProto_EncodeGimbal(&gimbal, frame);
    /* -9000 = 0xDCD8, -1250 = 0xFB1E, 2500 = 0x09C4 */
    const uint8_t expected_gimbal[8] = {0xDC, 0xD8, 0xFB, 0x1E, 0x09, 0xC4, 0x07, 0x0A};
    CHECK(memcmp(frame, expected_gimbal, 8) == 0);

    BoardStatusRaw_t status;
    memset(&status, 0, sizeof(status));
    status.chassis_mode = BOARD_CHASSIS_MODE_FOLLOW;
    status.status_flags = BOARD_STATUS_FLAG_INITIALIZED | BOARD_STATUS_FLAG_ENABLED | BOARD_STATUS_FLAG_MOTORS_OK |
                          BOARD_STATUS_FLAG_CMD_APPLIED;
    status.motor_online_mask = 0xFF;
    status.fault_code = BOARD_FAULT_NONE;
    status.last_cmd_seq = 10;
    status.protocol_version = BOARD_PROTOCOL_VERSION;
    status.sequence = 1;
    BoardProto_EncodeStatus(&status, frame);
    BoardStatusRaw_t decoded;
    CHECK(BoardProto_DecodeStatus(frame, 8, &decoded));
    CHECK(decoded.chassis_mode == BOARD_CHASSIS_MODE_FOLLOW);
    CHECK(decoded.motor_online_mask == 0xFF && decoded.protocol_version == BOARD_PROTOCOL_VERSION);
    CHECK(decoded.sequence == 1 && decoded.last_cmd_seq == 10);

    BoardDetailRaw_t detail;
    memset(&detail, 0, sizeof(detail));
    detail.max_temp_c = 42;
    detail.valid_mask = BOARD_DETAIL_VALID_MAX_TEMP;
    BoardProto_EncodeDetail(&detail, frame);
    BoardDetailRaw_t decoded_detail;
    CHECK(BoardProto_DecodeDetail(frame, 8, &decoded_detail));
    CHECK(decoded_detail.max_temp_c == 42 && decoded_detail.valid_mask == BOARD_DETAIL_VALID_MAX_TEMP);

    BoardRcRaw_t rc_raw;
    rc_raw.ch[0] = 660;
    rc_raw.ch[1] = -660;
    rc_raw.ch[2] = 100;
    rc_raw.ch[3] = -100;
    BoardProto_EncodeRcRaw(&rc_raw, frame);
    const uint8_t expected_rc_raw[8] = {0x02, 0x94, 0xFD, 0x6C, 0x00, 0x64, 0xFF, 0x9C};
    CHECK(memcmp(frame, expected_rc_raw, 8) == 0);
    BoardRcRaw_t rc_raw_decoded;
    CHECK(BoardProto_DecodeRcRaw(frame, 8, &rc_raw_decoded));
    CHECK(rc_raw_decoded.ch[0] == 660 && rc_raw_decoded.ch[1] == -660 &&
          rc_raw_decoded.ch[2] == 100 && rc_raw_decoded.ch[3] == -100);
}

static void TestLinkedDrive(void)
{
    ChassisCommandInputs_t in = ValidInputs();
    ChassisCommandOutput_t out;
    in.linked = 1;
    in.right_x = in.raw_ch[0] = 660;
    in.left_y = 330;
    ChassisCommand_Build(&in, &out);
    CHECK(out.linked && out.enable && out.mode == BOARD_CHASSIS_MODE_FOLLOW);
    CHECK(out.raw_ch[0] == 660 && out.wz_rad_s == 0 && Near(out.vx_mm_s, 0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));
    in.spin_request = 1U; /* 中上 */
    ChassisCommand_Build(&in, &out);
    CHECK(out.mode == BOARD_CHASSIS_MODE_ROTATE && out.wz_rad_s == 4 && Near(out.vx_mm_s, 0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));
    in.spin_request = 0U; /* 上中 */
    ChassisCommand_Build(&in, &out);
    CHECK(out.mode == BOARD_CHASSIS_MODE_FOLLOW);
    in.interlock_ok = 0;
    ChassisCommand_Build(&in, &out);
    CHECK(!out.enable);
    in.rc_estop = 1;
    ChassisCommand_Build(&in, &out);
    CHECK(out.estop && !out.enable && out.mode == BOARD_CHASSIS_MODE_ZERO_FORCE);

    /* f. 折叠趴下车体系驾驶：BODY_DEBUG 且 right_x 控 wz。 */
    in = ValidInputs();
    in.body_debug = 1U;
    in.left_y = 330;
    in.right_x = 330;
    in.yaw_valid = 0U;
    ChassisCommand_Build(&in, &out);
    CHECK(out.mode == BOARD_CHASSIS_MODE_BODY_DEBUG);
    CHECK(Near(out.vx_mm_s, 0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));
    CHECK(Near(out.wz_rad_s, -1.5f, 0.001f));
    CHECK(out.enable == 0U); /* 仍需 yaw_valid && imu_valid && interlock_ok */
    in.yaw_valid = 1U;
    ChassisCommand_Build(&in, &out);
    CHECK(out.enable == 1U);

    /* c. 云台底盘独立测试：NO_FOLLOW 纯平移 (wz=0)，就算推右杆也不旋转底盘。 */
    in = ValidInputs();
    in.linked = 1U;
    in.no_follow = 1U;
    in.left_x = -330;
    in.right_x = 660;
    ChassisCommand_Build(&in, &out);
    CHECK(out.linked == 1U && out.enable == 1U);
    CHECK(out.mode == BOARD_CHASSIS_MODE_NO_FOLLOW);
    CHECK(Near(out.vy_mm_s, 0.5f * BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));
    CHECK(out.wz_rad_s == 0.0f);

    /* d. 自瞄锁死底盘：NO_FOLLOW + vx=vy=wz=0，保持使能与 linked=1，屏蔽摇杆和小陀螺。 */
    in = ValidInputs();
    in.linked = 0U;
    in.auto_aim = 1U;
    in.chassis_lock = 1U;
    in.spin_request = 1U;
    in.left_x = 660;
    in.left_y = 660;
    in.right_x = 660;
    ChassisCommand_Build(&in, &out);
    CHECK(out.enable == 1U && out.linked == 1U && out.auto_aim == 1U);
    CHECK(out.mode == BOARD_CHASSIS_MODE_NO_FOLLOW);
    CHECK(out.vx_mm_s == 0.0f && out.vy_mm_s == 0.0f && out.wz_rad_s == 0.0f);
    in.rc_estop = 1U;
    ChassisCommand_Build(&in, &out);
    CHECK(out.estop == 1U && out.enable == 0U && out.mode == BOARD_CHASSIS_MODE_ZERO_FORCE);

    /* e. FOLLOW 模式临时锁死底盘：非自瞄下同样输出 NO_FOLLOW + 零速，切入拨轮小陀螺后恢复 ROTATE。 */
    in = ValidInputs();
    in.linked = 1U;
    in.auto_aim = 0U;
    in.chassis_lock = 1U;
    in.left_x = 660;
    in.left_y = -660;
    in.right_x = 660;
    ChassisCommand_Build(&in, &out);
    CHECK(out.enable == 1U && out.linked == 1U && out.auto_aim == 0U);
    CHECK(out.mode == BOARD_CHASSIS_MODE_NO_FOLLOW);
    CHECK(out.vx_mm_s == 0.0f && out.vy_mm_s == 0.0f && out.wz_rad_s == 0.0f);
    in.chassis_lock = 0U;
    in.spin_request = 1U;
    ChassisCommand_Build(&in, &out);
    CHECK(out.enable == 1U && out.mode == BOARD_CHASSIS_MODE_ROTATE);
    CHECK(Near(out.wz_rad_s, BOARD_CHASSIS_SPIN_WZ_RAD_S, 0.001f));
}

static void TestVT03(void)
{
    RemoteState r = {0};
    VT03_Ctrl_t p = {0};
    bool toggle = false;
#define STEP(ms) RemoteUpdate(&r, &p, true, true, toggle, (ms))
    p.rc.mode_sw = VT03_SW_S;
    STEP(0);
    CHECK(r.mode == RC_LOCKED);
    p.rc.mode_sw = VT03_SW_C;
    STEP(10);
    p.rc.mode_sw = VT03_SW_N;
    p.rc.ch_2 = 200;
    STEP(30);
    CHECK(r.mode == RC_STOP);
    p.rc.ch_2 = 0;
    STEP(50);
    CHECK(r.mode == RC_HOLD);
    p.rc.mode_sw = VT03_SW_S;
    p.rc.trigger = p.rc.fn_1 = p.rc.fn_2 = 1;
    p.rc.wheel = 600;
    STEP(120);
    STEP(140);
    CHECK(r.mode == RC_RUN && !r.trigger && !r.aim && r.block_wheel);
    p.rc.trigger = p.rc.fn_1 = p.rc.fn_2 = 0;
    p.rc.wheel = 0;
    STEP(160);
    CHECK(!r.friction && !r.block_wheel);
    p.rc.fn_1 = 1;
    STEP(200);
    STEP(1199);
    CHECK(!r.reverse);
    STEP(1200);
    CHECK(r.reverse);
    p.rc.fn_1 = 0;
    STEP(1230);
    CHECK(!r.reverse && !r.friction);
    p.rc.fn_1 = 1;
    STEP(1300);
    p.rc.fn_1 = 0;
    STEP(1360);
    CHECK(r.friction);
    p.rc.trigger = p.rc.fn_2 = 1;
    STEP(1400);
    CHECK(r.aim && r.trigger && r.friction);
    ChassisCommandInputs_t in = ValidInputs();
    ChassisCommandOutput_t out;
    in.linked = 1;
    in.auto_aim = r.aim;
    in.spin_request = ChassisCommand_UpdateSpinLatch(0, 660, 1);
    ChassisCommand_Build(&in, &out);
    CHECK(out.enable && out.auto_aim && out.mode == BOARD_CHASSIS_MODE_ROTATE);
    toggle = true;
    STEP(1420);
    CHECK(!r.aim);
    p.rc.fn_2 = 0;
    STEP(1440);
    p.rc.fn_2 = 1;
    STEP(1460);
    STEP(1500);
    p.rc.fn_2 = 0;
    STEP(1520);
    CHECK(r.aim);
    p.rc.pause = 1;
    STEP(1540);
    CHECK(r.mode == RC_FOLD && !r.aim && !r.trigger && !r.friction);
    STEP(1545);
    CHECK(r.mode == RC_FOLD);
    p.rc.pause = p.rc.trigger = 0;
    STEP(1560);
    p.rc.pause = 1;
    STEP(1570);
    CHECK(r.mode == RC_RUN && !r.friction && !r.aim);
    p.rc.pause = 0;
    p.rc.mode_sw = VT03_SW_C;
    STEP(1600);
    CHECK(r.mode == RC_STOP);
    p.rc.mode_sw = VT03_SW_N;
    STEP(1650);
    p.rc.fn_1 = 1;
    STEP(1700);
    STEP(2700);
    CHECK(r.mode == RC_HOLD);
    p.rc.fn_1 = 0;
    p.rc.pause = 1;
    STEP(2800);
    STEP(3900);
    CHECK(r.mode == RC_FOLD);
    p.rc.pause = 0;
    STEP(3950);
    p.rc.pause = 1;
    STEP(4000);
    STEP(5000);
    CHECK(r.mode == RC_HOLD && r.deploy_in_hold);
    p.rc.pause = 0;
    p.rc.fn_1 = 0;
    p.rc.fn_2 = 1;
    STEP(5100);
    STEP(6100);
    CHECK(r.mode == RC_INDEPENDENT);
    RemoteUpdate(&r, &p, false, true, toggle, 6200);
    STEP(6300);
    CHECK(r.mode == RC_LOCKED);
#undef STEP

    /* Trigger-gated vision auto-fire matrix */
    CHECK(!RemoteShouldFeedForward(false, true, false, true, true));
    CHECK(!RemoteShouldFeedForward(true, false, false, true, true));
    CHECK(!RemoteShouldFeedForward(true, false, true, true, true));
    CHECK(RemoteShouldFeedForward(true, true, false, true, false));
    CHECK(!RemoteShouldFeedForward(true, true, true, true, false));
    CHECK(RemoteShouldFeedForward(true, true, true, true, true));
    CHECK(RemoteShouldFeedForward(true, true, true, false, false));

    /* Tap trigger -> single shot; hold >= 200ms -> continuous burst; auto-aim -> Scheme 1 pulse single / hold burst */
    RemoteFireTrigger ft = {0};
    RemoteFireCmd fc = RemoteFireStep(&ft, false, true, false, true, true, false, VT03_TRIGGER_BURST_HOLD_MS, 100U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 0U);
    fc = RemoteFireStep(&ft, true, true, false, true, false, false, VT03_TRIGGER_BURST_HOLD_MS, 200U);
    CHECK(fc.single_fired && !fc.burst_forward && fc.single_seq == 1U);
    fc = RemoteFireStep(&ft, true, true, false, true, false, false, VT03_TRIGGER_BURST_HOLD_MS, 399U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 1U);
    fc = RemoteFireStep(&ft, true, true, false, true, false, false, VT03_TRIGGER_BURST_HOLD_MS, 400U);
    CHECK(!fc.single_fired && fc.burst_forward && fc.single_seq == 1U);
    fc = RemoteFireStep(&ft, true, false, false, true, false, false, VT03_TRIGGER_BURST_HOLD_MS, 410U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 1U);
    /* Quick second tap increments single_seq immediately and releases before burst */
    fc = RemoteFireStep(&ft, true, true, false, true, false, false, VT03_TRIGGER_BURST_HOLD_MS, 450U);
    CHECK(fc.single_fired && !fc.burst_forward && fc.single_seq == 2U);
    fc = RemoteFireStep(&ft, true, false, false, true, false, false, VT03_TRIGGER_BURST_HOLD_MS, 500U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 2U);
    /* Auto-aim Scheme 1: mode 1->2 rising edge fires 1 single shot; short pulse returns to 1 without burst */
    fc = RemoteFireStep(&ft, true, true, true, true, false, false, VT03_TRIGGER_BURST_HOLD_MS, 600U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 2U);
    fc = RemoteFireStep(&ft, true, true, true, true, true, false, VT03_TRIGGER_BURST_HOLD_MS, 605U);
    CHECK(fc.single_fired && !fc.burst_forward && fc.single_seq == 3U);
    fc = RemoteFireStep(&ft, true, true, true, true, true, false, VT03_TRIGGER_BURST_HOLD_MS, 620U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 3U);
    fc = RemoteFireStep(&ft, true, true, true, true, false, false, VT03_TRIGGER_BURST_HOLD_MS, 625U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 3U);
    /* Next mode 1->2 pulse triggers next single shot, and sustained >= 200ms transitions to burst */
    fc = RemoteFireStep(&ft, true, true, true, true, true, false, VT03_TRIGGER_BURST_HOLD_MS, 700U);
    CHECK(fc.single_fired && !fc.burst_forward && fc.single_seq == 4U);
    fc = RemoteFireStep(&ft, true, true, true, true, true, false, VT03_TRIGGER_BURST_HOLD_MS, 899U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 4U);
    fc = RemoteFireStep(&ft, true, true, true, true, true, false, VT03_TRIGGER_BURST_HOLD_MS, 900U);
    CHECK(!fc.single_fired && fc.burst_forward && fc.single_seq == 4U);
    /* vision_single_only = true blocks burst even when mode==2 is sustained */
    fc = RemoteFireStep(&ft, true, true, true, true, true, true, VT03_TRIGGER_BURST_HOLD_MS, 950U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 4U);
    fc = RemoteFireStep(&ft, true, true, true, true, false, true, VT03_TRIGGER_BURST_HOLD_MS, 960U);
    CHECK(!fc.single_fired && !fc.burst_forward && fc.single_seq == 4U);
    fc = RemoteFireStep(&ft, true, true, true, true, true, true, VT03_TRIGGER_BURST_HOLD_MS, 970U);
    CHECK(fc.single_fired && !fc.burst_forward && fc.single_seq == 5U);
    /* Auto-aim with vision autofire disabled uses manual tap/hold */
    fc = RemoteFireStep(&ft, true, true, true, false, false, false, VT03_TRIGGER_BURST_HOLD_MS, 980U);
    CHECK(fc.single_fired && !fc.burst_forward && fc.single_seq == 6U);
}

static void TestFoldYaw(void)
{
    const float turn = 6.28318530718f;
    const float tol = 0.05235988f;
    for (int k = -1; k <= 1; ++k) {
        FoldYaw y = {0};
        const float home = 1.0f + k * turn;
        float pos = home + 0.4f;
        for (unsigned t = 0; t <= 500; t += 5) {
            CHECK(FoldYawStep(&y, 1, pos, 0, true, true, 12.5f, tol, t));
            CHECK(fabsf(y.ref - pos) <= FOLD_MAX_STEP_RAD + 0.00001f);
            CHECK(fabsf(y.vel) <= FOLD_MAX_VEL_RAD_S + 0.0001f);
            pos = y.ref;
        }
        CHECK(y.aligned && Near(y.ref, home, 0.00001f) && Near(y.vel, 0.0f, 0.0001f));
        CHECK(FoldYawStep(&y, 1, pos, 0, true, false, 12.5f, tol, 505));
        CHECK(y.aligned && Near(y.ref, pos, 0.00001f));
        CHECK(!FoldYawStep(&y, 1, pos + 0.08f, 0, true, false, 12.5f, tol, 510));
        CHECK(y.fault && !y.aligned);
        CHECK(!FoldYawStep(&y, 1, pos, 0, true, true, 12.5f, tol, 515));
    }
    FoldYaw y = {0};
    CHECK(!FoldYawStep(&y, 0, 2, 0, true, false, 12.5f, tol, 0));
    y = (FoldYaw){0};
    CHECK(FoldYawStep(&y, 0, 0, 0, true, true, 12.5f, tol, 0));
    CHECK(FoldYawStep(&y, 0, 0, 0, true, true, 12.5f, tol, 49) && !y.aligned);
    CHECK(FoldYawStep(&y, 0, 0, 0, true, true, 12.5f, tol, 50) && y.aligned);
    CHECK(!FoldYawStep(&y, 0, 0, 0, false, true, 12.5f, tol, 55));
    CHECK(y.fault && !y.aligned);
    y = (FoldYaw){0};
    CHECK(!FoldYawStep(&y, 0, 12.4f, 0, true, true, 12.5f, tol, 0));
    /* Long move reaches 2.0 rad/s cruise and smoothly decelerates to 0 at home. */
    y = (FoldYaw){0};
    {
        float pos = 2.0f;
        float peak_vel = 0.0f;
        for (unsigned t = 0; t <= 1500; t += 5) {
            CHECK(FoldYawStep(&y, 0.0f, pos, 0.0f, true, true, 12.5f, tol, t));
            if (fabsf(y.vel) > peak_vel) peak_vel = fabsf(y.vel);
            pos = y.ref;
        }
        CHECK(Near(peak_vel, FOLD_MAX_VEL_RAD_S, 0.01f));
        CHECK(y.aligned && Near(y.ref, 0.0f, 0.00001f) && Near(y.vel, 0.0f, 0.0001f));
    }
    /* Physical stall clamps lead at FOLD_MAX_LEAD_RAD and drops feedforward vel to 0. */
    y = (FoldYaw){0};
    for (unsigned t = 0; t <= 500; t += 5) {
        CHECK(FoldYawStep(&y, 0.0f, 1.0f, 0.0f, true, true, 12.5f, tol, t));
    }
    CHECK(Near(y.ref, 1.0f - FOLD_MAX_LEAD_RAD, 0.0001f) && Near(y.vel, 0.0f, 0.0001f) && !y.aligned);
}

static void TestLoaderSingleStep(void)
{
    const float p_max = 12.56637f;
    LoaderSingleState s = {0};
    CHECK(Near(LOADER_SINGLE_STEP_RAD, 6.28318530718f / 12.0f, 0.0001f));

    /* First sample initializes position without motion */
    float pos = -12.40f;
    LoaderSingle_UpdatePos(&s, pos, p_max);
    CHECK(s.pos_valid && !s.active);
    CHECK(Near(LoaderSingle_CalcVel(&s, LOADER_SINGLE_KP_DEFAULT, LOADER_SINGLE_MAX_VEL_RAD_S,
                                    LOADER_SINGLE_MIN_VEL_RAD_S, LOADER_SINGLE_STOP_TOL_RAD,
                                    LOADER_SINGLE_TIMEOUT_MS, 0U), 0.0f, 0.0001f));

    /* Trigger 1/12 rev across -P_MAX -> +P_MAX wraparound boundary */
    LoaderSingle_Trigger(&s, LOADER_SINGLE_STEP_RAD, 100U);
    CHECK(s.active && Near(s.remaining_rad, LOADER_SINGLE_STEP_RAD, 0.0001f));
    float traveled = 0.0f;
    uint32_t t = 100U;
    for (int step = 0; step < 300 && s.active; ++step) {
        const float vel = LoaderSingle_CalcVel(&s, LOADER_SINGLE_KP_DEFAULT, LOADER_SINGLE_MAX_VEL_RAD_S,
                                               LOADER_SINGLE_MIN_VEL_RAD_S, LOADER_SINGLE_STOP_TOL_RAD,
                                               LOADER_SINGLE_TIMEOUT_MS, t);
        if (!s.active) break;
        CHECK(vel <= -LOADER_SINGLE_MIN_VEL_RAD_S + 0.0001f);
        CHECK(vel >= -LOADER_SINGLE_MAX_VEL_RAD_S - 0.0001f);
        const float dpos = vel * 0.001f;
        pos += dpos;
        if (pos < -p_max) pos += 2.0f * p_max;
        traveled += -dpos;
        t += 1U;
        LoaderSingle_UpdatePos(&s, pos, p_max);
    }
    CHECK(!s.active);
    CHECK(Near(traveled, LOADER_SINGLE_STEP_RAD, LOADER_SINGLE_STOP_TOL_RAD + 0.015f));

    /* Rapid triple-tap caps remaining distance at 2 shots */
    LoaderSingle_Trigger(&s, LOADER_SINGLE_STEP_RAD, 1000U);
    LoaderSingle_Trigger(&s, LOADER_SINGLE_STEP_RAD, 1010U);
    LoaderSingle_Trigger(&s, LOADER_SINGLE_STEP_RAD, 1020U);
    CHECK(Near(s.remaining_rad, 2.0f * LOADER_SINGLE_STEP_RAD, 0.0001f));

    /* Timeout aborts cleanly */
    CHECK(Near(LoaderSingle_CalcVel(&s, LOADER_SINGLE_KP_DEFAULT, LOADER_SINGLE_MAX_VEL_RAD_S,
                                    LOADER_SINGLE_MIN_VEL_RAD_S, LOADER_SINGLE_STOP_TOL_RAD,
                                    LOADER_SINGLE_TIMEOUT_MS, 1020U + LOADER_SINGLE_TIMEOUT_MS), 0.0f, 0.0001f));
    CHECK(!s.active);
}

static void TestLinearRamp(void)
{
    ChassisLinearRamp_t ramp = {0};
    ChassisCommandInputs_t in = ValidInputs();
    ChassisCommandOutput_t out;

    /* 1. 加速斜坡：满杆向前，每 100ms 递增 350 mm/s (accel=3500 mm/s^2) */
    in.left_y = 660;
    ChassisCommand_Build(&in, &out);
    ChassisCommand_ApplyLinearRamp(&ramp, &out, 0.1f, 3500.0f, 8000.0f);
    CHECK(Near(out.vx_mm_s, 350.0f, 0.01f) && Near(out.vy_mm_s, 0.0f, 0.01f));

    ChassisCommand_Build(&in, &out);
    ChassisCommand_ApplyLinearRamp(&ramp, &out, 0.1f, 3500.0f, 8000.0f);
    CHECK(Near(out.vx_mm_s, 700.0f, 0.01f));

    /* 2. 减速斜坡：松杆归零，按 decel=8000 mm/s^2 快速制动（0.05s 减 400） */
    in.left_y = 0;
    ChassisCommand_Build(&in, &out);
    ChassisCommand_ApplyLinearRamp(&ramp, &out, 0.05f, 3500.0f, 8000.0f);
    CHECK(Near(out.vx_mm_s, 300.0f, 0.01f));

    ChassisCommand_Build(&in, &out);
    ChassisCommand_ApplyLinearRamp(&ramp, &out, 0.05f, 3500.0f, 8000.0f);
    CHECK(Near(out.vx_mm_s, 0.0f, 0.01f));

    /* 3. 2D 矢量等比斜坡：对角满推，矢量变化量 <= accel * dt */
    in.left_x = -660;
    in.left_y = 660;
    ChassisCommand_Build(&in, &out);
    ChassisCommand_ApplyLinearRamp(&ramp, &out, 0.1f, 3500.0f, 8000.0f);
    const float diag_expected = 350.0f / sqrtf(2.0f);
    CHECK(Near(out.vx_mm_s, diag_expected, 0.05f) && Near(out.vy_mm_s, diag_expected, 0.05f));

    /* 4. 急停/失能立即清零斜坡状态，恢复后从 0 重新起坡 */
    in.rc_estop = 1U;
    ChassisCommand_Build(&in, &out);
    ChassisCommand_ApplyLinearRamp(&ramp, &out, 0.1f, 3500.0f, 8000.0f);
    CHECK(out.vx_mm_s == 0.0f && out.vy_mm_s == 0.0f);
    CHECK(ramp.vx_mm_s == 0.0f && ramp.vy_mm_s == 0.0f);

    /* 5. accel <= 0 时关闭斜坡直通 */
    in.rc_estop = 0U;
    in.left_x = 0;
    in.left_y = 660;
    ChassisCommand_Build(&in, &out);
    ChassisCommand_ApplyLinearRamp(&ramp, &out, 0.1f, 0.0f, 8000.0f);
    CHECK(Near(out.vx_mm_s, BOARD_CHASSIS_MAX_LINEAR_MM_S, 0.01f));
}

int main(void)
{
    TestFoldYaw();
    TestLoaderSingleStep();
    TestVT03();
    CHECK(ChassisCommand_GetVehicleOwner(VEHICLE_MODE_LINKED_ROTATE) == VEHICLE_OWNER_LINKED);
    TestLinkedDrive();
    TestInactiveOrUnsafeMatrix();
    TestStickMappingDeadbandAndSaturation();
    TestLinearRamp();
    TestModeSelectionFollowManualAndSpin();
    TestSpinLatchHysteresis();
    TestUnifiedVehicleModeOwnership();
    TestRawRcPassthroughClampAndNoDeadband();
    TestProtocolGoldenVectorsFromBothSides();
    printf("Summary: %d checks, %d failed\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
