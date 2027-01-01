#include "chassis_command.h"

#include <math.h>

#include "board_comm_config.h"
#include "board_comm_protocol.h"

static float ChassisCommand_ClampStick(int16_t raw)
{
    if (raw > BOARD_CHASSIS_STICK_DEADBAND)
    {
        int16_t value = raw;
        if (value > (int16_t)BOARD_CHASSIS_STICK_FULL_SCALE)
        {
            value = (int16_t)BOARD_CHASSIS_STICK_FULL_SCALE;
        }
        return (float)value;
    }
    if (raw < -BOARD_CHASSIS_STICK_DEADBAND)
    {
        int16_t value = raw;
        if (value < -(int16_t)BOARD_CHASSIS_STICK_FULL_SCALE)
        {
            value = -(int16_t)BOARD_CHASSIS_STICK_FULL_SCALE;
        }
        return (float)value;
    }
    return 0.0f;
}

/* 0x316 原始摇杆：只做 [-660,+660] 限幅，不加死区、不换算单位、不改符号（右/上已为正）。 */
static int16_t ChassisCommand_ClampRawChannel(int16_t raw)
{
    if (raw > (int16_t)BOARD_CHASSIS_STICK_FULL_SCALE)
    {
        return (int16_t)BOARD_CHASSIS_STICK_FULL_SCALE;
    }
    if (raw < -(int16_t)BOARD_CHASSIS_STICK_FULL_SCALE)
    {
        return -(int16_t)BOARD_CHASSIS_STICK_FULL_SCALE;
    }
    return raw;
}

VehicleControlOwner_e ChassisCommand_GetVehicleOwner(VehicleMode_e mode)
{
    switch (mode)
    {
        case VEHICLE_MODE_GIMBAL_SAFE_HOLD:
            return VEHICLE_OWNER_GIMBAL;
        case VEHICLE_MODE_GIMBAL_MANUAL_FOLD:
            return VEHICLE_OWNER_CHASSIS;
        case VEHICLE_MODE_LINKED_ROTATE:
        case VEHICLE_MODE_GIMBAL_MANUAL_DEPLOY:
        case VEHICLE_MODE_GIMBAL_FRICTION_DEPLOY:
        case VEHICLE_MODE_GIMBAL_AUTO_AIM:
        case VEHICLE_MODE_CHASSIS_DRIVE:
            return VEHICLE_OWNER_LINKED;
        default:
            return VEHICLE_OWNER_NONE;
    }
}

void ChassisCommand_Build(const ChassisCommandInputs_t *in, ChassisCommandOutput_t *out)
{
    if (in == 0 || out == 0)
    {
        return;
    }

    ChassisCommandOutput_t result = {0};
    result.mode = BOARD_CHASSIS_MODE_ZERO_FORCE;
    result.rc_online = in->rc_online ? 1U : 0U;
    result.yaw_valid = in->yaw_valid ? 1U : 0U;
    result.imu_valid = in->imu_valid ? 1U : 0U;
    result.interlock = in->interlock_ok ? 1U : 0U;
    result.linked = in->linked;
    result.auto_aim = (in->rc_online && in->gimbal_ready && in->auto_aim) ? 1U : 0U;
    result.estop = (in->rc_online && in->rc_estop) ? 1U : 0U;
    result.yaw_offset_rad = in->yaw_offset_rad;
    result.yaw_rel_speed_rad_s = in->yaw_rel_speed_rad_s;
    result.yaw_imu_speed_rad_s = in->yaw_imu_speed_rad_s;
    result.raw_valid = in->rc_online ? 1U : 0U;
    for (unsigned int i = 0U; i < 4U; ++i)
    {
        result.raw_ch[i] = in->rc_online ? ChassisCommand_ClampRawChannel(in->raw_ch[i]) : 0;
    }

    if (!in->rc_online || in->rc_estop || !in->gimbal_ready || in->spin_request > 1U)
    {
        *out = result;
        return;
    }
    const float x = ChassisCommand_ClampStick(in->left_x) / BOARD_CHASSIS_STICK_FULL_SCALE;
    const float y = ChassisCommand_ClampStick(in->left_y) / BOARD_CHASSIS_STICK_FULL_SCALE;

    /*
     * 先按遥控器输入生成“请求值”，便于台架在电机/IMU/Yaw 尚未就绪时仍能从 F405 的
     * g_board_comm_rx.remote_* 读出摇杆对应的控制量；是否允许真正运动由下面的 enable 决定。
     */
    result.vx_mm_s = y * BOARD_CHASSIS_MAX_LINEAR_MM_S;   /* 摇杆向上为正 -> 云台/车体前方 */
    result.vy_mm_s = -x * BOARD_CHASSIS_MAX_LINEAR_MM_S;  /* 摇杆向右为正 -> 底盘右移，vy 为负 */

    const float rotate = ChassisCommand_ClampStick(in->right_x) / BOARD_CHASSIS_STICK_FULL_SCALE;

    if (in->chassis_lock != 0U)
    {
        /* 原地锁死底盘：下发 NO_FOLLOW + 零速度并保持使能，linked=1 屏蔽 F405 0x316 原始摇杆，由 3508 位置环驻车锁轮。 */
        result.mode = BOARD_CHASSIS_MODE_NO_FOLLOW;
        result.linked = 1U;
        result.vx_mm_s = 0.0f;
        result.vy_mm_s = 0.0f;
        result.wz_rad_s = 0.0f;
    }
    else if (in->body_debug != 0U)
    {
        /* 折叠趴下模式：车体系控制，右摇杆横向控底盘旋转，不依赖 FOLLOW PID。 */
        result.mode = BOARD_CHASSIS_MODE_BODY_DEBUG;
        result.wz_rad_s = -rotate * BOARD_CHASSIS_MANUAL_WZ_RAD_S;
    }
    else if (in->no_follow != 0U)
    {
        /* 云台底盘独立测试模式：NO_FOLLOW 纯云台系平移，不主动旋转底盘。 */
        result.mode = BOARD_CHASSIS_MODE_NO_FOLLOW;
        result.wz_rad_s = 0.0f;
    }
    else if (in->spin_request != 0U)
    {
        result.mode = BOARD_CHASSIS_MODE_ROTATE;
        result.wz_rad_s = BOARD_CHASSIS_SPIN_WZ_RAD_S;
    }
    else if (!in->linked && ChassisCommand_ClampStick(in->right_x) != 0.0f)
    {
        /* 右摇杆横向：右推为正 -> 底盘顺时针旋转，wz 为负。 */
        result.mode = BOARD_CHASSIS_MODE_NO_FOLLOW;
        result.wz_rad_s = -rotate * BOARD_CHASSIS_MANUAL_WZ_RAD_S;
    }
    else
    {
        result.mode = BOARD_CHASSIS_MODE_FOLLOW;
        result.wz_rad_s = 0.0f;
    }
    /* 只有云台/底盘反馈全部新鲜有效且机械联锁允许时，才把 ENABLE 置 1。 */
    result.enable = (in->yaw_valid && in->imu_valid && in->interlock_ok) ? 1U : 0U;
    *out = result;
}

void ChassisCommand_ResetLinearRamp(ChassisLinearRamp_t *state)
{
    if (state == 0)
    {
        return;
    }
    state->vx_mm_s = 0.0f;
    state->vy_mm_s = 0.0f;
}

void ChassisCommand_ApplyLinearRamp(ChassisLinearRamp_t *state,
                                    ChassisCommandOutput_t *cmd,
                                    float dt_s,
                                    float accel_mm_s2,
                                    float decel_mm_s2)
{
    if (state == 0 || cmd == 0)
    {
        return;
    }

    if (!cmd->enable || cmd->estop || !cmd->rc_online ||
        cmd->mode == BOARD_CHASSIS_MODE_ZERO_FORCE)
    {
        ChassisCommand_ResetLinearRamp(state);
        return;
    }

    if (!isfinite(state->vx_mm_s) || !isfinite(state->vy_mm_s))
    {
        ChassisCommand_ResetLinearRamp(state);
    }

    const float target_vx = isfinite(cmd->vx_mm_s) ? cmd->vx_mm_s : 0.0f;
    const float target_vy = isfinite(cmd->vy_mm_s) ? cmd->vy_mm_s : 0.0f;

    if (!isfinite(dt_s) || dt_s <= 0.0f)
    {
        cmd->vx_mm_s = state->vx_mm_s;
        cmd->vy_mm_s = state->vy_mm_s;
        return;
    }

    const float cur_mag_sq = state->vx_mm_s * state->vx_mm_s + state->vy_mm_s * state->vy_mm_s;
    const float tgt_mag_sq = target_vx * target_vx + target_vy * target_vy;
    const float dot = state->vx_mm_s * target_vx + state->vy_mm_s * target_vy;
    const uint8_t is_decel = (tgt_mag_sq < cur_mag_sq) || (dot < 0.0f);
    const float rate = is_decel ? decel_mm_s2 : accel_mm_s2;

    if (!isfinite(rate) || rate <= 0.0f)
    {
        state->vx_mm_s = target_vx;
        state->vy_mm_s = target_vy;
        cmd->vx_mm_s = target_vx;
        cmd->vy_mm_s = target_vy;
        return;
    }

    const float dvx = target_vx - state->vx_mm_s;
    const float dvy = target_vy - state->vy_mm_s;
    const float dist = sqrtf(dvx * dvx + dvy * dvy);
    const float max_step = rate * dt_s;

    if (dist <= max_step || dist <= 1e-6f)
    {
        state->vx_mm_s = target_vx;
        state->vy_mm_s = target_vy;
    }
    else
    {
        const float scale = max_step / dist;
        state->vx_mm_s += dvx * scale;
        state->vy_mm_s += dvy * scale;
    }

    cmd->vx_mm_s = state->vx_mm_s;
    cmd->vy_mm_s = state->vy_mm_s;
}

uint8_t ChassisCommand_UpdateSpinLatch(uint8_t latched, int16_t wheel, uint8_t active)
{
    if (!active)
    {
        return 0U;
    }
    int32_t magnitude = wheel;
    if (magnitude < 0)
    {
        magnitude = -magnitude;
    }
    if (!latched)
    {
        return (magnitude >= BOARD_CHASSIS_SPIN_ENGAGE) ? 1U : 0U;
    }
    return (magnitude <= BOARD_CHASSIS_SPIN_RELEASE) ? 0U : 1U;
}
