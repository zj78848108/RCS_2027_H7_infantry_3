#include "shoot.h"
#include "loader_step.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "dm_motor.h"
#include "gimbal.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "math_utils.h"
#include "bsp_uart.h"

#include "ramp.h"
#include <math.h>
#include <stdlib.h>

#define FRICTION_FIXED_TARGET_SPEED 37000.0f
#define FRICTION_RAMP_STEP 4.0f
#define FRICTION_TEST_ACCEL_DEG_S_PER_MS 8.0f
#define FRICTION_TEST_DECEL_DEG_S_PER_MS 25.0f /* 快速斜坡反拖刹停：37000 -> 0 约 1.48s */
#define FRICTION_FEEDBACK_TIMEOUT_MS 30U
#define FRICTION_STOP_SPEED_DEG_S 180.0f /* 停稳判定阈值：180 deg/s = 30 RPM */
#define FRICTION_STOP_SETTLE_MS 50U
#define FRICTION_READY_ENTER_RATIO 0.90f /* 达到目标转速 90% 进入就绪 */
#define FRICTION_READY_EXIT_RATIO  0.75f /* 低于目标转速 75% 迟滞退出就绪 */
#define FRICTION_FF_MAX_CURRENT    6000.0f
#define LOADER_JOG_TIMEOUT_MS 30U
#define LOADER_JOG_STALL_SPEED_RAD_S 2.0f
#define LOADER_JOG_STALL_TORQUE_NM 1.5f
#define LOADER_JOG_STALL_TIME_MS 500U
#define LOADER_JOG_UNJAM_REVERSE_VEL_RAD_S 3.0f /* 堵转自动反转退弹速度 (+vel, 与 SUPPLY 一致) */
#define LOADER_JOG_UNJAM_REVERSE_TIME_MS 200U /* 堵转自动反转退弹持续时间 (ms) */

/* 当前实物为与 Yaw 共用 FDCAN1 的 DM4310，旧 DJI 拨盘路径禁用。 */
#define LOADER_LEGACY_M2006_ENABLE 0

/* 调参器写 request，只有任务可更新实际选轮。0xff 表示没有待处理请求。 */
enum { WHEEL_BOTH = 0, WHEEL_LEFT = 1, WHEEL_RIGHT = 2, WHEEL_NO_REQUEST = 0xff };
volatile uint8_t g_friction_test_wheel_request = WHEEL_NO_REQUEST;
volatile uint8_t g_friction_test_wheel = WHEEL_BOTH;

/* 摩擦轮在线调参变量与前馈（Watch / 调试器可实时修改，前馈默认 0 保持原闭环行为） */
volatile float g_friction_target_speed_deg_s = FRICTION_FIXED_TARGET_SPEED;
volatile float g_friction_accel_deg_s_per_ms = FRICTION_TEST_ACCEL_DEG_S_PER_MS;
volatile float g_friction_decel_deg_s_per_ms = FRICTION_TEST_DECEL_DEG_S_PER_MS;
volatile uint8_t g_friction_ff_enable = 1U;
volatile float g_friction_kv_ff = 0.003f; /* 粘滞/风阻前馈: C620 电流指令 / (deg/s) */
volatile float g_friction_kc_ff = 0.0f; /* 库仑静摩擦前馈: C620 电流指令 */
volatile float g_friction_ka_ff = 0.0f; /* 转动惯量加速度前馈: C620 电流指令 / (deg/s^2) */
volatile float g_friction_ff_cmd = 0.0f;

/* 拨弹轮 DM4310 单发/连发在线调参变量（一圈 12 发，单发默认步进 2*PI/12 = 0.5236 rad） */
volatile float g_loader_single_step_rad = LOADER_SINGLE_STEP_RAD;
volatile float g_loader_single_kp = LOADER_SINGLE_KP_DEFAULT;
volatile float g_loader_single_vel_rad_s = LOADER_SINGLE_MAX_VEL_RAD_S;
volatile float g_loader_burst_vel_rad_s = LOADER_SINGLE_MAX_VEL_RAD_S;
volatile uint8_t g_loader_single_active = 0U;
volatile float g_loader_single_remaining_rad = 0.0f;

static float s_friction_ff_l = 0.0f;
static float s_friction_ff_r = 0.0f;

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
DJIMotorInstance *friction_l, *friction_r;
#if !LOADER_LEGACY_M2006_ENABLE
static DM_Motor_Info_Typedef *loader_dm_motor;
static volatile uint8_t loader_jog_stall_latched;
static uint8_t loader_jog_stall_mask; /* bit1: 反转退弹(+vel)堵转锁存; 正转堵转优先触发自动反转 */
static uint8_t loader_jog_ready;
static uint8_t loader_jog_stall_timing;
static int8_t loader_jog_stall_dir;
static uint32_t loader_jog_stall_since_ms;
static uint8_t loader_jog_reversing;
static uint32_t loader_jog_reverse_since_ms;
static uint32_t loader_last_single_seq;
static LoaderSingleState loader_single_state;
#endif
// static servo_instance *lid; 需要增加弹舱盖

Publisher_t *shoot_pub;
Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
Subscriber_t *shoot_sub;
Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

static void Shoot_ResetPIDInstance(PIDInstance *pid, float cur_measure)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pid->Measure = cur_measure;
    pid->Last_Measure = cur_measure;
    pid->Err = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_ITerm = 0.0f;
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Output = 0.0f;
    pid->Last_Output = 0.0f;
    pid->Last_Dout = 0.0f;
    (void)DWT_GetDeltaT(&pid->DWT_CNT);
    __set_PRIMASK(primask);
}

static void Shoot_ResetFrictionPID(DJIMotorInstance *motor)
{
    if (motor == NULL)
    {
        return;
    }
    Shoot_ResetPIDInstance(&motor->motor_controller.speed_PID, motor->measure.speed_aps);
    Shoot_ResetPIDInstance(&motor->motor_controller.current_PID, (float)motor->measure.real_current);
}

void Shoot_RequestLoaderClearError(void)
{
#if !LOADER_LEGACY_M2006_ENABLE
    if (loader_dm_motor != NULL)
    {
        DM_Motor_Request_Clear_Error(loader_dm_motor);
    }
    loader_jog_stall_mask = 0U;
    loader_jog_stall_latched = 0U;
    loader_jog_stall_timing = 0U;
    loader_jog_stall_dir = 0;
    loader_jog_reversing = 0U;
    loader_jog_reverse_since_ms = 0U;
    LoaderSingle_Cancel(&loader_single_state);
    g_loader_single_active = 0U;
    g_loader_single_remaining_rad = 0.0f;
#endif
}

#if !LOADER_LEGACY_M2006_ENABLE
static void LoaderStopVelocityOnly(void)
{
    DM_Motor_Set_Velocity_Target(loader_dm_motor, 0.0f);
    loader_jog_stall_timing = 0U;
    loader_jog_stall_dir = 0;
    loader_jog_reversing = 0U;
}

static float Shoot_ClampFloat(float val, float min_val, float max_val)
{
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

static void LoaderUpdateManualJog(void)
{
    if (loader_dm_motor == NULL)
    {
        return;
    }

    /* 硬件使能/失能严格与三颗云台 DM4310 同源：
     * rc_estop == 1 (左 DOWN / 互锁 / IMU 异常) 一票否决强制 0xFD 脱力；
     * 遥控器离线时 (rc_estop == 0) 保留 g_gimbal_dm_bench_enable 供台架调试。 */
    const uint8_t enable_requested = ((g_friction_test_wheel == WHEEL_BOTH) &&
                                      (shoot_cmd_recv.loader_rc_estop == 0U) &&
                                      ((g_gimbal_dm_bench_enable != 0U) ||
                                       (shoot_cmd_recv.loader_dm_active != 0U)))
                                         ? 1U
                                         : 0U;
    DM_Motor_Set_Enable(loader_dm_motor, enable_requested);

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t last_feedback_ms = loader_dm_motor->Data.last_rx_ms;
    const uint32_t rx_count = loader_dm_motor->Data.rx_count;
    const uint8_t motor_state = loader_dm_motor->Data.State;
    const float motor_pos = loader_dm_motor->Data.Position;
    const float motor_vel = loader_dm_motor->Data.Velocity;
    const float motor_torque = loader_dm_motor->Data.Torque;
    __set_PRIMASK(primask);

    const uint32_t now_ms = HAL_GetTick();
    const bool motor_ready = (rx_count > 0U) &&
                             ((uint32_t)(now_ms - last_feedback_ms) <= LOADER_JOG_TIMEOUT_MS) &&
                             (motor_state == 1U) &&
                             isfinite(motor_pos) &&
                             isfinite(motor_vel) &&
                             isfinite(motor_torque);

    if (enable_requested == 0U)
    {
        loader_jog_ready = 0U;
        loader_jog_stall_mask = 0U;
        loader_jog_stall_latched = 0U;
        loader_last_single_seq = shoot_cmd_recv.loader_single_shot_seq;
        LoaderSingle_Reset(&loader_single_state);
        g_loader_single_active = 0U;
        g_loader_single_remaining_rad = 0.0f;
        LoaderStopVelocityOnly();
        return;
    }

    if (!motor_ready)
    {
        loader_jog_ready = 0U;
        loader_last_single_seq = shoot_cmd_recv.loader_single_shot_seq;
        LoaderSingle_Reset(&loader_single_state);
        g_loader_single_active = 0U;
        g_loader_single_remaining_rad = 0.0f;
        LoaderStopVelocityOnly();
        return;
    }

    (void)LoaderSingle_UpdatePos(&loader_single_state, motor_pos, loader_dm_motor->Param_Range.P_MAX);

    const float velocity_rad_s = shoot_cmd_recv.loader_jog_velocity_rad_s;
    const bool mode_valid = (shoot_cmd_recv.load_mode == LOAD_MANUAL_JOG ||
                             shoot_cmd_recv.load_mode == LOAD_1_BULLET ||
                             shoot_cmd_recv.load_mode == LOAD_BURSTFIRE ||
                             shoot_cmd_recv.load_mode == LOAD_REVERSE);
    if (!mode_valid ||
        shoot_cmd_recv.shoot_mode != SHOOT_OFF ||
        (uint32_t)(now_ms - shoot_cmd_recv.loader_jog_tick_ms) > LOADER_JOG_TIMEOUT_MS ||
        !isfinite(velocity_rad_s))
    {
        loader_jog_ready = 0U;
        loader_last_single_seq = shoot_cmd_recv.loader_single_shot_seq;
        LoaderSingle_Cancel(&loader_single_state);
        g_loader_single_active = 0U;
        g_loader_single_remaining_rad = 0.0f;
        LoaderStopVelocityOnly();
        return;
    }

    const bool friction_cmd_on = (shoot_cmd_recv.friction_mode == FRICTION_DR16_TEST);
    const bool friction_fb_fresh = ((uint32_t)(now_ms - shoot_feedback_data.friction_feedback_tick_ms) <= FRICTION_FEEDBACK_TIMEOUT_MS);
    const bool forward_permitted = friction_fb_fresh && friction_cmd_on && (shoot_feedback_data.friction_ready != 0U);
    const bool reverse_permitted = friction_fb_fresh && (shoot_cmd_recv.friction_mode == FRICTION_OFF) &&
                                   (shoot_feedback_data.friction_stopped != 0U);

    if (velocity_rad_s == 0.0f && !loader_single_state.active && loader_jog_reversing == 0U)
    {
        loader_jog_ready = 1U;
    }

    /* 消费点按单发序号边沿：摩擦轮未就绪或未解锁时直接丢弃，不缓存延迟误发 */
    const uint32_t cmd_seq = shoot_cmd_recv.loader_single_shot_seq;
    if (cmd_seq != loader_last_single_seq)
    {
        loader_last_single_seq = cmd_seq;
        if (loader_jog_ready != 0U &&
            forward_permitted &&
            velocity_rad_s == 0.0f &&
            (loader_jog_stall_mask & 1U) == 0U &&
            loader_jog_reversing == 0U)
        {
            const float step_rad = Shoot_ClampFloat(g_loader_single_step_rad, 0.05f, PI);
            LoaderSingle_Trigger(&loader_single_state, step_rad, now_ms);
        }
    }

    /* 进入连发或手动退弹时立即接管，取消剩余单发步进 */
    if (velocity_rad_s != 0.0f)
    {
        LoaderSingle_Cancel(&loader_single_state);
    }

    if (!forward_permitted)
    {
        LoaderSingle_Cancel(&loader_single_state);
        if (velocity_rad_s <= 0.0f)
        {
            g_loader_single_active = 0U;
            g_loader_single_remaining_rad = 0.0f;
            LoaderStopVelocityOnly();
            return;
        }
    }

    /* 正转堵转后进入自动反转退弹阶段：固定 +3.0 rad/s 反转 200ms */
    if (loader_jog_reversing != 0U)
    {
        if (velocity_rad_s > 0.0f)
        {
            /* 操作手主动切回手动反转时，退出自动反转状态机并直接执行手动反转 */
            loader_jog_reversing = 0U;
            loader_jog_stall_timing = 0U;
            loader_jog_stall_dir = 0;
        }
        else if (!forward_permitted)
        {
            g_loader_single_active = 0U;
            g_loader_single_remaining_rad = 0.0f;
            LoaderStopVelocityOnly();
            return;
        }
        else if ((uint32_t)(now_ms - loader_jog_reverse_since_ms) < LOADER_JOG_UNJAM_REVERSE_TIME_MS)
        {
            g_loader_single_active = 0U;
            g_loader_single_remaining_rad = 0.0f;
            DM_Motor_Set_Velocity_Target(loader_dm_motor, LOADER_JOG_UNJAM_REVERSE_VEL_RAD_S);
            return;
        }
        else
        {
            loader_jog_reversing = 0U;
            loader_jog_stall_timing = 0U;
            loader_jog_stall_dir = 0;
        }
    }

    float desired_vel = velocity_rad_s;
    if (desired_vel == 0.0f && loader_single_state.active)
    {
        const float kp = Shoot_ClampFloat(g_loader_single_kp, 1.0f, 80.0f);
        const float max_vel = Shoot_ClampFloat(g_loader_single_vel_rad_s, 1.0f, -LOADER_JOG_MIN_VELOCITY_RAD_S);
        const float min_vel = (LOADER_SINGLE_MIN_VEL_RAD_S < max_vel) ? LOADER_SINGLE_MIN_VEL_RAD_S : max_vel;
        desired_vel = LoaderSingle_CalcVel(&loader_single_state, kp, max_vel, min_vel,
                                           LOADER_SINGLE_STOP_TOL_RAD, LOADER_SINGLE_TIMEOUT_MS, now_ms);
    }

    g_loader_single_active = loader_single_state.active ? 1U : 0U;
    g_loader_single_remaining_rad = loader_single_state.active ? loader_single_state.remaining_rad : 0.0f;

    if (desired_vel == 0.0f)
    {
        loader_jog_ready = 1U;
        LoaderStopVelocityOnly();
        return;
    }

    const bool is_forward_feed = (desired_vel < 0.0f);
    const uint8_t dir_bit = is_forward_feed ? 1U : 2U;
    const int8_t req_dir = is_forward_feed ? -1 : 1;

    if (loader_jog_ready == 0U || (loader_jog_stall_mask & dir_bit) != 0U)
    {
        LoaderSingle_Cancel(&loader_single_state);
        g_loader_single_active = 0U;
        g_loader_single_remaining_rad = 0.0f;
        LoaderStopVelocityOnly();
        return;
    }

    /* 手动退弹只允许双轮停稳后执行。正向堵转解堵仍走下方独立逻辑。 */
    if ((is_forward_feed && !forward_permitted) ||
        (!is_forward_feed && !reverse_permitted))
    {
        LoaderSingle_Cancel(&loader_single_state);
        g_loader_single_active = 0U;
        g_loader_single_remaining_rad = 0.0f;
        LoaderStopVelocityOnly();
        return;
    }

    if (fabsf(motor_vel) < LOADER_JOG_STALL_SPEED_RAD_S &&
        fabsf(motor_torque) > LOADER_JOG_STALL_TORQUE_NM)
    {
        if (loader_jog_stall_timing == 0U || loader_jog_stall_dir != req_dir)
        {
            loader_jog_stall_timing = 1U;
            loader_jog_stall_dir = req_dir;
            loader_jog_stall_since_ms = now_ms;
        }
        else if ((uint32_t)(now_ms - loader_jog_stall_since_ms) >= LOADER_JOG_STALL_TIME_MS)
        {
            if (is_forward_feed)
            {
                /* 正转拨弹堵转（单发或连发）：取消当前单发并触发自动反转退弹，不锁死正转 */
                LoaderSingle_Cancel(&loader_single_state);
                g_loader_single_active = 0U;
                g_loader_single_remaining_rad = 0.0f;
                loader_jog_reversing = 1U;
                loader_jog_reverse_since_ms = now_ms;
                loader_jog_stall_timing = 0U;
                loader_jog_stall_dir = 0;
                DM_Motor_Set_Velocity_Target(loader_dm_motor, LOADER_JOG_UNJAM_REVERSE_VEL_RAD_S);
                return;
            }
            /* 手动反转退弹自身也持续堵转 500ms：安全锁存反转方向并停转 */
            loader_jog_stall_mask |= dir_bit;
            loader_jog_stall_latched = (loader_jog_stall_mask != 0U) ? 1U : 0U;
            LoaderStopVelocityOnly();
            return;
        }
    }
    else
    {
        loader_jog_stall_timing = 0U;
        loader_jog_stall_dir = 0;
    }

    const float cmd_vel = Shoot_ClampFloat(desired_vel, LOADER_JOG_MIN_VELOCITY_RAD_S, LOADER_JOG_MAX_VELOCITY_RAD_S);
    DM_Motor_Set_Velocity_Target(loader_dm_motor, cmd_vel);
}
#endif

static void FrictionDriveWheel(DJIMotorInstance *motor, bool active, float ref)
{
    DJIMotorSetRef(motor, active ? ref : 0.0f);
    if (active)
        DJIMotorEnable(motor);
    else
    {
        DJIMotorStop(motor);
        Shoot_ResetFrictionPID(motor);
    }
}

static void FrictionUpdate(void)
{
    static float ramp_ref_deg_s;
    static float prev_ramp_ref_deg_s;
    static uint32_t last_update_ms;
    static uint32_t stopped_since_ms;
    static uint8_t stopped_timing;
    static uint8_t dr16_test_active;
    static uint8_t last_dr16_test_requested;
    static uint8_t friction_ready_latched;

    const float cmd_target_speed = Shoot_ClampFloat(g_friction_target_speed_deg_s, 0.0f, 60000.0f);
    const float cmd_accel = Shoot_ClampFloat(g_friction_accel_deg_s_per_ms, 1.0f, 100.0f);
    const float cmd_decel = Shoot_ClampFloat(g_friction_decel_deg_s_per_ms, 1.0f, 100.0f);
    const float ready_enter_speed = cmd_target_speed * FRICTION_READY_ENTER_RATIO;
    const float ready_exit_speed = cmd_target_speed * FRICTION_READY_EXIT_RATIO;

    const uint8_t left_received = friction_l->feedback_received;
    const uint8_t right_received = friction_r->feedback_received;
    const uint32_t left_feedback_ms = friction_l->last_feedback_ms;
    const uint32_t right_feedback_ms = friction_r->last_feedback_ms;
    const uint32_t now_ms = HAL_GetTick();
    const uint32_t elapsed_ms = now_ms - last_update_ms;
    last_update_ms = now_ms;

    const bool feedback_fresh = (left_received != 0U) && (right_received != 0U) &&
        ((uint32_t)(now_ms - left_feedback_ms) <= FRICTION_FEEDBACK_TIMEOUT_MS) &&
        ((uint32_t)(now_ms - right_feedback_ms) <= FRICTION_FEEDBACK_TIMEOUT_MS);
    const bool wheels_slow = feedback_fresh &&
        (fabsf(friction_l->measure.speed_aps) <= FRICTION_STOP_SPEED_DEG_S) &&
        (fabsf(friction_r->measure.speed_aps) <= FRICTION_STOP_SPEED_DEG_S);

    const bool dr16_test_permitted = (shoot_cmd_recv.shoot_mode == SHOOT_OFF) &&
        (shoot_cmd_recv.friction_test_ramp_allowed != 0U) && feedback_fresh &&
        ((uint32_t)(now_ms - shoot_cmd_recv.friction_test_tick_ms) <= FRICTION_FEEDBACK_TIMEOUT_MS);
    const bool dr16_test_requested = dr16_test_permitted &&
        (shoot_cmd_recv.friction_mode == FRICTION_DR16_TEST);
    /* 运行中请求直接丢弃，不能留到下次停车自动生效。 */
    const uint8_t request = g_friction_test_wheel_request;
    if (request != WHEEL_NO_REQUEST)
    {
        if (request <= WHEEL_RIGHT && shoot_cmd_recv.shoot_mode == SHOOT_OFF &&
            shoot_cmd_recv.friction_mode == FRICTION_OFF && wheels_slow &&
            shoot_feedback_data.friction_stopped && ramp_ref_deg_s == 0.0f &&
            !dr16_test_active && elapsed_ms <= FRICTION_FEEDBACK_TIMEOUT_MS)
        {
            g_friction_test_wheel = request;
        }
        g_friction_test_wheel_request = WHEEL_NO_REQUEST;
    }
    const uint8_t wheel = g_friction_test_wheel;
    const bool legacy_enabled = (shoot_cmd_recv.shoot_mode == SHOOT_ON) && wheel == WHEEL_BOTH;

    if (dr16_test_requested)
    {
        dr16_test_active = 1U;
    }
    else if (!dr16_test_permitted)
    {
        dr16_test_active = 0U;
    }

    /* 从运行切入反拖刹停瞬间清零 PID 残余积分，防止正向 Iout 抵消制动 */
    const bool entering_dr16_brake = (last_dr16_test_requested != 0U) && !dr16_test_requested;
    last_dr16_test_requested = dr16_test_requested ? 1U : 0U;
    if (entering_dr16_brake)
    {
        Shoot_ResetFrictionPID(friction_l);
        Shoot_ResetFrictionPID(friction_r);
    }

    bool brake_hold_off = false;
    if (dr16_test_active != 0U)
    {
        const float target_deg_s = dr16_test_requested ? cmd_target_speed : 0.0f;
        if (!dr16_test_requested && wheels_slow)
        {
            /* 实测已低于停稳阈值时立即撤掉速度给定并断力等待 settle，防止反拖超调/积分重带转 */
            ramp_ref_deg_s = 0.0f;
            brake_hold_off = true;
        }
        else
        {
            const float rate = (target_deg_s > ramp_ref_deg_s) ? cmd_accel : cmd_decel;
            const float ramp_step = rate * (float)((elapsed_ms <= 20U) ? elapsed_ms : 20U);
            ramp_ref_deg_s = f_Ramp_Calc(ramp_ref_deg_s, target_deg_s, ramp_step);
        }
    }
    else if (legacy_enabled)
    {
        const float target_deg_s = (shoot_cmd_recv.friction_mode == FRICTION_ON) ? cmd_target_speed : 0.0f;
        ramp_ref_deg_s = f_Ramp_Calc(ramp_ref_deg_s, target_deg_s, FRICTION_RAMP_STEP);
    }
    else
    {
        ramp_ref_deg_s = 0.0f;
    }

    /* 双轮就绪判定（带符号方向校验 + 迟滞防抖：左正、右负） */
    if (wheel == WHEEL_BOTH && dr16_test_requested && feedback_fresh && cmd_target_speed > 0.0f)
    {
        const float left_spd = friction_l->measure.speed_aps;
        const float right_spd = -friction_r->measure.speed_aps;
        if (friction_ready_latched == 0U)
        {
            if (left_spd >= ready_enter_speed &&
                right_spd >= ready_enter_speed)
            {
                friction_ready_latched = 1U;
            }
        }
        else if (left_spd < ready_exit_speed ||
                 right_spd < ready_exit_speed)
        {
            friction_ready_latched = 0U;
        }
    }
    else
    {
        friction_ready_latched = 0U;
    }

    if (!dr16_test_requested && ramp_ref_deg_s == 0.0f && wheels_slow)
    {
        if (stopped_timing == 0U)
        {
            stopped_since_ms = now_ms;
            stopped_timing = 1U;
        }
    }
    else
    {
        stopped_timing = 0U;
    }

    shoot_feedback_data.friction_stopped = (stopped_timing != 0U) &&
        ((uint32_t)(now_ms - stopped_since_ms) >= FRICTION_STOP_SETTLE_MS);
    shoot_feedback_data.friction_ready = friction_ready_latched;
    shoot_feedback_data.friction_feedback_tick_ms = now_ms;
    if (shoot_feedback_data.friction_stopped != 0U)
    {
        dr16_test_active = 0U;
    }

    const bool motors_active = legacy_enabled || (dr16_test_active != 0U && !brake_hold_off);
    float ff_cmd = 0.0f;
    if (motors_active && g_friction_ff_enable != 0U)
    {
        const uint32_t dt_ms = (elapsed_ms == 0U) ? 1U : ((elapsed_ms <= 20U) ? elapsed_ms : 20U);
        const float accel_deg_s2 = (ramp_ref_deg_s - prev_ramp_ref_deg_s) / ((float)dt_ms * 0.001f);
        const float kv = Shoot_ClampFloat(g_friction_kv_ff, 0.0f, 0.5f);
        const float kc = Shoot_ClampFloat(g_friction_kc_ff, 0.0f, 3000.0f);
        const float ka = Shoot_ClampFloat(g_friction_ka_ff, 0.0f, 0.5f);
        ff_cmd = kv * ramp_ref_deg_s +
                 kc * tanhf(ramp_ref_deg_s / 500.0f) +
                 ka * accel_deg_s2;
        ff_cmd = Shoot_ClampFloat(ff_cmd, -FRICTION_FF_MAX_CURRENT, FRICTION_FF_MAX_CURRENT);
    }
    prev_ramp_ref_deg_s = ramp_ref_deg_s;
    g_friction_ff_cmd = ff_cmd;
    const bool left_on = motors_active && (wheel == WHEEL_BOTH || wheel == WHEEL_LEFT);
    const bool right_on = motors_active && (wheel == WHEEL_BOTH || wheel == WHEEL_RIGHT);
    s_friction_ff_l = left_on ? ff_cmd : 0.0f;
    s_friction_ff_r = right_on ? -ff_cmd : 0.0f; /* 右轮安装反向，前馈在反向后叠加 */
    FrictionDriveWheel(friction_l, left_on, ramp_ref_deg_s);
    FrictionDriveWheel(friction_r, right_on, ramp_ref_deg_s);
}

#if LOADER_LEGACY_M2006_ENABLE
#define LOADER_AUTOSTEP_TEST_ENABLE 0
#define LOADER_AUTOSTEP_PERIOD_MS 1500U
#define LOADER_AUTOSTEP_BULLET_COUNT 1.0f
static DJIMotorInstance *loader;

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;
static uint8_t last_load_mode = LOAD_STOP;    // 记录上一次的拨弹模式，用于检测边沿
float loader_target_angle = 0;         // 记录拨盘的绝对目标角度
static uint32_t last_loader_pid_upload_ms = 0;
static uint8_t loader_autostep_initialized = 0;
static uint32_t next_loader_autostep_ms = 0;
static uint8_t loader_target_initialized = 0;
static uint32_t last_loader_ctrl_ms = 0;

static float LoaderGetSingleBulletMotorDeltaAngle(void)
{
    return ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
}

static float LoaderGetContinuousMotorSpeedDegPerSec(float shoot_rate)
{
    return shoot_rate * LoaderGetSingleBulletMotorDeltaAngle();
}
#endif
		
void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hfdcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 8.0f,
                .Ki = 0.6f,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit | PID_OutputFilter,
                .IntegralLimit = 1500,
                .MaxOut = 15000,
                .DeadBand = 0.0f,
                .Output_LPF_RC = 0.004f,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_feedforward_ptr = &s_friction_ff_l,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 1,
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 2; // 右摩擦轮,改txid和方向就行
    friction_config.controller_param_init_config.current_feedforward_ptr = &s_friction_ff_r;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

#if !LOADER_LEGACY_M2006_ENABLE
    DM_Motor_Init_Config_s loader_config = {
        .motor_type = DM4310,
        .control_mode = VELOCITY,
        .can_init_config = {
            .can_handle = GIMBAL_YAW_CAN_HANDLE,
            .tx_id = 0x09U,
            .rx_id = 0x09U,
        },
    };
    loader_dm_motor = DM_Motor_Init(&loader_config);
    loader_dm_motor->AutoClearError = 1U; /* 与其余三颗云台 DM4310 保持一致 */
#endif

#if LOADER_LEGACY_M2006_ENABLE
    // 旧版 M2006 拨盘配置。
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hfdcan2,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 50, // 10
                .Ki = 0.02,
                .Kd = 0,
				.DeadBand = 0,
				.Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 150,
                .MaxOut = 35000,
            },
            .speed_PID = {
                .Kp = 4.5, // 10
                .Ki = 8, // 1
                .Kd = 0.02,
								.DeadBand = 1,//5
                .Improve = PID_OutputFilter | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5000,
                .MaxOut = 8000,
                .Output_LPF_RC = 0.03f,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 8000,
//						.angle_PID = {
//                .Kp = 25, // 8
//                .Ki = 0,
//                .Kd = 0.05,
//                .DeadBand = 0.1,
//                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
//                .IntegralLimit = 150,

//                .MaxOut = 500,
//            },
//            .speed_PID = {
//                .Kp = 100,  // 50
//                .Ki = 150, // 200
//                .Kd = 0,
//                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
//                .IntegralLimit = 5000,
//                .MaxOut = 10000,
//							  .DeadBand = 0,
//            },
							
							
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP, // 保持当前位置,所有拨盘模式统一走角度闭环
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M2006 
    };
    loader = DJIMotorInit(&loader_config);
//    USART_PID_AutoTune_BindPrimaryPID(&loader->motor_controller.angle_PID);
//    USART_PID_AutoTune_BindSecondaryPID(&loader->motor_controller.speed_PID);
#endif

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
#if LOADER_LEGACY_M2006_ENABLE
    uint32_t now_ms;
    float loader_dt_s;
#endif
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
#if LOADER_LEGACY_M2006_ENABLE
    now_ms = (uint32_t)DWT_GetTimeline_ms();

    if (loader_target_initialized == 0U)
    {
        loader_target_angle = loader->measure.total_angle;
        last_loader_ctrl_ms = now_ms;
        loader_target_initialized = 1U;
    }

    loader_dt_s = (float)(now_ms - last_loader_ctrl_ms) * 0.001f;
    if (loader_dt_s < 0.0f)
    {
        loader_dt_s = 0.0f;
    }
    else if (loader_dt_s > 0.05f)
    {
        // 防止任务卡顿后一次性积分过大的目标角
        loader_dt_s = 0.05f;
    }
    last_loader_ctrl_ms = now_ms;
#endif

#if LOADER_LEGACY_M2006_ENABLE
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF || g_friction_test_wheel != WHEEL_BOTH)
    {
        DJIMotorStop(loader);
    }
    else
    {
        DJIMotorEnable(loader);
    }
#endif

    FrictionUpdate();

#if !LOADER_LEGACY_M2006_ENABLE
    LoaderUpdateManualJog();
#else
#if LOADER_AUTOSTEP_TEST_ENABLE
    DJIMotorOuterLoop(loader, ANGLE_LOOP);

    if (loader_autostep_initialized == 0U)
    {
        loader_target_angle = loader->measure.total_angle;
        next_loader_autostep_ms = now_ms + LOADER_AUTOSTEP_PERIOD_MS;
        loader_autostep_initialized = 1U;
    }
    else if ((int32_t)(now_ms - next_loader_autostep_ms) >= 0)
    {
        loader_target_angle += LOADER_AUTOSTEP_BULLET_COUNT * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
        next_loader_autostep_ms += LOADER_AUTOSTEP_PERIOD_MS;
    }

    DJIMotorSetRef(loader, loader_target_angle);
#else
    DJIMotorOuterLoop(loader, ANGLE_LOOP);

    switch (shoot_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        if (last_load_mode == LOAD_BURSTFIRE || last_load_mode == LOAD_REVERSE)
        {
            // 连发/反转松手时立即锁定当前位置；单发/三发则保留上次目标直到执行完成。
            loader_target_angle = loader->measure.total_angle;
        }
        break;

    // 单发模式
    case LOAD_1_BULLET:
        if (last_load_mode != LOAD_1_BULLET) 
        {
            if (last_load_mode == LOAD_BURSTFIRE || last_load_mode == LOAD_REVERSE)
            {
                loader_target_angle = loader->measure.total_angle;
            }
            loader_target_angle += LoaderGetSingleBulletMotorDeltaAngle();
            hibernate_time = DWT_GetTimeline_ms(); 
            dead_time = 150;                       
        }                                                                          
        break;

    // 三连发模式
    case LOAD_3_BULLET:
        if (last_load_mode != LOAD_3_BULLET) 
        {
            if (last_load_mode == LOAD_BURSTFIRE || last_load_mode == LOAD_REVERSE)
            {
                loader_target_angle = loader->measure.total_angle;
            }
            loader_target_angle += 3.0f * LoaderGetSingleBulletMotorDeltaAngle();
            hibernate_time = DWT_GetTimeline_ms(); 
            dead_time = 300; 
        }
        break;

    // 连发模式: 按射频连续累加目标角,仍由角度环执行
    case LOAD_BURSTFIRE:
        if (last_load_mode != LOAD_BURSTFIRE && last_load_mode != LOAD_REVERSE)
        {
            loader_target_angle = loader->measure.total_angle;
        }
        loader_target_angle += LoaderGetContinuousMotorSpeedDegPerSec(shoot_cmd_recv.shoot_rate) * loader_dt_s;
        break;

    // 拨盘反转(退弹): 角度目标按相反方向连续积分
    case LOAD_REVERSE:
        if (last_load_mode != LOAD_REVERSE && last_load_mode != LOAD_BURSTFIRE)
        {
            loader_target_angle = loader->measure.total_angle;
        }
        loader_target_angle -= LoaderGetContinuousMotorSpeedDegPerSec(shoot_cmd_recv.shoot_rate) * loader_dt_s;
        break;

    default:
        while (1); // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }

    DJIMotorSetRef(loader, loader_target_angle);
#endif
#endif
				
    

#if LOADER_LEGACY_M2006_ENABLE
    last_load_mode = shoot_cmd_recv.load_mode;
#endif
    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }

    shoot_feedback_data.friction_current = (int16_t)((abs((int)friction_l->measure.real_current) +
                                                      abs((int)friction_r->measure.real_current)) / 2);
#if LOADER_LEGACY_M2006_ENABLE
    shoot_feedback_data.loader_current = (int16_t)abs((int)loader->measure.real_current);
#else
    shoot_feedback_data.loader_current = 0; // 尚未注册拨盘，未采集电流反馈。
#endif

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
//		USART_Vofa_Justfloat_Transmit(friction_l->measure.speed_aps,friction_l->motor_controller.pid_ref,(float)((int16_t)(friction_l->motor_can_instance->rx_buff[2] << 8 | friction_l->motor_can_instance->rx_buff[3]))*RPM_2_ANGLE_PER_SEC);		

#if LOADER_LEGACY_M2006_ENABLE
    if ((now_ms - last_loader_pid_upload_ms) >= 50U)
    {
        last_loader_pid_upload_ms = now_ms;
        USART_PID_AutoTune_Transmit(now_ms,
                                    loader->motor_controller.angle_PID.Ref,
                                    loader->motor_controller.angle_PID.Measure,
                                    loader->motor_controller.angle_PID.Output,
                                    loader->motor_controller.angle_PID.Err,
                                    loader->motor_controller.angle_PID.Kp,
                                    loader->motor_controller.angle_PID.Ki,
                                    loader->motor_controller.angle_PID.Kd,
                                    loader->motor_controller.speed_PID.Kp,
                                    loader->motor_controller.speed_PID.Ki,
                                    loader->motor_controller.speed_PID.Kd);
    }
#endif

}
