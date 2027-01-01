#include "gimbal.h"
#include "shoot.h"
#include "robot_def.h"
#include "fold_yaw.h"
#include "dm_motor.h"
#include "INS_Task.h"
#include "CH010.h"
#include "message_center.h"
#include "math_utils.h"
#include "bsp_uart.h"
#include "Minipc.h"
#include "stm32h7xx_hal.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

attitude_t *gimba_IMU_data; /* 保留板载 INS 反馈地址供视觉发包及现有接口兼容 */

/* 3 颗达妙 DM4310 电机实例（导出全局指针，方便硬件调试直接观测 Data 成员） */
DM_Motor_Info_Typedef *yaw_dm_motor;
DM_Motor_Info_Typedef *pitch_small_dm_motor;
DM_Motor_Info_Typedef *pitch_big_dm_motor;

/* 调试开关（在 Keil / VS Watch 中实时控制）：
 * - g_gimbal_dm_bench_enable   == 0：默认硬件失能 (0xFD)，绝对不出力；
 * - g_gimbal_dm_bench_enable   == 1 && g_gimbal_pitch_lock_enable == 0：三颗使能但全锁零力矩 (0,0,0,0,0)；
 * - g_gimbal_dm_bench_enable   == 1 && g_gimbal_pitch_lock_enable == 1：小 Pitch 按 g_gimbal_pitch_test_mode 运行，
 *                                                                      Yaw 与大 Pitch 仍保持纯零力矩；
 * - g_gimbal_pitch_test_mode   == 0：正常角度双环（水平锁定 / 手动改 g_gimbal_pitch_target_deg）；
 *                              == 1：开环标定（仅输出重力前馈 + NativeKd，第 1、2 步）；
 *                              == 2：纯速度内环自动方波激励（安全区间内 ±30 deg/s，第 3 步）；
 *                              == 3：角度双环自动方波/正弦激励（0°↔-10° 或 0.5Hz 正弦，第 4、5 步）。
 * - g_gimbal_dm_clear_err      == 1：向四颗电机（含拨弹轮）各发一次清错帧 (0xFB) 后自动归零。
 */
volatile uint8_t g_gimbal_dm_bench_enable = 0U;
volatile uint8_t g_gimbal_dm_clear_err = 0U;
volatile uint8_t g_gimbal_pitch_lock_enable = 0U;
volatile uint8_t g_gimbal_pitch_test_mode = GIMBAL_PITCH_TEST_NORMAL;

/* 小 Pitch IMU 水平锁定目标角（FLU: 0°=水平, 抬头<0, 低头>0） */
volatile float g_gimbal_pitch_target_deg = 0.0f;

#define GIMBAL_PID_PROFILE_A    0U /* 原 DM3507 串级双环 (当前留存你的调参值) */
#define GIMBAL_PID_PROFILE_B    1U /* 原 DM3507 备用档 */
#define GIMBAL_PID_PROFILE_F405 2U /* 严格按 F405 实车参数换算适配档 */
#define GIMBAL_PID_PROFILE_SELECT GIMBAL_PID_PROFILE_F405

/* 静态重力前馈：tau_ff = g_gimbal_pitch_gravity_ff * max(0, cosf(PitchRad + com_offset))
 * F405 档默认 -0.80 N*m（水平附近 -0.80，大仰角/俯角随 cos 自然衰减，防止过补偿） */
#if (GIMBAL_PID_PROFILE_SELECT == GIMBAL_PID_PROFILE_F405)
volatile float g_gimbal_pitch_gravity_ff = GIMBAL_F405_PITCH_GRAV_FF_NM;
#else
volatile float g_gimbal_pitch_gravity_ff = 0.0f;
#endif
volatile float g_gimbal_pitch_com_offset_deg = 0.0f;

/* 手动纯速度环调试开关（mode=0 时置 1 可手动改速度，保留兼容） */
volatile uint8_t g_gimbal_pitch_speed_test_enable = 0U;
volatile float g_gimbal_pitch_target_speed_deg_s = 0.0f;

/* mode=2 速度内环自动方波参数 & mode=3 角度双环自动方波/正弦参数 */
volatile float g_gimbal_pitch_speed_wave_amp_ds = 30.0f;
volatile uint32_t g_gimbal_pitch_speed_wave_half_ms = 800U;
volatile uint8_t g_gimbal_pitch_angle_wave_sine = 0U; /* 0: 方波阶跃, 1: 正弦 */
volatile float g_gimbal_pitch_step_low_deg = -10.0f;
volatile float g_gimbal_pitch_step_high_deg = 0.0f;
volatile uint32_t g_gimbal_pitch_step_half_ms = 1500U;
volatile float g_gimbal_pitch_sine_center_deg = -5.0f;
volatile float g_gimbal_pitch_sine_amp_deg = 8.0f;
volatile float g_gimbal_pitch_sine_freq_hz = 0.5f;

Gimbal_PitchLock_Debug_t g_gimbal_pitch_dbg = {0};
_Static_assert(offsetof(Gimbal_PitchLock_Debug_t, diag_tag) == 80 &&
               sizeof(Gimbal_PitchLock_Debug_t) == 168, "Pitch tuner layout");

/* Yaw 轴独立闭环调试开关与参数（默认 0 锁纯零力矩） */
volatile uint8_t g_gimbal_yaw_lock_enable = 0U;
volatile uint8_t g_gimbal_yaw_test_mode = 0U; /* 0: 角度闭环; 1: 纯速度测试 */
volatile float g_gimbal_yaw_target_deg = 0.0f;
volatile float g_gimbal_yaw_target_speed_deg_s = 0.0f;
volatile float g_gimbal_yaw_ff_torque_nm = 0.0f;
volatile uint8_t g_gimbal_yaw_ff_enable = 1U;
volatile float g_gimbal_yaw_coulomb_ff_nm = 0.09f;
volatile float g_gimbal_yaw_viscous_ff = 0.0f;
volatile float g_gimbal_yaw_fric_vel_th_ds = 8.0f;
volatile uint8_t g_gimbal_yaw_settle_bleed_en = 1U;
volatile float g_gimbal_yaw_enc_lock_kp = 45.0f;
volatile float g_gimbal_yaw_enc_lock_kd = 2.0f;
Gimbal_YawLock_Debug_t g_gimbal_yaw_dbg = {0};
volatile float yaw_motor_vel_deg_s = 0.0f; /* Live Watch：Yaw 电机反馈角速度 (°/s) */

/* 大 Pitch 展开并顶紧竖直机械限位调试开关与参数（默认 0 锁纯零力矩，数值同 F405） */
volatile uint8_t g_gimbal_big_pitch_deploy_enable = 0U;
volatile float g_gimbal_big_pitch_deploy_pos = 1.33f;
volatile float g_gimbal_big_pitch_ramp_rate = GIMBAL_PITCH_BIG_RAMP_RATE_RAD_S;
volatile float g_gimbal_big_pitch_fold_rate = GIMBAL_PITCH_BIG_FOLD_RATE_RAD_S;
volatile float g_gimbal_big_pitch_deploy_kp = 15.0f;
volatile float g_gimbal_big_pitch_deploy_kd = 1.2f;
volatile float g_gimbal_big_pitch_deploy_ff = 0.0f;
volatile float g_gimbal_big_pitch_hold_torque = 1.3f;
volatile float g_gimbal_big_pitch_hold_kd = 2.2f;
Gimbal_BigPitch_Debug_t g_gimbal_big_pitch_dbg = {0};

static uint8_t s_last_pitch_test_mode = 0xFFU;
static uint32_t s_wave_start_ms = 0U;
static uint32_t s_speed_wave_flip_ms = 0U;
static int8_t s_speed_wave_sign = 1;
static uint8_t s_yaw_was_active = 0U;
static uint8_t s_yaw_last_test_mode = 0xFFU;
static uint32_t s_yaw_sine_start_ms = 0U;
static float s_yaw_sine_center_deg = 0.0f;
static uint8_t s_big_pitch_holding_stop = 0U;
static uint8_t s_big_pitch_resting_fold = 0U;
static float s_big_pitch_unload_ratio = 1.0f;
static uint8_t s_big_pitch_was_active = 0U;
static uint8_t s_big_pitch_was_hold_mode = 0U;
static float s_big_pitch_hold_pos = 0.0f;
static float s_big_pitch_cmd_pos = 0.0f;
static float s_big_pitch_cmd_vel = 0.0f;
static uint32_t s_big_pitch_last_ms = 0U;

/* 小 Pitch 角度+速度 PID 参数档（PROFILE_A/B 保留原 3507 方案，PROFILE_F405 严格换算 F405 参数） */
static const PID_Init_Config_s gimbal_pitch_angle_pid_profiles[3] = {
    [GIMBAL_PID_PROFILE_A] = {
        .Kp = 12.0f,
        .Ki = 0.3f,
        .Kd = 0.3f,
        .MaxOut = 120.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = 20.0f,
        .DeadBand = 0.01f,
    },
    [GIMBAL_PID_PROFILE_B] = {
        .Kp = 18.0f,
        .Ki = 0.03f,
        .Kd = 0.03f,
        .MaxOut = 120.0f,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .IntegralLimit = 15.0f,
        .DeadBand = 0.001f,
    },
    [GIMBAL_PID_PROFILE_F405] = {
        .Kp = GIMBAL_F405_PITCH_KP_RAD_DEG * RadiansToDegrees,
        .Ki = GIMBAL_F405_PITCH_KI_RAD_DEGS * RadiansToDegrees,
        .Kd = 0.0f,
        .MaxOut = GIMBAL_F405_PITCH_SPD_LIM_RAD_S * RadiansToDegrees,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
        .IntegralLimit = GIMBAL_F405_PITCH_I_LIM_RAD_S * RadiansToDegrees,
        .DeadBand = 0.0f,
    },
};

static const PID_Init_Config_s gimbal_pitch_speed_pid_profiles[3] = {
    [GIMBAL_PID_PROFILE_A] = {
        .Kp = 0.024f,
        .Ki = 0.8f,
        .Kd = 0.0f,
        .MaxOut = 2.8f,
        .DeadBand = 0.1f,
        .IntegralLimit = 3.0f,
        .Improve = PID_Integral_Limit | PID_ChangingIntegrationRate | PID_Trapezoid_Intergral,
        .CoefA = 5.0f,
        .CoefB = 1.0f,
    },
    [GIMBAL_PID_PROFILE_B] = {
        .Kp = 0.025f,
        .Ki = 0.06f,
        .Kd = 0.0f,
        .MaxOut = 2.8f,
        .DeadBand = 0.1f,
        .IntegralLimit = 2.0f,
        .Improve = PID_Integral_Limit | PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_DerivativeFilter,
        .Output_LPF_RC = 0.01f,
        .CoefA = 5.0f,
        .CoefB = 1.0f,
    },
    [GIMBAL_PID_PROFILE_F405] = {
        /* 速度比例由达妙原生 NativeKd=1.8 承担，避免双 P 叠加；Ki=0.14 消除摩擦/线束静差 */
        .Kp = 0.0f,
        .Ki = GIMBAL_F405_PITCH_SPD_KI_NM_DEG,
        .Kd = 0.0f,
        .MaxOut = 2.8f,
        .DeadBand = 0.0f,
        .IntegralLimit = 2.5f,
        .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
    },
};

/* Yaw 角度+速度 PID 参数（按 F405 commit 367d7d9 参数严格换算，绑定 CH010 YawTotalAngle / Gyro[Z]） */
static const PID_Init_Config_s gimbal_yaw_angle_pid_f405 = {
    .Kp = GIMBAL_F405_YAW_KP_RAD_PER_DEG * RadiansToDegrees,
    .Ki = GIMBAL_F405_YAW_KI_RAD_PER_DEGS * RadiansToDegrees,
    .Kd = 0.0f,
    .MaxOut = GIMBAL_F405_YAW_SPD_LIMIT_RAD_S * RadiansToDegrees,
    /* 变速积分(积分分离): |err|<=1.5°满积分消静差, 1.5°~5.0°衰减, >5.0°停积防大角转动积分饱和 */
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_ChangingIntegrationRate,
    .IntegralLimit = GIMBAL_F405_YAW_I_LIMIT_RAD_S * RadiansToDegrees,
    .CoefB = 1.5f,
    .CoefA = 3.5f,
    .DeadBand = 0.05f,
};

static const PID_Init_Config_s gimbal_yaw_speed_pid_f405 = {
    /* 速度比例由达妙原生 NativeKd 承担，积分项用于克服滑环与同步带静摩擦。 */
    .Kp = 0.0f,
    .Ki = GIMBAL_F405_YAW_SPD_KI_NM_DEG,
    .Kd = 0.0f,
    .MaxOut = 2.5f,
    .DeadBand = 0.0f,
    .IntegralLimit = GIMBAL_F405_YAW_SPD_I_LIM_NM,
    .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
};

Publisher_t *gimbal_pub;                   /* 云台应用消息发布者(云台反馈给cmd) */
Subscriber_t *gimbal_sub;                  /* cmd控制消息订阅者 */
Gimbal_Upload_Data_s gimbal_feedback_data; /* 回传给cmd的云台状态信息 */
Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         /* 来自cmd的控制信息 */

float pitch_target_rad = 0.0f;
volatile float gimbal_yaw_vel_ff_gain = 0.83f;
volatile float gimbal_yaw_acc_ff_gain = 0.05f; /* 等效转动惯量前馈 J_ff [N*m/(rad/s^2)] */
volatile float gimbal_pitch_vel_ff_gain = 1.0f;
volatile float gimbal_pitch_acc_ff_gain = 0.0f;

static uint16_t Gimbal_RadToSingleRoundDeg(float rad)
{
    float deg = fmodf(rad * RadiansToDegrees, 360.0f);
    if (deg < 0.0f)
    {
        deg += 360.0f;
    }
    return (uint16_t)deg;
}

static float Gimbal_Clamp(float val, float min_v, float max_v)
{
    if (val < min_v) return min_v;
    if (val > max_v) return max_v;
    return val;
}

static void Gimbal_SetAllZeroTorqueMIT(void)
{
    DM_Motor_Set_MIT_Target(yaw_dm_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    DM_Motor_Set_MIT_Target(pitch_small_dm_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    DM_Motor_Set_MIT_Target(pitch_big_dm_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

/**
 * @brief 小 Pitch IMU 水平锁定闭环（采用原工程 DM3507 方案：DM_Motor_MIT_Calc 1kHz 串级 PID + 原生阻尼）
 * @note  通过 DM_Motor_Set_ClosedLoop_Enable() 与目标角接口驱动底层 DM_Motor_Control()，
 *        同时保留 IMU 新鲜度保护、目标角限位与编码器软限位观测。
 */
static void Gimbal_UpdateSmallPitchLock(uint8_t enable_requested)
{
    uint32_t now_ms = HAL_GetTick();
    bool imu_fresh = INS_IsFresh(GIMBAL_IMU_TIMEOUT_MS) &&
                     (gimba_IMU_data != NULL) &&
                     isfinite(gimba_IMU_data->Pitch) &&
                     isfinite(gimba_IMU_data->PitchRad) &&
                     isfinite(gimba_IMU_data->Gyro[IMU_GYRO_INDEX_PITCH]);
    bool motor_ready = (pitch_small_dm_motor != NULL) &&
                       (pitch_small_dm_motor->Data.State == 1U) &&
                       (pitch_small_dm_motor->Data.rx_count > 0U) &&
                       isfinite(pitch_small_dm_motor->Data.Position);

    uint8_t rc_gimbal_active = (gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE) ? 1U : 0U;
    uint8_t lock_en = (rc_gimbal_active != 0U) || (g_gimbal_pitch_lock_enable != 0U);
    float raw_target_deg = (rc_gimbal_active != 0U)
                               ? (gimbal_cmd_recv.pitch * RadiansToDegrees)
                               : g_gimbal_pitch_target_deg;
    float target_deg = Gimbal_Clamp(raw_target_deg, GIMBAL_PITCH_IMU_MIN_DEG, GIMBAL_PITCH_IMU_MAX_DEG);
    float measure_deg = imu_fresh ? gimba_IMU_data->Pitch : 0.0f;
    float gyro_deg_s = imu_fresh ? gimba_IMU_data->Gyro[IMU_GYRO_INDEX_PITCH] : 0.0f;
    float motor_pos = (pitch_small_dm_motor != NULL) ? pitch_small_dm_motor->Data.Position : 0.0f;
    float motor_vel_fb = (pitch_small_dm_motor != NULL) ? pitch_small_dm_motor->Data.Velocity : 0.0f;

    /* 计算静态重力补偿前馈（FLU 坐标系，水平附近为 -0.80 N*m，随 cos 自然衰减且非负裁剪防超 90° 反向） */
    float grav_ff_nm = 0.0f;
    if (imu_fresh)
    {
        float grav_angle_rad = gimba_IMU_data->PitchRad + (g_gimbal_pitch_com_offset_deg * DegreesToRadians);
        float cos_factor = Gimbal_Clamp(cosf(grav_angle_rad), 0.0f, 1.0f);
        grav_ff_nm = Gimbal_Clamp(g_gimbal_pitch_gravity_ff * cos_factor,
                                  -GIMBAL_PITCH_GRAVITY_FF_MAX_NM,
                                  GIMBAL_PITCH_GRAVITY_FF_MAX_NM);
    }

    g_gimbal_pitch_dbg.target_deg = target_deg;
    g_gimbal_pitch_dbg.measure_deg = measure_deg;
    g_gimbal_pitch_dbg.err_deg = target_deg - measure_deg;
    g_gimbal_pitch_dbg.gyro_deg_s = gyro_deg_s;
    g_gimbal_pitch_dbg.gravity_ff_nm = grav_ff_nm;
    g_gimbal_pitch_dbg.motor_pos_rad = motor_pos;
    g_gimbal_pitch_dbg.motor_vel_rad_s = motor_vel_fb;
    g_gimbal_pitch_dbg.imu_fresh = imu_fresh ? 1U : 0U;
    g_gimbal_pitch_dbg.at_min_limit = (motor_pos <= GIMBAL_PITCH_SMALL_MIN_RAD) ? 1U : 0U;
    g_gimbal_pitch_dbg.at_max_limit = (motor_pos >= GIMBAL_PITCH_SMALL_MAX_RAD) ? 1U : 0U;

    if ((enable_requested == 0U) || (lock_en == 0U) || !motor_ready)
    {
        s_last_pitch_test_mode = 0xFFU;
        DM_Motor_Set_Speed_Only_Target(pitch_small_dm_motor, 0U, 0.0f);
        DM_Motor_Set_ClosedLoop_Enable(pitch_small_dm_motor, 0U);
        DM_Motor_Set_Target_Feedforward(pitch_small_dm_motor, 0.0f, 0.0f);
        DM_Motor_Set_MIT_Target(pitch_small_dm_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        g_gimbal_pitch_dbg.test_mode_active = GIMBAL_PITCH_TEST_NORMAL;
        g_gimbal_pitch_dbg.lock_active = 0U;
        g_gimbal_pitch_dbg.speed_only_active = 0U;
    }
    else if (!imu_fresh)
    {
        /* IMU 掉线时关闭串级 PID 并切入原生阻尼零速保护，防止失控 */
        float safe_kd = Gimbal_Clamp(pitch_small_dm_motor->NativeKd, 0.0f, 5.0f);
        s_last_pitch_test_mode = 0xFFU;
        DM_Motor_Set_Speed_Only_Target(pitch_small_dm_motor, 0U, 0.0f);
        DM_Motor_Set_ClosedLoop_Enable(pitch_small_dm_motor, 0U);
        DM_Motor_Set_Target_Feedforward(pitch_small_dm_motor, 0.0f, 0.0f);
        DM_Motor_Set_MIT_Target(pitch_small_dm_motor, 0.0f, 0.0f, 0.0f, safe_kd, 0.0f);
        g_gimbal_pitch_dbg.test_mode_active = GIMBAL_PITCH_TEST_NORMAL;
        g_gimbal_pitch_dbg.lock_active = 0U;
        g_gimbal_pitch_dbg.speed_only_active = 0U;
    }
    else
    {
        uint8_t mode = (rc_gimbal_active != 0U) ? GIMBAL_PITCH_TEST_NORMAL : g_gimbal_pitch_test_mode;
        if (mode != s_last_pitch_test_mode)
        {
            /* 从速度方波退出回正常模式时同步目标角到当前角，防止猛甩回旧目标 */
            if ((s_last_pitch_test_mode == GIMBAL_PITCH_TEST_SPEED_SQUARE) &&
                (mode == GIMBAL_PITCH_TEST_NORMAL))
            {
                g_gimbal_pitch_target_deg = Gimbal_Clamp(measure_deg, GIMBAL_PITCH_IMU_MIN_DEG, GIMBAL_PITCH_IMU_MAX_DEG);
                target_deg = g_gimbal_pitch_target_deg;
                g_gimbal_pitch_dbg.target_deg = target_deg;
                g_gimbal_pitch_dbg.err_deg = 0.0f;
            }
            s_last_pitch_test_mode = mode;
            s_wave_start_ms = now_ms;
            s_speed_wave_flip_ms = now_ms;
            /* 进入速度方波时优先朝安全区间中点方向起步，防止起手撞边界 */
            s_speed_wave_sign = (measure_deg > -4.0f) ? -1 : 1;
        }
        g_gimbal_pitch_dbg.test_mode_active = mode;

        if (mode == GIMBAL_PITCH_TEST_OPEN_GRAV_KD)
        {
            /* 模式 1：开环标定（仅重力前馈 + NativeKd，方便第 1、2 步标定重力与阻尼） */
            float dir = (pitch_small_dm_motor->OutputDir < 0.0f) ? -1.0f : 1.0f;
            float kd_mit = Gimbal_Clamp(pitch_small_dm_motor->NativeKd, 0.0f, 5.0f);
            float t_limit = (pitch_small_dm_motor->MaxTorqueLimit > 0.0f) ? pitch_small_dm_motor->MaxTorqueLimit : 2.5f;
            float cmd_torque = Gimbal_Clamp(dir * grav_ff_nm, -t_limit, t_limit);

            if ((motor_pos <= GIMBAL_PITCH_SMALL_MIN_RAD || measure_deg <= GIMBAL_PITCH_IMU_MIN_DEG) && (cmd_torque < 0.0f))
            {
                cmd_torque = 0.0f;
            }
            else if ((motor_pos >= GIMBAL_PITCH_SMALL_MAX_RAD || measure_deg >= GIMBAL_PITCH_IMU_MAX_DEG) && (cmd_torque > 0.0f))
            {
                cmd_torque = 0.0f;
            }

            DM_Motor_Set_Speed_Only_Target(pitch_small_dm_motor, 0U, 0.0f);
            DM_Motor_Set_ClosedLoop_Enable(pitch_small_dm_motor, 0U);
            DM_Motor_Set_Target_Feedforward(pitch_small_dm_motor, 0.0f, grav_ff_nm);
            DM_Motor_Set_MIT_Target(pitch_small_dm_motor, 0.0f, 0.0f, 0.0f, kd_mit, cmd_torque);
            g_gimbal_pitch_dbg.lock_active = 1U;
            g_gimbal_pitch_dbg.speed_only_active = 0U;
        }
        else if (mode == GIMBAL_PITCH_TEST_SPEED_SQUARE)
        {
            /* 模式 2：纯速度内环自动方波激励（安全角度区间内自动 ±30 deg/s 往复，第 3 步） */
            float amp = Gimbal_Clamp(fabsf(g_gimbal_pitch_speed_wave_amp_ds), 0.0f, GIMBAL_PITCH_SPEED_TEST_MAX_DS);
            uint32_t half_ms = (g_gimbal_pitch_speed_wave_half_ms >= 200U) ? g_gimbal_pitch_speed_wave_half_ms : 200U;

            if ((measure_deg <= GIMBAL_PITCH_WAVE_SAFE_MIN_DEG) && (s_speed_wave_sign < 0))
            {
                s_speed_wave_sign = 1;
                s_speed_wave_flip_ms = now_ms;
            }
            else if ((measure_deg >= GIMBAL_PITCH_WAVE_SAFE_MAX_DEG) && (s_speed_wave_sign > 0))
            {
                s_speed_wave_sign = -1;
                s_speed_wave_flip_ms = now_ms;
            }
            else if ((uint32_t)(now_ms - s_speed_wave_flip_ms) >= half_ms)
            {
                s_speed_wave_sign = (int8_t)(-s_speed_wave_sign);
                s_speed_wave_flip_ms = now_ms;
            }

            float speed_ref = (float)s_speed_wave_sign * amp;
            if ((measure_deg <= GIMBAL_PITCH_IMU_MIN_DEG && speed_ref < 0.0f) ||
                (measure_deg >= GIMBAL_PITCH_IMU_MAX_DEG && speed_ref > 0.0f))
            {
                speed_ref = 0.0f;
            }

            DM_Motor_Set_Target_Feedforward(pitch_small_dm_motor, 0.0f, grav_ff_nm);
            DM_Motor_Set_Speed_Only_Target(pitch_small_dm_motor, 1U, speed_ref);
            DM_Motor_Set_ClosedLoop_Enable(pitch_small_dm_motor, 1U);
            g_gimbal_pitch_dbg.lock_active = 1U;
            g_gimbal_pitch_dbg.speed_only_active = 1U;
        }
        else if (mode == GIMBAL_PITCH_TEST_ANGLE_WAVE)
        {
            /* 模式 3：角度双环自动阶跃 (0°↔-10°) 或 0.5Hz 正弦激励（第 4、5 步） */
            float wave_target_deg;
            uint32_t elapsed_ms = now_ms - s_wave_start_ms;
            if (g_gimbal_pitch_angle_wave_sine != 0U)
            {
                float freq_hz = Gimbal_Clamp(g_gimbal_pitch_sine_freq_hz, 0.05f, 2.0f);
                float amp_deg = Gimbal_Clamp(fabsf(g_gimbal_pitch_sine_amp_deg), 0.0f, 15.0f);
                float phase = 2.0f * PI * freq_hz * ((float)elapsed_ms * 0.001f);
                wave_target_deg = g_gimbal_pitch_sine_center_deg + amp_deg * sinf(phase);
            }
            else
            {
                uint32_t half_ms = (g_gimbal_pitch_step_half_ms >= 300U) ? g_gimbal_pitch_step_half_ms : 300U;
                uint32_t step_idx = elapsed_ms / half_ms;
                wave_target_deg = ((step_idx & 1U) == 0U) ? g_gimbal_pitch_step_high_deg : g_gimbal_pitch_step_low_deg;
            }
            wave_target_deg = Gimbal_Clamp(wave_target_deg, GIMBAL_PITCH_IMU_MIN_DEG, GIMBAL_PITCH_IMU_MAX_DEG);

            g_gimbal_pitch_dbg.target_deg = wave_target_deg;
            g_gimbal_pitch_dbg.err_deg = wave_target_deg - measure_deg;

            DM_Motor_Set_Speed_Only_Target(pitch_small_dm_motor, 0U, 0.0f);
            DM_Motor_Set_Target_Feedforward(pitch_small_dm_motor, 0.0f, grav_ff_nm);
            DM_Motor_Set_Target_Angle(pitch_small_dm_motor, wave_target_deg);
            DM_Motor_Set_ClosedLoop_Enable(pitch_small_dm_motor, 1U);
            g_gimbal_pitch_dbg.lock_active = 1U;
            g_gimbal_pitch_dbg.speed_only_active = 0U;
        }
        else if ((rc_gimbal_active == 0U) && (g_gimbal_pitch_speed_test_enable != 0U))
        {
            /* 模式 0 下兼容手动速度环测试（直接改 g_gimbal_pitch_target_speed_deg_s） */
            float speed_ref = Gimbal_Clamp(g_gimbal_pitch_target_speed_deg_s,
                                           -GIMBAL_PITCH_SPEED_TEST_MAX_DS,
                                           GIMBAL_PITCH_SPEED_TEST_MAX_DS);
            if ((measure_deg <= GIMBAL_PITCH_IMU_MIN_DEG && speed_ref < 0.0f) ||
                (measure_deg >= GIMBAL_PITCH_IMU_MAX_DEG && speed_ref > 0.0f))
            {
                speed_ref = 0.0f;
            }
            DM_Motor_Set_Target_Feedforward(pitch_small_dm_motor, 0.0f, grav_ff_nm);
            DM_Motor_Set_Speed_Only_Target(pitch_small_dm_motor, 1U, speed_ref);
            DM_Motor_Set_ClosedLoop_Enable(pitch_small_dm_motor, 1U);
            g_gimbal_pitch_dbg.lock_active = 1U;
            g_gimbal_pitch_dbg.speed_only_active = 1U;
        }
        else
        {
            /* 模式 0：正常角度+速度双环闭环（水平锁定 / 手动改目标角 / 遥控与视觉自瞄含速度前馈） */
            float pitch_vel_ff_deg_s = 0.0f;
            if ((rc_gimbal_active != 0U) && isfinite(gimbal_cmd_recv.pitch_vel))
            {
                float v_gain = Gimbal_Clamp(gimbal_pitch_vel_ff_gain, 0.0f, 1.5f);
                pitch_vel_ff_deg_s = Gimbal_Clamp(v_gain * (gimbal_cmd_recv.pitch_vel * RadiansToDegrees),
                                                  -250.0f,
                                                  250.0f);
            }
            g_gimbal_pitch_dbg.vel_ff_deg_s = pitch_vel_ff_deg_s;
            DM_Motor_Set_Speed_Only_Target(pitch_small_dm_motor, 0U, 0.0f);
            DM_Motor_Set_Target_Feedforward(pitch_small_dm_motor, pitch_vel_ff_deg_s, grav_ff_nm);
            DM_Motor_Set_Target_Angle(pitch_small_dm_motor, target_deg);
            DM_Motor_Set_ClosedLoop_Enable(pitch_small_dm_motor, 1U);
            g_gimbal_pitch_dbg.lock_active = 1U;
            g_gimbal_pitch_dbg.speed_only_active = 0U;
        }
    }

    if (pitch_small_dm_motor != NULL)
    {
        g_gimbal_pitch_dbg.speed_ref_deg_s = pitch_small_dm_motor->speed_PID.Ref;
        g_gimbal_pitch_dbg.speed_filtered_deg_s = pitch_small_dm_motor->FilteredSpeedFeedback;
        g_gimbal_pitch_dbg.angle_pid_out_deg_s = pitch_small_dm_motor->angle_PID.Output;
        g_gimbal_pitch_dbg.speed_pid_out_nm = pitch_small_dm_motor->speed_PID.Output;
        g_gimbal_pitch_dbg.cmd_vel_rad_s = pitch_small_dm_motor->Control_Info.Velocity;
        g_gimbal_pitch_dbg.cmd_kd = pitch_small_dm_motor->Control_Info.KD;
        g_gimbal_pitch_dbg.cmd_torque_nm = pitch_small_dm_motor->Control_Info.Torque;
        g_gimbal_pitch_dbg.angle_i_deg_s = pitch_small_dm_motor->angle_PID.Iout;
        g_gimbal_pitch_dbg.speed_i_nm = pitch_small_dm_motor->speed_PID.Iout;
        g_gimbal_pitch_dbg.motor_rx = pitch_small_dm_motor->Data.rx_count;
    }
    Gimbal_PitchLock_Debug_t *dbg = &g_gimbal_pitch_dbg;
    dbg->tick_ms = now_ms;
    dbg->diag_tag = 0x50495431U; /* PIT1 */
#if INS_USE_CH010
    CH010_Sample_t raw;
    if (CH010_ReadSample(&raw))
    {
        dbg->raw_pitch_deg = raw.angle.pitch;
        dbg->raw_roll_deg = raw.angle.roll;
        memcpy(dbg->raw_quat, raw.quat, sizeof(raw.quat));
        memcpy(dbg->raw_accel_g, raw.accel_xyz, sizeof(raw.accel_xyz));
        dbg->frames = raw.frame_count;
        dbg->quat_frames = raw.quat_frames;
        dbg->quat_changes = raw.quat_changes;
        dbg->age_ms = raw.age_ms;
        dbg->quat_age_ms = raw.quat_age_ms;
        dbg->frame_has_quat = raw.frame_has_quat;
        dbg->errors = raw.err_count;
        dbg->payload_len = raw.payload_len;
    }
    else
    {
        dbg->frames = 0U;
    }
#endif
}

/**
 * @brief Yaw 轴 IMU 闭环（F405 参数适配进 H7 DM_Motor_MIT_Calc 链路，多圈连续角无跳变）
 */
static void Gimbal_UpdateYawLock(uint8_t enable_requested)
{
    bool imu_fresh = INS_IsFresh(GIMBAL_IMU_TIMEOUT_MS) &&
                     (gimba_IMU_data != NULL) &&
                     isfinite(gimba_IMU_data->YawTotalAngle) &&
                     isfinite(gimba_IMU_data->Gyro[IMU_GYRO_INDEX_YAW]);
    bool motor_ready = (yaw_dm_motor != NULL) &&
                       (yaw_dm_motor->Data.State == 1U) &&
                       (yaw_dm_motor->Data.rx_count > 0U) &&
                       isfinite(yaw_dm_motor->Data.Position);

    float measure_deg = imu_fresh ? gimba_IMU_data->YawTotalAngle : 0.0f;
    float gyro_deg_s = imu_fresh ? gimba_IMU_data->Gyro[IMU_GYRO_INDEX_YAW] : 0.0f;
    float motor_pos = (yaw_dm_motor != NULL) ? yaw_dm_motor->Data.Position : 0.0f;
    float motor_vel_fb = (yaw_dm_motor != NULL) ? yaw_dm_motor->Data.Velocity : 0.0f;

    g_gimbal_yaw_dbg.measure_deg = measure_deg;
    g_gimbal_yaw_dbg.gyro_deg_s = gyro_deg_s;
    g_gimbal_yaw_dbg.motor_pos_rad = motor_pos;
    g_gimbal_yaw_dbg.motor_vel_rad_s = motor_vel_fb;
    yaw_motor_vel_deg_s = motor_vel_fb * RadiansToDegrees;
    g_gimbal_yaw_dbg.imu_fresh = imu_fresh ? 1U : 0U;

    uint8_t rc_gimbal_active = (gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE) ? 1U : 0U;
    uint8_t yaw_lock_en = (rc_gimbal_active != 0U) || (g_gimbal_yaw_lock_enable != 0U);

    if ((enable_requested == 0U) || (yaw_lock_en == 0U) || !motor_ready)
    {
        s_yaw_was_active = 0U;
        s_yaw_last_test_mode = 0xFFU;
        DM_Motor_Set_Speed_Only_Target(yaw_dm_motor, 0U, 0.0f);
        DM_Motor_Set_ClosedLoop_Enable(yaw_dm_motor, 0U);
        DM_Motor_Set_Target_Feedforward(yaw_dm_motor, 0.0f, 0.0f);
        DM_Motor_Set_MIT_Target(yaw_dm_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        g_gimbal_yaw_dbg.target_deg = g_gimbal_yaw_target_deg;
        g_gimbal_yaw_dbg.err_deg = g_gimbal_yaw_target_deg - measure_deg;
        g_gimbal_yaw_dbg.vel_ff_deg_s = 0.0f;
        g_gimbal_yaw_dbg.acc_ff_nm = 0.0f;
        g_gimbal_yaw_dbg.fric_ff_nm = 0.0f;
        g_gimbal_yaw_dbg.total_ff_nm = 0.0f;
        g_gimbal_yaw_dbg.test_mode_active = 0U;
        g_gimbal_yaw_dbg.lock_active = 0U;
        g_gimbal_yaw_dbg.speed_only_active = 0U;
    }
    else if (gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE ||
             gimbal_cmd_recv.gimbal_mode == GIMBAL_YAW_DAMP)
    {
        /* 折叠趴下模式：脱离 IMU 闭环，直接使用达妙 MIT 模式锁死电机编码器位置，跟随底盘同步旋转 */
        s_yaw_was_active = 0U;
        s_yaw_last_test_mode = 0xFFU;
        /* Recheck at the consumer. Never apply a stale multi-turn position step. */
        const bool safe = gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE &&
            HAL_GetTick() - yaw_dm_motor->Data.last_rx_ms <= 30U &&
            isfinite(gimbal_cmd_recv.yaw) && fabsf(gimbal_cmd_recv.yaw - motor_pos) <= 0.50f;
        float enc_target = safe ? Gimbal_Clamp(gimbal_cmd_recv.yaw, motor_pos - 0.15f, motor_pos + 0.15f) : motor_pos;
        float enc_vel = (safe && isfinite(gimbal_cmd_recv.yaw_vel))
                            ? Gimbal_Clamp(gimbal_cmd_recv.yaw_vel, -FOLD_MAX_VEL_RAD_S, FOLD_MAX_VEL_RAD_S)
                            : 0.0f;
        float lock_kp = safe ? Gimbal_Clamp(g_gimbal_yaw_enc_lock_kp, 0.0f, 80.0f) : 0.0f;
        float lock_kd = Gimbal_Clamp(g_gimbal_yaw_enc_lock_kd, 0.0f, 5.0f);
        DM_Motor_Set_Speed_Only_Target(yaw_dm_motor, 0U, 0.0f);
        DM_Motor_Set_ClosedLoop_Enable(yaw_dm_motor, 0U);
        DM_Motor_Set_Target_Feedforward(yaw_dm_motor, 0.0f, 0.0f);
        DM_Motor_Set_MIT_Target(yaw_dm_motor, enc_target, enc_vel, lock_kp, lock_kd, 0.0f);
        g_gimbal_yaw_dbg.target_deg = enc_target * RadiansToDegrees;
        g_gimbal_yaw_dbg.err_deg = (enc_target - motor_pos) * RadiansToDegrees;
        g_gimbal_yaw_dbg.vel_ff_deg_s = enc_vel * RadiansToDegrees;
        g_gimbal_yaw_dbg.acc_ff_nm = 0.0f;
        g_gimbal_yaw_dbg.fric_ff_nm = 0.0f;
        g_gimbal_yaw_dbg.total_ff_nm = 0.0f;
        g_gimbal_yaw_dbg.test_mode_active = 0U;
        g_gimbal_yaw_dbg.lock_active = safe ? 1U : 0U;
        g_gimbal_yaw_dbg.speed_only_active = 0U;
    }
    else if (!imu_fresh)
    {
        /* IMU 掉线时切入纯阻尼零速保护 */
        float safe_kd = Gimbal_Clamp(yaw_dm_motor->NativeKd, 0.0f, 5.0f);
        s_yaw_was_active = 0U;
        s_yaw_last_test_mode = 0xFFU;
        DM_Motor_Set_Speed_Only_Target(yaw_dm_motor, 0U, 0.0f);
        DM_Motor_Set_ClosedLoop_Enable(yaw_dm_motor, 0U);
        DM_Motor_Set_Target_Feedforward(yaw_dm_motor, 0.0f, 0.0f);
        DM_Motor_Set_MIT_Target(yaw_dm_motor, 0.0f, 0.0f, 0.0f, safe_kd, 0.0f);
        g_gimbal_yaw_dbg.vel_ff_deg_s = 0.0f;
        g_gimbal_yaw_dbg.acc_ff_nm = 0.0f;
        g_gimbal_yaw_dbg.fric_ff_nm = 0.0f;
        g_gimbal_yaw_dbg.total_ff_nm = 0.0f;
        g_gimbal_yaw_dbg.test_mode_active = 0U;
        g_gimbal_yaw_dbg.lock_active = 0U;
        g_gimbal_yaw_dbg.speed_only_active = 0U;
    }
    else
    {
        /* 首次开启锁定瞬间捕获当前角度，绝不突跳 */
        if (s_yaw_was_active == 0U)
        {
            g_gimbal_yaw_target_deg = measure_deg;
            s_yaw_was_active = 1U;
            s_yaw_last_test_mode = 0xFFU;
        }

        uint8_t yaw_mode = (rc_gimbal_active != 0U) ? 0U : g_gimbal_yaw_test_mode;
        if (yaw_mode != s_yaw_last_test_mode)
        {
            if (yaw_mode == 2U)
            {
                s_yaw_sine_center_deg = measure_deg;
                s_yaw_sine_start_ms = HAL_GetTick();
            }
            else if ((s_yaw_last_test_mode == 2U) && (yaw_mode == 0U))
            {
                g_gimbal_yaw_target_deg = measure_deg;
            }
            s_yaw_last_test_mode = yaw_mode;
        }

        if (yaw_mode == 1U)
        {
            /* 速度测试期间持续让目标角跟随当前角，退出时无缝切回角度锁定不回甩 */
            g_gimbal_yaw_target_deg = measure_deg;
            float speed_ref = Gimbal_Clamp(g_gimbal_yaw_target_speed_deg_s,
                                           -GIMBAL_YAW_SPEED_TEST_MAX_DS,
                                           GIMBAL_YAW_SPEED_TEST_MAX_DS);
            DM_Motor_Set_Target_Feedforward(yaw_dm_motor, 0.0f, 0.0f);
            DM_Motor_Set_Speed_Only_Target(yaw_dm_motor, 1U, speed_ref);
            DM_Motor_Set_ClosedLoop_Enable(yaw_dm_motor, 1U);
            g_gimbal_yaw_dbg.target_deg = measure_deg;
            g_gimbal_yaw_dbg.err_deg = 0.0f;
            g_gimbal_yaw_dbg.vel_ff_deg_s = 0.0f;
            g_gimbal_yaw_dbg.acc_ff_nm = 0.0f;
            g_gimbal_yaw_dbg.fric_ff_nm = 0.0f;
            g_gimbal_yaw_dbg.total_ff_nm = 0.0f;
            g_gimbal_yaw_dbg.test_mode_active = 1U;
            g_gimbal_yaw_dbg.lock_active = 1U;
            g_gimbal_yaw_dbg.speed_only_active = 1U;
        }
        else
        {
            float target_deg;
            float ref_vel_rad_s;
            float ref_acc_rad_s2;
            if (yaw_mode == 2U)
            {
                /* 模式 2：以切入角度为中心的正弦波变速旋转验收 (±30°, 0.5Hz)，同步生成解析速度与加速度前馈 */
                const float sine_amp_deg = 30.0f;
                const float sine_omega = 2.0f * PI * 0.5f;
                float t_s = (float)(HAL_GetTick() - s_yaw_sine_start_ms) * 0.001f;
                float phase = sine_omega * t_s;
                float amp_rad = sine_amp_deg * DegreesToRadians;
                target_deg = s_yaw_sine_center_deg + sine_amp_deg * sinf(phase);
                ref_vel_rad_s = amp_rad * sine_omega * cosf(phase);
                ref_acc_rad_s2 = -amp_rad * sine_omega * sine_omega * sinf(phase);
                g_gimbal_yaw_target_deg = target_deg;
            }
            else
            {
                float raw_yaw_deg = (rc_gimbal_active != 0U)
                                        ? (gimbal_cmd_recv.yaw * RadiansToDegrees)
                                        : g_gimbal_yaw_target_deg;
                target_deg = isfinite(raw_yaw_deg) ? raw_yaw_deg : measure_deg;
                if (rc_gimbal_active != 0U)
                {
                    g_gimbal_yaw_target_deg = target_deg;
                }
                ref_vel_rad_s = ((rc_gimbal_active != 0U) && isfinite(gimbal_cmd_recv.yaw_vel))
                                    ? gimbal_cmd_recv.yaw_vel
                                    : 0.0f;
                ref_acc_rad_s2 = ((rc_gimbal_active != 0U) && isfinite(gimbal_cmd_recv.yaw_acc))
                                     ? gimbal_cmd_recv.yaw_acc
                                     : 0.0f;
            }
            float ref_vel_deg_s = ref_vel_rad_s * RadiansToDegrees;

            float vel_ff_deg_s = 0.0f;
            float acc_ff_nm = 0.0f;
            float fric_ff_nm = 0.0f;
            if (g_gimbal_yaw_ff_enable != 0U)
            {
                float vel_gain = Gimbal_Clamp(gimbal_yaw_vel_ff_gain, 0.0f, 1.5f);
                float acc_gain = Gimbal_Clamp(gimbal_yaw_acc_ff_gain, 0.0f, 0.25f);
                float kc = Gimbal_Clamp(g_gimbal_yaw_coulomb_ff_nm, 0.0f, 0.6f);
                float kv = Gimbal_Clamp(g_gimbal_yaw_viscous_ff, 0.0f, 0.5f);
                float v_th = (g_gimbal_yaw_fric_vel_th_ds >= 1.0f) ? g_gimbal_yaw_fric_vel_th_ds : 1.0f;

                vel_ff_deg_s = Gimbal_Clamp(vel_gain * ref_vel_deg_s,
                                            -GIMBAL_YAW_VEL_FF_MAX_DS,
                                            GIMBAL_YAW_VEL_FF_MAX_DS);
                acc_ff_nm = Gimbal_Clamp(acc_gain * ref_acc_rad_s2,
                                         -GIMBAL_YAW_ACC_FF_MAX_NM,
                                         GIMBAL_YAW_ACC_FF_MAX_NM);
                fric_ff_nm = Gimbal_Clamp(kc * tanhf(ref_vel_deg_s / v_th) + kv * ref_vel_rad_s,
                                          -GIMBAL_YAW_FRIC_FF_MAX_NM,
                                          GIMBAL_YAW_FRIC_FF_MAX_NM);
            }

            float total_ff_nm = Gimbal_Clamp(acc_ff_nm + fric_ff_nm + g_gimbal_yaw_ff_torque_nm,
                                             -GIMBAL_YAW_TOTAL_FF_MAX_NM,
                                             GIMBAL_YAW_TOTAL_FF_MAX_NM);

            /* 松杆停稳进入微误差带后柔和泄放残余积分，根治死区保留旧 Iout 引发的停车反复抖动 */
            float err_deg = target_deg - measure_deg;
            if ((g_gimbal_yaw_settle_bleed_en != 0U) &&
                (fabsf(ref_vel_deg_s) < 0.5f) &&
                (fabsf(err_deg) <= 0.15f) &&
                (fabsf(gyro_deg_s) < 2.0f))
            {
                yaw_dm_motor->angle_PID.Iout *= 0.95f;
                yaw_dm_motor->speed_PID.Iout *= 0.95f;
            }

            DM_Motor_Set_Speed_Only_Target(yaw_dm_motor, 0U, 0.0f);
            DM_Motor_Set_Target_Feedforward(yaw_dm_motor, vel_ff_deg_s, total_ff_nm);
            DM_Motor_Set_Target_Angle(yaw_dm_motor, target_deg);
            DM_Motor_Set_ClosedLoop_Enable(yaw_dm_motor, 1U);
            g_gimbal_yaw_dbg.target_deg = target_deg;
            g_gimbal_yaw_dbg.err_deg = err_deg;
            g_gimbal_yaw_dbg.vel_ff_deg_s = vel_ff_deg_s;
            g_gimbal_yaw_dbg.acc_ff_nm = acc_ff_nm;
            g_gimbal_yaw_dbg.fric_ff_nm = fric_ff_nm;
            g_gimbal_yaw_dbg.total_ff_nm = total_ff_nm;
            g_gimbal_yaw_dbg.test_mode_active = yaw_mode;
            g_gimbal_yaw_dbg.lock_active = 1U;
            g_gimbal_yaw_dbg.speed_only_active = 0U;
        }
    }

    if (yaw_dm_motor != NULL)
    {
        g_gimbal_yaw_dbg.speed_ref_deg_s = yaw_dm_motor->speed_PID.Ref;
        g_gimbal_yaw_dbg.speed_filtered_deg_s = yaw_dm_motor->FilteredSpeedFeedback;
        g_gimbal_yaw_dbg.angle_pid_out_deg_s = yaw_dm_motor->angle_PID.Output;
        g_gimbal_yaw_dbg.speed_pid_out_nm = yaw_dm_motor->speed_PID.Output;
        g_gimbal_yaw_dbg.cmd_vel_rad_s = yaw_dm_motor->Control_Info.Velocity;
        g_gimbal_yaw_dbg.cmd_kd = yaw_dm_motor->Control_Info.KD;
        g_gimbal_yaw_dbg.cmd_torque_nm = yaw_dm_motor->Control_Info.Torque;
    }
}

static float Gimbal_CalcBigPitchGravFF(float pos)
{
    /* 二连杆精确重力补偿：大 Pitch 臂自身重力矩 + 小 Pitch 前重传递过来的反作用重力矩 */
    float small_grav_couple_nm = -g_gimbal_pitch_gravity_ff;
    if (INS_IsFresh(GIMBAL_IMU_TIMEOUT_MS) &&
        (gimba_IMU_data != NULL) &&
        isfinite(gimba_IMU_data->PitchRad))
    {
        float small_cos = Gimbal_Clamp(cosf(gimba_IMU_data->PitchRad), 0.0f, 1.0f);
        small_grav_couple_nm = (-g_gimbal_pitch_gravity_ff) * small_cos;
    }
    float big_grav_ff_nm = GIMBAL_PITCH_BIG_GRAV_FF_NM * cosf(pos + GIMBAL_PITCH_BIG_GRAV_OFFSET_RAD)
                         + small_grav_couple_nm;
    return Gimbal_Clamp(big_grav_ff_nm, 0.0f, GIMBAL_PITCH_BIG_HOLD_MAX_NM);
}

/**
 * @brief 大 Pitch 平滑展开/主动趴低坐底卸载与顶紧竖直机械限位
 */
static void Gimbal_UpdateBigPitch(uint8_t enable_requested)
{
    uint32_t now_ms = HAL_GetTick();
    bool motor_ready = (pitch_big_dm_motor != NULL) &&
                       (pitch_big_dm_motor->Data.State == 1U) &&
                       (pitch_big_dm_motor->Data.rx_count > 0U) &&
                       isfinite(pitch_big_dm_motor->Data.Position);

    float pos = (pitch_big_dm_motor != NULL) ? pitch_big_dm_motor->Data.Position : 0.0f;
    g_gimbal_big_pitch_dbg.motor_pos_rad = pos;
    g_gimbal_big_pitch_dbg.motor_vel_rad_s = (pitch_big_dm_motor != NULL) ? pitch_big_dm_motor->Data.Velocity : 0.0f;
    g_gimbal_big_pitch_dbg.motor_torque_nm = (pitch_big_dm_motor != NULL) ? pitch_big_dm_motor->Data.Torque : 0.0f;

    uint8_t rc_gimbal_active = (gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE) ? 1U : 0U;
    /* 台架模式下始终保持大Pitch使能（deploy=1展开，deploy=0缓降折叠，均需闭环）；
     * 只有 enable_requested=0（台架总使能关）或 motor_ready=false 时才零力矩。 */
    uint8_t big_pitch_en = 1U;
    if ((enable_requested == 0U) || (big_pitch_en == 0U) || !motor_ready)
    {
        s_big_pitch_holding_stop = 0U;
        s_big_pitch_resting_fold = 0U;
        s_big_pitch_unload_ratio = 1.0f;
        s_big_pitch_was_active = 0U;
        s_big_pitch_was_hold_mode = 0U;
        s_big_pitch_cmd_vel = 0.0f;
        s_big_pitch_last_ms = now_ms;
        DM_Motor_Set_MIT_Target(pitch_big_dm_motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        g_gimbal_big_pitch_dbg.deploy_active = 0U;
        g_gimbal_big_pitch_dbg.holding_stop = 0U;
    }
    else
    {
        uint8_t rc_hold_mode = ((rc_gimbal_active != 0U) &&
                                (gimbal_cmd_recv.big_pitch_state == GIMBAL_BIG_PITCH_HOLD))
                                   ? 1U
                                   : 0U;
        float target_pos;
        if (rc_hold_mode != 0U)
        {
            if (s_big_pitch_was_hold_mode == 0U)
            {
                s_big_pitch_hold_pos = Gimbal_Clamp(pos, GIMBAL_PITCH_BIG_SOFT_MIN_RAD, GIMBAL_PITCH_BIG_MAX_RAD);
                /* Cancel any remaining descent trajectory when alignment is lost. */
                s_big_pitch_cmd_pos = s_big_pitch_hold_pos;
                s_big_pitch_cmd_vel = 0.0f;
                s_big_pitch_was_hold_mode = 1U;
            }
            target_pos = s_big_pitch_hold_pos;
        }
        else
        {
            s_big_pitch_was_hold_mode = 0U;
            if (rc_gimbal_active != 0U)
            {
                target_pos = (gimbal_cmd_recv.big_pitch_state == GIMBAL_BIG_PITCH_FOLD)
                                 ? GIMBAL_PITCH_BIG_MIN_RAD
                                 : GIMBAL_PITCH_BIG_DEPLOY_POS_RAD;
            }
            else
            {
                /* 台架模式：deploy_enable=1 → 展开到目标角；deploy_enable=0 → 缓降折叠到底限位
                 * 两者均走梯形速度规划，fold_rate 生效，不再直接零力矩释放 */
                target_pos = (g_gimbal_big_pitch_deploy_enable != 0U)
                                 ? Gimbal_Clamp(g_gimbal_big_pitch_deploy_pos,
                                               GIMBAL_PITCH_BIG_MIN_RAD,
                                               GIMBAL_PITCH_BIG_MAX_RAD)
                                 : GIMBAL_PITCH_BIG_MIN_RAD;
            }
        }

        /* 首次使能瞬间从当前编码器位置平滑起步，杜绝满力弹射 */
        if (s_big_pitch_was_active == 0U)
        {
            s_big_pitch_cmd_pos = Gimbal_Clamp(pos, GIMBAL_PITCH_BIG_SOFT_MIN_RAD, GIMBAL_PITCH_BIG_MAX_RAD);
            s_big_pitch_cmd_vel = 0.0f;
            s_big_pitch_last_ms = now_ms;
            s_big_pitch_was_active = 1U;
            if (((rc_hold_mode != 0U) || (target_pos <= (GIMBAL_PITCH_BIG_MIN_RAD + 0.01f))) &&
                (pos <= GIMBAL_PITCH_BIG_UNLOAD_ENTER_RAD))
            {
                /* 已经在底限位上时直接零力矩保持，避免无意义的抬起或发热 */
                s_big_pitch_resting_fold = 1U;
                s_big_pitch_unload_ratio = 0.0f;
            }
            else if ((rc_hold_mode != 0U) && (pos >= GIMBAL_PITCH_BIG_HOLD_ENTER_RAD))
            {
                s_big_pitch_holding_stop = 1U;
            }
        }

        float dt_s = (float)(now_ms - s_big_pitch_last_ms) * 0.001f;
        s_big_pitch_last_ms = now_ms;
        if (dt_s > 0.05f) dt_s = 0.05f;

        /* 1. 顶限位保持状态机（安全保护档维持现状；正常展开目标 >= 1.30 且减速到位时进入） */
        uint8_t prev_holding = s_big_pitch_holding_stop;
        if (rc_hold_mode == 0U)
        {
            if (target_pos < GIMBAL_PITCH_BIG_HOLD_ENTER_RAD)
            {
                s_big_pitch_holding_stop = 0U;
            }
            else if (s_big_pitch_holding_stop == 0U)
            {
                if ((pos >= GIMBAL_PITCH_BIG_HOLD_ENTER_RAD) && (fabsf(s_big_pitch_cmd_vel) <= 0.8f))
                {
                    s_big_pitch_holding_stop = 1U;
                }
            }
            else
            {
                if (pos < GIMBAL_PITCH_BIG_HOLD_EXIT_RAD)
                {
                    s_big_pitch_holding_stop = 0U;
                }
            }
        }
        else if ((s_big_pitch_holding_stop != 0U) && (pos < GIMBAL_PITCH_BIG_HOLD_EXIT_RAD))
        {
            s_big_pitch_holding_stop = 0U;
        }

        if ((prev_holding != 0U) && (s_big_pitch_holding_stop == 0U))
        {
            s_big_pitch_cmd_pos = Gimbal_Clamp(pos, GIMBAL_PITCH_BIG_SOFT_MIN_RAD, GIMBAL_PITCH_BIG_MAX_RAD);
            s_big_pitch_cmd_vel = 0.0f;
        }

        /* 2. 趴低坐底卸载状态机（安全保护档维持现状；折叠目标须等实测转速刹稳再柔和泄力坐底） */
        float vel = (pitch_big_dm_motor != NULL) ? pitch_big_dm_motor->Data.Velocity : 0.0f;
        uint8_t prev_resting = s_big_pitch_resting_fold;
        if (rc_hold_mode == 0U)
        {
            if (target_pos > (GIMBAL_PITCH_BIG_UNLOAD_ENTER_RAD + 0.05f))
            {
                s_big_pitch_resting_fold = 0U;
                s_big_pitch_unload_ratio = 1.0f;
            }
            else if ((s_big_pitch_resting_fold == 0U) &&
                     (target_pos <= (GIMBAL_PITCH_BIG_MIN_RAD + 0.01f)) &&
                     (s_big_pitch_cmd_pos <= (GIMBAL_PITCH_BIG_MIN_RAD + 0.01f)) &&
                     (pos <= GIMBAL_PITCH_BIG_UNLOAD_ENTER_RAD) &&
                     (fabsf(s_big_pitch_cmd_vel) <= 0.1f) &&
                     (fabsf(vel) <= 0.20f))
            {
                s_big_pitch_resting_fold = 1U;
                s_big_pitch_unload_ratio = 1.0f;
                s_big_pitch_cmd_vel = 0.0f;
            }
        }

        if ((prev_resting != 0U) && (s_big_pitch_resting_fold == 0U))
        {
            /* 从底限位重新抬起瞬间从实测位置 (约 0.01 rad) 零初速平滑起步 */
            s_big_pitch_cmd_pos = Gimbal_Clamp(pos, GIMBAL_PITCH_BIG_SOFT_MIN_RAD, GIMBAL_PITCH_BIG_MAX_RAD);
            s_big_pitch_cmd_vel = 0.0f;
        }

        if (s_big_pitch_holding_stop != 0U)
        {
            float hold_t = Gimbal_Clamp(g_gimbal_big_pitch_hold_torque, 0.0f, GIMBAL_PITCH_BIG_HOLD_MAX_NM);
            float hold_kp = GIMBAL_PITCH_BIG_HOLD_KP;
            float hold_kd = Gimbal_Clamp(g_gimbal_big_pitch_hold_kd, 0.0f, 5.0f);
            s_big_pitch_cmd_vel = 0.0f;
            DM_Motor_Set_MIT_Target(pitch_big_dm_motor, GIMBAL_PITCH_BIG_MAX_RAD, 0.0f, hold_kp, hold_kd, hold_t);
        }
        else if (s_big_pitch_resting_fold != 0U)
        {
            if (s_big_pitch_unload_ratio > 0.0f)
            {
                s_big_pitch_unload_ratio -= dt_s / GIMBAL_PITCH_BIG_UNLOAD_TIME_S;
                if (s_big_pitch_unload_ratio < 0.0f)
                {
                    s_big_pitch_unload_ratio = 0.0f;
                }
            }

            if (s_big_pitch_unload_ratio > 0.0f)
            {
                float unload_ff = Gimbal_CalcBigPitchGravFF(pos) * s_big_pitch_unload_ratio;
                DM_Motor_Set_MIT_Target(pitch_big_dm_motor, 0.0f, 0.0f, 0.0f, GIMBAL_PITCH_BIG_UNLOAD_KD, unload_ff);
            }
            else
            {
                /* 已柔和坐稳到底限位：纯零力矩 + 极轻被动阻尼，彻底消除发热 */
                DM_Motor_Set_MIT_Target(pitch_big_dm_motor, 0.0f, 0.0f, 0.0f, GIMBAL_PITCH_BIG_REST_KD, 0.0f);
            }
        }
        else
        {
            float big_grav_ff_nm = Gimbal_CalcBigPitchGravFF(pos);

            /* 上下分速梯形规划：上升快拉、下落提前平缓刹车防砸底 */
            float pos_err = target_pos - s_big_pitch_cmd_pos;
            float dist = fabsf(pos_err);
            float v_max = (pos_err >= 0.0f)
                              ? Gimbal_Clamp(g_gimbal_big_pitch_ramp_rate, 0.3f, GIMBAL_PITCH_BIG_RAMP_MAX_RAD_S)
                              : Gimbal_Clamp(g_gimbal_big_pitch_fold_rate, 0.3f, GIMBAL_PITCH_BIG_RAMP_MAX_RAD_S);
            float a_max = (pos_err >= 0.0f)
                              ? GIMBAL_PITCH_BIG_RAMP_ACC_UP
                              : GIMBAL_PITCH_BIG_RAMP_ACC_DOWN;

            if (dist <= 0.002f)
            {
                s_big_pitch_cmd_pos = target_pos;
                s_big_pitch_cmd_vel = 0.0f;
            }
            else
            {
                float v_brake = sqrtf(2.0f * a_max * dist);
                float v_des_mag = (v_brake < v_max) ? v_brake : v_max;
                float v_des = (pos_err > 0.0f) ? v_des_mag : -v_des_mag;

                float dv_max = a_max * dt_s;
                float dv = v_des - s_big_pitch_cmd_vel;
                if (dv > dv_max) dv = dv_max;
                else if (dv < -dv_max) dv = -dv_max;
                s_big_pitch_cmd_vel += dv;

                float next_pos = s_big_pitch_cmd_pos + s_big_pitch_cmd_vel * dt_s;
                if ((pos_err > 0.0f && next_pos >= target_pos) ||
                    (pos_err < 0.0f && next_pos <= target_pos))
                {
                    s_big_pitch_cmd_pos = target_pos;
                    s_big_pitch_cmd_vel = 0.0f;
                }
                else
                {
                    s_big_pitch_cmd_pos = Gimbal_Clamp(next_pos, GIMBAL_PITCH_BIG_SOFT_MIN_RAD, GIMBAL_PITCH_BIG_MAX_RAD);
                }
            }

            float d_kp = Gimbal_Clamp(g_gimbal_big_pitch_deploy_kp, 0.0f, 40.0f);
            float d_kd = Gimbal_Clamp(g_gimbal_big_pitch_deploy_kd, 0.0f, 5.0f);
            float d_ff = Gimbal_Clamp(big_grav_ff_nm + g_gimbal_big_pitch_deploy_ff,
                                      -GIMBAL_PITCH_BIG_HOLD_MAX_NM,
                                      GIMBAL_PITCH_BIG_HOLD_MAX_NM);
            DM_Motor_Set_MIT_Target(pitch_big_dm_motor, s_big_pitch_cmd_pos, s_big_pitch_cmd_vel, d_kp, d_kd, d_ff);
        }
        g_gimbal_big_pitch_dbg.deploy_active = 1U;
        g_gimbal_big_pitch_dbg.holding_stop = s_big_pitch_holding_stop;
    }

    if (pitch_big_dm_motor != NULL)
    {
        g_gimbal_big_pitch_dbg.cmd_pos_rad = pitch_big_dm_motor->Control_Info.Position;
        g_gimbal_big_pitch_dbg.cmd_kp = pitch_big_dm_motor->Control_Info.KP;
        g_gimbal_big_pitch_dbg.cmd_kd = pitch_big_dm_motor->Control_Info.KD;
        g_gimbal_big_pitch_dbg.cmd_torque_nm = pitch_big_dm_motor->Control_Info.Torque;
    }
}

void Update_Gimbal_To_Vision_Packet(void)
{
    gimbal_tx_data.q[0] = gimba_IMU_data->q[0]; // w
    gimbal_tx_data.q[1] = gimba_IMU_data->q[1]; // x
    gimbal_tx_data.q[2] = gimba_IMU_data->q[2]; // y
    gimbal_tx_data.q[3] = gimba_IMU_data->q[3]; // z

    gimbal_tx_data.yaw   = gimba_IMU_data->YawRad;
    gimbal_tx_data.pitch = gimba_IMU_data->PitchRad;

    gimbal_tx_data.yaw_vel   = gimba_IMU_data->Gyro[IMU_GYRO_INDEX_YAW] * DegreesToRadians;
    gimbal_tx_data.pitch_vel = gimba_IMU_data->Gyro[IMU_GYRO_INDEX_PITCH] * DegreesToRadians;

    gimbal_tx_data.mode = 1;
    gimbal_tx_data.bullet_speed = 25.0f;
    gimbal_tx_data.bullet_count = 0;

    MiniPC_Transmit_Info();
}

void GimbalInit(void)
{
    const uint8_t pid_profile = GIMBAL_PID_PROFILE_SELECT;
    gimba_IMU_data = INS_GetOutput();

    /* 1. Yaw 电机：DM4310, MIT 模式，CAN1 (过滑环)，tx=0x0A, rx=0x01
     *    pos_min/pos_max 置 0 关闭多圈编码器软限位，绑定 CH010 统一 FLU YawTotalAngle / Gyro[Z] */
    DM_Motor_Init_Config_s dm_yaw_config = {
        .motor_type = DM4310,
        .control_mode = MIT,
        .param_limits = {
            .P_MAX = GIMBAL_YAW_P_MAX,
            .V_MAX = GIMBAL_YAW_V_MAX,
            .T_MAX = GIMBAL_YAW_T_MAX,
        },
        .pos_min = 0.0f,
        .pos_max = 0.0f,
        .can_init_config = {
            .can_handle = GIMBAL_YAW_CAN_HANDLE,
            .tx_id = GIMBAL_YAW_TX_ID,
            .rx_id = GIMBAL_YAW_RX_ID,
        },
        .angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
        .speed_feedback_ptr = &gimba_IMU_data->Gyro[IMU_GYRO_INDEX_YAW],
        .speed_feedback_lpf_alpha = 0.4f,
        .output_dir = GIMBAL_YAW_DIR,
        .native_kd = GIMBAL_F405_YAW_MIT_KD,
        .max_torque_limit = 2.5f,
    };
    dm_yaw_config.angle_pid_config = gimbal_yaw_angle_pid_f405;
    dm_yaw_config.speed_pid_config = gimbal_yaw_speed_pid_f405;
    yaw_dm_motor = DM_Motor_Init(&dm_yaw_config);

    /* 2. 小 Pitch 电机（云台俯仰，IMU 所在臂）：DM4310, MIT 模式，CAN2 (同摩擦轮)，tx=0x05, rx=0x05
     *    按 GIMBAL_PID_PROFILE_SELECT 可在 F405 参数适配档与原 DM3507 双环档间一键切换 */
    DM_Motor_Init_Config_s dm_pitch_small_config = {
        .motor_type = DM4310,
        .control_mode = MIT,
        .param_limits = {
            .P_MAX = GIMBAL_PITCH_SMALL_P_MAX,
            .V_MAX = GIMBAL_PITCH_SMALL_V_MAX,
            .T_MAX = GIMBAL_PITCH_SMALL_T_MAX,
        },
        .pos_min = GIMBAL_PITCH_SMALL_MIN_RAD,
        .pos_max = GIMBAL_PITCH_SMALL_MAX_RAD,
        .can_init_config = {
            .can_handle = GIMBAL_PITCH_SMALL_CAN_HANDLE,
            .tx_id = GIMBAL_PITCH_SMALL_TX_ID,
            .rx_id = GIMBAL_PITCH_SMALL_RX_ID,
        },
        .angle_feedback_ptr = &gimba_IMU_data->Pitch,
        .speed_feedback_ptr = &gimba_IMU_data->Gyro[IMU_GYRO_INDEX_PITCH],
        .speed_feedback_lpf_alpha = 0.45f,
        .output_dir = GIMBAL_PITCH_SMALL_DIR,
        .native_kd = (pid_profile == GIMBAL_PID_PROFILE_F405) ? GIMBAL_F405_PITCH_MIT_KD : 0.3f,
        .max_torque_limit = 2.5f,
    };
    dm_pitch_small_config.angle_pid_config = gimbal_pitch_angle_pid_profiles[pid_profile];
    dm_pitch_small_config.speed_pid_config = gimbal_pitch_speed_pid_profiles[pid_profile];
    pitch_small_dm_motor = DM_Motor_Init(&dm_pitch_small_config);

    /* 3. 大 Pitch 电机（下端折叠机构臂，带机械限位）：DM4310, MIT 模式，CAN2 (同摩擦轮)，tx=0x06, rx=0x01 */
    DM_Motor_Init_Config_s dm_pitch_big_config = {
        .motor_type = DM4310,
        .control_mode = MIT,
        .param_limits = {
            .P_MAX = GIMBAL_PITCH_BIG_P_MAX,
            .V_MAX = GIMBAL_PITCH_BIG_V_MAX,
            .T_MAX = GIMBAL_PITCH_BIG_T_MAX,
        },
        .pos_min = GIMBAL_PITCH_BIG_SOFT_MIN_RAD,
        .pos_max = GIMBAL_PITCH_BIG_MAX_RAD,
        .can_init_config = {
            .can_handle = GIMBAL_PITCH_BIG_CAN_HANDLE,
            .tx_id = GIMBAL_PITCH_BIG_TX_ID,
            .rx_id = GIMBAL_PITCH_BIG_RX_ID,
        },
        .angle_feedback_ptr = NULL,
        .speed_feedback_ptr = NULL,
        .speed_feedback_lpf_alpha = 0.0f,
    };
    pitch_big_dm_motor = DM_Motor_Init(&dm_pitch_big_config);

    /* 初始 MIT 目标全部清零，保证任何情况下上电绝不出力 */
    Gimbal_SetAllZeroTorqueMIT();

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

void GimbalTask(void)
{
    DM_Motor_Info_Typedef *motors[3] = {
        yaw_dm_motor,
        pitch_small_dm_motor,
        pitch_big_dm_motor,
    };

    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    pitch_target_rad = gimbal_cmd_recv.pitch;

    /* 调试清错开关：置 1 后向 4 颗电机（含拨弹轮）登记一次 0xFB 清错请求，由 CAN_Task 统一错峰发送 */
    if (g_gimbal_dm_clear_err != 0U)
    {
        g_gimbal_dm_clear_err = 0U;
        for (uint8_t i = 0U; i < 3U; ++i)
        {
            DM_Motor_Request_Clear_Error(motors[i]);
        }
        Shoot_RequestLoaderClearError();
    }

    /* 遥控器在线且拨入急停/互锁时 (rc_estop == 1) 拥有一票否决权，立即硬件失能；
     * 遥控器离线时 (rc_estop == 0) 保留 g_gimbal_dm_bench_enable 供 VS 单轴台架调试。 */
    uint8_t enable_requested = ((gimbal_cmd_recv.rc_estop == 0U) &&
                                ((g_gimbal_dm_bench_enable != 0U) ||
                                 (gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE)))
                                   ? 1U
                                   : 0U;
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        DM_Motor_Set_Enable(motors[i], enable_requested);
    }

    /* 三轴分别由独立开关门控，互不干扰（默认全 0 锁纯零力矩） */
    Gimbal_UpdateBigPitch(enable_requested);
    Gimbal_UpdateSmallPitchLock(enable_requested);
    Gimbal_UpdateYawLock(enable_requested);

    /* 反馈数据更新（保持与 Control_Task 接口兼容） */
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    if (yaw_dm_motor != NULL)
    {
        gimbal_feedback_data.yaw_motor_single_round_angle =
            Gimbal_RadToSingleRoundDeg(yaw_dm_motor->Data.Position);
    }

    if (g_gimbal_pitch_dbg.speed_only_active != 0U)
    {
        USART_Vofa_Justfloat_Transmit(g_gimbal_pitch_dbg.speed_ref_deg_s,
                                      g_gimbal_pitch_dbg.speed_filtered_deg_s,
                                      g_gimbal_pitch_dbg.cmd_torque_nm);
    }
    else if (g_gimbal_pitch_dbg.test_mode_active == GIMBAL_PITCH_TEST_OPEN_GRAV_KD)
    {
        USART_Vofa_Justfloat_Transmit(g_gimbal_pitch_dbg.measure_deg,
                                      g_gimbal_pitch_dbg.gyro_deg_s,
                                      g_gimbal_pitch_dbg.cmd_torque_nm);
    }
    else
    {
        USART_Vofa_Justfloat_Transmit(g_gimbal_pitch_dbg.target_deg,
                                      g_gimbal_pitch_dbg.measure_deg,
                                      g_gimbal_pitch_dbg.cmd_torque_nm);
    }

    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);

    Update_Gimbal_To_Vision_Packet();
}
