/**
  ******************************************************************************
  * @file           : Control_Task.c
  * @brief          : Control task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Control_Task.h"
#include "cmsis_os.h"
#include "bsp_uart.h"
#include "vt03_control.h"
#include "VT03.h"
//#include "PID.h"
//#include "Motor.h"
#include "message_center.h"
#include "math_utils.h"
#include "dji_motor.h"
#include "bsp_dwt.h"
#include "INS_Task.h"
#include "robot_def.h"
#include "gimbal.h"
#include "shoot.h"
#include "chassis.h"
#include "board_comm.h"
#include "MiniPC.h"
#include <math.h>
#include <string.h>

#include "ws2812b.h"

/* Original mouse/keyboard branch stays disabled. UART5 has no control authority. */
#define CONTROL_REMOTE_ONLY 1U
volatile uint8_t g_vt03_autoaim_toggle_mode = 1U; /* 0 hold, 1 toggle */
volatile uint8_t g_vision_autofire_enable = 1U;   /* 1: 自瞄+按住扳机时由上位机 mode==2 控火(短脉冲单发/持续连发); 0: 退回手动扳机 */
volatile uint8_t g_vision_single_only = 0U;       /* 1: 自瞄仅响应 mode 1->2 上升沿纯单发(不自动转连发); 0: 持续 mode==2 超阈值转连发 */
volatile uint32_t g_vt03_trigger_burst_hold_ms = VT03_TRIGGER_BURST_HOLD_MS; /* 点按单发 / 长按(或持续 mode==2)连发切换阈值 (ms) */
volatile uint8_t g_autoaim_lock_chassis = 0U;     /* 1: 自瞄时底盘原地锁死 (NO_FOLLOW + 零速，屏蔽平移与小陀螺); 0: 恢复跟随/平移/小陀螺 */
volatile uint8_t g_follow_lock_chassis = 0U;      /* 1: S 档 FOLLOW 原地锁死底盘(默认，保留拨轮小陀螺); 0: S 档 FOLLOW 正常底盘跟随与平移 */
volatile float g_chassis_linear_accel_mm_s2 = BOARD_CHASSIS_LINEAR_ACCEL_MM_S2; /* 底盘平移加速斜坡 (mm/s^2)，调试器可实时调参，<=0 关闭 */
volatile float g_chassis_linear_decel_mm_s2 = BOARD_CHASSIS_LINEAR_DECEL_MM_S2; /* 底盘平移减速斜坡 (mm/s^2)，调试器可实时调参，<=0 关闭 */
static ChassisLinearRamp_t s_chassis_linear_ramp = {0};
volatile uint8_t g_vt03_friction_enabled, g_vt03_autoaim_enabled;
volatile uint8_t g_vt03_trigger_pressed, g_vt03_spin_enabled;
static RemoteState s_remote;
static VT03_Ctrl_t s_input;
static bool s_online;

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define VT03_RC_GIMBAL_STEP_RAD (0.0002f * DegreesToRadians)
#define VT03_MOUSE_GIMBAL_STEP_RAD (0.005f * DegreesToRadians)
#define CONTROL_TASK_PERIOD_S 0.005f
#define DR16_STICK_DEADBAND VT03_DEADBAND
#define VISION_RX_TIMEOUT_MS 200U
#define VISION_AIM_NEAR_ZERO_RAD (1.0f * DegreesToRadians)
#define VISION_AIM_ZERO_SNAP_DELTA_RAD (6.0f * DegreesToRadians)
#define VISION_AIM_REACQUIRE_DELTA_RAD (4.0f * DegreesToRadians)
#define VISION_AIM_REACQUIRE_FRAMES 3U

typedef enum
{
    /* Keep existing enum values for Watch and LED diagnostics. */
    DR16_CTRL_OFFLINE       = 0U, /* VT03 timeout */
    DR16_CTRL_ESTOP         = 1U, /* C or PAUSE */
    DR16_CTRL_INTERLOCK     = 2U, /* waiting for C -> neutral N */
    DR16_CTRL_SAFE_HOLD     = 3U, /* N */
    DR16_CTRL_MANUAL_FOLD   = 4U, /* PAUSE */
    DR16_CTRL_MANUAL_DEPLOY = 5U, /* S or independent test */
    DR16_CTRL_AUTO_AIM      = 6U, /* S + FN2 */
} DR16_Ctrl_State_e;

/* VT03 摇杆满杆云台角速度（保留原 Watch 变量名）。 */
volatile float g_dr16_yaw_rate_deg_s = 160.0f;
volatile float g_dr16_pitch_rate_deg_s = 80.0f;
volatile float g_dr16_yaw_acc_lpf_alpha = 0.35f; /* Yaw 指令加速度一阶低通系数 (200Hz 下 0.35 约 17Hz 截止) */
volatile DR16_Ctrl_State_e g_dr16_ctrl_state = DR16_CTRL_OFFLINE;
volatile float g_dr16_yaw_boot_enc_rad = 0.0f;  /* 上电首帧 Yaw 编码器角（台架折叠归中基准，与 s_dr16_yaw_boot_enc_rad 同步） */
volatile uint8_t g_dr16_auto_aim_active = 0U;    /* FN2 自瞄 */
volatile uint8_t g_dr16_vision_tracking = 0U;    /* 1: 视觉在线且有效锁定目标 */
volatile uint8_t g_dr16_vision_fire_cmd = 0U;    /* 1: 视觉有效锁定且上位机 mode==2 请求开火 */

volatile float g_mouse_yaw_vel_ff_gain = 0.7f;
volatile float g_mouse_pitch_vel_ff_gain = 0.6f;
volatile float g_ui_pitch_deg = 0.0f;
volatile uint8_t g_ui_fire_mode_selected = LOAD_1_BULLET;
volatile uint8_t g_ui_loader_mode_state = LOAD_STOP;
volatile uint8_t g_ui_friction_state = FRICTION_OFF;
volatile uint8_t g_ui_gimbal_enabled_state = 0U;
volatile int16_t g_ui_friction_current = 0;
volatile int16_t g_ui_loader_current = 0;

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

//static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
//static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等


static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
 Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

Robot_Status_e robot_state; // 机器人整体工作状态

static bool gimbal_enabled = false; // 云台使能软开关，初始为 false (失能)
#if !CONTROL_REMOTE_ONLY
static uint8_t last_fn_1_state = 0; // 用于检测 fn_1 是否产生按下动作 (边沿检测)
static uint8_t vt03_lost_pending = 0;
static uint32_t vt03_lost_start_ms = 0;
#endif

void RobotCMDInit()
{


    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
    gimbal_cmd_send.pitch = 0;

		// 初始化 WS2812B
    WS2812B_Init();
		WS2812B_SetBrightness(10);//亮度更改入口
    // 开机默认绿色，提示初始化成功
    WS2812B_SetPixelColor(0, 0, 255, 0); 
    WS2812B_Show();
	
    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}


/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
     angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
    //    chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
    //    chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
    //    chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
#else // 小于180度
    if (angle > YAW_ALIGN_ANGLE);
        // chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f);
        // chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else;
        // chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
#endif
}

// 记录上一次的云台模式，用于判断模式切换的瞬间
static uint8_t last_gimbal_mode = GIMBAL_ZERO_FORCE;

typedef struct
{
    float hold_yaw_rad;
    float hold_pitch_rad;
    float yaw_vel_rad_s;
    float yaw_acc_rad_s2;
    float pitch_vel_rad_s;
    float pitch_acc_rad_s2;
    float candidate_yaw_rad;
    float candidate_pitch_rad;
    uint8_t candidate_frames;
    bool have_hold_target;
    bool have_candidate;
    bool waiting_reacquire;
    bool tracking_valid;
    bool fire_valid;
} VisionAimTracker_s;

static VisionAimTracker_s vision_aim_tracker = {0};

static float Control_ClampPitchRad(float pitch_rad)
{
    if (pitch_rad > GIMBAL_PITCH_MAX_RAD) return GIMBAL_PITCH_MAX_RAD;
    if (pitch_rad < GIMBAL_PITCH_MIN_RAD) return GIMBAL_PITCH_MIN_RAD;
    return pitch_rad;
}

static float Control_WrapAngleDiffRad(float diff_rad)
{
    float wrapped = fmodf(diff_rad + PI, PI2);
    if (wrapped < 0.0f)
    {
        wrapped += PI2;
    }
    return wrapped - PI;
}

/* 将上位机单圈 [-PI, PI] 目标 Yaw 按最短路径展开到当前多圈 YawTotalAngleRad 附近，防止跨 ±180° 甩头 */
static float Control_UnwrapYawNearRefRad(float single_turn_yaw_rad, float ref_yaw_rad)
{
    return ref_yaw_rad + Control_WrapAngleDiffRad(single_turn_yaw_rad - ref_yaw_rad);
}

static void VisionAimTracker_EnterHoldCurrent(void)
{
    attitude_t *imu = INS_GetOutput();
    vision_aim_tracker.hold_yaw_rad = imu->YawTotalAngleRad;
    vision_aim_tracker.hold_pitch_rad = Control_ClampPitchRad(imu->PitchRad);
    vision_aim_tracker.have_hold_target = true;
    vision_aim_tracker.have_candidate = false;
    vision_aim_tracker.candidate_frames = 0;
    vision_aim_tracker.waiting_reacquire = true;
    vision_aim_tracker.tracking_valid = false;
    vision_aim_tracker.fire_valid = false;
    vision_aim_tracker.yaw_vel_rad_s = 0.0f;
    vision_aim_tracker.yaw_acc_rad_s2 = 0.0f;
    vision_aim_tracker.pitch_vel_rad_s = 0.0f;
    vision_aim_tracker.pitch_acc_rad_s2 = 0.0f;
}

static void VisionAimTracker_Reset(void)
{
    memset(&vision_aim_tracker, 0, sizeof(vision_aim_tracker));
}

static void VisionAimTracker_Update(void)
{
    attitude_t *imu = INS_GetOutput();
    VisionToGimbal_t rx_snapshot;
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    rx_snapshot = vision_rx_data;
    const bool vision_online = MiniPC_IsOnline(VISION_RX_TIMEOUT_MS);
    __set_PRIMASK(irq);

    float raw_yaw_rad = rx_snapshot.yaw;
    float raw_pitch_rad = rx_snapshot.pitch;
    bool data_finite = isfinite(raw_yaw_rad) && isfinite(raw_pitch_rad);
    bool mode_valid = (rx_snapshot.mode == 1U) || (rx_snapshot.mode == 2U);

    if (!vision_online || !data_finite || !mode_valid)
    {
        if (vision_aim_tracker.have_hold_target)
        {
            vision_aim_tracker.waiting_reacquire = true;
        }
        vision_aim_tracker.have_candidate = false;
        vision_aim_tracker.candidate_frames = 0;
        vision_aim_tracker.tracking_valid = false;
        vision_aim_tracker.fire_valid = false;
        vision_aim_tracker.yaw_vel_rad_s = 0.0f;
        vision_aim_tracker.yaw_acc_rad_s2 = 0.0f;
        vision_aim_tracker.pitch_vel_rad_s = 0.0f;
        vision_aim_tracker.pitch_acc_rad_s2 = 0.0f;
        return;
    }

    float unwrapped_yaw_rad = Control_UnwrapYawNearRefRad(raw_yaw_rad, imu->YawTotalAngleRad);
    float clamped_pitch_rad = Control_ClampPitchRad(raw_pitch_rad);

    bool near_zero = (fabsf(raw_yaw_rad) < VISION_AIM_NEAR_ZERO_RAD) &&
                     (fabsf(raw_pitch_rad) < VISION_AIM_NEAR_ZERO_RAD);
    bool zero_snap = vision_aim_tracker.have_hold_target &&
                     near_zero &&
                     ((fabsf(Control_WrapAngleDiffRad(raw_yaw_rad - vision_aim_tracker.hold_yaw_rad)) > VISION_AIM_ZERO_SNAP_DELTA_RAD) ||
                      (fabsf(clamped_pitch_rad - vision_aim_tracker.hold_pitch_rad) > VISION_AIM_ZERO_SNAP_DELTA_RAD));
    if (zero_snap)
    {
        if (vision_aim_tracker.have_hold_target)
        {
            vision_aim_tracker.waiting_reacquire = true;
        }
        vision_aim_tracker.have_candidate = false;
        vision_aim_tracker.candidate_frames = 0;
        vision_aim_tracker.tracking_valid = false;
        vision_aim_tracker.fire_valid = false;
        vision_aim_tracker.yaw_vel_rad_s = 0.0f;
        vision_aim_tracker.yaw_acc_rad_s2 = 0.0f;
        vision_aim_tracker.pitch_vel_rad_s = 0.0f;
        vision_aim_tracker.pitch_acc_rad_s2 = 0.0f;
        return;
    }

    if (vision_aim_tracker.waiting_reacquire)
    {
        bool candidate_continuous = !vision_aim_tracker.have_candidate ||
                                    ((fabsf(Control_WrapAngleDiffRad(raw_yaw_rad - vision_aim_tracker.candidate_yaw_rad)) <= VISION_AIM_REACQUIRE_DELTA_RAD) &&
                                     (fabsf(clamped_pitch_rad - vision_aim_tracker.candidate_pitch_rad) <= VISION_AIM_REACQUIRE_DELTA_RAD));

        vision_aim_tracker.candidate_frames = candidate_continuous ? (vision_aim_tracker.candidate_frames + 1U) : 1U;
        vision_aim_tracker.candidate_yaw_rad = raw_yaw_rad;
        vision_aim_tracker.candidate_pitch_rad = clamped_pitch_rad;
        vision_aim_tracker.have_candidate = true;

        if (vision_aim_tracker.candidate_frames >= VISION_AIM_REACQUIRE_FRAMES)
        {
            vision_aim_tracker.hold_yaw_rad = unwrapped_yaw_rad;
            vision_aim_tracker.hold_pitch_rad = clamped_pitch_rad;
            vision_aim_tracker.have_hold_target = true;
            vision_aim_tracker.waiting_reacquire = false;
            vision_aim_tracker.tracking_valid = true;
            vision_aim_tracker.fire_valid = (rx_snapshot.mode == 2U);
            vision_aim_tracker.yaw_vel_rad_s = isfinite(rx_snapshot.yaw_vel) ? rx_snapshot.yaw_vel : 0.0f;
            vision_aim_tracker.yaw_acc_rad_s2 = isfinite(rx_snapshot.yaw_acc) ? rx_snapshot.yaw_acc : 0.0f;
            vision_aim_tracker.pitch_vel_rad_s = isfinite(rx_snapshot.pitch_vel) ? rx_snapshot.pitch_vel : 0.0f;
            vision_aim_tracker.pitch_acc_rad_s2 = isfinite(rx_snapshot.pitch_acc) ? rx_snapshot.pitch_acc : 0.0f;
        }
        else
        {
            vision_aim_tracker.tracking_valid = false;
            vision_aim_tracker.fire_valid = false;
            vision_aim_tracker.yaw_vel_rad_s = 0.0f;
            vision_aim_tracker.yaw_acc_rad_s2 = 0.0f;
            vision_aim_tracker.pitch_vel_rad_s = 0.0f;
            vision_aim_tracker.pitch_acc_rad_s2 = 0.0f;
        }
        return;
    }

    vision_aim_tracker.hold_yaw_rad = unwrapped_yaw_rad;
    vision_aim_tracker.hold_pitch_rad = clamped_pitch_rad;
    vision_aim_tracker.have_hold_target = true;
    vision_aim_tracker.tracking_valid = true;
    vision_aim_tracker.fire_valid = (rx_snapshot.mode == 2U);
    vision_aim_tracker.yaw_vel_rad_s = isfinite(rx_snapshot.yaw_vel) ? rx_snapshot.yaw_vel : 0.0f;
    vision_aim_tracker.yaw_acc_rad_s2 = isfinite(rx_snapshot.yaw_acc) ? rx_snapshot.yaw_acc : 0.0f;
    vision_aim_tracker.pitch_vel_rad_s = isfinite(rx_snapshot.pitch_vel) ? rx_snapshot.pitch_vel : 0.0f;
    vision_aim_tracker.pitch_acc_rad_s2 = isfinite(rx_snapshot.pitch_acc) ? rx_snapshot.pitch_acc : 0.0f;
}

#if CONTROL_REMOTE_ONLY
#include "fold_yaw.h"
static FoldYaw s_fold_yaw;
static RemoteFireTrigger s_fire_trigger;
static bool s_s_fold_yaw_locked = false;
static bool s_s_fold_yaw_aligned = false;
static float s_s_fold_yaw_lock_pos = 0.0f;

static float s_dr16_prev_yaw_vel_rad_s = 0.0f;
static float s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
static uint8_t s_dr16_yaw_boot_captured = 0U;
static float s_dr16_yaw_boot_enc_rad = 0.0f;
static uint8_t s_dr16_yaw_lock_captured = 0U;
static float s_dr16_yaw_lock_imu_rad = 0.0f;
static DR16_Ctrl_State_e s_dr16_last_state = DR16_CTRL_OFFLINE;
static uint8_t s_dr16_last_led_code = 0xFFU;
/* bit0 未对齐，bit1 大 Pitch 反馈，bit2 摩擦轮，bit3 Yaw 反馈，bit4 折叠故障。 */
static volatile uint8_t g_dr16_fold_block_mask;

static int16_t DR16_ApplyDeadband(int16_t raw)
{
    if (raw <= DR16_STICK_DEADBAND && raw >= -DR16_STICK_DEADBAND)
    {
        return 0;
    }
    return raw;
}

static void VT03_SetLoaderJogCommand(bool stopped, bool vision_fire_allowed, uint32_t now_ms)
{
    uint32_t burst_hold_ms = g_vt03_trigger_burst_hold_ms;
    if (burst_hold_ms < 50U) burst_hold_ms = 50U;
    else if (burst_hold_ms > 2000U) burst_hold_ms = 2000U;

    const RemoteFireCmd fire_cmd = RemoteFireStep(&s_fire_trigger,
                                                  s_remote.friction, s_remote.trigger,
                                                  s_remote.aim, g_vision_autofire_enable != 0U,
                                                  vision_fire_allowed,
                                                  g_vision_single_only != 0U,
                                                  burst_hold_ms, now_ms);

    shoot_cmd_send.load_mode = LOAD_MANUAL_JOG;
    shoot_cmd_send.loader_jog_tick_ms = now_ms;
    shoot_cmd_send.loader_single_shot_seq = fire_cmd.single_seq;

    if (fire_cmd.burst_forward)
    {
        float burst_vel = fabsf(g_loader_burst_vel_rad_s);
        if (!isfinite(burst_vel) || burst_vel < 1.0f) burst_vel = 1.0f;
        else if (burst_vel > -LOADER_JOG_MIN_VELOCITY_RAD_S) burst_vel = -LOADER_JOG_MIN_VELOCITY_RAD_S;
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.loader_jog_velocity_rad_s = -burst_vel;
        g_ui_fire_mode_selected = LOAD_BURSTFIRE;
    }
    else if (fire_cmd.single_fired || (g_loader_single_active != 0U))
    {
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        shoot_cmd_send.loader_jog_velocity_rad_s = 0.0f;
        g_ui_fire_mode_selected = LOAD_1_BULLET;
    }
    else if (s_remote.reverse && stopped)
    {
        shoot_cmd_send.load_mode = LOAD_REVERSE;
        shoot_cmd_send.loader_jog_velocity_rad_s = LOADER_JOG_MAX_VELOCITY_RAD_S;
    }
}

static void DR16_UpdateStatusLED(DR16_Ctrl_State_e state, uint8_t vision_tracking)
{
    uint8_t led_code = (uint8_t)state;
    if ((state == DR16_CTRL_AUTO_AIM) && (vision_tracking != 0U))
    {
        led_code = 0x80U;
    }
    if (led_code == s_dr16_last_led_code)
    {
        return;
    }
    s_dr16_last_led_code = led_code;

    uint8_t r = 255U, g = 0U, b = 0U;
    switch (state)
    {
        case DR16_CTRL_OFFLINE:
        case DR16_CTRL_ESTOP:
            r = 255U; g = 0U; b = 0U;     /* 红：离线 / 急停 */
            break;
        case DR16_CTRL_INTERLOCK:
            r = 255U; g = 80U; b = 0U;    /* 橙：开机互锁未解锁 */
            break;
        case DR16_CTRL_SAFE_HOLD:
            r = 255U; g = 200U; b = 0U;   /* 黄：安全保护锁姿 */
            break;
        case DR16_CTRL_MANUAL_FOLD:
            r = 0U; g = 220U; b = 220U;   /* 青：手动折叠坐底 */
            break;
        case DR16_CTRL_MANUAL_DEPLOY:
            r = 0U; g = 255U; b = 0U;     /* 绿：手动展开起立 */
            break;
        case DR16_CTRL_AUTO_AIM:
            if (vision_tracking != 0U)
            {
                r = 0U; g = 120U; b = 255U; /* 蓝：自瞄锁定跟踪中 */
            }
            else
            {
                r = 180U; g = 0U; b = 255U; /* 紫：自瞄待机保持 */
            }
            break;
        default:
            break;
    }
    WS2812B_SetPixelColor(0, r, g, b);
    WS2812B_Show();
}

static void DR16_SetZeroForceOutputs(uint8_t rc_estop, DR16_Ctrl_State_e state)
{
    gimbal_enabled = false;
    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    gimbal_cmd_send.big_pitch_state = GIMBAL_BIG_PITCH_HOLD;
    gimbal_cmd_send.rc_estop = rc_estop;
    gimbal_cmd_send.yaw_vel = 0.0f;
    gimbal_cmd_send.yaw_acc = 0.0f;
    gimbal_cmd_send.pitch_vel = 0.0f;
    gimbal_cmd_send.pitch_acc = 0.0f;
    s_dr16_prev_yaw_vel_rad_s = 0.0f;
    s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
    s_fold_yaw = (FoldYaw){0};
    s_s_fold_yaw_locked = false;
    s_s_fold_yaw_aligned = false;
    s_s_fold_yaw_lock_pos = 0.0f;
    RemoteFireReset(&s_fire_trigger);
    s_dr16_yaw_lock_captured = 0U;
    g_dr16_ctrl_state = state;
    g_dr16_auto_aim_active = 0U;
    g_dr16_vision_tracking = 0U;
    g_dr16_vision_fire_cmd = 0U;
    VisionAimTracker_Reset();
    s_dr16_last_state = state;
    last_gimbal_mode = GIMBAL_ZERO_FORCE;
    DR16_UpdateStatusLED(state, 0U);
}

/**
 * @brief VT03 only. Keep existing gimbal tuning and Watch symbols.
 */
static void VT03_ControlSet(void)
{
    static uint32_t seen_losses;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    s_input = vt03_info.parsed;
    s_online = !vt03_info.is_lost && seen_losses == vt03_info.loss_count;
    seen_losses = vt03_info.loss_count;
    __set_PRIMASK(mask);

    RemoteUpdate(&s_remote, &s_input, s_online, INS_IsFresh(GIMBAL_IMU_TIMEOUT_MS),
                 g_vt03_autoaim_toggle_mode != 0U, HAL_GetTick());
    g_vt03_friction_enabled = s_remote.friction;
    g_vt03_autoaim_enabled = s_remote.aim;
    g_vt03_trigger_pressed = s_remote.trigger;

    /* Snapshot CAN feedback once so a new IRQ cannot mix position and speed. */
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const uint32_t now_ms = HAL_GetTick();
    const float yaw_pos = yaw_dm_motor ? yaw_dm_motor->Data.Position : 0.0f;
    const float yaw_speed = yaw_dm_motor ? yaw_dm_motor->Data.Velocity : 0.0f;
    const bool yaw_fresh = yaw_dm_motor && yaw_dm_motor->Data.rx_count &&
        now_ms - yaw_dm_motor->Data.last_rx_ms <= 30U && isfinite(yaw_pos) &&
        isfinite(yaw_speed) && fabsf(yaw_pos) <= GIMBAL_YAW_P_MAX;
    const bool yaw_enc_ok = yaw_fresh && yaw_dm_motor->Data.State == 1U;
    const float big_pitch_pos = pitch_big_dm_motor ? pitch_big_dm_motor->Data.Position : 0.0f;
    const float big_speed = pitch_big_dm_motor ? pitch_big_dm_motor->Data.Velocity : 0.0f;
    const bool big_pos_ok = pitch_big_dm_motor && pitch_big_dm_motor->Data.rx_count &&
        pitch_big_dm_motor->Data.State == 1U && now_ms - pitch_big_dm_motor->Data.last_rx_ms <= 30U &&
        isfinite(big_pitch_pos) && isfinite(big_speed);
    __set_PRIMASK(irq);
    if (!s_dr16_yaw_boot_captured && yaw_fresh)
    {
        s_dr16_yaw_boot_enc_rad = yaw_pos;
        s_dr16_yaw_boot_captured = 1U;
        g_dr16_yaw_boot_enc_rad = yaw_pos;
    }
    if (s_remote.mode != RC_FOLD)
    {
        s_fold_yaw = (FoldYaw){0};
        s_s_fold_yaw_locked = false;
        s_s_fold_yaw_aligned = false;
        s_s_fold_yaw_lock_pos = 0.0f;
    }

    shoot_cmd_send.bullet_speed = (Bullet_Speed_e)25;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 0;
    shoot_cmd_send.loader_jog_velocity_rad_s = 0.0f;
    shoot_cmd_send.loader_single_shot_seq = s_fire_trigger.single_seq;
    shoot_cmd_send.friction_test_ramp_allowed = 0U;
    shoot_cmd_send.friction_test_tick_ms = HAL_GetTick();
    g_dr16_fold_block_mask = 0U;

    if (!s_online || s_remote.mode == RC_LOCKED || s_remote.mode == RC_STOP)
    {
        robot_state = ROBOT_STOP;
        DR16_SetZeroForceOutputs(1U, !s_online ? DR16_CTRL_OFFLINE :
            (s_remote.mode == RC_STOP ? DR16_CTRL_ESTOP : DR16_CTRL_INTERLOCK));
        return;
    }
    robot_state = ROBOT_READY;
    /* Below clearance keep a chassis-relative hold through deployment.
       Never reuse an encoder angle as an IMU heading on exit. */
    static float low_yaw;
    static bool low_locked;
    const bool clearance = big_pos_ok && big_pitch_pos >= GIMBAL_PITCH_BIG_YAW_UNLOCK_RAD;
    if (s_remote.mode == RC_HOLD || (s_remote.mode != RC_FOLD && !clearance))
    {
        RemoteFireReset(&s_fire_trigger);
        shoot_cmd_send.friction_test_ramp_allowed = 1U;

        if (s_dr16_last_state != DR16_CTRL_SAFE_HOLD ||
            (clearance && last_gimbal_mode != GIMBAL_GYRO_MODE))
        {
            low_locked = false;
            attitude_t *imu = INS_GetOutput();
            gimbal_cmd_send.yaw = imu->YawTotalAngleRad;
            gimbal_cmd_send.pitch = (last_gimbal_mode == GIMBAL_FREE_MODE ||
                                     last_gimbal_mode == GIMBAL_YAW_DAMP)
                ? 0.0f : Control_ClampPitchRad(imu->PitchRad);
            s_dr16_prev_yaw_vel_rad_s = 0.0f;
            s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
            s_dr16_yaw_lock_captured = 0U;
            VisionAimTracker_Reset();
        }

        gimbal_cmd_send.yaw_vel = 0.0f;
        gimbal_cmd_send.yaw_acc = 0.0f;
        gimbal_cmd_send.pitch_vel = 0.0f;
        gimbal_cmd_send.pitch_acc = 0.0f;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        if (!clearance)
        {
            if (!yaw_enc_ok || !big_pos_ok) low_locked = false;
            else if (!low_locked)
            {
                low_yaw = yaw_pos;
                low_locked = true;
            }
            gimbal_cmd_send.gimbal_mode = low_locked ? GIMBAL_FREE_MODE : GIMBAL_YAW_DAMP;
            gimbal_cmd_send.yaw = low_locked ? low_yaw : 0.0f;
            gimbal_cmd_send.pitch = 0.0f;
        }
        const bool deploy = s_remote.mode != RC_HOLD || s_remote.deploy_in_hold;
        gimbal_cmd_send.big_pitch_state = deploy && big_pos_ok && yaw_enc_ok
            ? GIMBAL_BIG_PITCH_DEPLOY : GIMBAL_BIG_PITCH_HOLD;
        gimbal_cmd_send.rc_estop = 0U;
        gimbal_enabled = true;
        g_dr16_ctrl_state = DR16_CTRL_SAFE_HOLD;
        g_dr16_auto_aim_active = 0U;
        g_dr16_vision_tracking = 0U;
        g_dr16_vision_fire_cmd = 0U;
        s_dr16_last_state = DR16_CTRL_SAFE_HOLD;
        last_gimbal_mode = gimbal_cmd_send.gimbal_mode;
        DR16_UpdateStatusLED(DR16_CTRL_SAFE_HOLD, 0U);
        return;
    }


    const bool yaw_free_to_move = clearance;
    const bool friction_test_unfolded = big_pos_ok &&
        (big_pitch_pos >= GIMBAL_PITCH_BIG_HOLD_ENTER_RAD) &&
        (fabsf(big_speed) <= 0.20f);
    const bool friction_stopped = (shoot_fetch_data.friction_stopped != 0U) &&
        ((uint32_t)(now_ms - shoot_fetch_data.friction_feedback_tick_ms) <= 30U);
    shoot_cmd_send.friction_test_ramp_allowed = 1U;

    const bool is_auto_aim = s_remote.aim;
    const bool is_fold_drive = s_remote.mode == RC_FOLD;

    if (is_auto_aim)
    {
        attitude_t *imu = INS_GetOutput();

        if (!yaw_free_to_move)
        {
            if (s_dr16_yaw_lock_captured == 0U)
            {
                s_dr16_yaw_lock_imu_rad = imu->YawTotalAngleRad;
                s_dr16_yaw_lock_captured = 1U;
            }
            VisionAimTracker_EnterHoldCurrent();
            gimbal_cmd_send.yaw = s_dr16_yaw_lock_imu_rad;
            gimbal_cmd_send.pitch = Control_ClampPitchRad(imu->PitchRad);
            gimbal_cmd_send.yaw_vel = 0.0f;
            gimbal_cmd_send.yaw_acc = 0.0f;
            gimbal_cmd_send.pitch_vel = 0.0f;
            gimbal_cmd_send.pitch_acc = 0.0f;
            s_dr16_prev_yaw_vel_rad_s = 0.0f;
            s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
            g_dr16_vision_tracking = 0U;
            g_dr16_vision_fire_cmd = 0U;
        }
        else
        {
            s_dr16_yaw_lock_captured = 0U;
            if (s_dr16_last_state != DR16_CTRL_AUTO_AIM)
            {
                VisionAimTracker_EnterHoldCurrent();
                s_dr16_prev_yaw_vel_rad_s = 0.0f;
                s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
            }

            VisionAimTracker_Update();
            gimbal_cmd_send.yaw = vision_aim_tracker.hold_yaw_rad;
            gimbal_cmd_send.pitch = Control_ClampPitchRad(vision_aim_tracker.hold_pitch_rad);

            if (vision_aim_tracker.tracking_valid)
            {
                gimbal_cmd_send.yaw_vel = vision_aim_tracker.yaw_vel_rad_s;
                gimbal_cmd_send.yaw_acc = vision_aim_tracker.yaw_acc_rad_s2;
                gimbal_cmd_send.pitch_vel = vision_aim_tracker.pitch_vel_rad_s;
                gimbal_cmd_send.pitch_acc = vision_aim_tracker.pitch_acc_rad_s2;
            }
            else
            {
                gimbal_cmd_send.yaw_vel = 0.0f;
                gimbal_cmd_send.yaw_acc = 0.0f;
                gimbal_cmd_send.pitch_vel = 0.0f;
                gimbal_cmd_send.pitch_acc = 0.0f;
            }
            g_dr16_vision_tracking = vision_aim_tracker.tracking_valid ? 1U : 0U;
            g_dr16_vision_fire_cmd = (vision_aim_tracker.tracking_valid && vision_aim_tracker.fire_valid) ? 1U : 0U;
        }

        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        gimbal_cmd_send.big_pitch_state = GIMBAL_BIG_PITCH_DEPLOY;
        gimbal_cmd_send.rc_estop = 0U;
        gimbal_enabled = true;
        g_dr16_ctrl_state = DR16_CTRL_AUTO_AIM;
        g_dr16_auto_aim_active = 1U;
        s_dr16_last_state = DR16_CTRL_AUTO_AIM;
        last_gimbal_mode = GIMBAL_GYRO_MODE;
        DR16_UpdateStatusLED(DR16_CTRL_AUTO_AIM, g_dr16_vision_tracking);
    }
    else if (is_fold_drive)
    {
        /* PAUSE: align and hold in one encoder frame throughout descent. */
        attitude_t *imu = INS_GetOutput();
        if (s_dr16_last_state != DR16_CTRL_MANUAL_FOLD)
        {
            gimbal_cmd_send.yaw = imu->YawTotalAngleRad;
            s_dr16_prev_yaw_vel_rad_s = 0.0f;
            s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
            s_dr16_yaw_lock_captured = 0U;
            VisionAimTracker_Reset();
        }

        /* 展开到折叠及折叠后，小 Pitch 始终保持 IMU 目标角 0°（水平），屏蔽 ch1 微调 */
        gimbal_cmd_send.pitch = 0.0f;

        const bool s_fold_mode = s_remote.fold_from_run;
        gimbal_mode_e fold_yaw_mode = GIMBAL_YAW_DAMP;
        bool fold_yaw_aligned = false;
        bool fold_yaw_fault = false;
        if (s_fold_mode)
        {
            /* S 档折叠：Yaw 回中后锁死编码器目标，不因底盘机动微扰掉入纯阻尼态；若异常无法回中亦原地锁死 Yaw */
            if (!s_s_fold_yaw_locked)
            {
                const bool tracking = FoldYawStep(&s_fold_yaw, s_dr16_yaw_boot_enc_rad,
                    yaw_pos, yaw_speed, yaw_enc_ok && big_pos_ok && s_dr16_yaw_boot_captured,
                    yaw_free_to_move, GIMBAL_YAW_P_MAX, GIMBAL_YAW_FOLD_ALIGN_TOL_RAD, now_ms);
                if (tracking && s_fold_yaw.aligned)
                {
                    s_s_fold_yaw_locked = true;
                    s_s_fold_yaw_aligned = true;
                    s_s_fold_yaw_lock_pos = s_fold_yaw.home;
                }
                else if (!tracking && yaw_enc_ok)
                {
                    s_s_fold_yaw_locked = true;
                    s_s_fold_yaw_aligned = false;
                    s_s_fold_yaw_lock_pos = yaw_pos;
                }
                else if (tracking)
                {
                    fold_yaw_mode = GIMBAL_FREE_MODE;
                    gimbal_cmd_send.yaw = s_fold_yaw.ref;
                    gimbal_cmd_send.yaw_vel = s_fold_yaw.vel;
                    fold_yaw_aligned = s_fold_yaw.aligned;
                    fold_yaw_fault = s_fold_yaw.fault;
                }
                else
                {
                    gimbal_cmd_send.yaw = 0.0f;
                    gimbal_cmd_send.yaw_vel = 0.0f;
                    fold_yaw_fault = s_fold_yaw.fault;
                }
            }
            if (s_s_fold_yaw_locked)
            {
                if (yaw_enc_ok)
                {
                    fold_yaw_mode = GIMBAL_FREE_MODE;
                    gimbal_cmd_send.yaw = s_s_fold_yaw_lock_pos;
                    gimbal_cmd_send.yaw_vel = 0.0f;
                }
                else
                {
                    fold_yaw_mode = GIMBAL_YAW_DAMP;
                    gimbal_cmd_send.yaw = 0.0f;
                    gimbal_cmd_send.yaw_vel = 0.0f;
                }
                fold_yaw_aligned = s_s_fold_yaw_aligned;
                fold_yaw_fault = s_s_fold_yaw_aligned ? false : s_fold_yaw.fault;
            }
        }
        else
        {
            const bool tracking = FoldYawStep(&s_fold_yaw, s_dr16_yaw_boot_enc_rad,
                yaw_pos, yaw_speed, yaw_enc_ok && big_pos_ok && s_dr16_yaw_boot_captured,
                yaw_free_to_move, GIMBAL_YAW_P_MAX, GIMBAL_YAW_FOLD_ALIGN_TOL_RAD, now_ms);
            fold_yaw_mode = tracking ? GIMBAL_FREE_MODE : GIMBAL_YAW_DAMP;
            gimbal_cmd_send.yaw = tracking ? s_fold_yaw.ref : 0.0f;
            gimbal_cmd_send.yaw_vel = tracking ? s_fold_yaw.vel : 0.0f;
            fold_yaw_aligned = s_fold_yaw.aligned;
            fold_yaw_fault = s_fold_yaw.fault;
        }

        gimbal_cmd_send.yaw_acc = 0.0f;
        gimbal_cmd_send.pitch_vel = 0.0f;
        gimbal_cmd_send.pitch_acc = 0.0f;
        gimbal_cmd_send.gimbal_mode = fold_yaw_mode;
        g_dr16_fold_block_mask = (uint8_t)((!fold_yaw_aligned ? 1U : 0U) |
            (!big_pos_ok ? 2U : 0U) | (!friction_stopped ? 4U : 0U) |
            (!yaw_enc_ok ? 8U : 0U) | (fold_yaw_fault ? 16U : 0U));
        gimbal_cmd_send.big_pitch_state = (g_dr16_fold_block_mask == 0U)
                                              ? GIMBAL_BIG_PITCH_FOLD
                                              : GIMBAL_BIG_PITCH_HOLD;
        gimbal_cmd_send.rc_estop = 0U;
        gimbal_enabled = true;
        g_dr16_ctrl_state = DR16_CTRL_MANUAL_FOLD;
        g_dr16_auto_aim_active = 0U;
        g_dr16_vision_tracking = 0U;
        g_dr16_vision_fire_cmd = 0U;
        s_dr16_last_state = DR16_CTRL_MANUAL_FOLD;
        last_gimbal_mode = fold_yaw_mode;
        DR16_UpdateStatusLED(DR16_CTRL_MANUAL_FOLD, 0U);
    }
    else
    {
        attitude_t *imu = INS_GetOutput();

        if ((s_dr16_last_state != DR16_CTRL_MANUAL_DEPLOY) && (s_dr16_last_state != DR16_CTRL_MANUAL_FOLD))
        {
            gimbal_cmd_send.yaw = imu->YawTotalAngleRad;
            gimbal_cmd_send.pitch = (last_gimbal_mode == GIMBAL_FREE_MODE ||
                                     last_gimbal_mode == GIMBAL_YAW_DAMP)
                ? 0.0f : Control_ClampPitchRad(imu->PitchRad);
            s_dr16_prev_yaw_vel_rad_s = 0.0f;
            s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
            s_dr16_yaw_lock_captured = 0U;
            VisionAimTracker_Reset();
        }
        else if (last_gimbal_mode == GIMBAL_FREE_MODE || last_gimbal_mode == GIMBAL_YAW_DAMP)
        {
            /* 从折叠 MIT 编码器锁角切回 IMU 闭环时，无缝同步当前 IMU 角度防突跳，小 Pitch 保持 0° */
            gimbal_cmd_send.yaw = imu->YawTotalAngleRad;
            gimbal_cmd_send.pitch = 0.0f;
            s_dr16_prev_yaw_vel_rad_s = 0.0f;
            s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
        }

        int16_t ch0 = yaw_free_to_move ? DR16_ApplyDeadband(s_input.rc.ch_0) : 0;
        int16_t ch1 = DR16_ApplyDeadband(s_input.rc.ch_1);

        float yaw_vel_cmd_rad_s = -((float)ch0 / 660.0f) * (g_dr16_yaw_rate_deg_s * DegreesToRadians);
        float pitch_vel_cmd_rad_s = -((float)ch1 / 660.0f) * (g_dr16_pitch_rate_deg_s * DegreesToRadians);

        if (!yaw_free_to_move)
        {
            if (s_dr16_yaw_lock_captured == 0U)
            {
                s_dr16_yaw_lock_imu_rad = imu->YawTotalAngleRad;
                s_dr16_yaw_lock_captured = 1U;
            }
            gimbal_cmd_send.yaw = s_dr16_yaw_lock_imu_rad;
            s_dr16_prev_yaw_vel_rad_s = 0.0f;
            s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
        }
        else
        {
            s_dr16_yaw_lock_captured = 0U;
            gimbal_cmd_send.yaw += yaw_vel_cmd_rad_s * CONTROL_TASK_PERIOD_S;
            float raw_yaw_acc = (yaw_vel_cmd_rad_s - s_dr16_prev_yaw_vel_rad_s) / CONTROL_TASK_PERIOD_S;
            s_dr16_prev_yaw_vel_rad_s = yaw_vel_cmd_rad_s;
            float acc_alpha = g_dr16_yaw_acc_lpf_alpha;
            if (acc_alpha < 0.05f) acc_alpha = 0.05f;
            else if (acc_alpha > 1.0f) acc_alpha = 1.0f;
            s_dr16_yaw_acc_lpf_rad_s2 += acc_alpha * (raw_yaw_acc - s_dr16_yaw_acc_lpf_rad_s2);
            if ((ch0 == 0) && (fabsf(s_dr16_yaw_acc_lpf_rad_s2) < 0.05f))
            {
                s_dr16_yaw_acc_lpf_rad_s2 = 0.0f;
            }
        }

        gimbal_cmd_send.pitch = Control_ClampPitchRad(gimbal_cmd_send.pitch + pitch_vel_cmd_rad_s * CONTROL_TASK_PERIOD_S);
        gimbal_cmd_send.yaw_vel = yaw_vel_cmd_rad_s;
        gimbal_cmd_send.yaw_acc = s_dr16_yaw_acc_lpf_rad_s2;
        gimbal_cmd_send.pitch_vel = pitch_vel_cmd_rad_s;
        gimbal_cmd_send.pitch_acc = 0.0f;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        gimbal_cmd_send.big_pitch_state = GIMBAL_BIG_PITCH_DEPLOY;
        gimbal_cmd_send.rc_estop = 0U;
        gimbal_enabled = true;
        g_dr16_ctrl_state = DR16_CTRL_MANUAL_DEPLOY;
        g_dr16_auto_aim_active = 0U;
        g_dr16_vision_tracking = 0U;
        g_dr16_vision_fire_cmd = 0U;
        s_dr16_last_state = DR16_CTRL_MANUAL_DEPLOY;
        last_gimbal_mode = GIMBAL_GYRO_MODE;
        DR16_UpdateStatusLED(DR16_CTRL_MANUAL_DEPLOY, 0U);
    }

    /* 放到本周期 VisionAimTracker_Update() 之后，确保自瞄自动开火使用当前帧视觉指令 */
    if (s_remote.mode == RC_RUN && friction_test_unfolded)
    {
        if (s_remote.friction) shoot_cmd_send.friction_mode = FRICTION_DR16_TEST;
        const bool vision_fire_allowed = is_auto_aim && (g_dr16_vision_fire_cmd != 0U);
        VT03_SetLoaderJogCommand(friction_stopped, vision_fire_allowed, now_ms);
    }
    else
    {
        RemoteFireReset(&s_fire_trigger);
    }
}
#else

/**
 * @brief VT03 专属手动控制逻辑 (纯遥控器操作)
 */
static void RemoteControlSet()
{
    static uint8_t last_pause_state = 0;
    static uint8_t last_trigger_state = 0;
    uint8_t auto_aim_enabled = vt03_info.parsed.rc.pause;
    shoot_cmd_send.bullet_speed = (Bullet_Speed_e)25;
    // ========================================================
    // 1. 软开关逻辑 (fn_1 按键边沿检测)
    // ========================================================
    // 只有在 fn_1 从 0 变成 1 的瞬间，才切换云台的使能状态
    if (vt03_info.parsed.rc.fn_1 == 1 && last_fn_1_state == 0)
    {
        gimbal_enabled = !gimbal_enabled; 
    }
    last_fn_1_state = vt03_info.parsed.rc.fn_1; // 更新历史状态

    // ========================================================
    // 2. 云台控制 (受软开关管辖)
    // ========================================================
    if (gimbal_enabled)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
				shoot_cmd_send.shoot_mode = SHOOT_ON;
        // pause=1 时进入自瞄；pause=0 时退出自瞄并锁定到当前角度，避免切回手动时突跳。
        if (!auto_aim_enabled && last_pause_state)
        {
            gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngleRad;
            gimbal_cmd_send.pitch = gimbal_fetch_data.gimbal_imu_data.PitchRad;
            VisionAimTracker_Reset();
        }

        if (auto_aim_enabled)
        {
            if (!last_pause_state)
            {
                VisionAimTracker_EnterHoldCurrent();
            }
            VisionAimTracker_Update();
            gimbal_cmd_send.yaw = vision_aim_tracker.hold_yaw_rad;
            gimbal_cmd_send.pitch = vision_aim_tracker.hold_pitch_rad;
            gimbal_cmd_send.yaw_vel = vision_rx_data.yaw_vel;
            gimbal_cmd_send.yaw_acc = vision_rx_data.yaw_acc;
            gimbal_cmd_send.pitch_vel = vision_rx_data.pitch_vel;
            gimbal_cmd_send.pitch_acc = vision_rx_data.pitch_acc;
        }
        else
        {
            // 摇杆增量叠加 (系数 0.0002f 视底盘电机的实际灵敏度可调)
            // ch_3 控制 Yaw：负数向左，正数向右。
            gimbal_cmd_send.yaw -= VT03_RC_GIMBAL_STEP_RAD * (float)vt03_info.parsed.rc.ch_3;

            // ch_1 控制 Pitch：正数向上时目标角减小，负数向下时目标角增大。
            gimbal_cmd_send.pitch -= VT03_RC_GIMBAL_STEP_RAD * (float)vt03_info.parsed.rc.ch_1;
            gimbal_cmd_send.yaw_vel = 0.0f;
            gimbal_cmd_send.yaw_acc = 0.0f;
            gimbal_cmd_send.pitch_vel = 0.0f;
            gimbal_cmd_send.pitch_acc = 0.0f;
        }

        // Pitch 轴软件限位 (必须保留，防止扯断线)
        if (gimbal_cmd_send.pitch > GIMBAL_PITCH_MAX_RAD) 
        {
            gimbal_cmd_send.pitch = GIMBAL_PITCH_MAX_RAD;
        }
        else if (gimbal_cmd_send.pitch < GIMBAL_PITCH_MIN_RAD) 
        {
            gimbal_cmd_send.pitch = GIMBAL_PITCH_MIN_RAD;
        }
    }
    else
    {
        // 软开关为 false 时，云台绝对脱力
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
				shoot_cmd_send.shoot_mode = SHOOT_OFF;
    }
    last_pause_state = auto_aim_enabled;

    // ========================================================
    // 3. 摩擦轮控制 (mode_sw)
    // ========================================================
    if (vt03_info.parsed.rc.mode_sw == 2)
    {
        shoot_cmd_send.friction_mode = FRICTION_ON;
    }
    else
    {
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    }

    // ========================================================
    // 4. 拨弹与退弹控制 (trigger & wheel)
    // ========================================================
		
		// 静态变量：记录 fn_2 的上一次状态以及当前的射击模式
    static uint8_t last_fn_2_state = 0;
    static uint8_t rc_fire_mode = 0; // 0: 单发, 1: 三连发, 2: 连发

    // 边沿检测：只有在 fn_2 刚按下的瞬间切换模式
    if (vt03_info.parsed.rc.fn_2 == 1 && last_fn_2_state == 0)
    {
        rc_fire_mode = (rc_fire_mode + 1) % 3; // 在 0, 1, 2 之间循环
    }
    last_fn_2_state = vt03_info.parsed.rc.fn_2; // 更新状态
    if (rc_fire_mode == 0U)
    {
        g_ui_fire_mode_selected = LOAD_1_BULLET;
    }
    else if (rc_fire_mode == 1U)
    {
        g_ui_fire_mode_selected = LOAD_3_BULLET;
    }
    else
    {
        g_ui_fire_mode_selected = LOAD_BURSTFIRE;
    }
		
    // 默认不拨弹；单发/三发只在扳机按下边沿触发一次任务，连发按住持续有效。
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 0;

    // 退弹始终允许，不受摩擦轮状态限制。
    if (vt03_info.parsed.rc.wheel < -50) // 拨轮向下推过死区：退弹
    {
        shoot_cmd_send.load_mode = LOAD_REVERSE;
        // 线性映射：从 -50 到 -660 映射到 0~25 的速度等级
        float rate = (float)(-vt03_info.parsed.rc.wheel - 50) / 610.0f * 25.0f;
        shoot_cmd_send.shoot_rate = (uint8_t)rate;
    }
    // 扳机优先执行发射；单发/三发为边沿触发，连发为电平触发。
    else if ((shoot_cmd_send.friction_mode == FRICTION_ON) && (vt03_info.parsed.rc.trigger == 1))
    {
        if (rc_fire_mode == 2) 
        {
            shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            shoot_cmd_send.shoot_rate = 25; // 连发时设定满速射频
        }
        else if (last_trigger_state == 0U)
        {
            if (rc_fire_mode == 0)
            {
                shoot_cmd_send.load_mode = LOAD_1_BULLET;
            }
            else if (rc_fire_mode == 1)
            {
                shoot_cmd_send.load_mode = LOAD_3_BULLET;
            }
        }
    }
    else // 无操作时停止拨弹
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.shoot_rate = 0;
    }

    last_trigger_state = vt03_info.parsed.rc.trigger;
}

/**
 * @brief VT03 专属键鼠控制逻辑 (图传链路)
 */
static void MouseKeySet()
{
    static uint8_t last_press_r_state = 0;
    static uint8_t last_press_l_state = 0;
    static VT03_Key_t last_key = {0}; // 静态变量，记录上一帧的键盘状态
    VT03_Key_t cur_key = vt03_info.parsed.key; // 获取当前键盘状态
    // ========================================================
    // 1. 软开关逻辑 (复用 fn_1，并支持 V 键边沿切换)
    // ========================================================
    if ((vt03_info.parsed.rc.fn_1 == 1 && last_fn_1_state == 0) ||
        (cur_key.v && !last_key.v)) {
        gimbal_enabled = !gimbal_enabled; 
    }
    last_fn_1_state = vt03_info.parsed.rc.fn_1;
    // ========================================================

    // 如果云台未使能，强制失能并退出计算
    if (!gimbal_enabled) {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
				shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
			
			// 【必须加这一句】：即使不处理逻辑，也要把状态同步，防止解锁瞬间乱飞！
        if (last_press_r_state)
        {
            VisionAimTracker_Reset();
            last_press_r_state = 0;
        }
        last_press_l_state = 0;
        last_key = cur_key;
        return; 
    }

    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
		shoot_cmd_send.shoot_mode = SHOOT_ON;
		
		if (vt03_info.parsed.mouse.press_r) 
    {		
			if (!last_press_r_state)
        {
            VisionAimTracker_EnterHoldCurrent();
        }
        VisionAimTracker_Update();
			gimbal_cmd_send.yaw   = vision_aim_tracker.hold_yaw_rad;
      gimbal_cmd_send.pitch = vision_aim_tracker.hold_pitch_rad;
      gimbal_cmd_send.yaw_vel = vision_rx_data.yaw_vel;
      gimbal_cmd_send.yaw_acc = vision_rx_data.yaw_acc;
      gimbal_cmd_send.pitch_vel = vision_rx_data.pitch_vel;
      gimbal_cmd_send.pitch_acc = vision_rx_data.pitch_acc;
    if (gimbal_cmd_send.pitch > GIMBAL_PITCH_MAX_RAD) gimbal_cmd_send.pitch = GIMBAL_PITCH_MAX_RAD;
    else if (gimbal_cmd_send.pitch < GIMBAL_PITCH_MIN_RAD) gimbal_cmd_send.pitch = GIMBAL_PITCH_MIN_RAD;
        last_press_r_state = 1;

			
		}
		else{
    if (last_press_r_state)
    {
        VisionAimTracker_Reset();
    }
    last_press_r_state = 0;
    // ========================================================
    // 2. 鼠标控制云台 (鼠标位移增量直接叠加到目标角度)
    // ========================================================
    // 这里的 0.005f 是鼠标灵敏度，你需要根据上车后的实际手感去放大或缩小
    float mouse_yaw_delta_rad = -VT03_MOUSE_GIMBAL_STEP_RAD * (float)vt03_info.parsed.mouse.x;
    float mouse_pitch_delta_rad = -VT03_MOUSE_GIMBAL_STEP_RAD * (float)vt03_info.parsed.mouse.y;
    gimbal_cmd_send.yaw += mouse_yaw_delta_rad; 
    gimbal_cmd_send.pitch += mouse_pitch_delta_rad;
    gimbal_cmd_send.yaw_vel = (mouse_yaw_delta_rad / CONTROL_TASK_PERIOD_S) * g_mouse_yaw_vel_ff_gain;
    gimbal_cmd_send.yaw_acc = 0.0f;
    gimbal_cmd_send.pitch_vel = (mouse_pitch_delta_rad / CONTROL_TASK_PERIOD_S) * g_mouse_pitch_vel_ff_gain;
    gimbal_cmd_send.pitch_acc = 0.0f;

    // Pitch 轴软件限位
    if (gimbal_cmd_send.pitch > GIMBAL_PITCH_MAX_RAD) gimbal_cmd_send.pitch = GIMBAL_PITCH_MAX_RAD;
    else if (gimbal_cmd_send.pitch < GIMBAL_PITCH_MIN_RAD) gimbal_cmd_send.pitch = GIMBAL_PITCH_MIN_RAD;


    // ========================================================
    // 3. 键盘按键边沿检测与状态切换


    // 固定弹速语义值为 25，不再支持键盘切换弹速。
    shoot_cmd_send.bullet_speed = (Bullet_Speed_e)25;

    // --- E 键：切换发射模式 (停止 -> 单发 -> 3连发 -> 持续连发) ---
    static uint8_t fire_mode = 0;
    if (cur_key.e && !last_key.e) {
        fire_mode = (fire_mode + 1) % 4;
    }
    if (fire_mode == 1U)
    {
        g_ui_fire_mode_selected = LOAD_1_BULLET;
    }
    else if (fire_mode == 2U)
    {
        g_ui_fire_mode_selected = LOAD_3_BULLET;
    }
    else if (fire_mode == 3U)
    {
        g_ui_fire_mode_selected = LOAD_BURSTFIRE;
    }
    else
    {
        g_ui_fire_mode_selected = LOAD_STOP;
    }

    // --- R 键：开关弹舱 ---
    static uint8_t lid_state = 0;
    if (cur_key.r && !last_key.r) {
        lid_state = !lid_state;
    }
    shoot_cmd_send.lid_mode = lid_state ? LID_OPEN : LID_CLOSE;

    // --- C 键：开关摩擦轮 ---
    static uint8_t fric_state = 0;
    if (cur_key.c && !last_key.c) {
        fric_state = !fric_state;
    }
    shoot_cmd_send.friction_mode = fric_state ? FRICTION_ON : FRICTION_OFF;
		


// ========================================================
    // 3. 键盘按键边沿检测与状态切换 (WSZX 飞手沟通灯语)
    // ========================================================
    uint16_t mid_led = WS2812B_NUM_LEDS / 2;
    bool led_need_update = false; // 【修复点2】：引入标志位，防止单周期多次刷灯

    // --- W 键：向上飞 ---
    if (cur_key.w && !last_key.w) { 
        for(uint16_t i = 0; i < WS2812B_NUM_LEDS; i++) {
            WS2812B_SetPixelColor(i, 0, 255, 255);
        }
        led_need_update = true;
    }
    // --- S 键：向下飞 ---
    else if (cur_key.s && !last_key.s) { // 使用 else if 避免互斥按键冲突
        for(uint16_t i = 0; i < WS2812B_NUM_LEDS; i++) {
            WS2812B_SetPixelColor(i, 255, 128, 0); 
        }
        led_need_update = true;
    }
    // --- Z 键：向左飞 ---
    else if (cur_key.z && !last_key.z) {
        for(uint16_t i = 0; i < mid_led; i++) WS2812B_SetPixelColor(i, 255, 0, 255); 
        for(uint16_t i = mid_led; i < WS2812B_NUM_LEDS; i++) WS2812B_SetPixelColor(i, 0, 0, 0); 
        led_need_update = true;
    }
    // --- X 键：向右飞 ---
    else if (cur_key.x && !last_key.x) {
        for(uint16_t i = 0; i < mid_led; i++) WS2812B_SetPixelColor(i, 0, 0, 0); 
        for(uint16_t i = mid_led; i < WS2812B_NUM_LEDS; i++) WS2812B_SetPixelColor(i, 0, 255, 0); 
        led_need_update = true;
    }

    // --- 松开所有按键时恢复待机颜色 ---
    // 【修复点4】：增加括号明确优先级
    if ((!cur_key.w && last_key.w) || (!cur_key.s && last_key.s) || 
        (!cur_key.z && last_key.z) || (!cur_key.x && last_key.x)) {
        
        if(!cur_key.w && !cur_key.s && !cur_key.z && !cur_key.x) {
            for(uint16_t i = 0; i < WS2812B_NUM_LEDS; i++) {
                WS2812B_SetPixelColor(i, 10, 10, 10); 
            }
            led_need_update = true;
        }
    }

    // 统一发送灯珠数据，单周期最多耗时一次！
    if (led_need_update) {
        WS2812B_Show();
    }


    last_key = cur_key;

		
		
    // ========================================================
    // 4. 鼠标左键发射逻辑
    // ========================================================
    // 默认不发射；单发/三发只在左键按下边沿触发一次任务，连发按住持续有效。
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 0;

    if (cur_key.q)
    {
        shoot_cmd_send.load_mode = LOAD_REVERSE;
        shoot_cmd_send.shoot_rate = 25;
    }
    else if ((shoot_cmd_send.friction_mode == FRICTION_ON) && vt03_info.parsed.mouse.press_l)
    {
        if (fire_mode == 3)
        {
            shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            shoot_cmd_send.shoot_rate = 25;
        }
        else if (!last_press_l_state)
        {
            if (fire_mode == 1)
            {
                shoot_cmd_send.load_mode = LOAD_1_BULLET;
            }
            else if (fire_mode == 2)
            {
                shoot_cmd_send.load_mode = LOAD_3_BULLET;
            }
        }
    }

    last_press_l_state = vt03_info.parsed.mouse.press_l;
	}

    // 注意：底盘 WASD 的运动控制还没写，留到之后单独处理底盘时再补充！
}


/**
 * @brief  紧急停止与状态机守护 (VT03版)
 */
static void EmergencyHandler()
{
    uint32_t now_ms = (uint32_t)DWT_GetTimeline_ms();

    // ========================================================
    // 1. 最高优先级：致命错误检测 (VT03 掉线保护)
    // ========================================================
    if (vt03_info.is_lost == true) 
    {
        if (vt03_lost_pending == 0U)
        {
            vt03_lost_pending = 1U;
            vt03_lost_start_ms = now_ms;
        }
        else if ((now_ms - vt03_lost_start_ms) >= 1000U)
        {
            robot_state = ROBOT_STOP;   // 强制进入死锁状态
            gimbal_enabled = false;     // 出于安全考虑，掉线后必须强制重置软开关为失能！
        }
    }
    // ========================================================
    // 2. 解锁机制：重新连上后恢复到就绪状态
    // ========================================================
    else
    {
        vt03_lost_pending = 0U;
        vt03_lost_start_ms = 0U;

        if (robot_state == ROBOT_STOP)
        {
            robot_state = ROBOT_READY;  
            shoot_cmd_send.shoot_mode = SHOOT_ON;
            // 注意：恢复 READY 不代表云台马上有劲，必须等操作手再次按下 fn_1 才能使能
        }
    }

    // ========================================================
    // 3. 死锁状态下的输出强制清零
    // ========================================================
    if (robot_state == ROBOT_STOP)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.shoot_rate = 0;
    }
}
#endif

#if defined(GIMBAL_BOARD)

#if CONTROL_REMOTE_ONLY
static VehicleMode_e BoardComm_ClassifyVehicleMode(DR16_Ctrl_State_e state)
{
    switch (state)
    {
        case DR16_CTRL_ESTOP:
            return VEHICLE_MODE_ESTOP;
        case DR16_CTRL_INTERLOCK:
            return VEHICLE_MODE_INTERLOCK;
        case DR16_CTRL_SAFE_HOLD:
            return VEHICLE_MODE_GIMBAL_SAFE_HOLD;
        case DR16_CTRL_MANUAL_FOLD:
            return VEHICLE_MODE_GIMBAL_MANUAL_FOLD;
        case DR16_CTRL_MANUAL_DEPLOY:
        case DR16_CTRL_AUTO_AIM:
            if (s_remote.mode == RC_INDEPENDENT) return VEHICLE_MODE_CHASSIS_DRIVE;
            if (g_vt03_spin_enabled) return VEHICLE_MODE_LINKED_ROTATE;
            if (s_remote.aim) return VEHICLE_MODE_GIMBAL_AUTO_AIM;
            if (s_remote.friction) return VEHICLE_MODE_GIMBAL_FRICTION_DEPLOY;
            return VEHICLE_MODE_GIMBAL_MANUAL_DEPLOY;
        case DR16_CTRL_OFFLINE:
        default:
            return VEHICLE_MODE_OFFLINE;
    }
}
#endif

/**
 * @brief Use the same VT03 snapshot as the gimbal and loader.
 */
static void BoardComm_UpdateDriveCommand(void)
{
    ChassisCommandInputs_t in;
    ChassisCommandOutput_t out;
    memset(&in, 0, sizeof(in));
    memset(&out, 0, sizeof(out));
    out.mode = BOARD_CHASSIS_MODE_ZERO_FORCE;

#if CONTROL_REMOTE_ONLY
    const uint32_t now_ms = HAL_GetTick();
    const DR16_Ctrl_State_e state = g_dr16_ctrl_state;
    const attitude_t *imu = INS_GetOutput();
    const bool rc_online = s_online;
    const bool rc_estop = gimbal_cmd_send.rc_estop != 0U;
    const bool imu_valid = INS_IsFresh(GIMBAL_IMU_TIMEOUT_MS) && (imu != NULL) &&
        isfinite(imu->Gyro[IMU_GYRO_INDEX_YAW]);

    const bool yaw_valid = (yaw_dm_motor != NULL) &&
        (yaw_dm_motor->Data.rx_count > 0U) &&
        (yaw_dm_motor->Data.State == 1U) &&
        ((uint32_t)(now_ms - yaw_dm_motor->Data.last_rx_ms) <= BOARD_YAW_FEEDBACK_TIMEOUT_MS) &&
        isfinite(yaw_dm_motor->Data.Position) && isfinite(yaw_dm_motor->Data.Velocity);

    const bool big_pos_ok = (pitch_big_dm_motor != NULL) &&
        (pitch_big_dm_motor->Data.rx_count > 0U) &&
        (pitch_big_dm_motor->Data.State == 1U) &&
        ((uint32_t)(now_ms - pitch_big_dm_motor->Data.last_rx_ms) <= BOARD_BIG_PITCH_FEEDBACK_TIMEOUT_MS) &&
        isfinite(pitch_big_dm_motor->Data.Position);
    const bool yaw_unfolded = big_pos_ok &&
        (pitch_big_dm_motor->Data.Position >= GIMBAL_PITCH_BIG_YAW_UNLOCK_RAD);

    const bool auto_aim = s_remote.aim;
    const bool auto_aim_chassis_lock = (state == DR16_CTRL_AUTO_AIM) && auto_aim &&
        (g_autoaim_lock_chassis != 0U);
    const bool spin_mode_eligible = s_remote.mode == RC_RUN && !s_remote.block_wheel &&
        !auto_aim_chassis_lock &&
        rc_online && !rc_estop && gimbal_enabled && imu_valid && yaw_valid && yaw_unfolded;
    g_vt03_spin_enabled = ChassisCommand_UpdateSpinLatch(g_vt03_spin_enabled,
        s_input.rc.wheel, spin_mode_eligible);
    const VehicleMode_e vehicle_mode = BoardComm_ClassifyVehicleMode(state);
    g_vehicle_control_mode = (uint8_t)vehicle_mode;
    g_vehicle_control_owner = (uint8_t)ChassisCommand_GetVehicleOwner(vehicle_mode);

    const bool body_debug = (vehicle_mode == VEHICLE_MODE_GIMBAL_MANUAL_FOLD);
    const bool no_follow = (vehicle_mode == VEHICLE_MODE_CHASSIS_DRIVE);
    const bool follow_chassis_lock = (g_follow_lock_chassis != 0U) &&
        ((vehicle_mode == VEHICLE_MODE_GIMBAL_MANUAL_DEPLOY) ||
         (vehicle_mode == VEHICLE_MODE_GIMBAL_FRICTION_DEPLOY));
    const bool linked = (g_vehicle_control_owner == VEHICLE_OWNER_LINKED);
    const bool gimbal_ready = (linked || body_debug) && rc_online && gimbal_enabled;
    const bool s_fold_drive = body_debug && (s_remote.mode == RC_FOLD) && s_remote.fold_from_run;
    const bool folded = big_pos_ok && g_dr16_fold_block_mask == 0U &&
        pitch_big_dm_motor->Data.Position <= GIMBAL_PITCH_BIG_UNLOAD_ENTER_RAD &&
        fabsf(pitch_big_dm_motor->Data.Velocity) <= 0.20f;
    /* S 档折叠下不再依赖大 Pitch 位置/速度放行底盘，N 档折叠保留原有到位联锁。 */
    const bool interlock_ok = s_fold_drive ? true : (body_debug ? folded : yaw_unfolded);

    float yaw_offset_rad = 0.0f;
    float yaw_rel_speed_rad_s = 0.0f;
    float yaw_imu_speed_rad_s = 0.0f;
    float yaw_sign = g_board_yaw_sign;
    if (!isfinite(yaw_sign) || yaw_sign == 0.0f)
    {
        yaw_sign = 1.0f;
    }
    const float yaw_zero_rad = g_board_yaw_zero_rad;
    if (yaw_valid)
    {
        yaw_offset_rad = Control_WrapAngleDiffRad(yaw_sign * (yaw_dm_motor->Data.Position - yaw_zero_rad));
        yaw_rel_speed_rad_s = yaw_sign * yaw_dm_motor->Data.Velocity;
    }
    if (imu_valid)
    {
        yaw_imu_speed_rad_s = imu->Gyro[IMU_GYRO_INDEX_YAW] * DegreesToRadians;
    }

    in.left_x = s_input.rc.ch_3;
    in.left_y = s_input.rc.ch_2;
    in.right_x = s_input.rc.ch_0;
    /* F405 raw channel order is right X/Y, left X/Y. */
    in.raw_ch[0] = s_input.rc.ch_0;
    in.raw_ch[1] = s_input.rc.ch_1;
    in.raw_ch[2] = s_input.rc.ch_3;
    in.raw_ch[3] = s_input.rc.ch_2;

    in.rc_online = rc_online ? 1U : 0U;
    in.rc_estop = rc_estop ? 1U : 0U;
    in.linked = linked ? 1U : 0U;
    in.body_debug = body_debug ? 1U : 0U;
    in.no_follow = no_follow ? 1U : 0U;
    in.chassis_lock = (auto_aim_chassis_lock || follow_chassis_lock) ? 1U : 0U;
    in.gimbal_ready = gimbal_ready ? 1U : 0U;
    in.auto_aim = auto_aim ? 1U : 0U;
    in.yaw_valid = yaw_valid ? 1U : 0U;
    in.imu_valid = imu_valid ? 1U : 0U;
    in.interlock_ok = interlock_ok ? 1U : 0U;
    in.yaw_offset_rad = yaw_offset_rad;
    in.yaw_rel_speed_rad_s = yaw_rel_speed_rad_s;
    in.yaw_imu_speed_rad_s = yaw_imu_speed_rad_s;
    in.spin_request = (vehicle_mode == VEHICLE_MODE_LINKED_ROTATE) ? 1U : 0U;

    if (!BoardComm_IsFeedbackOnline(now_ms, 100U))
    {
        /* F405 状态心跳丢失时只记录（diag）；底盘是否运动由 F405 自己的独立保护决定。 */
        g_board_comm_diag.tx_inhibit_count++;
    }

    ChassisCommand_Build(&in, &out);
    static uint32_t s_ramp_last_ms = 0U;
    static bool s_ramp_has_tick = false;
    float ramp_dt_s = 0.005f;
    if (s_ramp_has_tick)
    {
        const uint32_t delta_ms = (uint32_t)(now_ms - s_ramp_last_ms);
        if (delta_ms > 0U)
        {
            ramp_dt_s = (float)delta_ms * 0.001f;
            if (ramp_dt_s > 0.05f)
            {
                ramp_dt_s = 0.05f;
            }
        }
        else
        {
            ramp_dt_s = 0.0f;
        }
    }
    s_ramp_last_ms = now_ms;
    s_ramp_has_tick = true;
    if (in.chassis_lock != 0U)
    {
        ChassisCommand_ResetLinearRamp(&s_chassis_linear_ramp);
    }
    else
    {
        ChassisCommand_ApplyLinearRamp(&s_chassis_linear_ramp, &out, ramp_dt_s,
                                       g_chassis_linear_accel_mm_s2,
                                       g_chassis_linear_decel_mm_s2);
    }
    BoardComm_SendCommand(&out);
#else
    ChassisCommand_ResetLinearRamp(&s_chassis_linear_ramp);
    g_vt03_spin_enabled = 0U;
    g_vehicle_control_mode = VEHICLE_MODE_OFFLINE;
    g_vehicle_control_owner = VEHICLE_OWNER_NONE;
    BoardComm_SendCommand(NULL);
#endif
}
#endif /* GIMBAL_BOARD */

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void Control_Task(void const * argument)
{
  /* USER CODE BEGIN Control_Task */
		RobotCMDInit();
  uint32_t PreviousWakeTime = osKernelSysTick();
   const uint32_t TaskPeriod = 5; // 200Hz = 5ms 周期

	for(;;)
  {

	    // 从其他应用获取回传数据
#ifdef ONE_BOARD
//	    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
	     SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
	     SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
         g_ui_pitch_deg = gimbal_fetch_data.gimbal_imu_data.PitchRad / DegreesToRadians;
         g_ui_loader_mode_state = shoot_cmd_send.load_mode;
         g_ui_friction_state = shoot_cmd_send.friction_mode;
         g_ui_gimbal_enabled_state = gimbal_enabled ? 1U : 0U;
         g_ui_friction_current = shoot_fetch_data.friction_current;
         g_ui_loader_current = shoot_fetch_data.loader_current;

	    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
	    CalcOffsetAngle();

#if CONTROL_REMOTE_ONLY
        VT03_ControlSet();
#else
	    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试还是键鼠
        // mode_sw 为 1 或 2 时，使用纯遥控器控制 (2为开摩擦轮状态)
        if (vt03_info.parsed.rc.mode_sw == 1 || vt03_info.parsed.rc.mode_sw == 2)
        {
            RemoteControlSet();
        }
        // mode_sw 为 0 时，使用键鼠图传链路控制
        else if (vt03_info.parsed.rc.mode_sw == 0)
        {
            MouseKeySet();
        }
		
	    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况
#endif

#if defined(GIMBAL_BOARD)
	    BoardComm_UpdateDriveCommand();
#endif

	    // 推送消息,双板通信,视觉通信等
	    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
	    // PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#if CONTROL_REMOTE_ONLY
	     shoot_cmd_send.loader_rc_estop = gimbal_cmd_send.rc_estop;
	     shoot_cmd_send.loader_dm_active = (gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE) ? 1U : 0U;
#endif
	     PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
	     PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);


	     osDelayUntil(&PreviousWakeTime, TaskPeriod);
  }
}
