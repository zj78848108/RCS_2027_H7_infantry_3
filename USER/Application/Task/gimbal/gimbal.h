#ifndef GIMBAL_H
#define GIMBAL_H


#include "dm_motor.h"
#include "math_utils.h"
#include "INS_Task.h"

/* 云台对外契约由模块拥有，Control 与其他消费者直接包含本头。 */
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 失能模式
    GIMBAL_FREE_MODE,      // Yaw 使用近邻编码器目标，小 Pitch 保持独立闭环
    GIMBAL_GYRO_MODE,      // IMU 反馈模式
    GIMBAL_YAW_DAMP,       // Yaw 仅阻尼，无位置指令
} gimbal_mode_e;

/* 大 Pitch（折叠机构臂）目标状态：折叠坐底 / 正常展开 / 原地锁定保护 */
typedef enum
{
    GIMBAL_BIG_PITCH_FOLD = 0,   // 折叠趴低并坐底卸载（0.10 -> 0.01 rad，零发热）
    GIMBAL_BIG_PITCH_DEPLOY = 1, // 垂直竖直展开并高刚度锁顶（1.33 -> 1.34 rad）
    GIMBAL_BIG_PITCH_HOLD = 2,   // 安全保护档：原地锁住当前姿态不动
} gimbal_big_pitch_state_e;

/* 保持原消息字段、顺序和 1 字节打包，不扩散到其他类型。 */
#pragma pack(push, 1)
typedef struct
{
    float yaw;
    float pitch;
    float yaw_vel;
    float yaw_acc;
    float pitch_vel;
    float pitch_acc;
    float chassis_rotate_wz;
    gimbal_mode_e gimbal_mode;
    gimbal_big_pitch_state_e big_pitch_state;
    uint8_t rc_estop; /* 1: 遥控器在线且拨入急停/互锁，一票否决强制硬件失能 */
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;
#pragma pack(pop)

/* 3 颗达妙 DM4310 电机参数与 CAN 分配（与参考工程 RCS_27infantry_3-main 一致） */
#define GIMBAL_DM4310_P_MAX            12.56637f /* 4*PI rad */
#define GIMBAL_DM4310_V_MAX            2.0f      /* rad/s */
#define GIMBAL_DM4310_T_MAX            10.0f     /* N*m */

/* Yaw 电机：走 CAN1 (过滑环)，无机械限位（pos_min/pos_max 置 0 关闭编码器软限位拦截） */
#define GIMBAL_YAW_CAN_HANDLE           (&hfdcan1)
#define GIMBAL_YAW_TX_ID                0x0AU
#define GIMBAL_YAW_RX_ID                0x01U
#define GIMBAL_YAW_P_MAX                12.5f    /* rad (与 Yaw 上位机 PMAX=12.5 一致) */
#define GIMBAL_YAW_V_MAX                10.0f    /* rad/s (与 Yaw 上位机 VMAX=10 一致，覆盖 8 rad/s 峰值留裕量) */
#define GIMBAL_YAW_T_MAX                10.0f    /* N*m (与 Yaw 上位机 TMAX=10 一致) */
#define GIMBAL_YAW_DIR                  (1.0f)   /* +1: 电机正向(逆时针左转)与 FLU Yaw+ 一致 */
#define GIMBAL_YAW_FOLD_ALIGN_TOL_RAD   (3.0f * DegreesToRadians) /* 允许开始折叠的对准误差阈值 (±3°) */
#define GIMBAL_PITCH_BIG_YAW_UNLOCK_RAD (0.85f)  /* 大 Pitch 抬过此高度后解锁 Yaw (rad，实测无干涉 0.75，留 0.10 裕量) */
#define GIMBAL_YAW_SPEED_TEST_MAX_DS    (300.0f) /* Yaw 速度测试硬限幅 (deg/s) */
#define GIMBAL_YAW_VEL_FF_MAX_DS        (300.0f) /* Yaw 速度前馈硬限幅 (deg/s) */
#define GIMBAL_YAW_ACC_FF_MAX_NM        (1.2f)   /* Yaw 加速度/惯量力矩前馈硬限幅 (N*m) */
#define GIMBAL_YAW_FRIC_FF_MAX_NM       (0.8f)   /* Yaw 摩擦/粘滞力矩前馈硬限幅 (N*m) */
#define GIMBAL_YAW_TOTAL_FF_MAX_NM      (2.5f)   /* Yaw 总力矩前馈硬限幅 (N*m) */

/* F405 实车参数原值宏（自动按 RadiansToDegrees 换算进 H7 deg/s 链路，可直接改此处） */
#define GIMBAL_F405_YAW_KP_RAD_PER_DEG  (11.0f * DegreesToRadians)  /* rad/s per deg -> 11.0 (deg/s)/deg (实测整定) */
#define GIMBAL_F405_YAW_KI_RAD_PER_DEGS (0.5f * DegreesToRadians)   /* rad/s per deg*s -> 0.5 (deg/s)/(deg*s) (实测整定) */
#define GIMBAL_F405_YAW_I_LIMIT_RAD_S   (0.08f)                     /* rad/s -> 4.58 deg/s */
#define GIMBAL_F405_YAW_SPD_LIMIT_RAD_S (650.0f * DegreesToRadians) /* rad/s -> 650.0 deg/s (实测整定，底层受 VMAX=10 限幅) */
#define GIMBAL_F405_YAW_SPD_KI_NM_DEG   (0.145f) /* N*m/(deg/s*s) */
#define GIMBAL_F405_YAW_SPD_I_LIM_NM    (0.5f)   /* N*m */
#define GIMBAL_F405_YAW_MIT_KD          (2.2f)   /* N*m/(rad/s)，实测 2.9 边缘尖叫 */

#define GIMBAL_F405_PITCH_KP_RAD_DEG    (23.0f * DegreesToRadians)  /* rad/s per deg -> 23.0 (deg/s)/deg (实测整定) */
#define GIMBAL_F405_PITCH_KI_RAD_DEGS   (2.0f * DegreesToRadians)   /* rad/s per deg*s -> 2.0 (deg/s)/(deg*s) (实测整定) */
#define GIMBAL_F405_PITCH_I_LIM_RAD_S   (0.02f)                     /* 20 * 0.001 rad/s -> 1.15 deg/s */
#define GIMBAL_F405_PITCH_SPD_LIM_RAD_S (250.0f * DegreesToRadians) /* rad/s -> 250.0 deg/s (实测整定，匹配 VMAX=6 rad/s) */
#define GIMBAL_F405_PITCH_SPD_KI_NM_DEG (0.14f)                     /* N*m/(deg/s*s)，实测消除速度内环静差 */
#define GIMBAL_F405_PITCH_MIT_KD        (1.8f)                      /* N*m/(rad/s)，实测 1.8 兼顾响应与防 2.5 异响裕量 */
#define GIMBAL_F405_PITCH_GRAV_FF_NM    (-0.70f)                    /* 水平位重力补偿 N*m (乘 cos(PitchRad)，实测标定) */

/* 小 Pitch 电机（云台俯仰，IMU 位于此臂）：与摩擦轮同走 CAN2 */
#define GIMBAL_PITCH_SMALL_CAN_HANDLE  (&hfdcan2)
#define GIMBAL_PITCH_SMALL_TX_ID       0x05U
#define GIMBAL_PITCH_SMALL_RX_ID       0x05U
#define GIMBAL_PITCH_SMALL_P_MAX       12.5f     /* rad (与小 Pitch 上位机 PMAX=12.5 一致) */
#define GIMBAL_PITCH_SMALL_V_MAX       6.0f      /* rad/s (与小 Pitch 上位机 VMAX=6 一致) */
#define GIMBAL_PITCH_SMALL_T_MAX       10.0f     /* N*m (与小 Pitch 上位机 TMAX=10 一致) */
#define GIMBAL_PITCH_SMALL_MIN_RAD     (-1.92f)  /* 抬头软限位 (rad，实测机械限位 -1.99，留 0.07 rad 裕量) */
#define GIMBAL_PITCH_SMALL_MAX_RAD     (-0.06f)  /* 低头软限位 (rad，实测机械限位 0.00，留 0.06 rad 裕量) */
#define GIMBAL_PITCH_SMALL_DIR         (1.0f)    /* +1: 电机正方向与 FLU Pitch+(低头) 一致；若实测相反改为 -1 */

/* 小 Pitch IMU 姿态闭环安全限幅（沿用原 DM3507 串级 PID + 达妙原生阻尼架构） */
#define GIMBAL_PITCH_IMU_MIN_DEG        (-27.0f) /* 最大抬头目标角 (deg, FLU 抬头为负) */
#define GIMBAL_PITCH_IMU_MAX_DEG        (21.5f)  /* 最大低头目标角 (deg, FLU 低头为正) */
#define GIMBAL_PITCH_SPEED_TEST_MAX_DS  (120.0f) /* 单独调速度环时的期望角速度硬限幅 (deg/s) */
#define GIMBAL_PITCH_GRAVITY_FF_MAX_NM  (2.5f)   /* 静态重力补偿前馈力矩硬限幅 (N*m) */
#define GIMBAL_PITCH_WAVE_SAFE_MIN_DEG  (-16.0f) /* 速度方波自动换向抬头安全界 (deg) */
#define GIMBAL_PITCH_WAVE_SAFE_MAX_DEG  (8.0f)   /* 速度方波自动换向低头安全界 (deg) */
#define GIMBAL_IMU_TIMEOUT_MS           (100U)   /* CH010 掉线保护超时 (ms) */

/* 小 Pitch 调试模式枚举（对应 g_gimbal_pitch_test_mode） */
typedef enum
{
    GIMBAL_PITCH_TEST_NORMAL       = 0U, /* 正常角度双环（水平锁定 / 手动改 g_gimbal_pitch_target_deg） */
    GIMBAL_PITCH_TEST_OPEN_GRAV_KD = 1U, /* 开环标定：仅输出重力前馈 + NativeKd（第 1、2 步） */
    GIMBAL_PITCH_TEST_SPEED_SQUARE = 2U, /* 纯速度内环自动方波激励：安全区间内 ±30 deg/s（第 3 步） */
    GIMBAL_PITCH_TEST_ANGLE_WAVE   = 3U, /* 角度双环自动激励：0°↔-10° 方波或 0.5Hz 正弦（第 4、5 步） */
} gimbal_pitch_test_mode_e;

typedef struct
{
    float target_deg;
    float measure_deg;
    float err_deg;
    float gyro_deg_s;
    float speed_ref_deg_s;
    float speed_filtered_deg_s;
    float angle_pid_out_deg_s;
    float speed_pid_out_nm;
    float gravity_ff_nm;
    float motor_pos_rad;
    float motor_vel_rad_s;
    float cmd_vel_rad_s;
    float cmd_kd;
    float cmd_torque_nm;
    float vel_ff_deg_s;
    float acc_ff_nm;
    float fric_ff_nm;
    float total_ff_nm;
    uint8_t test_mode_active;
    uint8_t lock_active;
    uint8_t speed_only_active;
    uint8_t imu_fresh;
    uint8_t at_min_limit;
    uint8_t at_max_limit;
    /* 保留前 80 字节布局。下列字段仅供上位机观测，按 32 位字读取。 */
    uint32_t diag_tag;
    float angle_i_deg_s, speed_i_nm;
    float raw_pitch_deg, raw_roll_deg;
    float raw_quat[4], raw_accel_g[3];
    uint32_t frames, quat_frames, quat_changes, age_ms, quat_age_ms;
    uint32_t frame_has_quat, errors, payload_len, motor_rx, tick_ms;
} Gimbal_PitchLock_Debug_t;

/* 大 Pitch 电机（机构折叠臂，下端带机械限位）：与摩擦轮同走 CAN2 */
#define GIMBAL_PITCH_BIG_CAN_HANDLE     (&hfdcan2)
#define GIMBAL_PITCH_BIG_TX_ID          0x06U
#define GIMBAL_PITCH_BIG_RX_ID          0x01U
#define GIMBAL_PITCH_BIG_P_MAX          12.5f    /* rad (与大 Pitch 上位机 PMAX=12.5 一致) */
#define GIMBAL_PITCH_BIG_V_MAX          4.0f     /* rad/s (与大 Pitch 上位机 VMAX=4 一致) */
#define GIMBAL_PITCH_BIG_T_MAX          10.0f    /* N*m (与大 Pitch 上位机 TMAX=10 一致) */
#define GIMBAL_PITCH_BIG_SOFT_MIN_RAD     (-0.10f) /* 大 Pitch 编码器/MIT 软下限保护 (rad，允许零点偏负时顺利落入卸力区) */
#define GIMBAL_PITCH_BIG_MIN_RAD          (0.00f)  /* 折叠规划目标下限 (rad，略低于 +0.02 卸力阈值，确保可靠触发坐底卸力) */
#define GIMBAL_PITCH_BIG_UNLOAD_ENTER_RAD (0.02f)  /* 折叠到位进入柔和泄力坐底阈值 (rad) */
#define GIMBAL_PITCH_BIG_DEPLOY_POS_RAD   (1.33f)  /* 展开目标位置 (rad) */
#define GIMBAL_PITCH_BIG_MAX_RAD        (1.34f)  /* 垂直竖直展开机械限位 (rad，实测 1.34) */
#define GIMBAL_PITCH_BIG_HOLD_ENTER_RAD (1.30f)  /* 进入顶限位纯力矩保持阈值 (rad，距 1.34 留 0.04 裕量) */
#define GIMBAL_PITCH_BIG_HOLD_EXIT_RAD  (1.26f)  /* 退出保持迟滞阈值 (rad，0.04 rad 迟滞防抖) */
#define GIMBAL_PITCH_BIG_HOLD_MAX_NM    (6.0f)   /* 展开前馈/顶限位力矩安全硬上限 (N*m) */
#define GIMBAL_PITCH_BIG_GRAV_FF_NM      (4.37f)  /* 大 Pitch 自身重力臂幅值 Kg1 (N*m，二连杆三点拟合) */
#define GIMBAL_PITCH_BIG_GRAV_OFFSET_RAD (0.270f) /* 大 Pitch 质心偏置角 p0 (rad，约 15.5°，与小 Pitch 耦合分离后一致) */
#define GIMBAL_PITCH_BIG_RAMP_RATE_RAD_S (2.6f)   /* 默认上升展开最大速度 (rad/s，约 0.55s，Watch 可调 0.3~3.5) */
#define GIMBAL_PITCH_BIG_FOLD_RATE_RAD_S (1.9f)   /* 默认下落趴低最大速度 (rad/s，Watch 可调 0.3~3.5) */
#define GIMBAL_PITCH_BIG_RAMP_MAX_RAD_S  (3.5f)   /* 展开/趴低速度上限 (rad/s，留出 VMAX=4.0 安全裕量) */
#define GIMBAL_PITCH_BIG_RAMP_ACC_UP     (18.0f)  /* 上升展开梯形加减速 (rad/s^2) */
#define GIMBAL_PITCH_BIG_RAMP_ACC_DOWN   (10.0f)  /* 下落趴低梯形加减速 (rad/s^2)，提前平缓刹停防砸底 */
#define GIMBAL_PITCH_BIG_HOLD_KP         (60.0f)  /* 顶限位锁紧高刚度 MIT Kp (静止在 1.34 时不增发热，受冲击瞬间强力锁死) */
#define GIMBAL_PITCH_BIG_UNLOAD_TIME_S   (0.35f)  /* 趴低到位后柔和泄力坐底耗时 (s)，泄至 0 N*m 由底限位承重 */
#define GIMBAL_PITCH_BIG_UNLOAD_KD       (2.0f)   /* 泄力坐底过程缓冲阻尼 Kd，防止磕碰底限位 */
#define GIMBAL_PITCH_BIG_REST_KD         (0.5f)   /* 完全坐底后保留微阻尼 Kd (此时力矩 0 N*m，零发热) */

typedef struct
{
    float target_deg;
    float measure_deg;
    float err_deg;
    float gyro_deg_s;
    float speed_ref_deg_s;
    float speed_filtered_deg_s;
    float angle_pid_out_deg_s;
    float speed_pid_out_nm;
    float motor_pos_rad;
    float motor_vel_rad_s;
    float cmd_vel_rad_s;
    float cmd_kd;
    float cmd_torque_nm;
    float vel_ff_deg_s;
    float acc_ff_nm;
    float fric_ff_nm;
    float total_ff_nm;
    uint8_t test_mode_active;
    uint8_t lock_active;
    uint8_t speed_only_active;
    uint8_t imu_fresh;
} Gimbal_YawLock_Debug_t;

typedef struct
{
    float motor_pos_rad;
    float motor_vel_rad_s;
    float motor_torque_nm;
    float cmd_pos_rad;
    float cmd_kp;
    float cmd_kd;
    float cmd_torque_nm;
    uint8_t deploy_active;
    uint8_t holding_stop;
} Gimbal_BigPitch_Debug_t;

/* 云台有效机械目标限位，单位 rad；与小 Pitch IMU 限位宏保持同一出处 (-27° ~ +21.5°) */
#define GIMBAL_PITCH_MAX_RAD (GIMBAL_PITCH_IMU_MAX_DEG * DegreesToRadians)
#define GIMBAL_PITCH_MIN_RAD (GIMBAL_PITCH_IMU_MIN_DEG * DegreesToRadians)

/* 旧云台/底盘对齐配置：偏角输出当前停用，保留已有条件编译行为，不作为有效归中功能。 */
#define YAW_CHASSIS_ALIGN_ECD 2711
#define YAW_ECD_GREATER_THAN_4096 0

/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();


extern DM_Motor_Info_Typedef *yaw_dm_motor;
extern DM_Motor_Info_Typedef *pitch_small_dm_motor;
extern DM_Motor_Info_Typedef *pitch_big_dm_motor;
extern volatile uint8_t g_gimbal_dm_bench_enable;   /* 0: 硬件失能并轮询反馈(绝对安全); 1: 使能电机 */
extern volatile uint8_t g_gimbal_dm_clear_err;      /* 置 1 触发一次 4 颗电机（含拨弹轮）清错 (0xFB) 及堵转锁存复位，随后自动清零 */
extern volatile uint8_t g_gimbal_pitch_lock_enable;       /* 0: 小Pitch锁零力矩; 1: 开启小Pitch闭环/调试模式 */
extern volatile uint8_t g_gimbal_pitch_test_mode;         /* 0:正常双环; 1:开环重力+Kd; 2:速度内环方波; 3:角度双环方波/正弦 */
extern volatile float g_gimbal_pitch_target_deg;          /* 角度+速度双环目标角 (deg, 0=水平, 负=抬头, 正=低头) */
extern volatile float g_gimbal_pitch_gravity_ff;          /* 水平基准静态重力补偿 K_g (N*m, 默认 0, 前重托举为负) */
extern volatile float g_gimbal_pitch_com_offset_deg;      /* 可选质心偏置角 theta_0 (deg, 默认 0) */
extern volatile uint8_t g_gimbal_pitch_speed_test_enable; /* mode=0 时置 1 可手动直接给 g_gimbal_pitch_target_speed_deg_s */
extern volatile float g_gimbal_pitch_target_speed_deg_s;  /* 手动速度环模式目标角速度 (deg/s, 正=低头, 负=抬头) */
extern volatile float g_gimbal_pitch_speed_wave_amp_ds;   /* mode=2 速度方波幅值 (deg/s, 默认 30) */
extern volatile uint32_t g_gimbal_pitch_speed_wave_half_ms; /* mode=2 速度方波半周期 (ms, 默认 800) */
extern volatile uint8_t g_gimbal_pitch_angle_wave_sine;   /* mode=3 波形选择: 0=方波阶跃(0°↔-10°), 1=0.5Hz 正弦 */
extern volatile float g_gimbal_pitch_step_low_deg;        /* mode=3 方波低位角 (deg, 默认 -10) */
extern volatile float g_gimbal_pitch_step_high_deg;       /* mode=3 方波高位角 (deg, 默认 0) */
extern volatile uint32_t g_gimbal_pitch_step_half_ms;     /* mode=3 方波半周期 (ms, 默认 1500) */
extern volatile float g_gimbal_pitch_sine_center_deg;     /* mode=3 正弦中心角 (deg, 默认 -5) */
extern volatile float g_gimbal_pitch_sine_amp_deg;        /* mode=3 正弦幅值 (deg, 默认 8) */
extern volatile float g_gimbal_pitch_sine_freq_hz;        /* mode=3 正弦频率 (Hz, 默认 0.5) */
extern Gimbal_PitchLock_Debug_t g_gimbal_pitch_dbg;

/* Yaw 轴独立 IMU 闭环调试入口（默认 0 锁零力矩） */
extern volatile uint8_t g_gimbal_yaw_lock_enable;         /* 0: Yaw锁零力矩; 1: 开启 Yaw IMU 闭环 */
extern volatile uint8_t g_gimbal_yaw_test_mode;           /* 0: 角度闭环; 1: 纯速度测试; 2: 正弦波变速旋转验收 (±30°, 0.5Hz) */
extern volatile float g_gimbal_yaw_target_deg;            /* Yaw 多圈连续目标角 (deg, 左转正) */
extern volatile float g_gimbal_yaw_target_speed_deg_s;    /* Yaw 纯速度测试目标角速度 (deg/s, 左转正) */
extern volatile float g_gimbal_yaw_ff_torque_nm;          /* Yaw 附加常值前馈力矩 (N*m, 默认 0) */
extern volatile uint8_t g_gimbal_yaw_ff_enable;           /* Yaw 前馈总开关 (1: 开启速度+惯量+摩擦前馈; 0: 关闭便于对比) */
extern volatile float g_gimbal_yaw_coulomb_ff_nm;         /* Yaw 滑环库仑摩擦前馈幅值 Kc (N*m, 默认 0.09) */
extern volatile float g_gimbal_yaw_viscous_ff;            /* Yaw 粘滞阻尼前馈系数 Kv (N*m/(rad/s), 默认 0.0) */
extern volatile float g_gimbal_yaw_fric_vel_th_ds;        /* Yaw 库仑摩擦 tanh 平滑过渡角速度阈值 (deg/s, 默认 8.0) */
extern volatile uint8_t g_gimbal_yaw_settle_bleed_en;     /* Yaw 停稳进入误差带后柔和泄放残余积分防抖动 (默认 1) */
extern volatile float g_gimbal_yaw_enc_lock_kp;           /* 折叠趴下编码器锁角 MIT Kp (默认 45.0) */
extern volatile float g_gimbal_yaw_enc_lock_kd;           /* 折叠趴下编码器锁角 MIT Kd (默认 2.0) */
extern Gimbal_YawLock_Debug_t g_gimbal_yaw_dbg;

/* 大 Pitch 展开并顶紧竖直机械限位调试入口（默认 0 锁零力矩） */
extern volatile uint8_t g_gimbal_big_pitch_deploy_enable; /* 0: 锁零力矩; 1: 展开到 1.35rad 并用 2.0Nm 顶紧限位 */
extern volatile float g_gimbal_big_pitch_deploy_pos;      /* 展开目标编码器角 (rad, 默认 1.33) */
extern volatile float g_gimbal_big_pitch_ramp_rate;       /* 上升展开速度 (rad/s, 默认 2.6, 范围 0.3~3.5) */
extern volatile float g_gimbal_big_pitch_fold_rate;       /* 下落趴低速度 (rad/s, 默认 1.9, 范围 0.3~3.5) */
extern volatile float g_gimbal_big_pitch_deploy_kp;       /* 展开阶段 MIT Kp (默认 10.0) */
extern volatile float g_gimbal_big_pitch_deploy_kd;       /* 展开阶段 MIT Kd (默认 0.8) */
extern volatile float g_gimbal_big_pitch_deploy_ff;       /* 展开阶段前馈力矩 (N*m, 默认 0.5) */
extern volatile float g_gimbal_big_pitch_hold_torque;     /* 到位后顶限位保持力矩 (N*m, 默认 2.0) */
extern volatile float g_gimbal_big_pitch_hold_kd;         /* 到位后顶限位阻尼 (默认 0.0, 同 F405) */
extern Gimbal_BigPitch_Debug_t g_gimbal_big_pitch_dbg;
extern volatile float gimbal_yaw_vel_ff_gain;
extern volatile float gimbal_yaw_acc_ff_gain;
extern volatile float gimbal_pitch_vel_ff_gain;
extern volatile float gimbal_pitch_acc_ff_gain;

#endif // GIMBAL_H
