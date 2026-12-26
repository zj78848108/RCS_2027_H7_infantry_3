#ifndef SHOOT_H
#define SHOOT_H

#include <stdint.h>

/* 模式枚举与命令/反馈属于发射模块，保留现有取值和消息字段。 */
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;

typedef enum
{
    FRICTION_OFF = 0,
    FRICTION_ON,
    FRICTION_DR16_TEST,
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0,
    LID_CLOSE,
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,
    LOAD_REVERSE,
    LOAD_1_BULLET,
    LOAD_3_BULLET,
    LOAD_BURSTFIRE,
    LOAD_MANUAL_JOG,
} loader_mode_e;

#define LOADER_JOG_MIN_VELOCITY_RAD_S (-10.0f)
#define LOADER_JOG_MAX_VELOCITY_RAD_S (10.0f)

/* 历史弹速枚举；Control 仍写入 25，本次不改变枚举或弹速选择逻辑。 */
typedef enum
{
    BULLET_SPEED_NONE = 0,
    BIG_AMU_10 = 10,
    SMALL_AMU_15 = 15,
    BIG_AMU_16 = 16,
    SMALL_AMU_18 = 18,
    SMALL_AMU_30 = 30,
} Bullet_Speed_e;

#pragma pack(push, 1)
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed;
    uint8_t rest_heat;
    float shoot_rate; // 连发射频，单位发/秒
    float loader_jog_velocity_rad_s;
    uint32_t loader_jog_tick_ms;
    uint32_t loader_single_shot_seq; /* 每次点按扳机递增 1，驱动 DM4310 定角单发一格 (1/12 圈) */
    uint8_t friction_test_ramp_allowed;
    uint32_t friction_test_tick_ms;
    uint8_t loader_dm_active; /* 与三颗云台 DM4310 同源：gimbal_mode != GIMBAL_ZERO_FORCE */
    uint8_t loader_rc_estop;  /* 1: 遥控器在线急停/互锁/IMU异常，一票否决强制 0xFD 失能 */
} Shoot_Ctrl_Cmd_s;

typedef struct
{
    int16_t friction_current;
    int16_t loader_current;
    uint8_t friction_stopped;
    uint8_t friction_ready;
    uint32_t friction_feedback_tick_ms;
} Shoot_Upload_Data_s;
#pragma pack(pop)

/* 发射机构侧每发步进角，单位 deg；保留原字面值和数值类型，不改变目标换算。 */
#define ONE_BULLET_DELTA_ANGLE 51.5
#define REDUCTION_RATIO_LOADER 36.0f

/* 历史装载量，当前不参与单发角度计算；与 51.5 度的机械关系仍需实测核验。 */
#define NUM_PER_CIRCLE 10

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

/**
 * @brief 向拨弹轮 DM4310 登记一次清错请求 (0xFB) 并清除软件堵转锁存
 */
void Shoot_RequestLoaderClearError(void);

extern volatile float g_friction_target_speed_deg_s;
extern volatile float g_friction_accel_deg_s_per_ms;
extern volatile float g_friction_decel_deg_s_per_ms;
extern volatile uint8_t g_friction_ff_enable;
extern volatile float g_friction_kv_ff;
extern volatile float g_friction_kc_ff;
extern volatile float g_friction_ka_ff;
extern volatile float g_friction_ff_cmd;
extern volatile float g_loader_single_step_rad;
extern volatile float g_loader_single_kp;
extern volatile float g_loader_single_vel_rad_s;
extern volatile float g_loader_burst_vel_rad_s;
extern volatile uint8_t g_loader_single_active;
extern volatile float g_loader_single_remaining_rad;

#endif // SHOOT_H
