/**
 * @file chassis_command.h
 * @brief H7 操作输入 -> 双板底盘运动指令的纯逻辑映射（不依赖 HAL，可主机测试）。
 */
#ifndef CHASSIS_COMMAND_H
#define CHASSIS_COMMAND_H

#include <stdint.h>

/*
 * 整车统一控制模式（仅供模式切换/状态观测，不改变原 H7 云台状态机的任何输出）。
 * 云台模式完全由现有 DR16_ControlSet() 决定；这里的云台模式名是它在整车层的显式映射。
 * 数值仅用于调试器 Watch / 文档，修改时保持稳定。
 */
typedef enum
{
    VEHICLE_MODE_OFFLINE = 0,               /* DR16 离线：云台/发射/底盘全部安全失能 */
    VEHICLE_MODE_ESTOP = 1,                 /* 左拨杆 DOWN（或云台保护触发）：急停失能 */
    VEHICLE_MODE_INTERLOCK = 2,             /* 开机互锁：尚未经过安全档解锁 */
    VEHICLE_MODE_GIMBAL_SAFE_HOLD = 3,      /* 左 MID + 右 MID：安全锁姿待命（解锁档），底盘失能 */
    VEHICLE_MODE_GIMBAL_MANUAL_FOLD = 4,    /* 左 MID + 右 DOWN：大 Pitch 折叠趴下 + 车体系底盘驾驶 */
    VEHICLE_MODE_GIMBAL_MANUAL_DEPLOY = 5,  /* 左 MID + 右 UP：手动云台 + 底盘 FOLLOW */
    VEHICLE_MODE_GIMBAL_AUTO_AIM = 6,       /* 左 UP + 右 UP：视觉自瞄 + 自动摩擦轮 + 拨轮拨弹 + FOLLOW */
    VEHICLE_MODE_CHASSIS_DRIVE = 7,         /* 左 UP + 右 DOWN：云台底盘互不干扰独立测试 (NO_FOLLOW 仅平移) */
    VEHICLE_MODE_LINKED_ROTATE = 8,         /* 左 MID + 右 UP + 按住拨轮：手动云台 + 小陀螺 */
    VEHICLE_MODE_GIMBAL_FRICTION_DEPLOY = 9 /* 左 UP + 右 MID：手动云台 + 自动摩擦轮 + 拨轮拨弹 + FOLLOW */
} VehicleMode_e;

typedef enum
{
    VEHICLE_OWNER_NONE = 0,   /* 离线/急停/互锁，无控制权 */
    VEHICLE_OWNER_GIMBAL = 1, /* 云台安全锁姿：底盘零输出 */
    VEHICLE_OWNER_CHASSIS = 2, /* 折叠趴下车体系底盘驾驶：右横控底盘旋转 */
    VEHICLE_OWNER_LINKED = 3 /* 联动/独立测试：左杆底盘，右杆(或视觉)云台 */
} VehicleControlOwner_e;

/** @brief 模式 -> 当前控制权归属（纯函数，便于调试显示与测试）。 */
VehicleControlOwner_e ChassisCommand_GetVehicleOwner(VehicleMode_e mode);

typedef struct
{
    uint8_t rc_online;      /* DR16 在线 */
    uint8_t rc_estop;       /* 左拨杆急停档 */
    uint8_t gimbal_ready;   /* 当前模式允许底盘准备输出 */
    uint8_t linked;         /* 联动/独立测试时右杆不解释为底盘旋转 */
    uint8_t body_debug;     /* 1: 车体系驾驶模式 (折叠趴下行驶，right_x 控 wz) */
    uint8_t no_follow;      /* 1: NO_FOLLOW 纯平移测试模式 (wz=0) */
    uint8_t chassis_lock;   /* 1: 自瞄/FOLLOW 临时锁车时原地锁死底盘 (NO_FOLLOW + vx=vy=wz=0，保持使能由 F405 驻车锁轮) */
    uint8_t auto_aim;       /* 左上 + 右上自瞄档 */
    uint8_t spin_request;   /* 联动自旋档，或独立驾驶档的拨轮请求 */
    uint8_t yaw_valid;      /* Yaw 电机反馈新鲜有效 */
    uint8_t imu_valid;      /* CH010 姿态反馈新鲜有效 */
    uint8_t interlock_ok;   /* 大 Pitch 反馈新鲜且高度允许底盘运动 */
    int16_t left_x;         /* DR16 channel[2]，右为正，原始 -700..700 */
    int16_t left_y;         /* DR16 channel[3]，上为正，原始 -700..700 */
    int16_t right_x;        /* DR16 channel[0]，右为正，原始 -700..700；底盘模式内手动旋转 */
    int16_t raw_ch[4];      /* DR16 原始 channel[0..3] 顺序，原样带给 F405（右/上为正） */
    float yaw_offset_rad;        /* 云台相对底盘角，左转为正，[-pi, pi) */
    float yaw_rel_speed_rad_s;   /* Yaw 电机反馈的云台相对底盘角速度 */
    float yaw_imu_speed_rad_s;   /* 云台 IMU 惯性 Yaw 角速度 */
} ChassisCommandInputs_t;

typedef struct
{
    float vx_mm_s;      /* 期望的云台系前后速度（FOLLOW/ROTATE 下由 F405 旋转到底盘系） */
    float vy_mm_s;      /* 期望的云台系左右速度，左为正 */
    float wz_rad_s;     /* ROTATE 下为自旋角速度；FOLLOW 下 F405 忽略此值 */
    uint8_t mode;       /* BOARD_CHASSIS_MODE_* */
    uint8_t enable;
    uint8_t estop;
    uint8_t rc_online;
    uint8_t interlock;
    uint8_t yaw_valid;
    uint8_t imu_valid;
    uint8_t linked; /* 联动时右杆只控制云台 */
    uint8_t auto_aim;
    float yaw_offset_rad;          /* 随 0x313 下发的云台相对角 */
    float yaw_rel_speed_rad_s;     /* 随 0x313 下发的相对角速度 */
    float yaw_imu_speed_rad_s;     /* 随 0x313 下发的 IMU 惯性 Yaw 角速度 */
    /* 0x316：单纯的 DR16 四路摇杆原始值，已钳位 [-660,+660]，不做死区/速度换算。 */
    int16_t raw_ch[4];
    uint8_t raw_valid;             /* DR16 在线为 1；离线时 raw_ch 全 0 */
} ChassisCommandOutput_t;

typedef struct
{
    float vx_mm_s;
    float vy_mm_s;
} ChassisLinearRamp_t;

/** @brief 生成安全优先的底盘指令；任一安全条件不满足则输出 ZERO_FORCE/失能。 */
void ChassisCommand_Build(const ChassisCommandInputs_t *in, ChassisCommandOutput_t *out);

/** @brief 清零平移加速度斜坡内部状态。 */
void ChassisCommand_ResetLinearRamp(ChassisLinearRamp_t *state);

/**
 * @brief 对已使能的底盘平移指令 (vx, vy) 施加 2D 矢量加速度斜坡限制。
 * @note 失能/急停/离线/ZERO_FORCE 时自动清零斜坡状态，不改动指令内容；
 *       accel_mm_s2 或 decel_mm_s2 <= 0 表示该方向关闭斜坡直通。
 */
void ChassisCommand_ApplyLinearRamp(ChassisLinearRamp_t *state,
                                    ChassisCommandOutput_t *cmd,
                                    float dt_s,
                                    float accel_mm_s2,
                                    float decel_mm_s2);

/** @brief 拨轮滞回状态更新；active=0 时立即清除请求。 */
uint8_t ChassisCommand_UpdateSpinLatch(uint8_t latched, int16_t wheel, uint8_t active);

#endif /* CHASSIS_COMMAND_H */
