/**
 * @file board_comm_config.h
 * @brief F405 底盘板双板通信与安全策略参数（初始值，实车可调）。
 */
#ifndef BOARD_COMM_CONFIG_H
#define BOARD_COMM_CONFIG_H

/* 1: 双板模式：底盘只接受 H7 的 0x312/0x313 运动指令；0: 退回原来的本地 SBUS 调试路径。 */
#define BOARD_COMM_ENABLED                  (1)

/* 通信超时（F405 本地时钟，ms）。 */
#define BOARD_LINK_STOP_TIMEOUT_MS          (20U) /* 超时只停车（驱动目标 0，转向保持） */
#define BOARD_LINK_FAULT_TIMEOUT_MS         (50U) /* 超时强制零输出并锁存故障 */
#define BOARD_PAIR_MAX_SKEW_MS              (15U) /* 0x312/0x313 同一序号允许的最大到达间隔 */
#define BOARD_REARM_SAFE_FRAMES             (3U)  /* 故障/上电后需连续收到的安全帧数（约 15 ms） */

/* 0x316 DR16 原始摇杆（ch[0..3] 原始值，右/上为正）与 F405 底盘控制映射。 */
#define BOARD_RC_RAW_TIMEOUT_MS             (20U)  /* 原始摇杆帧新鲜门限，H7 每 5 ms 发一帧 */
#define BOARD_RC_RAW_LIMIT                  (660)  /* 协议允许范围 ±660；超出视为非法帧 */
#define BOARD_RC_STICK_DEADBAND             (50)   /* 仅控制层使用；rc_ch[] 读数保持原始值不过死区 */
#define BOARD_RC_STICK_FULL_SCALE           (660.0f)
#define BOARD_RC_MAX_LINEAR_MM_S            (1000.0f) /* 原始摇杆满杆的云台系平移速度，与 H7 原映射一致 */
#define BOARD_RC_MANUAL_WZ_RAD_S            (3.0f) /* 右摇杆横向满杆手动旋转 rad/s，右推为负 */
/*
 * F405 底盘控制用原始摇杆映射（与 Jelly 原 SBUS 的通道习惯一致）：
 *   ch[3] 左摇杆纵向 -> vx（上为正，满杆 ±BOARD_CHASSIS_MAX_LINEAR_MM_S）
 *   ch[2] 左摇杆横向 -> vy（右推为负）
 *   ch[0] 右摇杆横向 -> 非自旋时：回中 FOLLOW；偏移时 NO_FOLLOW + 手动 wz
 *   ch[1] 右摇杆纵向 -> 原样读入 rc_ch[1] 备用；当前三自由度舵轮映射不占用
 * 自旋 ROTATE 由 H7 拨轮锁存，F405 继续使用 0x312 下发的 +4 rad/s。
 */

/* 底盘运动上限（协议本身范围更大，F405 本地再限一次）。 */
#define BOARD_CHASSIS_MAX_LINEAR_MM_S       (6000.0f)
#define BOARD_CHASSIS_MAX_ANGULAR_RAD_S     (12.0f)

/* 底盘跟随云台 PID 与前馈初始参数（位置式，误差 = 云台相对底盘角，左转为正）。 */
#define BOARD_FOLLOW_KP                     (8.5f)
#define BOARD_FOLLOW_KI                     (2.0f)
#define BOARD_FOLLOW_KD                     (0.5f)
#define BOARD_FOLLOW_KFF                    (0.0f)         /* 云台 IMU Yaw 角速度前馈系数（0 关闭，推荐 0.5~0.9） */
#define BOARD_FOLLOW_FF_DEADBAND_RAD_S      (0.05f)        /* 前馈角速度死区 rad/s（约 2.9 deg/s，抑制 IMU 零漂噪声） */
#define BOARD_FOLLOW_FF_MAX_RAD_S           (2.8f)         /* 前馈项最大贡献 rad/s */
#define BOARD_FOLLOW_MAX_WZ_RAD_S           (3.5f)
#define BOARD_FOLLOW_DEADBAND_RAD           (0.02617994f) /* 1.5 deg，进入死区 PID 输出为 0 */
#define BOARD_FOLLOW_INTEGRAL_LIMIT         (1.0f)         /* 积分项最大贡献 rad/s */
#define BOARD_FOLLOW_DERIV_ALPHA            (0.25f)        /* 微分低通系数，Kd=0 时不生效 */

/* 反馈帧发送周期与调试开关。 */
#define BOARD_STATUS_PERIOD_MS              (10U)  /* 0x311 @ 100 Hz */
#define BOARD_DETAIL_FEEDBACK_ENABLE        (1U)
#define BOARD_DETAIL_PERIOD_MS              (20U)  /* 0x315 @ 50 Hz */

/*
 * 1: 零输出台架测试（与 taskslist.cpp 中 zero_output_test 一致）。
 * 0: 允许底盘输出，仍受急停、通信和反馈联锁约束。
 */
#define BOARD_ZERO_OUTPUT_TEST              (0)

#endif /* BOARD_COMM_CONFIG_H */
 