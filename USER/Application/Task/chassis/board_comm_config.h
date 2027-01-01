/**
 * @file board_comm_config.h
 * @brief H7 云台板侧双板通信/底盘指令初始参数（未实车标定的值均有注明）。
 */
#ifndef BOARD_COMM_CONFIG_H
#define BOARD_COMM_CONFIG_H

/*
 * Yaw 相对角零点与方向：
 *   theta_offset = wrap_pi(BOARD_YAW_OFFSET_SIGN * (yaw_motor_pos - zero_rad))
 * 机械正方向对正后，把此时 Yaw 电机 Data.Position 填到 zero_rad（或运行时用调试器改
 * g_board_yaw_zero_rad）。方向反了把 SIGN 改为 -1.0f。
 * 实车标定（2026-12-20）：正前方 Position = 1.93 rad，俯视逆时针转动 Position 增大。
 */
#define BOARD_YAW_OFFSET_ZERO_RAD           (1.93f)
#define BOARD_YAW_OFFSET_SIGN               (1.0f)

/*
 * H7 与 F405 通信所用外设：实车第二路 CAN = FDCAN1，与 Yaw GM/达妙电机(tx0x0A)、
 * 拨弹轮电机(tx/rx0x09) 以及 F405 CAN2 在同一对 CAN_H/CAN_L 上，因此单帧都必须是经典 CAN。
 * 如果实际接线改到别的 FDCAN，只改这一个句柄；接收过滤与发送会同步切换。
 */
#define BOARD_COMM_H7_CAN_HANDLE            (&hfdcan1)

/* 反馈有效性门限。 */
#define BOARD_YAW_FEEDBACK_TIMEOUT_MS       (30U)
#define BOARD_BIG_PITCH_FEEDBACK_TIMEOUT_MS (30U)

/* DR16 左摇杆 -> 底盘平移（云台系）。 */
#define BOARD_CHASSIS_MAX_LINEAR_MM_S       (5000.0f)
#define BOARD_CHASSIS_LINEAR_ACCEL_MM_S2    (3500.0f) /* 平移加速斜坡 (mm/s^2)，<=0 关闭 */
#define BOARD_CHASSIS_LINEAR_DECEL_MM_S2    (8000.0f) /* 平移减速/反拉制动斜坡 (mm/s^2)，<=0 关闭 */
#define BOARD_CHASSIS_STICK_DEADBAND        (50)
#define BOARD_CHASSIS_STICK_FULL_SCALE      (660.0f)

/*
 * 新增「底盘控制模式」：DR16 左拨杆 MID + 右拨杆 DOWN（沿用原 SAFE_HOLD 的云台原地锁姿，
 * 不修改任何既有云台分支）。只有在该组合下才下发底盘运动，其余云台模式底盘保持失能。
 * 在该模式内：
 *   - 左摇杆：底盘平移（云台系前后/左右）；
 *   - 右摇杆横向：手动旋转（NO_FOLLOW）；回中时自动 FOLLOW 云台；
 *   - 拨轮 |channel[4]| >= 400 锁存小陀螺 ROTATE，回到 <= 250 释放（滞回防抖）；
 *   - 右摇杆纵向、拨弹等原有机构在 SAFE_HOLD 下本来就不参与控制，无同杆冲突。
 */
#define BOARD_CHASSIS_SPIN_WZ_RAD_S         (4.0f)
#define BOARD_CHASSIS_SPIN_ENGAGE           (400)
#define BOARD_CHASSIS_SPIN_RELEASE          (250)
#define BOARD_CHASSIS_MANUAL_WZ_RAD_S       (3.0f)

#endif /* BOARD_COMM_CONFIG_H */
