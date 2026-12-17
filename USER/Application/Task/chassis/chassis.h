/**
 * @file chassis.h
 * @brief 底盘模块模板：集中机械参数并预留与云台/发射一致的接口。
 * @note 参数来自原 robot_def.h，未针对实际底盘标定。当前模块不参与运行。
 */
#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>

/* 保留现有底盘消息契约，不代表已实现对应模式或控制功能。 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,
    CHASSIS_ROTATE,
    CHASSIS_NO_FOLLOW,
    CHASSIS_FOLLOW_GIMBAL_YAW,
} chassis_mode_e;

#pragma pack(push, 1)
typedef struct
{
    float vx;
    float vy;
    float wz;
    float offset_angle;
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    uint8_t rest_heat; // 历史反馈字段，当前没有底盘发布者
} Chassis_Upload_Data_s;
#pragma pack(pop)

/* 底盘几何，单位 mm；偏移量的正方向应在接入运动学前明确。 */
#define WHEEL_BASE 350
#define TRACK_WIDTH 300
#define CENTER_GIMBAL_OFFSET_X 0
#define CENTER_GIMBAL_OFFSET_Y 0
#define RADIUS_WHEEL 60

/* 电机侧转速 / 轮侧转速，不包含在 rpm 的通用单位换算中。 */
#define REDUCTION_RATIO_WHEEL 19.0f

/**
 * @brief 预留初始化接口，将来由 RobotInit 装配调用。
 * @note 仅声明，未实现；不得取消 Robot_Task 中的注释来启用本模板。
 */
void ChassisInit(void);

/**
 * @brief 预留模块执行接口，将来与 GimbalTask/ShootTask 同层调度。
 * @note 仅声明，未实现；没有任务、电机、消息或控制输出。
 */
void ChassisTask(void);

#endif /* CHASSIS_H */
