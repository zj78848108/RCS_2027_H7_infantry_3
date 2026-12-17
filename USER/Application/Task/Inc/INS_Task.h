/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : INS_Task.h
  * @brief          : INS task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef INS_TASK_H
#define INS_TASK_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include "stdint.h"

/* 1: 使用串口 CH010 + SO(3) 安装旋转矩阵输出统一机器人 FLU 右手系姿态；
 * 0: 回退原板载 BMI088 + EKF 解算链路。
 */
#define INS_USE_CH010 1U

#if INS_USE_CH010
/* 统一机器人本体右手系 FLU: +X 前(Roll), +Y 左(Pitch, 低头正/抬头负), +Z 上(Yaw, 左转正) */
#define IMU_ANGLE_INDEX_YAW   0U
#define IMU_ANGLE_INDEX_PITCH 1U
#define IMU_ANGLE_INDEX_ROLL  2U
#define IMU_GYRO_INDEX_ROLL   0U
#define IMU_GYRO_INDEX_PITCH  1U
#define IMU_GYRO_INDEX_YAW    2U
#else
/* 旧板载 BMI088 索引映射 */
#define IMU_ANGLE_INDEX_PITCH 2U
#define IMU_ANGLE_INDEX_YAW   0U
#define IMU_ANGLE_INDEX_ROLL  1U
#define IMU_GYRO_INDEX_PITCH  0U
#define IMU_GYRO_INDEX_YAW    2U
#define IMU_GYRO_INDEX_ROLL   1U
#endif

typedef struct
{
	float q[4];     // 标准右手系 FLU 四元数 [w, x, y, z] (R_world_from_body)
	float Gyro[3];  // deg/s，按 IMU_GYRO_INDEX_* 访问（FLU 下 [0]=Roll/X, [1]=Pitch/Y, [2]=Yaw/Z）
	float Accel[3]; // m/s^2，FLU 本体三轴加速度（静止水平约 [0, 0, +9.81]）
	float Roll;     // deg，右倾为正
	float Pitch;    // deg，低头为正、抬头为负
	float Yaw;      // deg，左转为正（[-180, 180]）
	float YawTotalAngle;
	float RollRad;  // rad
	float PitchRad; // rad
	float YawRad;   // rad
	float YawTotalAngleRad;
} attitude_t; // 最终解算得到的统一机器人坐标系姿态

/**
 * @brief 获取地址稳定的姿态输出，供云台绑定反馈、USB视觉发包与闭环读取。
 */
attitude_t *INS_GetOutput(void);
bool INS_IsFresh(uint32_t timeout_ms);
void INS_Task(void const * argument);

extern attitude_t INS_Output;

#endif //INS_TASK_H
