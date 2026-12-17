
#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include "bsp_can.h"
#include "motor_def.h"
#include "stdint.h"



/* Includes ------------------------------------------------------------------*/
#include <stdbool.h> /* 设备实例类型不依赖机器人参数头。 */
#include "stm32h723xx.h"
#include "bsp_can.h"
#include "motor_def.h"
#include "controller.h"

/**
 * @brief  typedef enum that control mode the type of DM_Motor.
 */
typedef enum
{
  MIT,
	POSITION_VELOCITY,
	VELOCITY,
}DM_Motor_Control_Mode_Type_e;

/**
 * @brief  typedef enum that CMD of DM_Motor .
 */
typedef enum{
  Motor_Enable,
  Motor_Disable,
  Motor_Save_Zero_Position,
  Motor_Clear_Error,
  DM_Motor_CMD_Type_Num,
}DM_Motor_CMD_Type_e;

/**
 * @brief typedef structure that contains the information for the motor FDCAN transmit and recieved .
 */
typedef struct
{
  uint32_t TxIdentifier;   /*!< Specifies FDCAN transmit identifier */
  uint32_t RxIdentifier;   /*!< Specifies FDCAN recieved identifier */

}Motor_CANFrameInfo_typedef;


/**
 * @brief typedef structure that contains the param range for the DM_Motor .
 */
typedef struct
{
  float  P_MAX;
	float  V_MAX;
	float  T_MAX;
}DM_Motor_Param_Range_Typedef;

/**
 * @brief typedef structure that contains the data for the DJI Motor Device.
 */
typedef struct
{

  bool Initlized;    /*!< init flag */
  uint8_t  Motor_ID;       /*!< Feedback low-4bit CAN ID */
  uint8_t  State;          /*!< Motor Message (0:Disable, 1:Enable, >=8:Error) */
  uint8_t  LastErrorState; /*!< Last non-zero fault code (>=8) observed */
  uint16_t  P_int;   /*!< Motor Positon  uint16 */
	uint16_t  V_int;   /*!< Motor Velocity uint16 */
	uint16_t  T_int;   /*!< Motor Torque   uint16 */
	float  Position;   /*!< Motor Positon (rad) */
  float  Velocity;   /*!< Motor Velocity (rad/s) */
  float  Torque;     /*!< Motor Torque (Nm) */
  float  Temperature_MOS;   /*!< Motor Temperature_MOS (C) */
	float  Temperature_Rotor; /*!< Motor Temperature_Rotor (C) */
  float  Angle;
  uint32_t rx_count;          /*!< Valid feedback frame count */
  uint32_t id_mismatch_count; /*!< Rx ID matched but Data[0]&0x0F mismatched */
  uint32_t last_rx_ms;        /*!< Last valid feedback HAL_GetTick() */

}DM_Motor_Data_Typedef;

/**
 * @brief ר���ڴ������ĳ�ʼ���ṹ��
 */
typedef struct
{
    Motor_Type_e motor_type;                       // ����ͺ� (���� motor_def.h)
    DM_Motor_Control_Mode_Type_e control_mode;     // ����ģʽ
    DM_Motor_Param_Range_Typedef param_limits;     // Ӳ����������
    float pos_min;                                 /* Soft position limit min (rad, active when pos_max > pos_min) */
    float pos_max;                                 /* Soft position limit max (rad) */
    CAN_Init_Config_s can_init_config;             // �ײ� CAN ����
	
		// ======== ������������ PID �����뷴����Դ ========
    PID_Init_Config_s angle_pid_config; // �ǶȻ�����
    PID_Init_Config_s speed_pid_config; // �ٶȻ�����
    float *angle_feedback_ptr;          // ָ���ⲿ�Ƕ����ݵ�ָ�� (�� IMU Pitch)
    float *speed_feedback_ptr;          // ָ���ⲿ���ٶ����ݵ�ָ�� (�� IMU Gyro)
    float speed_feedback_lpf_alpha;     // �ٶȷ�����һ�׵�ͨ, 0 ����
    // ==================================================
    float output_dir;                   /* Output polarity (+1.0f or -1.0f, 0 defaults to +1.0f) */
    float native_kd;                    /* DM MIT native velocity damping Kd (0 defaults to 0.3f) */
    float max_torque_limit;             /* MIT cascade torque clamp in Nm (0 defaults to 2.5f) */
	
} DM_Motor_Init_Config_s;


/**
 * @brief typedef structure that contains the control information for the DM Motor Device .
 */
typedef struct
{
  float Position;
	float Velocity;
	float KP;
	float KD;
	float Torque;
	float Angle;
  float VelocityFeedforward;
  float TorqueFeedforward;
}DM_Motor_Control_Info_Typedef;


/**
 * @brief typedef structure that contains the information for the DJI Motor Device.
 */
typedef struct
{

	DM_Motor_Control_Mode_Type_e	Control_Mode;
  Motor_CANFrameInfo_typedef FDCANFrame;
	DM_Motor_Param_Range_Typedef Param_Range;
	float PosMin;
	float PosMax;
	DM_Motor_Data_Typedef Data;
	
	CANInstance *motor_can_instance;
	DM_Motor_Control_Info_Typedef Control_Info;
	
	// ======== ������������ʱ�� PID ʵ���뷴��ָ�� ========
	PIDInstance angle_PID;     // �ǶȻ�ʵ��
	PIDInstance speed_PID;     // �ٶȻ�ʵ��
	float *angle_feedback_ptr; // �󶨵ĽǶȷ���Դ
	float *speed_feedback_ptr; // �󶨵Ľ��ٶȷ���Դ
    float SpeedFeedbackLPFAlpha;
    float FilteredSpeedFeedback;
    float OutputDir;
    float NativeKd;
    float MaxTorqueLimit;
    uint8_t ClosedLoopEnable;
    uint8_t SpeedLoopOnly;
    float TargetSpeedDeg;

    /* Unified state-machine fields driven solely by CAN_Task -> DM_Motor_Control() */
    uint8_t EnableRequested;
    uint8_t ClearErrorPending;
    uint8_t AutoClearError;
    uint8_t LastSentCmd;
    uint32_t LastCmdMs;
    uint32_t CmdTxCount;
    uint32_t CmdTxFailCount;
    uint32_t CtrlTxCount;
    uint32_t CtrlTxFailCount;
	// =====================================================


}DM_Motor_Info_Typedef;


/* Externs ------------------------------------------------------------------*/

extern void DM_Motor_MIT_Calc(DM_Motor_Info_Typedef *motor, float target_angle);
extern void DM_Motor_Set_Target_Angle(DM_Motor_Info_Typedef *motor, float target_angle);
extern void DM_Motor_Set_Target_Feedforward(DM_Motor_Info_Typedef *motor, float target_velocity_deg, float target_torque);

extern DM_Motor_Info_Typedef* DM_Motor_Init(DM_Motor_Init_Config_s *config);

extern uint8_t DM_Motor_Command(DM_Motor_Info_Typedef *DM_Motor, DM_Motor_CMD_Type_e CMD);

extern uint8_t DM_Motor_CAN_TxMessage(DM_Motor_Info_Typedef *DM_Motor,float Postion, float Velocity, float KP, float KD, float Torque);

extern void DM_Motor_Set_Enable(DM_Motor_Info_Typedef *motor, uint8_t enable);
extern void DM_Motor_Set_ClosedLoop_Enable(DM_Motor_Info_Typedef *motor, uint8_t enable);
extern void DM_Motor_Set_Speed_Only_Target(DM_Motor_Info_Typedef *motor, uint8_t speed_only, float target_speed_deg);
extern void DM_Motor_Reset_PID(DM_Motor_Info_Typedef *motor);
extern void DM_Motor_Request_Clear_Error(DM_Motor_Info_Typedef *motor);
extern void DM_Motor_Set_MIT_Target(DM_Motor_Info_Typedef *motor, float pos, float vel, float kp, float kd, float torq);
extern void DM_Motor_Set_PosVel_Target(DM_Motor_Info_Typedef *motor, float pos, float vel_limit);
extern void DM_Motor_Set_Velocity_Target(DM_Motor_Info_Typedef *motor, float velocity_rad_s);

extern void DM_Motor_Control(void);
extern void DM_Motor_Enable_All(void);
extern void DM_Motor_Disable_All(void);


#endif
