/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : INS_Task.c
  * @brief          : INS task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "INS_Task.h"
#include "CH010.h"
#include "bmi088.h"
#include "lpf.h"
#include "pid.h"
#include "math_utils.h"
#include <math.h>
#include <string.h>
#include "tim.h"
#include "Quaternion.h"
#include "bsp_pwm.h"
#include "bsp_uart.h"

/* 内部解算/累计状态由 INS 私有维护，对外仅提供 attitude_t 输出接口。 */
typedef struct
{
	float Pitch_Angle;
	float Yaw_Angle;
	float Yaw_TolAngle;
	float Roll_Angle;

	float Pitch_Gyro;
	float Yaw_Gyro;
	float Roll_Gyro;

	float Angle[3];
	float Gyro[3];
	float Accel[3];

	float Last_Yaw_Angle;
	int16_t YawRoundCount;
} INS_Info_Typedef;

static INS_Info_Typedef INS_Info;
attitude_t INS_Output = {
	.q = {1.0f, 0.0f, 0.0f, 0.0f},
};

#if INS_USE_CH010
#define INS_GRAVITY_MPS2 9.80665f

/*
 * CH010 传感器系 S -> 机器人统一 FLU 右手系 B 的常值安装旋转矩阵 R_B_from_S (SO(3), det = +1):
 *   +X_B (前) = +X_S
 *   +Y_B (左) = -Y_S
 *   +Z_B (上) = -Z_S
 * 等价于绕 X 轴旋转 180°，对应单位四元数 q_B_from_S = [0, 1, 0, 0]。
 *
 * 将世界系绕 +Z_W 旋转 180° (q_world_align = [0, 0, 0, 1])，使开机水平朝前时
 * q ≈ [1, 0, 0, 0]、Yaw ≈ 0°（避免落于 ±180° 边界），不改变重力方向及本体三轴角速度/加速度。
 */
static const float INS_CH010_R_B_FROM_S[3][3] = {
	{ 1.0f,  0.0f,  0.0f},
	{ 0.0f, -1.0f,  0.0f},
	{ 0.0f,  0.0f, -1.0f},
};
static const float INS_CH010_Q_B_FROM_S[4] = {0.0f, 1.0f, 0.0f, 0.0f};
static const float INS_CH010_Q_WORLD_ALIGN[4] = {0.0f, 0.0f, 0.0f, 1.0f};

static bool ins_ch010_initialized = false;
static uint32_t ins_ch010_last_frame_count = 0U;

static void INS_QuatMultiply(const float a[4], const float b[4], float out[4])
{
	out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
	out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
	out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
	out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

static bool INS_QuatNormalize(float q[4])
{
	float norm_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
	if (!(norm_sq > 1e-8f))
	{
		return false;
	}
	float inv_norm = 1.0f / sqrtf(norm_sq);
	q[0] *= inv_norm;
	q[1] *= inv_norm;
	q[2] *= inv_norm;
	q[3] *= inv_norm;
	return true;
}

static void INS_Mat3Vec3(const float R[3][3], const float v_in[3], float v_out[3])
{
	for (uint8_t i = 0U; i < 3U; ++i)
	{
		v_out[i] = R[i][0] * v_in[0] + R[i][1] * v_in[1] + R[i][2] * v_in[2];
	}
}

static void INS_UpdateFromCH010(void)
{
	CH010_Sample_t sample;
	if (!CH010_ReadSample(&sample) || !sample.has_quat)
	{
		return;
	}
	if (sample.frame_count == ins_ch010_last_frame_count)
	{
		return;
	}
	ins_ch010_last_frame_count = sample.frame_count;

	float q_ws[4] = {sample.quat[0], sample.quat[1], sample.quat[2], sample.quat[3]};
	if (!INS_QuatNormalize(q_ws))
	{
		return;
	}

	/* q_wb = q_world_align ⊗ q_ws ⊗ conj(q_b_from_s) */
	float q_bs_conj[4] = {
		INS_CH010_Q_B_FROM_S[0],
		-INS_CH010_Q_B_FROM_S[1],
		-INS_CH010_Q_B_FROM_S[2],
		-INS_CH010_Q_B_FROM_S[3],
	};
	float q_tmp[4];
	float q_wb[4];
	INS_QuatMultiply(q_ws, q_bs_conj, q_tmp);
	INS_QuatMultiply(INS_CH010_Q_WORLD_ALIGN, q_tmp, q_wb);
	if (!INS_QuatNormalize(q_wb))
	{
		return;
	}

	/* 保证四元数半球连续性，避免上位机收到 ±q 跳变 */
	if (!ins_ch010_initialized)
	{
		if (q_wb[0] < 0.0f)
		{
			q_wb[0] = -q_wb[0];
			q_wb[1] = -q_wb[1];
			q_wb[2] = -q_wb[2];
			q_wb[3] = -q_wb[3];
		}
	}
	else
	{
		float dot = q_wb[0] * INS_Output.q[0] + q_wb[1] * INS_Output.q[1] +
		            q_wb[2] * INS_Output.q[2] + q_wb[3] * INS_Output.q[3];
		if (dot < 0.0f)
		{
			q_wb[0] = -q_wb[0];
			q_wb[1] = -q_wb[1];
			q_wb[2] = -q_wb[2];
			q_wb[3] = -q_wb[3];
		}
	}

	/* 标准右手系 FLU 内旋 Z-Y-X 欧拉角: Yaw(+Z左转正), Pitch(+Y低头正/抬头负), Roll(+X右倾正) */
	float w = q_wb[0];
	float x = q_wb[1];
	float y = q_wb[2];
	float z = q_wb[3];

	float yaw_rad = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
	float sin_pitch = 2.0f * (w * y - x * z);
	if (sin_pitch > 1.0f)
	{
		sin_pitch = 1.0f;
	}
	else if (sin_pitch < -1.0f)
	{
		sin_pitch = -1.0f;
	}
	float pitch_rad = asinf(sin_pitch);
	float roll_rad = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));

	float yaw_deg = yaw_rad * RadiansToDegrees;
	float pitch_deg = pitch_rad * RadiansToDegrees;
	float roll_deg = roll_rad * RadiansToDegrees;

	if (!ins_ch010_initialized)
	{
		INS_Info.YawRoundCount = 0;
		INS_Info.Last_Yaw_Angle = yaw_deg;
		ins_ch010_initialized = true;
	}
	else
	{
		if (yaw_deg - INS_Info.Last_Yaw_Angle < -180.0f)
		{
			INS_Info.YawRoundCount++;
		}
		else if (yaw_deg - INS_Info.Last_Yaw_Angle > 180.0f)
		{
			INS_Info.YawRoundCount--;
		}
		INS_Info.Last_Yaw_Angle = yaw_deg;
	}

	float gyro_b[3];
	float accel_b_g[3];
	INS_Mat3Vec3(INS_CH010_R_B_FROM_S, sample.gyro_xyz, gyro_b);
	INS_Mat3Vec3(INS_CH010_R_B_FROM_S, sample.accel_xyz, accel_b_g);

	INS_Info.Yaw_Angle = yaw_deg;
	INS_Info.Pitch_Angle = pitch_deg;
	INS_Info.Roll_Angle = roll_deg;
	INS_Info.Yaw_TolAngle = yaw_deg + (float)INS_Info.YawRoundCount * 360.0f;

	INS_Output.q[0] = q_wb[0];
	INS_Output.q[1] = q_wb[1];
	INS_Output.q[2] = q_wb[2];
	INS_Output.q[3] = q_wb[3];

	INS_Output.Yaw = yaw_deg;
	INS_Output.Pitch = pitch_deg;
	INS_Output.Roll = roll_deg;
	INS_Output.YawTotalAngle = INS_Info.Yaw_TolAngle;

	INS_Output.YawRad = yaw_rad;
	INS_Output.PitchRad = pitch_rad;
	INS_Output.RollRad = roll_rad;
	INS_Output.YawTotalAngleRad = yaw_rad + (float)INS_Info.YawRoundCount * 2.0f * PI;

	INS_Output.Gyro[IMU_GYRO_INDEX_ROLL] = gyro_b[0];
	INS_Output.Gyro[IMU_GYRO_INDEX_PITCH] = gyro_b[1];
	INS_Output.Gyro[IMU_GYRO_INDEX_YAW] = gyro_b[2];

	INS_Output.Accel[0] = accel_b_g[0] * INS_GRAVITY_MPS2;
	INS_Output.Accel[1] = accel_b_g[1] * INS_GRAVITY_MPS2;
	INS_Output.Accel[2] = accel_b_g[2] * INS_GRAVITY_MPS2;
}
#else
/**
  * @brief the array that contains the data of LPF2p coefficients.
  */
static float INS_LPF2p_Alpha[3]={1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f};

/**
  * @brief the structure that contains the Information of accel LPF2p.
  */
static LowPassFilter2p_Info_TypeDef INS_AccelPF2p[3];

/**
  * @brief the Initialize data of state transition matrix.
  */
static float QuaternionEKF_A_Data[36]={1, 0, 0, 0, 0, 0,
                                       0, 1, 0, 0, 0, 0,
                                       0, 0, 1, 0, 0, 0,
                                       0, 0, 0, 1, 0, 0,
                                       0, 0, 0, 0, 1, 0,
                                       0, 0, 0, 0, 0, 1};

/**
  * @brief the Initialize data of posteriori covariance matrix.
  */																
static float QuaternionEKF_P_Data[36]= {100000, 0.1, 0.1, 0.1, 0.1, 0.1,
                                        0.1, 100000, 0.1, 0.1, 0.1, 0.1,
                                        0.1, 0.1, 100000, 0.1, 0.1, 0.1,
                                        0.1, 0.1, 0.1, 100000, 0.1, 0.1,
                                        0.1, 0.1, 0.1,   0.1,  100, 0.1,
                                        0.1, 0.1, 0.1,   0.1,  0.1, 100};

/**
  * @brief the Initialize data of Temperature Control PID.
  */																				
static float TemCtrl_PID_Param[PID_PARAMETER_NUM]={1200,20,0,0,0,0,2000};

/**
  * @brief the structure that contains the Information of Temperature Control PID.
  */
static PID_Info_TypeDef TempCtrl_PID;

/**
 * @brief Initializes the INS_Task.
 */
static void INS_Task_Init(void);

/**
  * @brief  Control the BMI088 temperature
  */
static void BMI088_Temp_Control(float temp);
#endif

/* USER CODE BEGIN Header_INS_Task */
/**
  * @brief  Function implementing the StartINSTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_INS_Task */
void INS_Task(void const * argument)
{
  /* USER CODE BEGIN INS_Task */
  TickType_t INS_Task_SysTick = 0;

#if INS_USE_CH010
	memset(&INS_Info, 0, sizeof(INS_Info));
	INS_Output.q[0] = 1.0f;
	INS_Output.q[1] = 0.0f;
	INS_Output.q[2] = 0.0f;
	INS_Output.q[3] = 0.0f;
	ins_ch010_initialized = false;
	ins_ch010_last_frame_count = 0U;
	Heat_Power_Control(0U);

	INS_Task_SysTick = osKernelSysTick();
	for(;;)
	{
		INS_UpdateFromCH010();
		osDelayUntil(&INS_Task_SysTick, 1);
	}
#else
	/* Initializes the INS_Task. */
	INS_Task_Init();
	
	 INS_Task_SysTick = osKernelSysTick();
  /* Infinite loop */
  for(;;)
  {

		
		/* Update the BMI088 measurement */
    BMI088_Info_Update(&BMI088_Info);

    /* Accel measurement LPF2p */
    INS_Info.Accel[0]   =   LowPassFilter2p_Update(&INS_AccelPF2p[0],BMI088_Info.Accel[0]);
    INS_Info.Accel[1]   =   LowPassFilter2p_Update(&INS_AccelPF2p[1],BMI088_Info.Accel[1]);
    INS_Info.Accel[2]   =   LowPassFilter2p_Update(&INS_AccelPF2p[2],BMI088_Info.Accel[2]);


  	INS_Output.Accel[0] = INS_Info.Accel[0];
  	INS_Output.Accel[1] = INS_Info.Accel[1];
  	INS_Output.Accel[2] = INS_Info.Accel[2];

    /* Update the INS gyro in radians */
  	INS_Info.Gyro[0]   =   BMI088_Info.Gyro[0];
    INS_Info.Gyro[1]   =   BMI088_Info.Gyro[1];
    INS_Info.Gyro[2]   =   BMI088_Info.Gyro[2];


		
		/* Update the QuaternionEKF */
    QuaternionEKF_Update(&Quaternion_Info,INS_Info.Gyro,INS_Info.Accel,0.001f);
		
		// --- 新增：将四元数从 EKF 结果拷贝到对外接口 ---
		INS_Output.q[0] = Quaternion_Info.quat[0];
		INS_Output.q[1] = Quaternion_Info.quat[2];
		INS_Output.q[2] = Quaternion_Info.quat[1];
		INS_Output.q[3] = Quaternion_Info.quat[3];

    memcpy(INS_Info.Angle,Quaternion_Info.EulerAngle,sizeof(INS_Info.Angle));

		/* Update the Euler angle in degrees. */
    INS_Info.Pitch_Angle = Quaternion_Info.EulerAngle[IMU_ANGLE_INDEX_PITCH]*57.295779513f;
    INS_Info.Yaw_Angle   = Quaternion_Info.EulerAngle[IMU_ANGLE_INDEX_YAW]   *57.295779513f;
    INS_Info.Roll_Angle  = Quaternion_Info.EulerAngle[IMU_ANGLE_INDEX_ROLL]*57.295779513f;

  	INS_Output.Pitch = INS_Info.Pitch_Angle;
  	INS_Output.Yaw   = INS_Info.Yaw_Angle;
  	INS_Output.Roll  = INS_Info.Roll_Angle;
		INS_Output.PitchRad = Quaternion_Info.EulerAngle[IMU_ANGLE_INDEX_PITCH];
		INS_Output.YawRad   = Quaternion_Info.EulerAngle[IMU_ANGLE_INDEX_YAW];
		INS_Output.RollRad  = Quaternion_Info.EulerAngle[IMU_ANGLE_INDEX_ROLL];

		/* Update the yaw total angle */
		if(INS_Info.Yaw_Angle - INS_Info.Last_Yaw_Angle < -180.f)
		{
			INS_Info.YawRoundCount++;
		}
		else if(INS_Info.Yaw_Angle - INS_Info.Last_Yaw_Angle > 180.f)
		{
			INS_Info.YawRoundCount--;
		}
		INS_Info.Last_Yaw_Angle = INS_Info.Yaw_Angle;
		
		INS_Info.Yaw_TolAngle = INS_Info.Yaw_Angle + INS_Info.YawRoundCount*360.f;

  		INS_Output.YawTotalAngle = INS_Info.Yaw_TolAngle;
		INS_Output.YawTotalAngleRad = INS_Output.YawRad + (float)INS_Info.YawRoundCount * 2.0f * PI;

    /* Update the INS gyro in degrees */
    INS_Info.Pitch_Gyro = INS_Info.Gyro[IMU_GYRO_INDEX_PITCH]*RadiansToDegrees;
    INS_Info.Yaw_Gyro   = INS_Info.Gyro[IMU_GYRO_INDEX_YAW]*RadiansToDegrees;
    INS_Info.Roll_Gyro  = INS_Info.Gyro[IMU_GYRO_INDEX_ROLL]*RadiansToDegrees;

		INS_Output.Gyro[IMU_GYRO_INDEX_PITCH] = INS_Info.Pitch_Gyro;
  	INS_Output.Gyro[IMU_GYRO_INDEX_YAW] = INS_Info.Yaw_Gyro;
  	INS_Output.Gyro[IMU_GYRO_INDEX_ROLL] = INS_Info.Roll_Gyro;

		if(INS_Task_SysTick%5 == 0)
		{
			BMI088_Temp_Control(BMI088_Info.Temperature);
		}

//		USART_Vofa_Justfloat_Transmit(INS_Info.Yaw_Angle,INS_Info.Pitch_Angle,INS_Info.Roll_Angle);
    osDelayUntil(&INS_Task_SysTick,1);
		
  }
#endif
  /* USER CODE END INS_Task */
}
//------------------------------------------------------------------------------
#if !INS_USE_CH010
/**
 * @brief Initializes the INS_Task.
 */
static void INS_Task_Init(void)
{
  /* Initializes the Second order lowpass filter  */
  LowPassFilter2p_Init(&INS_AccelPF2p[0],INS_LPF2p_Alpha);
  LowPassFilter2p_Init(&INS_AccelPF2p[1],INS_LPF2p_Alpha);
  LowPassFilter2p_Init(&INS_AccelPF2p[2],INS_LPF2p_Alpha);
	
  /* Initializes the Temperature Control PID  */
	PID_Init(&TempCtrl_PID,PID_POSITION,TemCtrl_PID_Param);
	
  /* Initializes the Quaternion EKF */
	QuaternionEKF_Init(&Quaternion_Info,10.f, 0.001f, 1000000.f,QuaternionEKF_A_Data,QuaternionEKF_P_Data);
}

static void BMI088_Temp_Control(float Temp)
{
	/* 无效温度不参与 PID，避免污染历史状态；加热器只接受非负有限 PWM。 */
	if (!isfinite(Temp))
	{
		Heat_Power_Control(0U);
		return;
	}

	float heat_output = PID_Calculate(&TempCtrl_PID,40.f,Temp);
	if (!isfinite(heat_output))
	{
		heat_output = 0.0f;
	}
	VAL_LIMIT(heat_output,0.0f,TempCtrl_PID.Param.LimitOutput);
	Heat_Power_Control((uint16_t)heat_output);
}
#endif

attitude_t *INS_GetOutput(void)
{
	return &INS_Output;
}

bool INS_IsFresh(uint32_t timeout_ms)
{
#if INS_USE_CH010
	return CH010_IsFresh(timeout_ms);
#else
	(void)timeout_ms;
	return true;
#endif
}
//------------------------------------------------------------------------------


