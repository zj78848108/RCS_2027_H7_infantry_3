/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Motor.c
  * @brief          : Motor interfaces functions
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "dm_motor.h"
#include "stm32h7xx_hal.h"
#include <math.h>
#include <stdlib.h> // 包含 malloc
#include <string.h> // 包含 memset


//定义最大支持的达妙电机数量
#define DM_MOTOR_CNT 10 

//达妙电机实例池与全局索引
static DM_Motor_Info_Typedef *dm_motor_instance[DM_MOTOR_CNT] = {NULL}; 
static uint8_t dm_idx = 0;

#define DM_BUS_CMD_SPACING_MS          5U   /* 同 CAN 总线管理帧(0xFB/0xFC/0xFD)最小错峰间隔 */
#define DM_DISABLE_FAST_RETRY_MS       10U  /* 刚切失能且电机仍为 State==1 时快速补发 0xFD */
#define DM_DISABLE_POLL_INTERVAL_MS    50U  /* 失能态 20Hz 轮询反馈 */
#define DM_ENABLE_RETRY_INTERVAL_MS    50U  /* 未使能态 20Hz 重试 0xFC 使能 */
#define DM_CLEAR_ERR_RETRY_INTERVAL_MS 100U /* 故障态 (State>=8) 每 100ms 发一次 0xFB 清错 */
#define DM_FEEDBACK_TIMEOUT_MS         150U /* 使能态超过 150ms 无回包视为掉电重启，重新发 0xFC */

static uint32_t dm_bus_last_cmd_ms[3] = {0U, 0U, 0U};
static uint8_t dm_bus_cmd_sent[3] = {0U, 0U, 0U};

static uint8_t DM_GetCanBusIndex(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == &hfdcan1) return 0U;
    if (hfdcan == &hfdcan2) return 1U;
    return 2U;
}

static bool DM_CanBusCmdReady(FDCAN_HandleTypeDef *hfdcan, uint32_t now_ms)
{
    uint8_t bus_idx = DM_GetCanBusIndex(hfdcan);
    if (dm_bus_cmd_sent[bus_idx] == 0U)
    {
        return true;
    }
    return (uint32_t)(now_ms - dm_bus_last_cmd_ms[bus_idx]) >= DM_BUS_CMD_SPACING_MS;
}

static void DM_MarkCanBusCmdSent(FDCAN_HandleTypeDef *hfdcan, uint32_t now_ms)
{
    uint8_t bus_idx = DM_GetCanBusIndex(hfdcan);
    dm_bus_last_cmd_ms[bus_idx] = now_ms;
    dm_bus_cmd_sent[bus_idx] = 1U;
}


static void DM_Motor_Decode(CANInstance *_instance);

/**
 * @brief 达妙电机初始化函数
 * @param config 初始化配置指针
 * @return 动态分配的 DM_Motor 实例指针
* 注意速度限制设为0时电机不被控制，软绵无力。
 */
DM_Motor_Info_Typedef* DM_Motor_Init(DM_Motor_Init_Config_s *config)
{
    // 1. 动态分配内存
    DM_Motor_Info_Typedef *instance = (DM_Motor_Info_Typedef *)malloc(sizeof(DM_Motor_Info_Typedef));
    memset(instance, 0, sizeof(DM_Motor_Info_Typedef));

    // 2. 加载基础配置参数
    instance->Control_Mode = config->control_mode;


    if (config->param_limits.P_MAX != 0.0f) 
    {
        instance->Param_Range = config->param_limits;
    } 
    else 
    {
        switch (config->motor_type) 
        {
						case DM4310:
                instance->Param_Range.P_MAX = 12.56637f;
                instance->Param_Range.V_MAX = 10.0f;
                instance->Param_Range.T_MAX = 10.0f;	
							break;
            case DM3507:
                instance->Param_Range.P_MAX = 12.566f;
                instance->Param_Range.V_MAX = 50.0f;
                instance->Param_Range.T_MAX = 5.0f;
                break;
            case DM8009: // 依据原作者的数据
                instance->Param_Range.P_MAX = 3.141593f;
                instance->Param_Range.V_MAX = 45.0f;
                instance->Param_Range.T_MAX = 54.0f;
                break;
            // 如果你还有 DM4310 或其他型号，可以在这里继续加 case
            default:
                // 默认给一个宽泛的值，防止解码报错
                instance->Param_Range.P_MAX = 12.5f;
                instance->Param_Range.V_MAX = 50.0f;
                instance->Param_Range.T_MAX = 10.0f;
                break;
        }
    }	
	
    instance->FDCANFrame.TxIdentifier = config->can_init_config.tx_id;
    instance->FDCANFrame.RxIdentifier = config->can_init_config.rx_id;
    instance->PosMin = config->pos_min;
    instance->PosMax = config->pos_max;

    // 3. 注册到 CAN 总线
    // 把当前电机的实例指针绑到 id 上，这样触发接收中断时，回调函数就能认出是哪个电机
    config->can_init_config.id = instance; 
    config->can_init_config.can_module_callback = DM_Motor_Decode; // 绑定解析回调
    
    instance->motor_can_instance = CANRegister(&config->can_init_config);
// 【修复新增】将外部传入的反馈指针绑定到电机实例上
    instance->angle_feedback_ptr = config->angle_feedback_ptr;
    instance->speed_feedback_ptr = config->speed_feedback_ptr;
    instance->SpeedFeedbackLPFAlpha = config->speed_feedback_lpf_alpha;
    instance->FilteredSpeedFeedback = 0.0f;
    instance->OutputDir = (config->output_dir < 0.0f) ? -1.0f : 1.0f;
    instance->NativeKd = (config->native_kd > 0.0f) ? config->native_kd : 0.3f;
    instance->MaxTorqueLimit = (config->max_torque_limit > 0.0f) ? config->max_torque_limit : 2.5f;
    instance->ClosedLoopEnable = 0U;
    instance->SpeedLoopOnly = 0U;
    instance->TargetSpeedDeg = 0.0f;
    
    // 【修复新增】调用 controller.c 的接口，初始化两个环的 PID 实例
    PIDInit(&instance->angle_PID, &config->angle_pid_config);
    PIDInit(&instance->speed_PID, &config->speed_pid_config);
    // ========================================================
    // 4. 标记初始化完成
    instance->Data.Initlized = true;
    instance->EnableRequested = 0U;
    instance->ClearErrorPending = 0U;
    instance->AutoClearError = 1U;
    instance->LastCmdMs = HAL_GetTick() - 1000U;

		
		if (dm_idx < DM_MOTOR_CNT) {
        dm_motor_instance[dm_idx++] = instance;
    } else {
        // 如果超过最大数量，可以加个错误打印或断言 (while(1))
    }

    return instance;
}



//------------------------------------------------------------------------------



float F_Loop_Constrain(float Input, float Min_Value, float Max_Value);

static float uint_to_float(int X_int, float X_min, float X_max, int Bits);

static int float_to_uint(float x, float x_min, float x_max, int bits);

static float DM_Clamp(float value, float min_val, float max_val)
{
    if (value < min_val)
    {
        return min_val;
    }
    if (value > max_val)
    {
        return max_val;
    }
    return value;
}

//------------------------------------------------------------------------------

/**
  * @brief  float loop constrain
  * @param  Input    the specified variables
  * @param  minValue minimum number of the specified variables
  * @param  maxValue maximum number of the specified variables
  * @retval variables
  */
float F_Loop_Constrain(float Input, float Min_Value, float Max_Value)
{
  if (Max_Value < Min_Value)
  {
    return Input;
  }

  float len = Max_Value - Min_Value;

  if (Input > Max_Value)
  {
      do{
          Input -= len;
      }while (Input > Max_Value);
  }
  else if (Input < Min_Value)
  {
      do{
          Input += len;
      }while (Input < Min_Value);
  }
  return Input;
}
//------------------------------------------------------------------------------


/**
 * @brief  Transmit enable disable save zero position Command to DM motor 
 * @param  *DM_Motor：pointer to the DM_Motor instance
 * @param  CMD：Transmit Command  
 */
uint8_t DM_Motor_Command(DM_Motor_Info_Typedef *DM_Motor, DM_Motor_CMD_Type_e CMD)
{
    if (DM_Motor == NULL || DM_Motor->motor_can_instance == NULL) return 0U; // 安全检查

    CANInstance *instance = DM_Motor->motor_can_instance;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // SPEED 模式的管理帧与速度给定使用同一模式地址。
    instance->txconf.Identifier = DM_Motor->FDCANFrame.TxIdentifier +
        ((DM_Motor->Control_Mode == VELOCITY) ? 0x200U : 0U);
    instance->txconf.DataLength = FDCAN_DLC_BYTES_8;

    // 达妙指令前7个字节固定为 0xFF
    memset(instance->tx_buff, 0xFF, 7); 

    switch(CMD){
        case Motor_Enable :
            instance->tx_buff[7] = 0xFC; 
            break;
        case Motor_Disable :
            instance->tx_buff[7] = 0xFD; 
            break;
        case Motor_Save_Zero_Position :
            instance->tx_buff[7] = 0xFE; 
            break;
        case Motor_Clear_Error :
            instance->tx_buff[7] = 0xFB;
            break;
        default:
            __set_PRIMASK(primask);
            return 0U;  
    }
    
    // 调用 BSP 层的发送接口
    uint8_t ok = CANTransmit(instance, 1);
    DM_Motor->LastSentCmd = instance->tx_buff[7];
    if (ok)
    {
        DM_Motor->CmdTxCount++;
    }
    else
    {
        DM_Motor->CmdTxFailCount++;
    }
    __set_PRIMASK(primask);
    return ok;
}

/**
 * @brief  CAN Transmit DM motor Information
 * @param  *DM_Motor  pointer to the DM_Motor
 * @param  Postion Velocity KP KD Torgue: Target
 */
uint8_t DM_Motor_CAN_TxMessage(DM_Motor_Info_Typedef *DM_Motor, float Postion, float Velocity, float KP, float KD, float Torque)
{
    if(DM_Motor == NULL || DM_Motor->motor_can_instance == NULL) return 0U; // 安全检查

    CANInstance *instance = DM_Motor->motor_can_instance;
    uint8_t *tx_buff = instance->tx_buff; // 拿到发送缓冲区的指针，方便下面赋值
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if(DM_Motor->Control_Mode == MIT){
        uint16_t Postion_Tmp, Velocity_Tmp, Torque_Tmp, KP_Tmp, KD_Tmp;

        if (DM_Motor->PosMax > DM_Motor->PosMin)
        {
            Postion = DM_Clamp(Postion, DM_Motor->PosMin, DM_Motor->PosMax);
        }
        Postion  = DM_Clamp(Postion,  -DM_Motor->Param_Range.P_MAX, DM_Motor->Param_Range.P_MAX);
        Velocity = DM_Clamp(Velocity, -DM_Motor->Param_Range.V_MAX, DM_Motor->Param_Range.V_MAX);
        Torque   = DM_Clamp(Torque,   -DM_Motor->Param_Range.T_MAX, DM_Motor->Param_Range.T_MAX);
        KP       = DM_Clamp(KP, 0.0f, 500.0f);
        KD       = DM_Clamp(KD, 0.0f, 5.0f);
         
        Postion_Tmp  = float_to_uint(Postion, -DM_Motor->Param_Range.P_MAX, DM_Motor->Param_Range.P_MAX, 16);
        Velocity_Tmp = float_to_uint(Velocity, -DM_Motor->Param_Range.V_MAX, DM_Motor->Param_Range.V_MAX, 12);
        Torque_Tmp   = float_to_uint(Torque, -DM_Motor->Param_Range.T_MAX, DM_Motor->Param_Range.T_MAX, 12);
        KP_Tmp = float_to_uint(KP, 0.0f, 500.0f, 12);
        KD_Tmp = float_to_uint(KD, 0.0f, 5.0f, 12);
         
        instance->txconf.Identifier = DM_Motor->FDCANFrame.TxIdentifier; // 确保使用基础 ID
        instance->txconf.DataLength = FDCAN_DLC_BYTES_8;
         
        tx_buff[0] = (uint8_t)(Postion_Tmp >> 8);
        tx_buff[1] = (uint8_t)(Postion_Tmp);
        tx_buff[2] = (uint8_t)(Velocity_Tmp >> 4);
        tx_buff[3] = (uint8_t)((Velocity_Tmp & 0x0F) << 4) | (uint8_t)(KP_Tmp >> 8);
        tx_buff[4] = (uint8_t)(KP_Tmp);
        tx_buff[5] = (uint8_t)(KD_Tmp >> 4);
        tx_buff[6] = (uint8_t)((KD_Tmp & 0x0F) << 4) | (uint8_t)(Torque_Tmp >> 8);
        tx_buff[7] = (uint8_t)(Torque_Tmp);

    } else if(DM_Motor->Control_Mode == POSITION_VELOCITY) {
        uint8_t *Postion_Tmp  = (uint8_t*) & Postion;
        uint8_t *Velocity_Tmp = (uint8_t*) & Velocity;
        
        // 利用现成的 txconf 动态修改发送 ID
        instance->txconf.Identifier = DM_Motor->FDCANFrame.TxIdentifier + 0x100;
        instance->txconf.DataLength = FDCAN_DLC_BYTES_8;
        
        tx_buff[0] = *(Postion_Tmp);
        tx_buff[1] = *(Postion_Tmp + 1);
        tx_buff[2] = *(Postion_Tmp + 2);
        tx_buff[3] = *(Postion_Tmp + 3);
        tx_buff[4] = *(Velocity_Tmp);
        tx_buff[5] = *(Velocity_Tmp + 1);
        tx_buff[6] = *(Velocity_Tmp + 2);
        tx_buff[7] = *(Velocity_Tmp + 3);

    } else if(DM_Motor->Control_Mode == VELOCITY) {
        uint8_t *Velocity_Tmp = (uint8_t*) & Velocity;
        
        // 利用现成的 txconf 动态修改发送 ID
        instance->txconf.Identifier = DM_Motor->FDCANFrame.TxIdentifier + 0x200;
        instance->txconf.DataLength = FDCAN_DLC_BYTES_4;
        
        tx_buff[0] = *(Velocity_Tmp);
        tx_buff[1] = *(Velocity_Tmp + 1);
        tx_buff[2] = *(Velocity_Tmp + 2);
        tx_buff[3] = *(Velocity_Tmp + 3);
    }
     
    // 打包完毕，调用你的 BSP 接口将数据推入硬件 FIFO
    uint8_t ok = CANTransmit(instance, 1);
    if (ok)
    {
        DM_Motor->CtrlTxCount++;
    }
    else
    {
        DM_Motor->CtrlTxFailCount++;
    }
    __set_PRIMASK(primask);
    return ok;
}

///**
// * @brief  达妙电机 MIT 模式串级 PID 闭环计算
// * @note   调用前请确保已正确绑定外部反馈指针(如 IMU)
// * @param  motor        电机实例指针
// * @param  target_angle 目标绝对角度 (单位需与 feedback 保持一致)
// */
//void DM_Motor_MIT_Calc(DM_Motor_Info_Typedef *motor, float target_angle)
//{
//    // 安全检查：指针必须非空，且当前必须是 MIT 模式
//    if (motor == NULL || motor->Control_Mode != MIT) return;
//    if (motor->angle_feedback_ptr == NULL || motor->speed_feedback_ptr == NULL) return;

//    float alpha = 0.03f; 
//    filtered_gyro = alpha * (*motor->speed_feedback_ptr) + (1.0f - alpha) * filtered_gyro;

//		float target_speed = PIDCalculate(&motor->angle_PID, *(motor->angle_feedback_ptr), target_angle);
//    float target_torque = PIDCalculate(&motor->speed_PID, filtered_gyro, target_speed);

//	  target_torque = -target_torque;
//    

//    float final_torque = target_torque;// + gravity_torque;
//    
//    // 为了安全，最后做一道总限幅
//    if(final_torque > 2.0f) final_torque = 2.0f;
//    if(final_torque < -2.0f) final_torque = -2.0f;
//	
//    // 3. 将计算出的纯力矩赋值给底层发送缓存
//    DM_Motor_Set_MIT_Target(motor, 0.0f, 0.0f, 0.0f, 0.0f, final_torque);
//}



/**
 * @brief 达妙电机 MIT 模式串级闭环 (原 DM3507 方案：MCU 角度+速度双环力矩 + 达妙原生阻尼)
 */
void DM_Motor_MIT_Calc(DM_Motor_Info_Typedef *motor, float target_angle)
{
    if (motor == NULL || motor->Control_Mode != MIT) return;
    if (motor->angle_feedback_ptr == NULL || motor->speed_feedback_ptr == NULL) return;

    float speed_feedback = *motor->speed_feedback_ptr;

    if (motor->SpeedFeedbackLPFAlpha > 0.0f && motor->SpeedFeedbackLPFAlpha < 1.0f)
    {
        motor->FilteredSpeedFeedback =
            motor->SpeedFeedbackLPFAlpha * speed_feedback +
            (1.0f - motor->SpeedFeedbackLPFAlpha) * motor->FilteredSpeedFeedback;
        speed_feedback = motor->FilteredSpeedFeedback;
    }

    // ====================================================
    // 1. MCU 角度环（或纯速度调试模式直接给定目标角速度 deg/s）
    // ====================================================
    float target_speed_deg;
    if (motor->SpeedLoopOnly != 0U)
    {
        target_speed_deg = motor->TargetSpeedDeg;
    }
    else
    {
        target_speed_deg = PIDCalculate(&motor->angle_PID, *(motor->angle_feedback_ptr), target_angle);
    }
    target_speed_deg += motor->Control_Info.VelocityFeedforward;
    if (motor->Param_Range.V_MAX > 0.0f)
    {
        float max_vel_deg = motor->Param_Range.V_MAX * 57.2957795f;
        target_speed_deg = DM_Clamp(target_speed_deg, -max_vel_deg, max_vel_deg);
    }

    float dir = (motor->OutputDir < 0.0f) ? -1.0f : 1.0f;
    float final_target_speed_rad = dir * (target_speed_deg * 0.0174532925f);

    // ====================================================
    // 2. 编码器机械软限位软墙：在速度环之前连续限速，避免 speed_PID 顶着软限位积分饱和
    // ====================================================
    uint8_t hit_pos_min = 0U;
    uint8_t hit_pos_max = 0U;
    if (motor->PosMax > motor->PosMin)
    {
        const float soft_wall_kp = 15.0f; /* 临近边界柔顺减速斜率 (rad/s per rad)，低于外环 Kp 保证过阻尼无反弹 */
        const float soft_wall_return_max = 1.0f;

        float min_allowed_vel = -soft_wall_kp * (motor->Data.Position - motor->PosMin);
        if (min_allowed_vel > soft_wall_return_max) min_allowed_vel = soft_wall_return_max;
        if (final_target_speed_rad < min_allowed_vel)
        {
            final_target_speed_rad = min_allowed_vel;
            target_speed_deg = dir * (final_target_speed_rad * 57.2957795f);
            if ((dir * motor->angle_PID.Iout) < 0.0f) motor->angle_PID.Iout = 0.0f;
            hit_pos_min = 1U;
        }

        float max_allowed_vel = soft_wall_kp * (motor->PosMax - motor->Data.Position);
        if (max_allowed_vel < -soft_wall_return_max) max_allowed_vel = -soft_wall_return_max;
        if (final_target_speed_rad > max_allowed_vel)
        {
            final_target_speed_rad = max_allowed_vel;
            target_speed_deg = dir * (final_target_speed_rad * 57.2957795f);
            if ((dir * motor->angle_PID.Iout) > 0.0f) motor->angle_PID.Iout = 0.0f;
            hit_pos_max = 1U;
        }
    }

    // ====================================================
    // 3. MCU 速度环：算出期望力矩 (Nm) - 变速积分自动克服重力/摩擦
    // ====================================================
    float pid_torque = PIDCalculate(&motor->speed_PID, speed_feedback, target_speed_deg);

    if (motor->PosMax > motor->PosMin)
    {
        if ((motor->Data.Position <= motor->PosMin) || (hit_pos_min != 0U && motor->Data.Position <= (motor->PosMin + 0.01f)))
        {
            if ((dir * pid_torque) < 0.0f) pid_torque = 0.0f;
            if ((dir * motor->speed_PID.Iout) < 0.0f) motor->speed_PID.Iout = 0.0f;
        }
        else if ((motor->Data.Position >= motor->PosMax) || (hit_pos_max != 0U && motor->Data.Position >= (motor->PosMax - 0.01f)))
        {
            if ((dir * pid_torque) > 0.0f) pid_torque = 0.0f;
            if ((dir * motor->speed_PID.Iout) > 0.0f) motor->speed_PID.Iout = 0.0f;
        }
    }

    float torque_limit = (motor->MaxTorqueLimit > 0.0f) ? motor->MaxTorqueLimit : 2.5f;
    if (torque_limit > motor->Param_Range.T_MAX)
    {
        torque_limit = motor->Param_Range.T_MAX;
    }

    float target_torque = pid_torque + motor->Control_Info.TorqueFeedforward;
    float final_torque = DM_Clamp(dir * target_torque, -torque_limit, torque_limit);
    float native_kd = DM_Clamp(motor->NativeKd, 0.0f, 5.0f);

    // ====================================================
    // 5. 终极指令下发：MCU 双环力矩 + 达妙原生 20kHz 阻尼
    // ====================================================
    DM_Motor_Set_MIT_Target(motor,
                            0.0f,                   // P_des: 0
                            final_target_speed_rad, // V_des: 期望速度 (rad/s)
                            0.0f,                   // Kp: 0
                            native_kd,              // Kd: 达妙原生阻尼
                            final_torque);          // T_ff: MCU 串级 PID 力矩
}




void DM_Motor_Set_Target_Angle(DM_Motor_Info_Typedef *motor, float target_angle)
{
    if (motor != NULL) {
        motor->Control_Info.Angle = target_angle; 
    }
}

void DM_Motor_Set_Target_Feedforward(DM_Motor_Info_Typedef *motor, float target_velocity_deg, float target_torque)
{
    if (motor == NULL) return;
    motor->Control_Info.VelocityFeedforward = target_velocity_deg;
    motor->Control_Info.TorqueFeedforward = target_torque;
}

static void DM_ResetPIDInstance(PIDInstance *pid, float cur_measure)
{
    pid->Measure = cur_measure;
    pid->Last_Measure = cur_measure;
    pid->Err = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_ITerm = 0.0f;
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Output = 0.0f;
    pid->Last_Output = 0.0f;
    pid->Last_Dout = 0.0f;
    (void)DWT_GetDeltaT(&pid->DWT_CNT);
}

void DM_Motor_Reset_PID(DM_Motor_Info_Typedef *motor)
{
    if (motor == NULL) return;
    float ang_fb = (motor->angle_feedback_ptr != NULL) ? *(motor->angle_feedback_ptr) : 0.0f;
    float spd_fb = (motor->speed_feedback_ptr != NULL) ? *(motor->speed_feedback_ptr) : 0.0f;
    motor->FilteredSpeedFeedback = spd_fb;
    DM_ResetPIDInstance(&motor->angle_PID, ang_fb);
    DM_ResetPIDInstance(&motor->speed_PID, spd_fb);
}

void DM_Motor_Set_ClosedLoop_Enable(DM_Motor_Info_Typedef *motor, uint8_t enable)
{
    if (motor == NULL) return;
    uint8_t req = (enable != 0U) ? 1U : 0U;
    if (req == 0U)
    {
        if (motor->ClosedLoopEnable != 0U)
        {
            motor->ClosedLoopEnable = 0U;
            DM_Motor_Reset_PID(motor);
        }
    }
    else
    {
        if (motor->ClosedLoopEnable == 0U)
        {
            DM_Motor_Reset_PID(motor);
            motor->ClosedLoopEnable = 1U;
        }
    }
}

void DM_Motor_Set_Speed_Only_Target(DM_Motor_Info_Typedef *motor, uint8_t speed_only, float target_speed_deg)
{
    if (motor == NULL) return;
    uint8_t mode = (speed_only != 0U) ? 1U : 0U;
    if (motor->SpeedLoopOnly != mode)
    {
        motor->SpeedLoopOnly = mode;
        DM_Motor_Reset_PID(motor);
    }
    motor->TargetSpeedDeg = target_speed_deg;
}

void DM_Motor_Set_Enable(DM_Motor_Info_Typedef *motor, uint8_t enable)
{
    if (motor == NULL) return;
    uint8_t req = (enable != 0U) ? 1U : 0U;
    if (motor->EnableRequested != req)
    {
        motor->EnableRequested = req;
        /* 状态边沿切换时清退节流窗口，让 CAN_Task 在下一个周期立即执行 */
        motor->LastCmdMs = HAL_GetTick() - 1000U;
    }
}

void DM_Motor_Request_Clear_Error(DM_Motor_Info_Typedef *motor)
{
    if (motor == NULL) return;
    motor->ClearErrorPending = 1U;
}

void DM_Motor_Set_MIT_Target(DM_Motor_Info_Typedef *motor, float pos, float vel, float kp, float kd, float torq)
{
    if (motor == NULL) return;
    if (motor->PosMax > motor->PosMin)
    {
        pos = DM_Clamp(pos, motor->PosMin, motor->PosMax);
    }
    motor->Control_Info.Position = DM_Clamp(pos, -motor->Param_Range.P_MAX, motor->Param_Range.P_MAX);
    motor->Control_Info.Velocity = DM_Clamp(vel, -motor->Param_Range.V_MAX, motor->Param_Range.V_MAX);
    motor->Control_Info.KP = DM_Clamp(kp, 0.0f, 500.0f);
    motor->Control_Info.KD = DM_Clamp(kd, 0.0f, 5.0f);
    motor->Control_Info.Torque = DM_Clamp(torq, -motor->Param_Range.T_MAX, motor->Param_Range.T_MAX);
}

void DM_Motor_Set_PosVel_Target(DM_Motor_Info_Typedef *motor, float pos, float vel_limit)
{
    if (motor == NULL) return;
    motor->Control_Info.Position = pos;
    motor->Control_Info.Velocity = vel_limit; // 在该模式下，这是最大速度限制
}

void DM_Motor_Set_Velocity_Target(DM_Motor_Info_Typedef *motor, float velocity_rad_s)
{
    if (motor == NULL || motor->Control_Mode != VELOCITY)
    {
        return;
    }
    motor->Control_Info.Velocity = isfinite(velocity_rad_s)
        ? DM_Clamp(velocity_rad_s, -motor->Param_Range.V_MAX, motor->Param_Range.V_MAX)
        : 0.0f;
}


/**
 * @brief 遍历所有达妙电机，在 CAN_Task 中统一调度失能/清错/使能/MIT控制帧（单任务独占 CAN TX）
 * @note  同总线多电机管理帧 (0xFB/0xFC/0xFD) 自动错峰至少 5ms，避免 CAN2 上大小 Pitch 同时发包竞争
 */
void DM_Motor_Control(void)
{
    DM_Motor_Info_Typedef *motor;
    uint32_t now_ms = HAL_GetTick();

    for (size_t i = 0; i < dm_idx; ++i)
    {
        motor = dm_motor_instance[i];
        if (motor == NULL || motor->Data.Initlized != true || motor->motor_can_instance == NULL)
        {
            continue;
        }

        FDCAN_HandleTypeDef *bus = motor->motor_can_instance->can_handle;
        bool feedback_fresh = (motor->Data.rx_count > 0U) &&
                              ((uint32_t)(now_ms - motor->Data.last_rx_ms) <= DM_FEEDBACK_TIMEOUT_MS);

        /* 1. 手动清错请求优先处理 */
        if (motor->ClearErrorPending != 0U)
        {
            if (DM_CanBusCmdReady(bus, now_ms))
            {
                motor->ClearErrorPending = 0U;
                motor->LastCmdMs = now_ms;
                DM_MarkCanBusCmdSent(bus, now_ms);
                DM_Motor_Command(motor, Motor_Clear_Error);
            }
            continue;
        }

        /* 2. 请求失能态：若仍处于 State==1 快速补发 0xFD，否则 50ms 轮询反馈保持断力 */
        if (motor->EnableRequested == 0U)
        {
            uint32_t interval_ms = (feedback_fresh && (motor->Data.State == 1U))
                                       ? DM_DISABLE_FAST_RETRY_MS
                                       : DM_DISABLE_POLL_INTERVAL_MS;
            if (((uint32_t)(now_ms - motor->LastCmdMs) >= interval_ms) && DM_CanBusCmdReady(bus, now_ms))
            {
                motor->LastCmdMs = now_ms;
                DM_MarkCanBusCmdSent(bus, now_ms);
                DM_Motor_Command(motor, Motor_Disable);
            }
            continue;
        }

        /* 3. 请求使能态但反馈报故障码 (State >= 0x08)：先发 0xFB 清错，不可直接发 0xFC/MIT */
        if (feedback_fresh && (motor->Data.State >= 0x08U))
        {
            if ((motor->AutoClearError != 0U) &&
                ((uint32_t)(now_ms - motor->LastCmdMs) >= DM_CLEAR_ERR_RETRY_INTERVAL_MS) &&
                DM_CanBusCmdReady(bus, now_ms))
            {
                motor->LastCmdMs = now_ms;
                DM_MarkCanBusCmdSent(bus, now_ms);
                DM_Motor_Command(motor, Motor_Clear_Error);
            }
            continue;
        }

        /* 4. 请求使能态但尚未收到有效 State==1（含掉电重启超时恢复）：按 50ms 错峰发 0xFC */
        if (!feedback_fresh || (motor->Data.State != 1U))
        {
            if (((uint32_t)(now_ms - motor->LastCmdMs) >= DM_ENABLE_RETRY_INTERVAL_MS) &&
                DM_CanBusCmdReady(bus, now_ms))
            {
                motor->LastCmdMs = now_ms;
                DM_MarkCanBusCmdSent(bus, now_ms);
                DM_Motor_Command(motor, Motor_Enable);
            }
            continue;
        }

        /* 5. 已确认使能 (State == 1 且反馈新鲜)：按需执行 DM3507 串级 MIT 闭环并下发控制帧 */
        if (motor->ClosedLoopEnable != 0U &&
            motor->Control_Mode == MIT &&
            motor->angle_feedback_ptr != NULL &&
            motor->speed_feedback_ptr != NULL)
        {
            DM_Motor_MIT_Calc(motor, motor->Control_Info.Angle);
        }

        DM_Motor_CAN_TxMessage(motor,
                               motor->Control_Info.Position,
                               motor->Control_Info.Velocity,
                               motor->Control_Info.KP,
                               motor->Control_Info.KD,
                               motor->Control_Info.Torque);
    }
}

/**
 * @brief  一键请求使能所有已注册的达妙电机（由 CAN_Task 统一错峰发包）
 */
void DM_Motor_Enable_All(void)
{
    for (size_t i = 0; i < dm_idx; ++i)
    {
        DM_Motor_Set_Enable(dm_motor_instance[i], 1U);
    }
}

/**
 * @brief  一键请求失能所有已注册的达妙电机（由 CAN_Task 统一发包）
 */
void DM_Motor_Disable_All(void)
{
    for (size_t i = 0; i < dm_idx; ++i)
    {
        DM_Motor_Set_Enable(dm_motor_instance[i], 0U);
    }
}


//------------------------------------------------------------------------------

/**
 * @brief  达妙电机CAN接收回调函数 (替代原来的 DM_Motor_Info_Update)
 * @note   挂载在 CANInstance 上，收到对应 ID 的报文时会自动被 BSP 层调用
 */
static void DM_Motor_Decode(CANInstance *_instance)
{
    // 1. 从 instance 提取我们在 Init 时强行绑定的 DM_Motor 实例指针
    DM_Motor_Info_Typedef *DM_Motor = (DM_Motor_Info_Typedef *)_instance->id;
    uint8_t *Rx_Buf = _instance->rx_buff;

    // 2. 原来的 if(*Identifier != DM_Motor->FDCANFrame.RxIdentifier) return; 被删除了！
    // 因为你的 bsp_can 已经完美保证了进到这里的绝对是属于这个电机的报文。

    // 校验反馈帧 Data[0] 低 4 位是否为本电机的 CAN ID 低 4 位，防止同总线或错 ID 误解析
    uint8_t feedback_id = Rx_Buf[0] & 0x0FU;
    if (feedback_id != (uint8_t)(DM_Motor->FDCANFrame.TxIdentifier & 0x0FU))
    {
        DM_Motor->Data.id_mismatch_count++;
        return;
    }

    DM_Motor->Data.Motor_ID = feedback_id;
    DM_Motor->Data.State = (Rx_Buf[0] >> 4) & 0x0FU;
    if (DM_Motor->Data.State >= 0x08U)
    {
        DM_Motor->Data.LastErrorState = DM_Motor->Data.State;
    }
    DM_Motor->Data.P_int = ((uint16_t)(Rx_Buf[1]) << 8) | ((uint16_t)(Rx_Buf[2]));
    DM_Motor->Data.V_int = ((uint16_t)(Rx_Buf[3]) << 4) | ((uint16_t)(Rx_Buf[4]) >> 4);
    DM_Motor->Data.T_int = ((uint16_t)(Rx_Buf[4] & 0xF) << 8) | ((uint16_t)(Rx_Buf[5]));
    
    DM_Motor->Data.Torque   = uint_to_float(DM_Motor->Data.T_int, -DM_Motor->Param_Range.T_MAX, DM_Motor->Param_Range.T_MAX, 12);
    DM_Motor->Data.Position = uint_to_float(DM_Motor->Data.P_int, -DM_Motor->Param_Range.P_MAX, DM_Motor->Param_Range.P_MAX, 16);
    DM_Motor->Data.Velocity = uint_to_float(DM_Motor->Data.V_int, -DM_Motor->Param_Range.V_MAX, DM_Motor->Param_Range.V_MAX, 12);

    DM_Motor->Data.Temperature_MOS   = (float)(Rx_Buf[6]);
    DM_Motor->Data.Temperature_Rotor = (float)(Rx_Buf[7]);
    DM_Motor->Data.rx_count++;
    DM_Motor->Data.last_rx_ms = HAL_GetTick();
}

static float uint_to_float(int X_int, float X_min, float X_max, int Bits){

    float span = X_max - X_min;
    float offset = X_min;
    return ((float)X_int)*span/((float)((1<<Bits)-1)) + offset;
}

static int float_to_uint(float x, float x_min, float x_max, int bits){

    float span = x_max - x_min;
    float offset = x_min;
    x = DM_Clamp(x, x_min, x_max);
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}
