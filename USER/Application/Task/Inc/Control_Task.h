/**
  ******************************************************************************
  * @file           : Control_Task.c
  * @brief          : Control task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"


/**
 * @brief typedef structure that contains the information of chassis control
*/

typedef struct 
{
    struct{
        float Chassis_Velocity;
        float Supply_Velocity;
			  float Shooter_Velocity[2];
				float Pitch_Angle_Target;
				float Yaw_Angle_Target;
			
    }Target;    
 
    struct{
        float Chassis_Velocity;
        float Supply_Velocity;
				float Shooter_Velocity[2];
				float Pitch_Angle_Measure;
				float Yaw_Angle_Measure;
    }Measure;
    
    int16_t Shooter_Output[2];
    int16_t Supply_Output; 
		int16_t Yaw_Output;
		int16_t Pitch_Output;
    
} Control_Info_Typedef;

extern Control_Info_Typedef Control_Info;
extern volatile float g_ui_pitch_deg;
extern volatile uint8_t g_ui_fire_mode_selected;
extern volatile uint8_t g_ui_loader_mode_state;
extern volatile uint8_t g_ui_friction_state;
extern volatile uint8_t g_ui_gimbal_enabled_state;
extern volatile int16_t g_ui_friction_current;
extern volatile int16_t g_ui_loader_current;
#endif //CONTROL_TASK_H
