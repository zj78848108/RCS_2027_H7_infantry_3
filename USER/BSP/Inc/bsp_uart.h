/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_uart.h
  * @brief          : The header file of bsp_can.h 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to extern the functions and structure
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef BSP_UART_H
#define BSP_UART_H

#ifdef __cplusplus
extern "C" {
#endif

/* Include------------------------------------------------------------------*/
#include "stm32h7xx.h"

typedef struct
{
    float p;
    float i;
    float d;
} PID_AutoTune_Gains_t;

typedef struct
{
    PID_AutoTune_Gains_t primary_pid;
    PID_AutoTune_Gains_t secondary_pid;
    uint8_t status_requested;
    uint8_t primary_updated;
    uint8_t secondary_updated;
} USART_PID_AutoTune_State_t;

/* 串口层的接收活动与恢复统计，不等同于裁判协议校验或 UI 显示状态。 */
typedef struct
{
    uint32_t referee_last_rx_tick_ms;
    uint32_t referee_last_recover_tick_ms;
    uint32_t referee_recover_count;
    uint32_t vt03_last_rx_tick_ms;
    uint32_t vt03_last_recover_tick_ms;
    uint32_t vt03_recover_count;
    uint32_t ch010_last_rx_tick_ms;
    uint32_t ch010_last_recover_tick_ms;
    uint32_t ch010_recover_count;
    uint8_t referee_rx_online; /* 最近收到原始字节，不保证这些字节组成有效裁判帧。 */
    uint8_t vt03_rx_online;
    uint8_t ch010_rx_online;
} BSP_UART_Comm_State_t;

/* 完整裁判帧发送出口；限流丢弃或发送错误不会通过本接口返回。 */
extern void RefereeSend(uint8_t *send, uint16_t tx_len);

extern void BSP_USART_Init(void);
	   		 
extern void USART_Vofa_Justfloat_Transmit(float SendValue1,float SendValue2,float SendValue3);
extern void USART_PID_AutoTune_Transmit(uint32_t timestamp_ms,
                                        float setpoint,
                                        float input_value,
                                        float pwm_output,
                                        float error,
                                        float angle_kp,
                                        float angle_ki,
                                        float angle_kd,
                                        float speed_kp,
                                        float speed_ki,
                                        float speed_kd);
extern void USART_PID_AutoTune_BindPrimaryPID(void *pid);
extern void USART_PID_AutoTune_BindSecondaryPID(void *pid);
extern void USART_PID_AutoTune_ResetRxParser(void);
extern void USART_PID_AutoTune_ProcessByte(uint8_t byte);
extern void USART_PID_AutoTune_ProcessBuffer(const uint8_t *data, uint16_t len);
extern void USART_PID_AutoTune_SendStatus(void);
extern const USART_PID_AutoTune_State_t *USART_PID_AutoTune_GetState(void);
/* 由检测任务周期调用，按接收活动超时触发 DMA 恢复。 */
extern void BSP_UART_CommMonitor(void);
extern uint8_t BSP_UART_TakeRefereeRecoveredEvent(void);
extern const BSP_UART_Comm_State_t *BSP_UART_GetCommState(void);

#ifdef __cplusplus
}
#endif

#endif
