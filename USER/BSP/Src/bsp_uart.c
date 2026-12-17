/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_uart.c
  * @brief          : bsp uart functions 
  * @author         : GrassFan Wang
  * @date           : 2025/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to init the  BSP_USART_Init functions
  ******************************************************************************
  */
/* USER CODE END Header */

#include "bsp_uart.h"
#include "usart.h"
#include "DR16.h"
#include "Referee_System.h"
#include "VT03.h"
#include "CH010.h"
#include "cmsis_os.h"
#include "controller.h"
#include "Referee_Task.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define BSP_USART10_USE_CH010 1U
#define PID_AUTOTUNE_RX_DMA_BUF_LEN 128U
#define PID_AUTOTUNE_RX_BUF_LEN 96U
#define UART_DMA_DISABLE_WAIT_MAX 10000U
/* 裁判接收超时与恢复间隔属于链路策略，升级收发频率时一起核对。 */
#define REFEREE_UART_RX_TIMEOUT_MS 300U
#define VT03_UART_RX_TIMEOUT_MS 120U
#define CH010_UART_RX_TIMEOUT_MS 120U
#define UART_RECOVER_MIN_INTERVAL_MS 100U

#if !BSP_USART10_USE_CH010
__attribute__((section (".AXI_SRAM"), aligned(32)))
static uint8_t PID_AutoTune_MultiRx_Buf[2][PID_AUTOTUNE_RX_DMA_BUF_LEN];
#endif
static BSP_UART_Comm_State_t g_bsp_uart_comm_state;
static volatile uint8_t g_referee_rebuild_pending = 0U;
static volatile uint8_t g_referee_recovered_event = 0U;

/**
 * @brief 裁判完整帧发送出口：按命令限流后通过 USART1 阻塞发送。
 * @param send 已完成协议打包和 CRC 的数据首地址。
 * @param tx_len 完整帧字节数。
 * @note 限流直接丢弃本次提交，不排队、不重试，也不向上层返回发送结果。
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	uint16_t cmd_id = 0U;
	uint16_t sub_cmd_id = 0U;
	uint32_t now_ms;
	uint32_t min_interval_ms = 0U;
	static uint32_t last_tx_0301_ms = 0U;
	static uint32_t last_tx_0310_ms = 0U;
	static uint32_t last_tx_0311_ms = 0U;
	static uint32_t last_tx_other_ms = 0U;

	if ((send == NULL) || (tx_len < 7U))
	{
		return;
	}

	cmd_id = (uint16_t)((send[6] << 8) | send[5]);
	if (tx_len >= 9U)
	{
		sub_cmd_id = (uint16_t)((send[8] << 8) | send[7]);
	}

	/* 限流参数是当前实现策略，不代表未来赛季标准；更换协议时核对官方限制。 */
	if (cmd_id == 0x0301U)
	{
		(void)sub_cmd_id;
		min_interval_ms = 33U; /* 当前 UI 共用这一间隔，约每秒 30 次提交。 */
	}
	else if (cmd_id == 0x0310U)
	{
		min_interval_ms = 20U; /* 50Hz upper bound */
	}
	else if (cmd_id == 0x0311U)
	{
		min_interval_ms = 14U; /* about 71Hz, conservative for 75Hz */
	}
	else
	{
		min_interval_ms = 2U;
	}

	now_ms = HAL_GetTick();
	if (cmd_id == 0x0301U)
	{
		if ((now_ms - last_tx_0301_ms) < min_interval_ms)
		{
			return;
		}
		last_tx_0301_ms = now_ms;
	}
	else if (cmd_id == 0x0310U)
	{
		if ((now_ms - last_tx_0310_ms) < min_interval_ms)
		{
			return;
		}
		last_tx_0310_ms = now_ms;
	}
	else if (cmd_id == 0x0311U)
	{
		if ((now_ms - last_tx_0311_ms) < min_interval_ms)
		{
			return;
		}
		last_tx_0311_ms = now_ms;
	}
	else
	{
		if ((now_ms - last_tx_other_ms) < min_interval_ms)
		{
			return;
		}
		last_tx_other_ms = now_ms;
	}

	/* 缓存通过限流的最近帧前缀供调试；此时尚未确认串口发送成功。 */
	g_referee_ui_debug.last_tx_cmd_id = cmd_id;
	g_referee_ui_debug.last_tx_sub_cmd_id = sub_cmd_id;
	g_referee_ui_debug.last_tx_len = tx_len;
	memset(g_referee_ui_debug.last_tx_raw, 0, sizeof(g_referee_ui_debug.last_tx_raw));
	{
		uint16_t copy_len = (tx_len < (uint16_t)sizeof(g_referee_ui_debug.last_tx_raw)) ? tx_len : (uint16_t)sizeof(g_referee_ui_debug.last_tx_raw);
		memcpy(g_referee_ui_debug.last_tx_raw, send, copy_len);
	}

	HAL_StatusTypeDef status = HAL_UART_Transmit(&huart1, send, tx_len, 1000);

	if (status != HAL_OK) {
		__NOP();
	}
}



void USART_Vofa_Justfloat_Transmit(float SendValue1,float SendValue2,float SendValue3){
 
    __attribute__((section (".AXI_SRAM")))  static uint8_t Rx_Buf[16];

		uint8_t *SendValue1_Pointer,*SendValue2_Pointer,*SendValue3_Pointer;

		SendValue1_Pointer = (uint8_t *)&SendValue1;
		SendValue2_Pointer = (uint8_t *)&SendValue2;
		SendValue3_Pointer = (uint8_t *)&SendValue3;


		Rx_Buf[0] =  *SendValue1_Pointer;
		Rx_Buf[1] =  *(SendValue1_Pointer + 1);
		Rx_Buf[2] =  *(SendValue1_Pointer + 2);
		Rx_Buf[3] =  *(SendValue1_Pointer + 3);
		Rx_Buf[4] =  *SendValue2_Pointer;
		Rx_Buf[5] =  *(SendValue2_Pointer + 1);
		Rx_Buf[6] =  *(SendValue2_Pointer + 2);
		Rx_Buf[7] =  *(SendValue2_Pointer + 3);
		Rx_Buf[8] =  *SendValue3_Pointer;
		Rx_Buf[9] =  *(SendValue3_Pointer + 1);
		Rx_Buf[10] = *(SendValue3_Pointer + 2);
		Rx_Buf[11] = *(SendValue3_Pointer + 3);
		Rx_Buf[12] =  0x00;
		Rx_Buf[13] =  0x00;
		Rx_Buf[14] =  0x80;
		Rx_Buf[15] =  0x7F;
		HAL_UART_Transmit_DMA(&huart7,Rx_Buf,sizeof(Rx_Buf));
	

}

void USART_PID_AutoTune_Transmit(uint32_t timestamp_ms,
                                 float setpoint,
                                 float input_value,
                                 float pwm_output,
                                 float error,
                                 float angle_kp,
                                 float angle_ki,
                                 float angle_kd,
                                 float speed_kp,
                                 float speed_ki,
                                 float speed_kd)
{
    char tx_buf[160];
    int len = snprintf(tx_buf,
                       sizeof(tx_buf),
                       "%lu,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
                       (unsigned long)timestamp_ms,
                       (double)setpoint,
                       (double)input_value,
                       (double)pwm_output,
                       (double)error,
                       (double)angle_kp,
                       (double)angle_ki,
                       (double)angle_kd,
                       (double)speed_kp,
                       (double)speed_ki,
                       (double)speed_kd);

    if (len <= 0)
    {
        return;
    }

    if (len >= (int)sizeof(tx_buf))
    {
        len = sizeof(tx_buf) - 1;
        tx_buf[len - 1] = '\n';
    }

#if !BSP_USART10_USE_CH010
    HAL_UART_Transmit(&huart10, (uint8_t *)tx_buf, (uint16_t)len, 10);
#else
    (void)tx_buf;
    (void)len;
#endif
}

static PIDInstance *g_primary_pid = NULL;
static PIDInstance *g_secondary_pid = NULL;
USART_PID_AutoTune_State_t g_pid_autotune_state;
static char g_pid_autotune_rx_buf[PID_AUTOTUNE_RX_BUF_LEN];
static uint16_t g_pid_autotune_rx_len = 0U;
static uint8_t g_pid_autotune_rx_overflow = 0U;

static void USART_PID_AutoTune_ClearPidState(PIDInstance *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->Measure = 0.0f;
    pid->Last_Measure = 0.0f;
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
    pid->Ref = 0.0f;
    pid->dt = 0.0f;
    pid->ERRORHandler.ERRORCount = 0U;
    pid->ERRORHandler.ERRORType = PID_ERROR_NONE;
    DWT_GetDeltaT(&pid->DWT_CNT);
}

static uint8_t USART_PID_AutoTune_ParseTriple(const char *params,
                                              PID_AutoTune_Gains_t *gains)
{
    const char *p_ptr;
    const char *i_ptr;
    const char *d_ptr;

    if ((params == NULL) || (gains == NULL))
    {
        return 0U;
    }

    p_ptr = strstr(params, "P:");
    i_ptr = strstr(params, "I:");
    d_ptr = strstr(params, "D:");
    if ((p_ptr == NULL) || (i_ptr == NULL) || (d_ptr == NULL))
    {
        return 0U;
    }

    gains->p = strtof(p_ptr + 2, NULL);
    gains->i = strtof(i_ptr + 2, NULL);
    gains->d = strtof(d_ptr + 2, NULL);
    return 1U;
}

static void USART_PID_AutoTune_ReplyLine(const char *line)
{
    if (line == NULL)
    {
        return;
    }

#if !BSP_USART10_USE_CH010
    HAL_UART_Transmit(&huart10, (uint8_t *)line, (uint16_t)strlen(line), 20);
#endif
}

static void USART_PID_AutoTune_HandleLine(const char *line)
{
    PID_AutoTune_Gains_t gains;
    char reply_buf[128];

    if ((line == NULL) || (line[0] == '\0'))
    {
        return;
    }

    if (strcmp(line, "STATUS") == 0)
    {
        g_pid_autotune_state.status_requested = 1U;
        USART_PID_AutoTune_SendStatus();
        return;
    }

    if (strncmp(line, "SET2 ", 5) == 0)
    {
        if (USART_PID_AutoTune_ParseTriple(line + 5, &gains) == 0U)
        {
            USART_PID_AutoTune_ReplyLine("# ERROR: SET2 format invalid\n");
            return;
        }

        g_pid_autotune_state.secondary_pid = gains;
        g_pid_autotune_state.secondary_updated = 1U;

        if (g_secondary_pid != NULL)
        {
            g_secondary_pid->Kp = gains.p;
            g_secondary_pid->Ki = gains.i;
            g_secondary_pid->Kd = gains.d;
            USART_PID_AutoTune_ClearPidState(g_secondary_pid);
        }

        snprintf(reply_buf,
                 sizeof(reply_buf),
                 "# PID2 Updated: P=%.3f I=%.3f D=%.3f\n",
                 (double)gains.p,
                 (double)gains.i,
                 (double)gains.d);
        USART_PID_AutoTune_ReplyLine(reply_buf);
        return;
    }

    if (strncmp(line, "SET ", 4) == 0)
    {
        if (USART_PID_AutoTune_ParseTriple(line + 4, &gains) == 0U)
        {
            USART_PID_AutoTune_ReplyLine("# ERROR: SET format invalid\n");
            return;
        }

        g_pid_autotune_state.primary_pid = gains;
        g_pid_autotune_state.primary_updated = 1U;

        if (g_primary_pid != NULL)
        {
            g_primary_pid->Kp = gains.p;
            g_primary_pid->Ki = gains.i;
            g_primary_pid->Kd = gains.d;
            USART_PID_AutoTune_ClearPidState(g_primary_pid);
        }

        snprintf(reply_buf,
                 sizeof(reply_buf),
                 "# PID Updated: P=%.3f I=%.3f D=%.3f\n",
                 (double)gains.p,
                 (double)gains.i,
                 (double)gains.d);
        USART_PID_AutoTune_ReplyLine(reply_buf);
        return;
    }

    USART_PID_AutoTune_ReplyLine("# ERROR: unsupported command\n");
}

void USART_PID_AutoTune_BindPrimaryPID(void *pid)
{
    g_primary_pid = (PIDInstance *)pid;
    if (g_primary_pid != NULL)
    {
        g_pid_autotune_state.primary_pid.p = g_primary_pid->Kp;
        g_pid_autotune_state.primary_pid.i = g_primary_pid->Ki;
        g_pid_autotune_state.primary_pid.d = g_primary_pid->Kd;
    }
}

void USART_PID_AutoTune_BindSecondaryPID(void *pid)
{
    g_secondary_pid = (PIDInstance *)pid;
    if (g_secondary_pid != NULL)
    {
        g_pid_autotune_state.secondary_pid.p = g_secondary_pid->Kp;
        g_pid_autotune_state.secondary_pid.i = g_secondary_pid->Ki;
        g_pid_autotune_state.secondary_pid.d = g_secondary_pid->Kd;
    }
}

void USART_PID_AutoTune_ResetRxParser(void)
{
    g_pid_autotune_rx_len = 0U;
    g_pid_autotune_rx_overflow = 0U;
    memset(g_pid_autotune_rx_buf, 0, sizeof(g_pid_autotune_rx_buf));
}

void USART_PID_AutoTune_ProcessByte(uint8_t byte)
{
    if (byte == '\r')
    {
        return;
    }

    if (byte != '\n')
    {
        if (g_pid_autotune_rx_overflow == 0U)
        {
            if (g_pid_autotune_rx_len < (PID_AUTOTUNE_RX_BUF_LEN - 1U))
            {
                g_pid_autotune_rx_buf[g_pid_autotune_rx_len++] = (char)byte;
            }
            else
            {
                g_pid_autotune_rx_overflow = 1U;
            }
        }
        return;
    }

    if (g_pid_autotune_rx_overflow != 0U)
    {
        USART_PID_AutoTune_ReplyLine("# ERROR: command too long\n");
        USART_PID_AutoTune_ResetRxParser();
        return;
    }

    g_pid_autotune_rx_buf[g_pid_autotune_rx_len] = '\0';
    USART_PID_AutoTune_HandleLine(g_pid_autotune_rx_buf);
    USART_PID_AutoTune_ResetRxParser();
}

void USART_PID_AutoTune_ProcessBuffer(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    if (data == NULL)
    {
        return;
    }

    for (i = 0U; i < len; ++i)
    {
        USART_PID_AutoTune_ProcessByte(data[i]);
    }
}

void USART_PID_AutoTune_SendStatus(void)
{
    char reply_buf[160];

    if (g_primary_pid != NULL)
    {
        g_pid_autotune_state.primary_pid.p = g_primary_pid->Kp;
        g_pid_autotune_state.primary_pid.i = g_primary_pid->Ki;
        g_pid_autotune_state.primary_pid.d = g_primary_pid->Kd;
    }

    if (g_secondary_pid != NULL)
    {
        g_pid_autotune_state.secondary_pid.p = g_secondary_pid->Kp;
        g_pid_autotune_state.secondary_pid.i = g_secondary_pid->Ki;
        g_pid_autotune_state.secondary_pid.d = g_secondary_pid->Kd;
    }

    snprintf(reply_buf,
             sizeof(reply_buf),
             "# STATUS: P=%.3f I=%.3f D=%.3f P2=%.3f I2=%.3f D2=%.3f\n",
             (double)g_pid_autotune_state.primary_pid.p,
             (double)g_pid_autotune_state.primary_pid.i,
             (double)g_pid_autotune_state.primary_pid.d,
             (double)g_pid_autotune_state.secondary_pid.p,
             (double)g_pid_autotune_state.secondary_pid.i,
             (double)g_pid_autotune_state.secondary_pid.d);
    USART_PID_AutoTune_ReplyLine(reply_buf);
}

const USART_PID_AutoTune_State_t *USART_PID_AutoTune_GetState(void)
{
    return &g_pid_autotune_state;
}

static void DR16_UART_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);

static void USER_USART2_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);

static void USER_USART3_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);

static void USART_RxDMA_MultiBuffer_Init(UART_HandleTypeDef *, uint32_t *, uint32_t *, uint32_t );
static uint8_t USART_RxDMA_DisableAndWait(UART_HandleTypeDef *huart);
static void USART_RxDMA_ClearStreamFlags(DMA_HandleTypeDef *hdma);
static void USART_RxDMA_ClearFlags(UART_HandleTypeDef *huart);
static void USART_RxDMA_Recover(UART_HandleTypeDef *huart);
static void USART_RxLink_Update(UART_HandleTypeDef *huart);


/**
  * @brief  Configures the USART.
  * @param  None
  * @retval None
  */
void BSP_USART_Init(void){
    uint32_t now_ms = HAL_GetTick();

    memset(&g_bsp_uart_comm_state, 0, sizeof(g_bsp_uart_comm_state));
    g_bsp_uart_comm_state.referee_last_rx_tick_ms = now_ms;
    g_bsp_uart_comm_state.referee_last_recover_tick_ms = now_ms;
    g_bsp_uart_comm_state.vt03_last_rx_tick_ms = now_ms;
    g_bsp_uart_comm_state.vt03_last_recover_tick_ms = now_ms;
    g_bsp_uart_comm_state.ch010_last_rx_tick_ms = now_ms;
    g_bsp_uart_comm_state.ch010_last_recover_tick_ms = now_ms;
    g_referee_rebuild_pending = 0U;
    g_referee_recovered_event = 0U;

	/* USART1 作为裁判接口；双缓冲容量、DMA 计数和缓存维护长度须配套修改。 */
	USART_RxDMA_MultiBuffer_Init(&huart1,(uint32_t *)Referee_System_Info_MultiRx_Buf[0],(uint32_t *)Referee_System_Info_MultiRx_Buf[1],REFEREE_RXFRAME_LENGTH);
	
	USART_RxDMA_MultiBuffer_Init(&huart7, (uint32_t *)VT03_MultiRx_Buf[0], (uint32_t *)VT03_MultiRx_Buf[1], VT03_RX_BUF_NUM);
	
	USART_RxDMA_MultiBuffer_Init(&huart5,(uint32_t *)DR16_RxDMABuffer[0],(uint32_t *)DR16_RxDMABuffer[1],DR16_RX_FRAME_LEN);

#if BSP_USART10_USE_CH010
	CH010_Init();
	USART_RxDMA_MultiBuffer_Init(&huart10,
	                             (uint32_t *)CH010_RxDMABuffer[0],
	                             (uint32_t *)CH010_RxDMABuffer[1],
	                             CH010_RX_BUFFER_SIZE);
#else
	USART_RxDMA_MultiBuffer_Init(&huart10,
	                             (uint32_t *)PID_AutoTune_MultiRx_Buf[0],
	                             (uint32_t *)PID_AutoTune_MultiRx_Buf[1],
	                             PID_AUTOTUNE_RX_DMA_BUF_LEN);
#endif

}

static uint8_t USART_RxDMA_DisableAndWait(UART_HandleTypeDef *huart)
{
    DMA_Stream_TypeDef *stream;
    uint32_t wait_cnt = UART_DMA_DISABLE_WAIT_MAX;

    if ((huart == NULL) || (huart->hdmarx == NULL))
    {
        return 0U;
    }

    stream = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;
    __HAL_DMA_DISABLE(huart->hdmarx);

    while ((stream->CR & DMA_SxCR_EN) != 0U)
    {
        if (wait_cnt-- == 0U)
        {
            return 0U;
        }
    }

    return 1U;
}

/* 记录原始接收活动，不代表帧 CRC 正确；恢复后首次收到数据再请求 UI 重建。 */
static void USART_RxLink_Update(UART_HandleTypeDef *huart)
{
    uint32_t now_ms = HAL_GetTick();

    if (huart == &huart1)
    {
        g_bsp_uart_comm_state.referee_last_rx_tick_ms = now_ms;
        g_bsp_uart_comm_state.referee_rx_online = 1U;
        if (g_referee_rebuild_pending != 0U)
        {
            g_referee_rebuild_pending = 0U;
            g_referee_recovered_event = 1U;
            Referee_UI_RequestRefresh();
        }
    }
    else if (huart == &huart7)
    {
        g_bsp_uart_comm_state.vt03_last_rx_tick_ms = now_ms;
        g_bsp_uart_comm_state.vt03_rx_online = 1U;
    }
    else if (huart == &huart10)
    {
        g_bsp_uart_comm_state.ch010_last_rx_tick_ms = now_ms;
        g_bsp_uart_comm_state.ch010_rx_online = 1U;
    }
}

static void USART_RxDMA_ClearStreamFlags(DMA_HandleTypeDef *hdma)
{
    if (hdma == NULL)
    {
        return;
    }

    /* STM32H7 硬件要求：重新置位 DMA_SxCR_EN 前必须清零该 Stream 的所有事件标志，否则硬件拒绝使能 */
    __HAL_DMA_CLEAR_FLAG(hdma,
                         __HAL_DMA_GET_TC_FLAG_INDEX(hdma) |
                         __HAL_DMA_GET_HT_FLAG_INDEX(hdma) |
                         __HAL_DMA_GET_TE_FLAG_INDEX(hdma) |
                         __HAL_DMA_GET_DME_FLAG_INDEX(hdma) |
                         __HAL_DMA_GET_FE_FLAG_INDEX(hdma));
}

static void USART_RxDMA_ClearFlags(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return;
    }

    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_IDLEFLAG(huart);
}

static void USART_RxDMA_Recover(UART_HandleTypeDef *huart)
{
    uint32_t now_ms = HAL_GetTick();

    if (huart == NULL)
    {
        return;
    }

    USART_RxDMA_ClearFlags(huart);
    huart->ErrorCode = HAL_UART_ERROR_NONE;

    if (huart == &huart1)
    {
        g_bsp_uart_comm_state.referee_last_recover_tick_ms = now_ms;
        g_bsp_uart_comm_state.referee_recover_count++;
        g_bsp_uart_comm_state.referee_rx_online = 0U;
        /* 先恢复 DMA 接收，等待下一次数据到达，不在此处直接发送界面。 */
        g_referee_rebuild_pending = 1U;
        USART_RxDMA_MultiBuffer_Init(&huart1,
                                     (uint32_t *)Referee_System_Info_MultiRx_Buf[0],
                                     (uint32_t *)Referee_System_Info_MultiRx_Buf[1],
                                     REFEREE_RXFRAME_LENGTH);
    }
    else if (huart == &huart7)
    {
        g_bsp_uart_comm_state.vt03_last_recover_tick_ms = now_ms;
        g_bsp_uart_comm_state.vt03_recover_count++;
        g_bsp_uart_comm_state.vt03_rx_online = 0U;
        USART_RxDMA_MultiBuffer_Init(&huart7,
                                     (uint32_t *)VT03_MultiRx_Buf[0],
                                     (uint32_t *)VT03_MultiRx_Buf[1],
                                     VT03_RX_BUF_NUM);
    }
    else if (huart == &huart5)
    {
        USART_RxDMA_MultiBuffer_Init(&huart5,
                                     (uint32_t *)DR16_RxDMABuffer[0],
                                     (uint32_t *)DR16_RxDMABuffer[1],
                                     DR16_RX_FRAME_LEN);
    }
    else if (huart == &huart10)
    {
#if BSP_USART10_USE_CH010
        g_bsp_uart_comm_state.ch010_last_recover_tick_ms = now_ms;
        g_bsp_uart_comm_state.ch010_recover_count++;
        g_bsp_uart_comm_state.ch010_rx_online = 0U;
        USART_RxDMA_MultiBuffer_Init(&huart10,
                                     (uint32_t *)CH010_RxDMABuffer[0],
                                     (uint32_t *)CH010_RxDMABuffer[1],
                                     CH010_RX_BUFFER_SIZE);
#else
        USART_PID_AutoTune_ResetRxParser();
        USART_RxDMA_MultiBuffer_Init(&huart10,
                                     (uint32_t *)PID_AutoTune_MultiRx_Buf[0],
                                     (uint32_t *)PID_AutoTune_MultiRx_Buf[1],
                                     PID_AUTOTUNE_RX_DMA_BUF_LEN);
#endif
    }
}

/**
  * @brief  Init the multi_buffer DMA Transfer with interrupt enabled.
  * @param  huart       pointer to a UART_HandleTypeDef structure that contains
  *                     the configuration information for the specified USART Stream.  
  * @param  SrcAddress pointer to The source memory Buffer address
  * @param  DstAddress pointer to The destination memory Buffer address
  * @param  SecondMemAddress pointer to The second memory Buffer address in case of multi buffer Transfer  
  * @param  DataLength The length of data to be transferred from source to destination
  * @retval none
  */
static void USART_RxDMA_MultiBuffer_Init(UART_HandleTypeDef *huart, uint32_t *DstAddress, uint32_t *SecondMemAddress, uint32_t DataLength){
 DMA_Stream_TypeDef *stream;

 if ((huart == NULL) || (huart->hdmarx == NULL))
 {
     return;
 }

 stream = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;

 /* 先关闭 IDLE 中断再重配 DMA，避免线程恢复与串口 IDLE 中断竞态 */
 __HAL_UART_DISABLE_IT(huart, UART_IT_IDLE);

 huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;

 huart->RxXferSize    = DataLength;

 if (USART_RxDMA_DisableAndWait(huart) == 0U)
 {
     return;
 }

  /* Configure the source memory Buffer address  */
  stream->PAR = (uint32_t)&huart->Instance->RDR;

  /* Configure the destination memory Buffer address */
  stream->M0AR = (uint32_t)DstAddress;

  /* Configure DMA Stream destination address */
  stream->M1AR = (uint32_t)SecondMemAddress;

  /* Configure the length of data to be transferred from source to destination */
  stream->NDTR = DataLength;

  CLEAR_BIT(stream->CR, DMA_SxCR_CT);

  /* Enable double memory buffer */
  SET_BIT(stream->CR, DMA_SxCR_DBM);

  /* 清除残留 DMA 与 UART 标志，再开启 DMA 和 IDLE 中断 */
  USART_RxDMA_ClearStreamFlags(huart->hdmarx);
  USART_RxDMA_ClearFlags(huart);
  SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);

  /* Enable DMA */
  __HAL_DMA_ENABLE(huart->hdmarx);

  __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);	
	
	
}



/* UART5/DR16：满帧后CT已自动切换，读取相反缓冲；短帧丢弃并重新对齐。 */
static void DR16_UART_RxHandler(UART_HandleTypeDef *huart,uint16_t Size)
{
    if (USART_RxDMA_DisableAndWait(huart) == 0U)
    {
        USART_RxDMA_Recover(huart);
        return;
    }

    DMA_Stream_TypeDef *stream = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;
    uint32_t current = (stream->CR & DMA_SxCR_CT) ? 1U : 0U;
    uint32_t received = (Size == DR16_RX_FRAME_LEN) ? (current ^ 1U) : current;
    if (Size == DR16_RX_FRAME_LEN)
    {
        SCB_InvalidateDCache_by_Addr((uint32_t *)DR16_RxDMABuffer[received],
                                   DR16_RX_BUFFER_SIZE);
    }
    else
    {
        /* 未收满时没有自动切换，主动换缓冲丢弃当前片段，不作为有效帧提交。 */
        stream->CR ^= DMA_SxCR_CT;
    }
    DR16_ParseFrame(DR16_RxDMABuffer[received], Size);
    __HAL_DMA_SET_COUNTER(huart->hdmarx, DR16_RX_FRAME_LEN);
    __HAL_DMA_ENABLE(huart->hdmarx);
}



/* 裁判 DMA 接收入口：处理已完成缓冲、维护 DCache，再把实际字节数交给解析器。 */
static void USER_USART1_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){
  uint8_t *rx_buf;
  if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
	{
          rx_buf = Referee_System_Info_MultiRx_Buf[1];
                    if (USART_RxDMA_DisableAndWait(huart) == 0U)
                    {
                        USART_RxDMA_Recover(huart);
                        return;
                    }

					((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;

			  if(Size > 0U){

						SCB_InvalidateDCache_by_Addr((uint32_t *)rx_buf, 160);
                        USART_RxLink_Update(huart);
						Referee_System_Frame_Update(rx_buf, Size);
      }
      __HAL_DMA_SET_COUNTER(huart->hdmarx,REFEREE_RXFRAME_LENGTH);
	}
	else
	{
        rx_buf = Referee_System_Info_MultiRx_Buf[0];
                if (USART_RxDMA_DisableAndWait(huart) == 0U)
                {
                    USART_RxDMA_Recover(huart);
                    return;
                }

				((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);

	    if(Size > 0U){

						SCB_InvalidateDCache_by_Addr((uint32_t *)rx_buf, 160);
                        USART_RxLink_Update(huart);
						Referee_System_Frame_Update(rx_buf, Size);
      }
      __HAL_DMA_SET_COUNTER(huart->hdmarx,REFEREE_RXFRAME_LENGTH);
	}
}

/**
 * @brief  USER UART7 Reception Event Callback.(VT03 Remote Control)
 */
static void USER_UART7_RxHandler(UART_HandleTypeDef *huart, uint16_t Size)
{
    uint8_t *rx_buf;

    /* Current memory buffer used is Memory 0 */
    if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
    {
        rx_buf = VT03_MultiRx_Buf[1];
        if (USART_RxDMA_DisableAndWait(huart) == 0U)
        {
            USART_RxDMA_Recover(huart);
            return;
        }
        ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
        __HAL_DMA_SET_COUNTER(huart->hdmarx, VT03_RX_BUF_NUM);

        if(Size == VT03_RX_BUF_NUM)
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)rx_buf, 32); 
            VT03_Parse(rx_buf);
            USART_RxLink_Update(huart);
        }
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
    /* Current memory buffer used is Memory 1 */
    else
    {
        rx_buf = VT03_MultiRx_Buf[0];
        if (USART_RxDMA_DisableAndWait(huart) == 0U)
        {
            USART_RxDMA_Recover(huart);
            return;
        }
        ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
        __HAL_DMA_SET_COUNTER(huart->hdmarx, VT03_RX_BUF_NUM);

        if(Size == VT03_RX_BUF_NUM)
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)rx_buf, 32);
            VT03_Parse(rx_buf);
            USART_RxLink_Update(huart);
        }
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
}


/**
  * @brief  USER USART10 Reception Event Callback.
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
static void USER_USART10_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){
#if BSP_USART10_USE_CH010
    DMA_Stream_TypeDef *stream = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;
    uint32_t dma_was_enabled = ((stream->CR & DMA_SxCR_EN) != 0U) ? 1U : 0U;
    uint32_t dma_tc_flag = (__HAL_DMA_GET_FLAG(huart->hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(huart->hdmarx)) != 0U) ? 1U : 0U;

    /* HAL 在 DMA_CIRCULAR 且 NDTR == RxXferSize（实际搬运 0 字节）时仍会回调 Size == 192；
       仅当真正触发 TC 翻转时 192 才有效，否则为无数据假 IDLE，清标志恢复后直接返回。 */
    if ((Size == CH010_RX_BUFFER_SIZE) && (dma_tc_flag == 0U))
    {
        USART_RxDMA_ClearFlags(huart);
        if (dma_was_enabled == 0U)
        {
            USART_RxDMA_ClearStreamFlags(huart->hdmarx);
            __HAL_DMA_SET_COUNTER(huart->hdmarx, CH010_RX_BUFFER_SIZE);
            __HAL_DMA_ENABLE(huart->hdmarx);
        }
        return;
    }

    if (USART_RxDMA_DisableAndWait(huart) == 0U)
    {
        USART_RxDMA_Recover(huart);
        return;
    }

    uint32_t current = (stream->CR & DMA_SxCR_CT) ? 1U : 0U;
    uint32_t received = (Size == CH010_RX_BUFFER_SIZE) ? (current ^ 1U) : current;

    if (Size < CH010_RX_BUFFER_SIZE)
    {
        /* 未写满整块缓冲时 CT 尚未自动翻转，手动切换至另一缓冲承接下一帧 */
        stream->CR ^= DMA_SxCR_CT;
    }

    /* 禁用 DMA 会置位 TCIF，必须先清所有 DMA 标志再重新使能，否则 STM32H7 硬件拒绝启动 DMA */
    USART_RxDMA_ClearFlags(huart);
    USART_RxDMA_ClearStreamFlags(huart->hdmarx);
    __HAL_DMA_SET_COUNTER(huart->hdmarx, CH010_RX_BUFFER_SIZE);
    __HAL_DMA_ENABLE(huart->hdmarx);

    if ((Size > 0U) && (Size <= CH010_RX_BUFFER_SIZE))
    {
        SCB_InvalidateDCache_by_Addr((uint32_t *)CH010_RxDMABuffer[received], CH010_RX_BUFFER_SIZE);
        USART_RxLink_Update(huart);
        CH010_ParseBuffer(CH010_RxDMABuffer[received], Size);
    }
#else
    if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
    {
        if (USART_RxDMA_DisableAndWait(huart) == 0U)
        {
            USART_RxDMA_Recover(huart);
            return;
        }
        ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
        __HAL_DMA_SET_COUNTER(huart->hdmarx, PID_AUTOTUNE_RX_DMA_BUF_LEN);

        if ((Size > 0U) && (Size <= PID_AUTOTUNE_RX_DMA_BUF_LEN))
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)PID_AutoTune_MultiRx_Buf[0], PID_AUTOTUNE_RX_DMA_BUF_LEN);
            USART_PID_AutoTune_ProcessBuffer(PID_AutoTune_MultiRx_Buf[0], Size);
        }
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
    else
    {
        if (USART_RxDMA_DisableAndWait(huart) == 0U)
        {
            USART_RxDMA_Recover(huart);
            return;
        }
        ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
        __HAL_DMA_SET_COUNTER(huart->hdmarx, PID_AUTOTUNE_RX_DMA_BUF_LEN);

        if ((Size > 0U) && (Size <= PID_AUTOTUNE_RX_DMA_BUF_LEN))
        {
            SCB_InvalidateDCache_by_Addr((uint32_t *)PID_AutoTune_MultiRx_Buf[1], PID_AUTOTUNE_RX_DMA_BUF_LEN);
            USART_PID_AutoTune_ProcessBuffer(PID_AutoTune_MultiRx_Buf[1], Size);
        }
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
#endif
}

/**
  * @brief  USER USART3 Reception Event Callback.
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
static void USER_USART3_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){

	
}

/**
  * @brief  USER USART2 Reception Event Callback.
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
static void USER_USART2_RxHandler(UART_HandleTypeDef *huart,uint16_t Size){

	
}

/**
  * @brief  Reception Event Callback (Rx event notification called after use of advanced reception service).
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t Size)
{
	 if(huart == &huart5){
	
		  DR16_UART_RxHandler(huart,Size);
			
	 } 
	 
	 if(huart == &huart1){
	 
      USER_USART1_RxHandler(huart,Size);
			
	 }
	 if(huart == &huart7){
		 
        USER_UART7_RxHandler(huart, Size);
		 
    }

	 if(huart == &huart10){

        USER_USART10_RxHandler(huart, Size);

    }
	
   huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
	
  /* Enalbe IDLE interrupt */
  __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
	
  /* Enable the DMA transfer for the receiver request */
  SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
	
  /* Enable DMA */
  __HAL_DMA_ENABLE(huart->hdmarx);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    USART_RxDMA_Recover(huart);
}

/* Detect_Task 周期调用；这里只判断接收超时并恢复 DMA，不检查裁判载荷含义。 */
void BSP_UART_CommMonitor(void)
{
    uint32_t now_ms = HAL_GetTick();

    if ((now_ms - g_bsp_uart_comm_state.referee_last_rx_tick_ms) >= REFEREE_UART_RX_TIMEOUT_MS)
    {
        g_bsp_uart_comm_state.referee_rx_online = 0U;
        if ((now_ms - g_bsp_uart_comm_state.referee_last_recover_tick_ms) >= UART_RECOVER_MIN_INTERVAL_MS)
        {
            USART_RxDMA_Recover(&huart1);
        }
    }

    if ((now_ms - g_bsp_uart_comm_state.vt03_last_rx_tick_ms) >= VT03_UART_RX_TIMEOUT_MS)
    {
        g_bsp_uart_comm_state.vt03_rx_online = 0U;
        if ((now_ms - g_bsp_uart_comm_state.vt03_last_recover_tick_ms) >= UART_RECOVER_MIN_INTERVAL_MS)
        {
            USART_RxDMA_Recover(&huart7);
        }
    }

#if BSP_USART10_USE_CH010
    if ((now_ms - g_bsp_uart_comm_state.ch010_last_rx_tick_ms) >= CH010_UART_RX_TIMEOUT_MS)
    {
        g_bsp_uart_comm_state.ch010_rx_online = 0U;
        if ((now_ms - g_bsp_uart_comm_state.ch010_last_recover_tick_ms) >= UART_RECOVER_MIN_INTERVAL_MS)
        {
            USART_RxDMA_Recover(&huart10);
        }
    }
#endif
}

uint8_t BSP_UART_TakeRefereeRecoveredEvent(void)
{
    uint8_t event_flag = g_referee_recovered_event;
    g_referee_recovered_event = 0U;
    return event_flag;
}

const BSP_UART_Comm_State_t *BSP_UART_GetCommState(void)
{
    return &g_bsp_uart_comm_state;
}


