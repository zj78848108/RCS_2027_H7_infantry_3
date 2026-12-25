#include "can.h"
#include "label.h"
#include "string.h"
#include "imu.h"          // ? 新增：为了 CanRxMsg_t / g_imu_can_queue
#include "FreeRTOS.h"
#include "queue.h"
#include "xuc_can.h" 
#include "board_comm.h"
volatile uint32_t can2_dm_cnt[6] = { 0 };   // [1]..[5] 有效
volatile uint32_t can2_dm_last_motor_id = 0;
volatile uint32_t can2_dm_last_stdid = 0;
volatile uint8_t  can2_dm_last_d0 = 0;

static uint8_t ResolveDmMotorId(const uint8_t* data)
{
    uint8_t motor_id = data[0] & 0x0F;
    if (motor_id >= 1 && motor_id <= 5) {
        return motor_id;
    }

    return 0;
}

bool CAN::Init(CAN_TypeDef* instance)
{
    hcan.Instance = instance;

    hcan.Init.Prescaler = 3;
    hcan.Init.Mode = CAN_MODE_NORMAL;
    hcan.Init.SJW = CAN_SJW_1TQ;
    hcan.Init.BS1 = CAN_BS1_11TQ;
    hcan.Init.BS2 = CAN_BS2_2TQ;
    hcan.Init.TTCM = DISABLE;
    hcan.Init.ABOM = ENABLE;
    hcan.Init.AWUM = ENABLE;
    /*
     * 保留硬件自动重传（NART=DISABLE）：CAN2 现在与 H7 的 Yaw/拨弹 DM 电机共享总线，
     * 它们的命令帧 ID 更小、优先级更高；若关闭自动重传，F405 状态帧(0x311/0x315)
     * 在仲裁失败时会被直接丢弃。改为直接写空邮箱 + TXRQ 的非阻塞发送，不轮询 HAL；
     * 对长期无 ACK 的邮箱由 Transmit() 按超时写 ABRQ 回收，避免三个邮箱永久占满。
     */
    hcan.Init.NART = DISABLE;
    for (unsigned int i = 0; i < 3U; ++i)
    {
        tx_mailbox_tick[i] = 0;
        tx_mailbox_busy[i] = false;
    }
    tx_abort_count = 0;
    hcan.Init.RFLM = DISABLE;
    hcan.Init.TXFP = DISABLE;

    init_status = HAL_CAN_Init(&hcan);
    if (init_status != HAL_OK) return false;
    InitFilter();
    if (filter_status != HAL_OK) return false;

    if (TxMutex == nullptr) {
        TxMutex = xSemaphoreCreateMutex();
    }
    return TxMutex != nullptr;
}

void CAN::StartRx()
{
    if (hcan.Instance == nullptr) {
        return;
    }
    // FIFO0 may already be pending. Finish initial arming before its ISR runs.
    taskENTER_CRITICAL();
    RecoverRx();
    taskEXIT_CRITICAL();
}

void CAN::RecoverRx()
{
    if (hcan.Instance == nullptr) {
        return;
    }
    if (rx_status != 0xFFU) {
        ++rx_recovery_count;
        last_rx_error = hcan.ErrorCode;
    }
    __HAL_CAN_CLEAR_FLAG(&hcan, CAN_FLAG_FOV0);
    __HAL_CAN_CLEAR_FLAG(&hcan, CAN_FLAG_FF0);
    __HAL_CAN_CLEAR_FLAG(&hcan, CAN_FLAG_ERRI);
    hcan.ErrorCode = HAL_CAN_ERROR_NONE;
    if (hcan.State == HAL_CAN_STATE_ERROR || hcan.State == HAL_CAN_STATE_TIMEOUT) {
        hcan.State = HAL_CAN_STATE_READY;
    }
    __HAL_UNLOCK(&hcan);
    __HAL_CAN_ENABLE_IT(&hcan, CAN_IT_FMP0);
    rx_status = HAL_CAN_Receive_IT(&hcan, CAN_FIFO0);
}

void CAN::InitFilter()
{
    CAN_FilterConfTypeDef CAN_FilterConfigStructure;

    if (hcan.Instance == CAN1) {
        CAN_FilterConfigStructure.FilterNumber = 0;
    }
    else if (hcan.Instance == CAN2) {
        CAN_FilterConfigStructure.FilterNumber = 14;
    }

    CAN_FilterConfigStructure.FilterMode = CAN_FILTERMODE_IDMASK;
    CAN_FilterConfigStructure.FilterScale = CAN_FILTERSCALE_32BIT;
    CAN_FilterConfigStructure.FilterIdHigh = 0x0000;
    CAN_FilterConfigStructure.FilterIdLow = 0x0000;
    CAN_FilterConfigStructure.FilterMaskIdHigh = 0x0000;
    CAN_FilterConfigStructure.FilterMaskIdLow = 0x0000;    // 接收所有
    /*
     * 注意：这里保持原 Jelly 的全收(mask=0)配置，不对 CAN2 做硬件 ID 收窄。
     * 实板首次联调时曾把 CAN2 收窄到 0x310~0x317，H7 已确认在 FDCAN1 发出且收到 F405 状态帧，
     * 但 F405 一条也没进接收回调；为排除这类未上板验证过的过滤配置风险，双板模式改由
     * HAL_CAN_RxCpltCallback 软件分流板间 ID，其余帧在回调中直接忽略，不影响电机/H7 的 ACK。
     */
    CAN_FilterConfigStructure.FilterFIFOAssignment = CAN_FilterFIFO0;
    CAN_FilterConfigStructure.FilterActivation = ENABLE;
    CAN_FilterConfigStructure.BankNumber = 14;

    filter_status = HAL_CAN_ConfigFilter(&hcan, &CAN_FilterConfigStructure);

    hcan.pTxMsg = &TxMessage;
    hcan.pRxMsg = &RxMessage;
}

void HAL_CAN_MspInit(CAN_HandleTypeDef* hcan)
{
    GPIO_InitTypeDef GPIO_InitStruct;
    if (hcan->Instance == CAN1)
    {
        __HAL_RCC_CAN1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        GPIO_InitStruct.Pin = GPIO_PIN_11 | GPIO_PIN_12;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        HAL_NVIC_SetPriority(CAN1_TX_IRQn, 7, 0);
        HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
        HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 6, 0);
        HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    }
    else if (hcan->Instance == CAN2)
    {
        __HAL_RCC_CAN1_CLK_ENABLE();
        __HAL_RCC_CAN2_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_13;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF9_CAN2;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

        HAL_NVIC_SetPriority(CAN2_TX_IRQn, 7, 0);
        HAL_NVIC_EnableIRQ(CAN2_TX_IRQn);
        HAL_NVIC_SetPriority(CAN2_RX0_IRQn, 6, 0);
        HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
    }
}

HAL_StatusTypeDef CAN::Transmit(const uint32_t ID, const uint8_t* const pData, const uint8_t len)
{
    if (pData == nullptr ||
        len > 8 ||
        ID > 0x7FF ||
        TxMutex == nullptr ||
        hcan.Instance == nullptr)
    {
        return HAL_ERROR;
    }

    // 未取得发送锁时立即返回，不修改共享发送结构。
    if (xSemaphoreTake(TxMutex, 0) != pdTRUE)
    {
        return HAL_BUSY;
    }

    /* 选一个空邮箱前，先回收“发送卡住超过 5 ms”的旧请求（例如总线暂时无 ACK）。 */
    CAN_TypeDef* const regs = hcan.Instance;
    const TickType_t now_tick = xTaskGetTickCount();
    const TickType_t mailbox_timeout_ticks = pdMS_TO_TICKS(5);
    uint32_t tsr = regs->TSR;
    uint32_t abort_mask = 0U;
    for (unsigned int i = 0; i < 3U; ++i)
    {
        const uint32_t tme_bit = (uint32_t)(CAN_TSR_TME0 << i);
        if (!tx_mailbox_busy[i])
        {
            continue;
        }
        if ((tsr & tme_bit) != 0U)
        {
            tx_mailbox_busy[i] = false; /* 已成功发出 */
        }
        else if ((TickType_t)(now_tick - tx_mailbox_tick[i]) >= mailbox_timeout_ticks)
        {
            /* ABRQ0=bit7, ABRQ1=bit15, ABRQ2=bit23：终止自动重传请求，释放邮箱。 */
            abort_mask |= (uint32_t)(CAN_TSR_ABRQ0 << (8U * i));
            tx_mailbox_busy[i] = false;
            tx_abort_count++;
        }
    }
    if (abort_mask != 0U)
    {
        regs->TSR |= abort_mask;
        tsr = regs->TSR;
    }

    /* 三个都忙时直接返回 HAL_BUSY，本周期不发送，绝不阻塞任务。 */
    uint32_t mailbox_index = 3U;
    if ((tsr & CAN_TSR_TME0) != 0U) mailbox_index = 0U;
    else if ((tsr & CAN_TSR_TME1) != 0U) mailbox_index = 1U;
    else if ((tsr & CAN_TSR_TME2) != 0U) mailbox_index = 2U;

    if (mailbox_index >= 3U)
    {
        xSemaphoreGive(TxMutex);
        return HAL_BUSY;
    }

    CAN_TxMailBox_TypeDef* const mailbox = &regs->sTxMailBox[mailbox_index];
    /* 标准数据帧：IDE=0、RTR=0，StdId 位于 TIR[31:21]；未用字节补 0。 */
    mailbox->TIR = ((ID & 0x7FFU) << 21);
    mailbox->TDTR = (uint32_t)(len & 0x0FU);
    mailbox->TDLR = (len > 0U ? ((uint32_t)pData[0]) : 0U) |
                    (len > 1U ? ((uint32_t)pData[1] << 8) : 0U) |
                    (len > 2U ? ((uint32_t)pData[2] << 16) : 0U) |
                    (len > 3U ? ((uint32_t)pData[3] << 24) : 0U);
    mailbox->TDHR = (len > 4U ? ((uint32_t)pData[4]) : 0U) |
                    (len > 5U ? ((uint32_t)pData[5] << 8) : 0U) |
                    (len > 6U ? ((uint32_t)pData[6] << 16) : 0U) |
                    (len > 7U ? ((uint32_t)pData[7] << 24) : 0U);
    __DMB();
    mailbox->TIR |= CAN_TI0R_TXRQ;
    tx_mailbox_busy[mailbox_index] = true;
    tx_mailbox_tick[mailbox_index] = now_tick;
    const HAL_StatusTypeDef result = HAL_OK;

    xSemaphoreGive(TxMutex);

    return result;
}
uint32_t error = 0;
static void RearmCanRx(CAN_HandleTypeDef* hcan)
{
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_FMP0);
    if (HAL_CAN_Receive_IT(hcan, CAN_FIFO0) != HAL_OK) {
        if (hcan == &can1.hcan) can1.RecoverRx();
        else if (hcan == &can2.hcan) can2.RecoverRx();
    }
}

void HAL_CAN_RxCpltCallback(CAN_HandleTypeDef* hcan)
{
    uint32_t stdid = hcan->pRxMsg->StdId;
    uint8_t* d = hcan->pRxMsg->Data;

    // ========== CAN1 ==========
    if (hcan == &can1.hcan)
    {
        ++can1.rx_count;
        if (hcan->pRxMsg->IDE == CAN_ID_STD &&
            hcan->pRxMsg->RTR == CAN_RTR_DATA &&
            hcan->pRxMsg->DLC == 8 &&
            stdid >= 0x201 &&
            stdid <= 0x208)
        {
            uint32_t idx = stdid - 0x201;
            memcpy(can1.data[idx], d, 8);
            can1.feedback_tick[idx] = xTaskGetTickCountFromISR();
            can1.feedback_received[idx] = true;
        }

        RearmCanRx(hcan);
        return;
    }

    // ========== CAN2 ==========
    if (hcan == &can2.hcan)
    {
        ++can2.rx_count;
        error = HAL_CAN_GetError(&can2.hcan);
        // 双板通信：0x312/0x313/0x314/0x316 由 board_comm 环形队列交给 ControlTask 处理，
        // 不能再落入下面按 Byte0 低四位猜测 DM 电机 ID 的旧逻辑。
        if (hcan->pRxMsg->IDE == CAN_ID_STD &&
            hcan->pRxMsg->RTR == CAN_RTR_DATA &&
            (stdid == BOARD_CAN_ID_CHASSIS_MOTION ||
             stdid == BOARD_CAN_ID_GIMBAL_STATE ||
             stdid == BOARD_CAN_ID_REFEREE_POWER ||
             stdid == BOARD_CAN_ID_RC_RAW))
        {
            BoardComm_OnRxFrame(stdid, d, static_cast<uint8_t>(hcan->pRxMsg->DLC), true,
                                static_cast<uint32_t>(xTaskGetTickCountFromISR()));

            RearmCanRx(hcan);
            return;
        }
#if BOARD_COMM_ENABLED
        // 双板模式下 CAN2 仅接收板间帧；即使滤波器未挡住（如长度/IDE 异常）也不能落入旧 DM 解析。
        RearmCanRx(hcan);
        return;
#endif
        // 保留 IMU/XUC 的 CAN 转发接口（当前改为串口方案，暂不启用）
        // if (stdid == 0x99 && hcan->pRxMsg->DLC == 8)
        // {
        //     if (g_imu_can_queue != NULL)
        //     {
        //         CanRxMsg_t m;
        //         m.id = stdid;
        //         m.dlc = hcan->pRxMsg->DLC;
        //         memcpy(m.data, d, 8);
        //
        //         BaseType_t hpw = pdFALSE;
        //         xQueueSendFromISR(g_imu_can_queue, &m, &hpw);
        //         portYIELD_FROM_ISR(hpw);
        //     }
        //
        //     __HAL_CAN_ENABLE_IT(hcan, CAN_IT_FMP0);
        //     HAL_CAN_Receive_IT(hcan, CAN_FIFO0);
        //     return;
        // }
        // if (stdid == 0x98 && hcan->pRxMsg->DLC == 8)
        // {
        //     if (g_xuc_can_queue != NULL)
        //     {
        //         CanRxMsg_t m;
        //         m.id = stdid;
        //         m.dlc = hcan->pRxMsg->DLC;
        //         memcpy(m.data, d, 8);
        //
        //         BaseType_t hpw = pdFALSE;
        //         xQueueSendFromISR(g_xuc_can_queue, &m, &hpw);
        //         portYIELD_FROM_ISR(hpw);
        //     }
        //
        //     __HAL_CAN_ENABLE_IT(hcan, CAN_IT_FMP0);
        //     HAL_CAN_Receive_IT(hcan, CAN_FIFO0);
        //     return;
        // }
        uint8_t motor_id = ResolveDmMotorId(d);

        can2_dm_last_stdid = stdid;
        can2_dm_last_d0 = d[0];
        can2_dm_last_motor_id = motor_id;

        if (motor_id >= 1 && motor_id <= 5) {
            can2_dm_cnt[motor_id]++;
            memcpy(can2.jointidata[motor_id - 1], d, 8);
        }

        if (stdid >= 0x201) {
            uint32_t idx = stdid - 0x201;
                if (idx < 12) {
                    memcpy(can2.data[idx], d, 8);
                }
            }
        

        RearmCanRx(hcan);
        return;
    }

    RearmCanRx(hcan);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef* hcan)
{
    if (hcan == &can1.hcan) {
        can1.RecoverRx();
    } else if (hcan == &can2.hcan) {
        can2.RecoverRx();
    }
}

extern "C" void CAN1_TX_IRQHandler() { HAL_CAN_IRQHandler(&can1.hcan); }
extern "C" void CAN1_RX0_IRQHandler() { HAL_CAN_IRQHandler(&can1.hcan); }
extern "C" void CAN2_TX_IRQHandler() { HAL_CAN_IRQHandler(&can2.hcan); }
extern "C" void CAN2_RX0_IRQHandler() { HAL_CAN_IRQHandler(&can2.hcan); }
