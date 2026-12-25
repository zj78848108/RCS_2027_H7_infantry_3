#include "label.h"
#include "taskslist.h"
#include "can.h"
#include "motor.h"
#include "imu.h"
#include "RC.h"
#include "tim.h"
#include "control.h"
#include "led.h"
#include "delay.h"
#include "HTmotor.h"
#include "UI.h"
#include "Power_limit.h"
#include "supercap.h"
#include "judgement.h"
#include "xuc_can.h"
#include "Heat_limit.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include <cstring>
#include "board_comm.h"

namespace
{
	struct TASK_HEARTBEAT
	{
		TickType_t last_tick = 0;
		bool received = false;
	};

	TASK_HEARTBEAT chassis_control_heartbeat{};
	TASK_HEARTBEAT can1_motor_heartbeat{};
}

extern float Kp = 10;
extern float Kd = 0.6;
extern int start_flag;
#define CTRL_PERIOD_MS          10      // 控制周期，可按实际循环频率调整
#define JAM_CURRENT_THRESHOLD   9000    // 卡弹电流阈值，需结合实机调参
#define JAM_DETECT_TIME_MS      1500    // 超阈值持续该时间后判定卡弹
#define JAM_BACK_TIME_MS        2100    // 卡弹后反转持续时间
// 1 HAL, 2 clock ready, 3/4 CAN setup, 5 scheduler, 6 tasks, 7 RX armed.
volatile uint32_t g_boot_stage = 0;
volatile bool g_can_tx_started = false;

void TASK::Init()
{
   // 创建启动任务并启动调度器
	const BaseType_t created = xTaskCreate((TaskFunction_t)start_task,            // Task entry
        (const char*)"start_task",          // 任务入口
		(uint16_t)START_STK_SIZE,        // 任务名
		(void*)NULL,                  // 栈大小
		(UBaseType_t)START_TASK_PRIO,       // 参数
		(TaskHandle_t*)&StartTask_Handler);   // 任务句柄
	if (created != pdPASS) {
		g_boot_stage = 0xE0;
		return;
	}
	vTaskStartScheduler();
	g_boot_stage = 0xEF; // Scheduler returned unexpectedly.
}

/*
创建所有应用任务
*/
void start_task(void* pvParameters)
{
	g_boot_stage = 6;
	taskENTER_CRITICAL();           // 进入临界区
	// 创建各任务

	xTaskCreate((TaskFunction_t)ArmTask,
		(const char*)"ArmTask",
		(uint16_t)LED_STK_SIZE,
		(void*)NULL,
		(UBaseType_t)LED_TASK_PRIO,
		(TaskHandle_t*)&LedTask_Handler);

	xTaskCreate((TaskFunction_t)DecodeTask,
		(const char*)"DecodeTask",
		(uint16_t)DECODE_STK_SIZE,
		(void*)NULL,
		(UBaseType_t)DECODE_TASK_PRIO,
		(TaskHandle_t*)&DecodeTask_Handler);

	xTaskCreate((TaskFunction_t)MotorUpdateTask,
		(const char*)"MotorUpdateTask",
		(uint16_t)MOTOR_STK_SIZE,
		(void*)NULL,
		(UBaseType_t)MOTOR_TASK_PRIO,
		(TaskHandle_t*)&MotorTask_Handler);

	const BaseType_t tx_created = xTaskCreate((TaskFunction_t)CanTransimtTask,
		(const char*)"CanTransimtTask",
		(uint16_t)CANTX_STK_SIZE,
		(void*)NULL,
		(UBaseType_t)CANTX_TASK_PRIO,
		(TaskHandle_t*)&CanTxTask_Handler);

	if (tx_created != pdPASS) g_boot_stage = 0xE3;
	configASSERT(tx_created == pdPASS);

	const BaseType_t control_created = xTaskCreate(
		ControlTask,
		"ControlTask",
		CONTROL_STK_SIZE,
		nullptr,
		CONTROL_TASK_PRIO,
		&ControlTask_Handler);

	if (control_created != pdPASS) g_boot_stage = 0xE4;
	configASSERT(control_created == pdPASS);

	xTaskCreate((TaskFunction_t)UiSendTask,
		(const char*)"UiSendTask",
		(uint16_t)UISEND_STK_SIZE,
		(void*)NULL,
		(UBaseType_t)UISEND_TASK_PRIO,
		(TaskHandle_t*)&UiSendTask_Handler);

	taskEXIT_CRITICAL();
	can1.StartRx();
	can2.StartRx();
	g_boot_stage = (can1.rx_status != HAL_OK) ? 0xE5 :
	               (can2.rx_status != HAL_OK) ? 0xE6 : 7;
	vTaskDelete(nullptr);
}
int CNT = 0;
int CNT_1 = 0;
int CNT_2 = 0;
void MotorUpdateTask(void* pvParameters)
{
	TickType_t xlastWakeTime = xTaskGetTickCount();

	uint8_t feedback_data[CAN1_MOTOR_NUM][8]{};
	TickType_t feedback_tick[CAN1_MOTOR_NUM]{};
	bool feedback_received[CAN1_MOTOR_NUM]{};

	while (1)
	{

		taskENTER_CRITICAL();

		for (unsigned int i = 0; i < CAN1_MOTOR_NUM; ++i)
		{
			std::memcpy(feedback_data[i], can1.data[i], 8);
			feedback_tick[i] = can1.feedback_tick[i];
			feedback_received[i] = can1.feedback_received[i];
		}

		taskEXIT_CRITICAL();

		const TickType_t current_tick = xTaskGetTickCount();
		const TickType_t timeout_ticks = pdMS_TO_TICKS(50);

		for (int i = 0; i < CAN1_MOTOR_NUM; ++i) {
			if (!feedback_received[i] || 
				static_cast<TickType_t>(current_tick - feedback_tick[i]) > timeout_ticks) {
				can1_motor[i].ClearOutput(can1.temp_data);
				continue;
			}
			can1_motor[i].Ontimer(feedback_data, can1.temp_data);
			can1_motor[i].MarkFeedbackReceived(feedback_tick[i]);
		}

		taskENTER_CRITICAL();
		can1_motor_heartbeat.last_tick = xTaskGetTickCount();
		can1_motor_heartbeat.received = true;
		taskEXIT_CRITICAL();

		// 更新 can2 上的电机
		//for (auto& motor : can2_motor)motor.Ontimer(can2.data, can2.temp_data);

		//powerLimiter.ApplyToMotors(can1);

  //      for (int i = 0; i < 3; ++i) {             // 解算前 3 个关节（ID1~ID3）
		//	DMmotor[i].State_Decode(can2, can2.jointidata);
		//	DMmotor[i].DMmotor_Ontimer(can2, DMmotor[i].Kp, DMmotor[i].Kd, can2.jointpdata[i]);
		//}

		CNT_1++;

		vTaskDelayUntil(&xlastWakeTime, pdMS_TO_TICKS(2));// 任务周期 2ms
	}
}

void CanTransimtTask(void* pvParameters)
{
	g_can_tx_started = true;
	(void)pvParameters;

	// board_comm_config.h 中的零输出测试开关独立于运行时安全联锁。
	constexpr bool zero_output_test = (BOARD_ZERO_OUTPUT_TEST != 0);

	uint8_t tx_data[16]{};

	// 可在调试器中观察。
	static volatile uint32_t fail_count_1ff = 0;
	static volatile uint32_t fail_count_200 = 0;

	static volatile HAL_StatusTypeDef status_1ff = HAL_OK;
	static volatile HAL_StatusTypeDef status_200 = HAL_OK;

	TickType_t last_wake_tick = xTaskGetTickCount();
	const TickType_t period_ticks = pdMS_TO_TICKS(5);

	while (true)
	{

		// 取得本周期完整快照，避免发送时读取正在变化的缓冲区。
		TASK_HEARTBEAT control_snapshot{};
		TASK_HEARTBEAT motor_snapshot{};

		taskENTER_CRITICAL();

		std::memcpy(tx_data, can1.temp_data, sizeof(tx_data));
		control_snapshot = chassis_control_heartbeat;
		motor_snapshot = can1_motor_heartbeat;

		taskEXIT_CRITICAL();

		const TickType_t now_tick = xTaskGetTickCount();

		// 暂定允许间隔 10 ms，相当于五个正常控制周期。
		const TickType_t heartbeat_timeout = pdMS_TO_TICKS(10);

		if (zero_output_test || BoardComm_OutputInhibited() ||
			!control_snapshot.received || !motor_snapshot.received ||
			static_cast<TickType_t>(now_tick - control_snapshot.last_tick) > heartbeat_timeout ||
			static_cast<TickType_t>(now_tick - motor_snapshot.last_tick) > heartbeat_timeout)
		{
			std::memset(tx_data, 0, sizeof(tx_data));
		}

		// 后四个槽位：转向电机。
		status_1ff = can1.Transmit(0x1FF, tx_data + 8);
		if (status_1ff != HAL_OK)
		{
			++fail_count_1ff;
		}

		// 前四个槽位：驱动电机。
		status_200 = can1.Transmit(0x200, tx_data);
		if (status_200 != HAL_OK)
		{
			++fail_count_200;
		}

		// CAN2 双板反馈：0x311 每 10 ms，0x315 每 20 ms；不占用 CAN1 电机总线。
		BoardComm_ServiceTx(static_cast<uint32_t>(now_tick));

        // 单次循环完成全部发送
		/*DMmotor[0].DMmotor_transmit();
		DMmotor[1].DMmotor_transmit();
		DMmotor[2].DMmotor_transmit();*/
		/*can1.Transmit(0x1ff, can1.temp_data + 8);
		can2.Transmit(0x1ff, can2.temp_data + 8);

		can1.Transmit(0x200, can1.temp_data);
		can2.Transmit(0x200, can2.temp_data);*/
		
		vTaskDelayUntil(&last_wake_tick, period_ticks);
	}
}

uint8_t flag_shoot = 0;
void ControlTask(void* pvParameters)
{
	(void)pvParameters;

	TickType_t last_wake_tick = xTaskGetTickCount();
	const TickType_t period_ticks = pdMS_TO_TICKS(2);

	while (true)
	{
		
		const float judgeLimit = static_cast<float>(judgement.data.robot_status_t.chassis_power_limit);

		if (flag_shoot==1) {
			powerLimiter.SetMaxPower(judgeLimit + 150.0f);
		}
		else if (flag_shoot == 2) {
			powerLimiter.SetMaxPower(judgeLimit - 10.0f);
		}
		else {
			powerLimiter.SetMaxPower(judgeLimit);
		}

	#if BOARD_COMM_ENABLED
		// 双板模式：底盘只认 H7 指令；本地 SBUS/旧单板遥控路径不参与底盘控制。
		const uint32_t board_now_ms = static_cast<uint32_t>(xTaskGetTickCount());
		BoardComm_Poll(board_now_ms);
		ctrl.chassis.UpdateFromBoard(BoardComm_Output());
	#else
		xuc.Encode();
		rc.Decode(); // 与底盘控制在同一任务读取本周期的遥控输入。
		rc.Update();

		ctrl.chassis.Update();
	#endif

		taskENTER_CRITICAL();
		chassis_control_heartbeat.last_tick = xTaskGetTickCount();
		chassis_control_heartbeat.received = true;
		taskEXIT_CRITICAL();

	#if !BOARD_COMM_ENABLED
		ctrl.pantile.Update();
		ctrl.shooter.Update();
	#endif

		vTaskDelayUntil(&last_wake_tick, period_ticks);
	}
}




void DecodeTask(void* pvParameters)
{
	while (true)
	{
		supercap.decode();
		judgement.BuffData();
		judgement.GetData();
		xuc.Decode();
		vTaskDelay(1);
	}
}

// 优先级 2 —— UI 发送 + 超级电容编码，不受低优先级 CAN 操作阻塞
void UiSendTask(void* pvParameters)
{
	static uint8_t b_last = 0;

	while (true)
	{
		supercap.encode();

		if (rc.pc.B == 1 && b_last == 0) {
			rc.judement_start = true;
			ui.count = 0;
			ui.graphInit = 0;
		}
		b_last = rc.pc.B;

		if (rc.judement_start) {
			judgement.SendData();
		}

	#if !BOARD_COMM_ENABLED
		// --------------------- G键达妙直接发使能（CAN2 在双板模式下专用于 H7 通信，禁止旧 DM 发送） ----------------------
		if (rc.pc.G == 1 && rc.g_last == 0)
		{
			rc.g_toggle = !rc.g_toggle;
		}
		rc.g_last = rc.pc.G;

		if (rc.g_toggle) {
			for (uint32_t i = 0; i < 3; ++i) {
				DMmotor[i].Motor_Start(can2, DMmotor[i].GetControlStdId());
			}
		}
	#endif

		vTaskDelay(30);
	}
}

// 优先级 1 —— DM 电机使能，可能阻塞在 CAN 发送（被 UiSendTask 抢占）
void ArmTask(void* pvParameters)
{
	static uint8_t enable_key_last = 0;
	static uint8_t dm_reenable_pending = 0;
	static uint8_t dm_reenable_retry = 0;
	static TickType_t dm_reenable_tick = 0;

	while (true)
	{
	#if BOARD_COMM_ENABLED
		// CAN2 已分配给 H7 双板通信，不再在该总线上执行旧达妙电机重使能流程。
		vTaskDelay(30);
		continue;
	#else
		const uint8_t enable_key_pressed = (rc.pc.CTRL == 1 || rc.rc.custom_key_l == 1) ? 1U : 0U;
		const TickType_t now = xTaskGetTickCount();

		if (enable_key_pressed == 1 && enable_key_last == 0) {
			ctrl.init_DM = 0;
			dm_reenable_pending = 1;
			dm_reenable_retry = 0;
			dm_reenable_tick = now + pdMS_TO_TICKS(800);
		}

		if (dm_reenable_pending == 1 && now >= dm_reenable_tick) {
			uint8_t has_fault = 0;
			uint8_t need_start = 0;

			for (uint32_t i = 0; i < 3; ++i) {
				const uint8_t err = DMmotor[i].err;
				if (err >= 8) {
					has_fault = 1;
					DMmotor[i].CanComm_ControlCmd(can2, CMD_CLEAR_MODE, DMmotor[i].GetControlStdId());
				} else if (err == 0) {
					need_start = 1;
				}
			}

			if (has_fault == 0) {
				for (uint32_t i = 0; i < 3; ++i) {
					if (DMmotor[i].err == 0) {
						DMmotor[i].Motor_Start(can2, DMmotor[i].GetControlStdId());
					}
				}
			}

			if (dm_reenable_retry == 0) {
				ctrl.init_DM = 1;
			}

			dm_reenable_retry++;
			if ((has_fault == 0 && need_start == 0) || dm_reenable_retry >= 20) {
				dm_reenable_pending = 0;
			} else {
				dm_reenable_tick = now + pdMS_TO_TICKS(100);
			}
		}

		enable_key_last = enable_key_pressed;
		vTaskDelay(30);
	#endif
	}
}




