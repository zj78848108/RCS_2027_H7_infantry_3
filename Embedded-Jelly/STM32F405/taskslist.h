#pragma once
#include "FreeRTOS.h"
#include "task.h"


extern volatile uint32_t g_boot_stage;
extern volatile bool g_can_tx_started;

class TASK
{
public:
	void Init();
	bool led_flag = false;
	uint32_t counter;
	static constexpr bool ShouldAutoAimFire(bool autoAimMode, bool autoShootEnabled,
		uint8_t fireCommand)
	{
		return autoAimMode && autoShootEnabled && fireCommand == 1;
	}
private:

};
void start_task(void* pvParameters);
void CanTransimtTask(void* pvParameters);
void ArmTask(void* pvParameters);
void DecodeTask(void* pvParameters);
void MotorUpdateTask(void* pvParameters);
void ControlTask(void* pvParameters);
void UiSendTask(void* pvParameters);

extern TASK task;

static_assert(TASK::ShouldAutoAimFire(true, true, 1),
	"auto-aim shoot mode must accept the upper-computer fire command");
static_assert(!TASK::ShouldAutoAimFire(true, false, 1),
	"auto-aim-only mode must reject the upper-computer fire command");
static_assert(!TASK::ShouldAutoAimFire(true, true, 0),
	"auto-aim shoot mode must not fire without an upper-computer command");
