// 执行从 taskslist.cpp 提取的实际发送函数；不运行硬件和 RTOS。
#include "../STM32F405/can.h"
#include "../STM32F405/board_comm.h"
#include "FreeRTOS.h"
#include "task.h"
#include <array>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

CAN can1;
volatile bool g_can_tx_started = false;
static TickType_t test_now = 1000;
static bool test_zero_output = false;
static bool test_board_output_inhibited = false;
static uint32_t test_status_tx_calls = 0;
static unsigned int critical_depth = 0;
static bool change_shared_output_after_first_send = false;
struct SentFrame { uint32_t id; std::array<uint8_t, 8> data; };
static std::vector<SentFrame> sent_frames;
static HAL_StatusTypeDef first_send_status = HAL_OK;
struct EndOfCycle {};

static void Check(bool condition, const char* expression)
{
    if (!condition) throw std::runtime_error(expression);
}
#define CHECK(expression) Check((expression), #expression)

extern "C" TickType_t xTaskGetTickCount(void) { return test_now; }
extern "C" void vPortEnterCritical(void) { ++critical_depth; }
extern "C" void vPortExitCritical(void)
{
    CHECK(critical_depth > 0);
    --critical_depth;
}
extern "C" void vTaskDelayUntil(TickType_t* const previous, const TickType_t period)
{
    CHECK(critical_depth == 0);
    CHECK(*previous == test_now);
    CHECK(period == pdMS_TO_TICKS(2));
    throw EndOfCycle{}; // 在实际函数完成一轮发送后结束无限循环。
}
HAL_StatusTypeDef CAN::Transmit(const uint32_t id, const uint8_t* const data, const uint8_t size)
{
    CHECK(critical_depth == 0); // 发送绝不能位于临界区内。
    CHECK(size == 8 && data != nullptr);
    SentFrame frame{};
    frame.id = id;
    std::memcpy(frame.data.data(), data, size);
    sent_frames.push_back(frame);
    if (sent_frames.size() == 1 && change_shared_output_after_first_send) {
        std::memset(can1.temp_data, 0xEE, sizeof(can1.temp_data));
    }
    return sent_frames.size() == 1 ? first_send_status : HAL_OK;
}

// 主机替身：真实的 CAN2 状态帧发送在 board_comm.cpp 中，另由固件 ARM 构建与协议测试覆盖。
bool BoardComm_OutputInhibited(void) { return test_board_output_inhibited; }
void BoardComm_ServiceTx(uint32_t) { ++test_status_tx_calls; }

// 脚本自动从生产文件生成，唯一替换点是测试副本的零输出开关。
#include "can1_transmit_task_under_test.h"

static void Reset()
{
    test_now = 1000;
    test_zero_output = false;
    test_board_output_inhibited = false;
    test_status_tx_calls = 0;
    critical_depth = 0;
    change_shared_output_after_first_send = false;
    first_send_status = HAL_OK;
    sent_frames.clear();
    chassis_control_heartbeat = TASK_HEARTBEAT{};
    can1_motor_heartbeat = TASK_HEARTBEAT{};
    for (unsigned int i = 0; i < sizeof(can1.temp_data); ++i) {
        can1.temp_data[i] = static_cast<uint8_t>(i + 1);
    }
}
static void MarkBoth(TickType_t tick)
{
    chassis_control_heartbeat.last_tick = tick;
    chassis_control_heartbeat.received = true;
    can1_motor_heartbeat = chassis_control_heartbeat;
}
static void RunCycle(bool expect_zero)
{
    try { CanTransimtTask(nullptr); }
    catch (const EndOfCycle&) {}
    CHECK(sent_frames.size() == 2);
    CHECK(sent_frames[0].id == 0x1FF);
    CHECK(sent_frames[1].id == 0x200);
    CHECK(critical_depth == 0);
    for (unsigned int i = 0; i < 8; ++i) {
        CHECK(sent_frames[0].data[i] == (expect_zero ? 0 : i + 9));
        CHECK(sent_frames[1].data[i] == (expect_zero ? 0 : i + 1));
    }
}
static void TestStartupNeedsBothHeartbeats()
{
    RunCycle(true);
    Reset(); MarkBoth(test_now); chassis_control_heartbeat.received = false;
    RunCycle(true);
    Reset(); MarkBoth(test_now); can1_motor_heartbeat.received = false;
    RunCycle(true);
}
static void TestFreshOutputAndSlotMapping()
{
    MarkBoth(test_now);
    RunCycle(false);
}
static void TestEachHeartbeatTimeout()
{
    MarkBoth(test_now);
    chassis_control_heartbeat.last_tick = test_now - pdMS_TO_TICKS(10) - 1;
    RunCycle(true);
    Reset(); MarkBoth(test_now);
    can1_motor_heartbeat.last_tick = test_now - pdMS_TO_TICKS(10) - 1;
    RunCycle(true);
}
static void TestTenMillisecondBoundary()
{
    MarkBoth(test_now - pdMS_TO_TICKS(10));
    RunCycle(false);
}
static void TestTickZeroIsValidAfterUpdate()
{
    test_now = pdMS_TO_TICKS(10);
    MarkBoth(0);
    RunCycle(false);
}
static void TestHeartbeatClockWrap()
{
    const TickType_t maximum = std::numeric_limits<TickType_t>::max();
    MarkBoth(maximum - 4);
    test_now = 5; // 回绕后相隔 10 tick。
    RunCycle(false);
    sent_frames.clear();
    test_now = 6;
    RunCycle(true);
}
static void TestZeroModeOverridesFreshOutput()
{
    MarkBoth(test_now);
    test_zero_output = true;
    RunCycle(true);
}
static void TestBoardInhibitForcesZeroEvenWhenBenchOutputAllowed()
{
    MarkBoth(test_now);
    test_board_output_inhibited = true;
    RunCycle(true);
    CHECK(test_status_tx_calls == 1);
}
static void TestTwoFramesUseOneSnapshot()
{
    MarkBoth(test_now);
    change_shared_output_after_first_send = true;
    RunCycle(false);
}
static void TestFirstFrameFailureStillAttemptsSecond()
{
    const HAL_StatusTypeDef failures[] = {HAL_ERROR, HAL_BUSY, HAL_TIMEOUT};
    for (HAL_StatusTypeDef status : failures) {
        Reset(); MarkBoth(test_now);
        first_send_status = status;
        RunCycle(false);
    }
}

int main()
{
    const struct Test { const char* name; void (*run)(); } tests[] = {
        {"can1_startup_needs_both_heartbeats", TestStartupNeedsBothHeartbeats},
        {"can1_fresh_output_and_slot_mapping", TestFreshOutputAndSlotMapping},
        {"can1_each_heartbeat_timeout_sends_zero", TestEachHeartbeatTimeout},
        {"can1_ten_millisecond_boundary", TestTenMillisecondBoundary},
        {"can1_tick_zero_valid_after_update", TestTickZeroIsValidAfterUpdate},
        {"can1_heartbeat_clock_wrap", TestHeartbeatClockWrap},
        {"can1_zero_mode_overrides_fresh_output", TestZeroModeOverridesFreshOutput},
        {"can1_board_inhibit_forces_zero_output", TestBoardInhibitForcesZeroEvenWhenBenchOutputAllowed},
        {"can1_two_frames_use_one_snapshot", TestTwoFramesUseOneSnapshot},
        {"can1_first_failure_still_attempts_second", TestFirstFrameFailureStillAttemptsSecond}
    };
    unsigned int passed = 0, failed = 0;
    for (const auto& test : tests) {
        try {
            Reset(); test.run(); ++passed;
            std::cout << "[PASS] " << test.name << '\n';
        } catch (const std::exception& error) {
            ++failed;
            std::cerr << "[FAIL] " << test.name << ": " << error.what() << '\n';
        }
    }
    std::cout << "Summary: " << passed << " passed, " << failed << " failed\n";
    return failed == 0 ? 0 : 1;
}
