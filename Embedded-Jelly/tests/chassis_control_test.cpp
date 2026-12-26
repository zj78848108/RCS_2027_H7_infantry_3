// 主机控制层测试：调用真实 CONTROL::CHASSIS::Update 和真实运动学实现。
// 使用真实 Motor 对象保存反馈和目标，不运行 HAL、RTOS 或电机发送任务。
#include "../STM32F405/control.h"
#include "../STM32F405/RC.h"
#include "../STM32F405/HTmotor.h"
#include "../STM32F405/xuc_can.h"
#include "../STM32F405/Heat_limit.h"
#include "../STM32F405/judgement.h"
#include <array>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <new>
#include <sstream>
#include <stdexcept>

CONTROL ctrl;
RC rc;
PARAMETER para;
XUC xuc;
CAN can2;
Judgement judgement;

// 仅替换主机测试中的 RTOS 时钟，时间戳与新鲜度判断仍使用真实 Motor 实现。
static TickType_t test_tick = 1000;
extern "C" TickType_t xTaskGetTickCount(void)
{
    return test_tick;
}
DMMOTOR DMmotor[5] = {
    DMMOTOR(1, POS_DM), DMMOTOR(2, POS_DM), DMMOTOR(3, POS_DM),
    DMMOTOR(4, POS_DM), DMMOTOR(5, POS_DM)
};
Motor can1_motor[CAN1_MOTOR_NUM] = {
    Motor(M3508, SPD, chassis, ID1, PID()),
    Motor(M3508, SPD, chassis, ID2, PID()),
    Motor(M3508, SPD, chassis, ID3, PID()),
    Motor(M3508, SPD, chassis, ID4, PID()),
    Motor(M6020, POS, chassis, ID5, PID(), PID()),
    Motor(M6020, POS, chassis, ID6, PID(), PID()),
    Motor(M6020, POS, chassis, ID7, PID(), PID()),
    Motor(M6020, POS, chassis, ID8, PID(), PID())
};
Motor can2_motor[CAN2_MOTOR_NUM] = {
    Motor(M3508, SPD_SHOOT, shooter, ID1, PID()),
    Motor(M3508, SPD_SHOOT, shooter, ID2, PID()),
    Motor(M6020, POS, pantile, ID5, PID(), PID())
};

// 仅满足 control.cpp 中其他机构函数的链接依赖；底盘测试不应调用它们。
// 若接入意外依赖了上位机，立即失败，而不是伪造有效的 IMU 数据。
bool XUC::ControlEnabled() const
{
    throw std::logic_error("chassis unexpectedly depends on XUC::ControlEnabled");
}
bool XUC::IMUDataValid() const
{
    throw std::logic_error("chassis unexpectedly depends on XUC::IMUDataValid");
}

// 只替换队列运输、串口初始化和临界区；解析、时间检查和控制使用真实实现。
struct TestRxQueue {
    std::array<uint8_t, UART_MAX_LEN> bytes{};
    bool available = false;
};
static TestRxQueue test_rx_queue;
static unsigned int critical_depth = 0;
static bool allow_uart_setup = false;
static UART::FRAME_FORMAT expected_uart_format = UART::FRAME_FORMAT::UART_8N1;

extern "C" QueueHandle_t xQueueGenericCreate(UBaseType_t length, UBaseType_t size, uint8_t type)
{
    if (length != 1 || size != UART_MAX_LEN || type != queueQUEUE_TYPE_BASE) {
        throw std::logic_error("unexpected UART queue layout");
    }
    return reinterpret_cast<QueueHandle_t>(&test_rx_queue);
}
extern "C" BaseType_t xQueueGenericReceive(QueueHandle_t queue, void* const output,
                                          TickType_t wait, const BaseType_t peek)
{
    if (queue != reinterpret_cast<QueueHandle_t>(&test_rx_queue) || output == nullptr ||
        wait != 0 || peek != pdFALSE || critical_depth == 0) {
        throw std::logic_error("RC must receive without waiting inside its critical section");
    }
    if (!test_rx_queue.available) return pdFAIL;
    std::memcpy(output, test_rx_queue.bytes.data(), UART_MAX_LEN);
    test_rx_queue.available = false;
    return pdPASS;
}
extern "C" void vPortEnterCritical(void)
{
    ++critical_depth;
}
extern "C" void vPortExitCritical(void)
{
    if (critical_depth == 0) throw std::logic_error("unbalanced critical section");
    --critical_depth;
}
UART& UART::Init(USART_TypeDef* instance, uint32_t baud, FRAME_FORMAT format)
{
    if (!allow_uart_setup || instance != USART3 || baud != 100000 || format != expected_uart_format) {
        throw std::logic_error("unexpected UART initialization");
    }
    return *this;
}
UART& UART::DMARxInit(const uint8_t* buffer, const uint32_t size)
{
    if (!allow_uart_setup || buffer != nullptr || size != UART_MAX_LEN) {
        throw std::logic_error("unexpected UART DMA initialization");
    }
    return *this;
}
static UART test_uart;
uint32_t DMMOTOR::GetControlStdId() const
{
    throw std::logic_error("input mapping unexpectedly accesses a DM motor");
}
void DMMOTOR::Motor_Start(CAN, uint32_t)
{
    throw std::logic_error("input mapping unexpectedly enables a DM motor");
}

namespace {
void Check(bool condition, const char* expression, int line)
{
    if (!condition) {
        std::ostringstream error;
        error << "line " << line << ": " << expression;
        throw std::runtime_error(error.str());
    }
}
#define CHECK(expression) Check((expression), #expression, __LINE__)

void Near(float actual, float expected)
{
    CHECK(std::isfinite(actual));
    if (std::fabs(actual - expected) > 0.01f) {
        std::ostringstream error;
        error << "expected " << expected << ", got " << actual;
        throw std::runtime_error(error.str());
    }
}

void ResetRemoteInput(RC::PROTOCOL protocol = RC::PROTOCOL::DBUS)
{
    // RC 的 PC 成员含 const 字段，使用公开构造函数重建，避免访问私有接收标志。
    rc.~RC();
    new (&rc) RC{};
    test_rx_queue = TestRxQueue{};
    test_uart.UartQueueHandler = reinterpret_cast<QueueHandle_t>(&test_rx_queue);
    test_uart.last_rx_tick = 0;
    test_uart.last_rx_size = 0;
    allow_uart_setup = true;
    expected_uart_format = protocol == RC::PROTOCOL::SBUS ? UART::FRAME_FORMAT::UART_8E2 : UART::FRAME_FORMAT::UART_8N1;
    rc.Init(&test_uart, USART3, 100000, protocol);
    allow_uart_setup = false;
}

void QueueRemoteFrame(const int16_t (&channels)[4], uint8_t switch0, uint8_t switch1,
                      TickType_t tick, uint32_t size = 18)
{
    test_rx_queue.bytes.fill(0);
    // 按协议连续写入四个 11 位通道，与被测解码函数的逐字节表达式独立。
    for (unsigned int channel = 0; channel < 4; ++channel) {
        const uint16_t raw = static_cast<uint16_t>(channels[channel] + 1024);
        for (unsigned int bit = 0; bit < 11; ++bit) {
            const unsigned int position = channel * 11 + bit;
            test_rx_queue.bytes[position / 8] |=
                static_cast<uint8_t>(((raw >> bit) & 1U) << (position % 8));
        }
    }
    test_rx_queue.bytes[5] |= static_cast<uint8_t>((switch0 & 3U) << 6);
    test_rx_queue.bytes[5] |= static_cast<uint8_t>((switch1 & 3U) << 4);
    test_uart.last_rx_tick = tick;
    test_uart.last_rx_size = size;
    test_rx_queue.available = true;
}

void ReceiveRemoteFrame(const int16_t (&channels)[4], uint8_t switch0 = MID,
                        uint8_t switch1 = DOWN, TickType_t tick = test_tick)
{
    QueueRemoteFrame(channels, switch0, switch1, tick);
    rc.Decode();
    CHECK(critical_depth == 0);
    CHECK(!test_rx_queue.available);
}

void RefreshRemoteInput(TickType_t tick = test_tick)
{
    const int16_t neutral[4]{};
    ReceiveRemoteFrame(neutral, MID, DOWN, tick);
}

void QueueSbusFrame(const uint16_t (&channels)[16], TickType_t tick)
{
    test_rx_queue.bytes.fill(0);
    test_rx_queue.bytes[0] = 0x0F;
    for (unsigned int channel = 0; channel < 16; ++channel) {
        for (unsigned int bit = 0; bit < 11; ++bit) {
            const unsigned int position = channel * 11 + bit;
            test_rx_queue.bytes[1 + position / 8] |=
                static_cast<uint8_t>(((channels[channel] >> bit) & 1U) << (position % 8));
        }
    }
    test_uart.last_rx_tick = tick;
    test_uart.last_rx_size = 25;
    test_rx_queue.available = true;
}

// Fixture angles are relative to straight ahead. Apply LF/RF/RB/LB offsets
// (ID6/5/7/8) independently of the production kinematics.
static float SteerCount(unsigned int module, float relative)
{
    constexpr float zero[] = {340.f, 7161.f, 4388.f, 7195.f};
    // Positive steering angles decrease the encoder count on all four modules.
    return std::fmod(zero[module] - relative + 8192.f, 8192.f);
}

static int DriveSign(unsigned int module)
{
    constexpr int signs[] = {-1, 1, -1, -1};
    return signs[module];
}

struct Fixture {
    // 全局基准对象从不记录反馈；每例复制，保证接收标志不在测试间泄漏。
    Motor motors[CAN1_MOTOR_NUM] = {
        can1_motor[0], can1_motor[1], can1_motor[2], can1_motor[3],
        can1_motor[4], can1_motor[5], can1_motor[6], can1_motor[7]
    };

    explicit Fixture(bool mark_feedback = true, bool receive_remote = true)
    {
        test_tick = 1000;
        ResetRemoteInput();
        if (receive_remote) RefreshRemoteInput();
        ctrl.chassis = CONTROL::CHASSIS{};
        ctrl.mode = CONTROL::PC;
        ctrl.pantile_motor[CONTROL::PANTILE::YAW] = nullptr;
        rc.rc.pause_key = 0;
        for (unsigned int i = 0; i < 8; ++i) {
            ctrl.chassis_motor[i] = &motors[i];
            motors[i].setspeed = 999;
            motors[i].setangle = 777.f;
            motors[i].angle[now] = i < 4 ? 0.f : SteerCount(i - 4, 0.f);
            if (mark_feedback) motors[i].MarkFeedbackReceived(test_tick);
        }
    }

    ~Fixture()
    {
        for (auto& motor : ctrl.chassis_motor) motor = nullptr;
    }

    void CheckStopped() const
    {
        for (unsigned int i = 0; i < 4; ++i) {
            if (ctrl.chassis_motor[i] != nullptr) CHECK(motors[i].setspeed == 0);
            Near(motors[4 + i].setangle, 777.f);
        }
        CHECK(ctrl.chassis.speedx == 0.f);
        CHECK(ctrl.chassis.speedy == 0.f);
        CHECK(ctrl.chassis.speedz == 0.f);
    }
};

void TestForwardWithoutYaw()
{
    Fixture fixture;
    ctrl.chassis.speedx = 1000.f;
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) {
        CHECK(fixture.motors[i].setspeed == DriveSign(i) * 1494);
        Near(fixture.motors[4 + i].setangle, SteerCount(i, 0.f));
    }
}

void TestLateralUsesSteerFeedback()
{
    Fixture fixture;
    ctrl.chassis.speedy = 1000.f;
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) {
        CHECK(fixture.motors[i].setspeed == 0); // 相差 90 度时余弦补偿为零。
        Near(fixture.motors[4 + i].setangle, SteerCount(i, 2048.f));
        fixture.motors[4 + i].angle[now] = SteerCount(i, 2048.f);
    }
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == DriveSign(i) * 1494);
}

void TestRotationAndFractionalAngularVelocity()
{
    const float speeds[] = {1.f, 0.5f};
    const int magnitudes[] = {267, 133};
    for (unsigned int sample = 0; sample < 2; ++sample) {
        Fixture fixture;
        ctrl.chassis.speedz = speeds[sample];
        ctrl.chassis.Update();
        const int signs[] = {-1, 1, 1, -1};
        const float encoders[] = {7168.f, 1024.f, 7168.f, 1024.f};
        for (unsigned int i = 0; i < 4; ++i) {
            CHECK(fixture.motors[i].setspeed == DriveSign(i) * signs[i] * magnitudes[sample]);
            Near(fixture.motors[4 + i].setangle, SteerCount(i, encoders[i]));
        }
    }
}

void TestStopResetAndPause()
{
    for (unsigned int sample = 0; sample < 3; ++sample) {
        Fixture fixture;
        ctrl.chassis.speedx = 1000.f;
        ctrl.chassis.speedy = 500.f;
        ctrl.chassis.speedz = 1.f;
        if (sample == 0) ctrl.mode = CONTROL::STOP;
        if (sample == 1) ctrl.mode = CONTROL::RESET;
        if (sample == 2) rc.rc.pause_key = 1;
        ctrl.chassis.Update();
        fixture.CheckStopped();
    }
}

void TestInvalidCommandStopsAllDrives()
{
    const float bad_values[] = {std::numeric_limits<float>::quiet_NaN(),
                                std::numeric_limits<float>::infinity()};
    for (float bad : bad_values) {
        for (unsigned int field = 0; field < 3; ++field) {
            Fixture fixture;
            ctrl.chassis.speedx = field == 0 ? bad : 100.f;
            ctrl.chassis.speedy = field == 1 ? bad : 100.f;
            ctrl.chassis.speedz = field == 2 ? bad : 1.f;
            ctrl.chassis.Update();
            fixture.CheckStopped();
        }
    }
}

void TestLateInvalidFeedbackDoesNotCommitPartialTargets()
{
    const float bad_values[] = {-1.f, 8192.f, std::numeric_limits<float>::quiet_NaN()};
    for (float bad : bad_values) {
        Fixture fixture;
        ctrl.chassis.speedx = 1000.f;
        fixture.motors[STEER_LB].angle[now] = bad;
        ctrl.chassis.Update();
        fixture.CheckStopped();
    }
}

void TestMissingDrivePointer()
{
    Fixture fixture;
    ctrl.chassis.speedx = 1000.f;
    ctrl.chassis_motor[DRIVE_RB] = nullptr;
    ctrl.chassis.Update();
    fixture.CheckStopped();
}

void TestMissingSteerPointer()
{
    Fixture fixture;
    ctrl.chassis.speedx = 1000.f;
    ctrl.chassis_motor[STEER_LB] = nullptr;
    ctrl.chassis.Update();
    fixture.CheckStopped();
}

void TestZeroCommandKeepsLastSteerTargets()
{
    Fixture fixture;
    const float targets[] = {3000.f, 1000.f, 7000.f, 4096.f};
    const float feedback[] = {3100.f, 1100.f, 6900.f, 4200.f};
    for (unsigned int i = 0; i < 4; ++i) {
        fixture.motors[4 + i].setangle = targets[i];
        fixture.motors[4 + i].angle[now] = feedback[i];
    }
    for (unsigned int cycle = 0; cycle < 3; ++cycle) {
        ctrl.chassis.Update();
        for (unsigned int i = 0; i < 4; ++i) {
            CHECK(fixture.motors[i].setspeed == 0);
            Near(fixture.motors[4 + i].setangle, targets[i]);
            fixture.motors[4 + i].angle[now] += 1.f;
        }
    }
}

void TestForwardSpeedLimit()
{
    Fixture fixture;
    ctrl.chassis.speedx = 4000.f;
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) {
        CHECK(std::abs(fixture.motors[i].setspeed - DriveSign(i) * 3800) <= 1);
        CHECK(std::abs(fixture.motors[i].setspeed) <= 3800);
    }
}

void TestMotorFeedbackTimeSemantics()
{
    Motor motor(M3508, SPD, chassis, ID1, PID());
    CHECK(!motor.IsFeedbackFresh(0, 50));
    CHECK(!motor.IsFeedbackFresh(10, 50));
    motor.MarkFeedbackReceived(0);
    CHECK(motor.IsFeedbackFresh(0, 50));
    motor.MarkFeedbackReceived(100);
    CHECK(motor.IsFeedbackFresh(150, 50));
    CHECK(!motor.IsFeedbackFresh(151, 50));
    motor.MarkFeedbackReceived(160);
    CHECK(motor.IsFeedbackFresh(160, 50));

    const TickType_t maximum = std::numeric_limits<TickType_t>::max();
    motor.MarkFeedbackReceived(static_cast<TickType_t>(maximum - 10));
    CHECK(motor.IsFeedbackFresh(10, 21));
    CHECK(!motor.IsFeedbackFresh(10, 20));
}

void TestNeverReceivedFeedbackStopsChassis()
{
    Fixture fixture(false);
    ctrl.chassis.speedx = 1000.f;
    ctrl.chassis.Update();
    fixture.CheckStopped();
}

// 分别使八个槽位过期，确保驱动和转向均参与门槛判断。
void TestAnyExpiredMotorStopsAllDrives()
{
    for (unsigned int expired = 0; expired < CAN1_MOTOR_NUM; ++expired) {
        Fixture fixture;
        fixture.motors[expired].MarkFeedbackReceived(
            static_cast<TickType_t>(test_tick - pdMS_TO_TICKS(50) - 1));
        ctrl.chassis.speedx = 1000.f;
        ctrl.chassis.Update();
        fixture.CheckStopped();
    }
}

void TestExactlyFiftyMillisecondsIsFresh()
{
    Fixture fixture;
    for (auto& motor : fixture.motors) {
        motor.MarkFeedbackReceived(static_cast<TickType_t>(test_tick - pdMS_TO_TICKS(50)));
    }
    ctrl.chassis.speedx = 1000.f;
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == DriveSign(i) * 1494);
}

void TestFeedbackRecoveryDoesNotReuseOldCommand()
{
    Fixture fixture;
    ctrl.chassis.speedx = 1000.f;
    test_tick += pdMS_TO_TICKS(50) + 1;
    RefreshRemoteInput(); // 此例只测试电机超时，遥控输入保持有效。
    ctrl.chassis.Update();
    fixture.CheckStopped();

    for (auto& motor : fixture.motors) motor.MarkFeedbackReceived(test_tick);
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == 0);
    CHECK(ctrl.chassis.speedx == 0.f);

    ctrl.chassis.speedx = 1000.f; // 明确的新指令才能重新驱动。
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == DriveSign(i) * 1494);
}

void TestChassisFeedbackClockWrap()
{
    Fixture fixture;
    const TickType_t maximum = std::numeric_limits<TickType_t>::max();
    for (auto& motor : fixture.motors) {
        motor.MarkFeedbackReceived(static_cast<TickType_t>(maximum - 10));
    }
    RefreshRemoteInput(static_cast<TickType_t>(maximum - 10));
    test_tick = 10; // 无符号时间差为 21 tick。
    ctrl.chassis.speedx = 1000.f;
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == DriveSign(i) * 1494);

    test_tick = 41; // 时间差为 52 tick，必须停机。
    RefreshRemoteInput();
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) {
        CHECK(fixture.motors[i].setspeed == 0);
        Near(fixture.motors[4 + i].setangle, SteerCount(i, 0.f));
    }
    CHECK(ctrl.chassis.speedx == 0.f);
}

// 测试八个槽位及缓冲区两侧哨兵，捕获 ID1 被排除或邻槽被误清零。
void TestClearOutputTouchesOnlySelectedSlot()
{
    for (uint32_t id = ID1; id <= ID8; ++id) {
        Motor motor(M3508, SPD, chassis, id, PID());
        motor.setspeed = 123;
        motor.setcurrent = -456;
        motor.current = 789;
        uint8_t guarded_data[18];
        for (auto& byte : guarded_data) byte = 0xA5;
        motor.ClearOutput(guarded_data + 1);
        CHECK(motor.setspeed == 0);
        CHECK(motor.setcurrent == 0);
        CHECK(motor.current == 0);
        const uint32_t first = 1 + (id - ID1) * 2;
        for (uint32_t byte = 0; byte < 18; ++byte) {
            const uint8_t expected = (byte == first || byte == first + 1) ? 0 : 0xA5;
            CHECK(guarded_data[byte] == expected);
        }
    }
}

void TestClearOutputAcceptsNullBuffer()
{
    Motor motor(M3508, SPD, chassis, ID1, PID());
    motor.setspeed = 123;
    motor.setcurrent = -456;
    motor.current = 789;
    motor.ClearOutput(nullptr);
    CHECK(motor.setspeed == 0);
    CHECK(motor.setcurrent == 0);
    CHECK(motor.current == 0);
}

void TestClearOutputRejectsInvalidIds()
{
    const uint32_t ids[] = {0U, ID1 - 1U, ID8 + 1U, std::numeric_limits<uint32_t>::max()};
    for (uint32_t id : ids) {
        Motor motor(M3508, SPD, chassis, id, PID());
        motor.setspeed = 123;
        motor.setcurrent = -456;
        motor.current = 789;
        uint8_t data[16];
        for (auto& byte : data) byte = 0xA5;
        motor.ClearOutput(data);
        CHECK(motor.setspeed == 0);
        CHECK(motor.setcurrent == 0);
        CHECK(motor.current == 0);
        for (uint8_t byte : data) CHECK(byte == 0xA5);
    }
}

void TestClearOutputPreservesSteerAndFeedback()
{
    Motor motor(M6020, POS, chassis, ID5, PID(), PID());
    motor.setspeed = 123;
    motor.setcurrent = -456;
    motor.current = 789;
    motor.setangle = 4567.f;
    motor.angle[now] = 1234.f;
    motor.curspeed = 321;
    motor.MarkFeedbackReceived(100);
    uint8_t data[16]{};
    motor.ClearOutput(data);
    CHECK(motor.setspeed == 0);
    CHECK(motor.setcurrent == 0);
    CHECK(motor.current == 0);
    Near(motor.setangle, 4567.f);
    Near(motor.angle[now], 1234.f);
    CHECK(motor.curspeed == 321);
    CHECK(motor.IsFeedbackFresh(150, 50));
    CHECK(!motor.IsFeedbackFresh(151, 50));
}

void TestPidResetPositionHistoryAndParameters()
{
    PID used(2.f, 0.5f, 3.f, 0.4f);
    PID fresh(2.f, 0.5f, 3.f, 0.4f);
    used.max_limit = 77.f;
    used.Position(10.f, 1000.f);
    used.Position(-4.f, 1000.f);
    used.Position(6.f, 1000.f);
    used.Reset();
    Near(used.m_Kp, 2.f);
    Near(used.m_Ti, 0.5f);
    Near(used.m_Td, 3.f);
    Near(used.max_limit, 77.f);
    // 含非零 alpha，后续输出同时验证私有微分状态清零及参数保留。
    const float errors[] = {0.f, 3.f, -2.f, 0.f};
    for (float error : errors) Near(used.Position(error, 1000.f), fresh.Position(error, 1000.f));
}

void TestPidResetPosition1History()
{
    PID used(2.f, 0.5f, 3.f, 0.4f);
    PID fresh(2.f, 0.5f, 3.f, 0.4f);
    used.Position1(8.f);
    used.Position1(-3.f);
    used.Reset();
    const float errors[] = {0.f, 4.f, -2.f, 0.f};
    for (float error : errors) Near(used.Position1(error), fresh.Position1(error));
}

void TestPidResetIncrementalHistory()
{
    PID used(2.f, 0.5f, 3.f, 0.4f);
    PID fresh(2.f, 0.5f, 3.f, 0.4f);
    used.Delta(10.f);
    used.Delta(-5.f);
    used.Delta(3.f);
    used.Reset();
    const float errors[] = {0.f, 4.f, -3.f, 0.f};
    for (float error : errors) Near(used.Delta(error), fresh.Delta(error));
}

void TestPidResetFilterHistory()
{
    PID used(2.f, 0.5f, 3.f, 0.4f);
    PID fresh(2.f, 0.5f, 3.f, 0.4f);
    used.Filter(10.f);
    used.Filter(20.f);
    used.Filter(30.f);
    used.Reset();
    const float samples[] = {0.f, 5.f, -8.f, 2.f};
    for (float sample : samples) Near(used.Filter(sample), fresh.Filter(sample));
    used.Reset();
    used.Reset(); // 连续复位不应改变新状态的行为。
    Near(used.Filter(0.f), 0.f);
    Near(used.Filter(4.f), 2.f);
}

void TestClearOutputResetsIncrementalSpeedController()
{
    Motor motor(M3508, SPD, chassis, ID1, PID(2.f, 0.5f, 3.f, 0.4f));
    PID fresh(2.f, 0.5f, 3.f, 0.4f);
    motor.current += static_cast<int32_t>(motor.pid[speed].Delta(20.f));
    motor.current += static_cast<int32_t>(motor.pid[speed].Delta(-5.f));
    uint8_t data[16]{};
    motor.ClearOutput(data);
    CHECK(motor.current == 0);
    const float errors[] = {0.f, 4.f, -3.f};
    for (float error : errors) Near(motor.pid[speed].Delta(error), fresh.Delta(error));
}

// 复位必须发生在所有提前返回之前，不能只复位有合法缓冲区的电机。
void TestClearOutputResetsBothControllersOnEveryPath()
{
    const uint32_t ids[] = {ID5, ID5, ID1 - 1U, ID8 + 1U};
    for (unsigned int sample = 0; sample < 4; ++sample) {
        Motor motor(M6020, POS, chassis, ids[sample],
                    PID(2.f, 0.5f, 3.f, 0.4f), PID(4.f, 0.2f, 1.f, 0.3f));
        PID fresh_speed(2.f, 0.5f, 3.f, 0.4f);
        PID fresh_position(4.f, 0.2f, 1.f, 0.3f);
        motor.pid[speed].Position(20.f, 1000.f);
        motor.pid[speed].Position(-3.f, 1000.f);
        motor.pid[position].Position(10.f, 1000.f);
        motor.pid[position].Position(4.f, 1000.f);
        motor.setspeed = motor.setcurrent = motor.current = 123;
        uint8_t data[16]{};
        motor.ClearOutput(sample == 1 ? nullptr : data);
        CHECK(motor.setspeed == 0);
        CHECK(motor.setcurrent == 0);
        CHECK(motor.current == 0);
        const float errors[] = {0.f, 3.f, -2.f};
        for (float error : errors) {
            Near(motor.pid[speed].Position(error, 1000.f), fresh_speed.Position(error, 1000.f));
            Near(motor.pid[position].Position(error, 1000.f), fresh_position.Position(error, 1000.f));
        }
    }
}

void WriteFeedbackAngle(uint8_t (&feedback)[CAN1_MOTOR_NUM][8], uint32_t id, uint16_t count)
{
    const uint32_t slot = id - ID1;
    feedback[slot][0] = static_cast<uint8_t>(count >> 8);
    feedback[slot][1] = static_cast<uint8_t>(count & 0xFF);
    feedback[slot][6] = 25;
}

void TestSteerFirstFeedbackInitializesTarget()
{
    rc.rc.pause_key = 0;
    Motor motor(M6020, POS, chassis, ID5,
                PID(10.f, 1.f, 2.f, 0.3f), PID(2.f, 0.5f, 1.f, 0.4f));
    motor.setangle = 777.f;
    motor.pid[speed].Position(500.f, 1000.f);
    motor.pid[speed].Position(-200.f, 1000.f);
    motor.pid[position].Position(300.f, 1000.f);
    motor.pid[position].Position(100.f, 1000.f);
    uint8_t feedback[CAN1_MOTOR_NUM][8]{};
    uint8_t output[16]{};
    WriteFeedbackAngle(feedback, ID5, 3000);
    motor.Ontimer(feedback, output);
    Near(motor.angle[now], 3000.f);
    Near(motor.setangle, 3000.f);
    CHECK(motor.setspeed == 0);
    CHECK(motor.current == 0); // 静止反馈且两环已复位，不产生初始追零控制量。
    CHECK(output[8] == 0 && output[9] == 0);
}

void TestSteerLaterFeedbackDoesNotOverwriteTarget()
{
    rc.rc.pause_key = 0;
    Motor motor(M6020, POS, chassis, ID5, PID(10.f, 0.f, 0.f), PID(2.f, 0.f, 0.f));
    uint8_t feedback[CAN1_MOTOR_NUM][8]{};
    uint8_t output[16]{};
    WriteFeedbackAngle(feedback, ID5, 3000);
    motor.Ontimer(feedback, output);
    motor.setangle = 4500.f;
    WriteFeedbackAngle(feedback, ID5, 3100);
    motor.Ontimer(feedback, output);
    Near(motor.angle[now], 3100.f);
    Near(motor.setangle, 4500.f);
}

void TestInvalidFirstSteerFeedbackDoesNotLatchInitialization()
{
    rc.rc.pause_key = 0;
    const uint16_t invalid_counts[] = {8192, 65535};
    for (uint16_t invalid : invalid_counts) {
        Motor motor(M6020, POS, chassis, ID5, PID(10.f, 0.f, 0.f), PID(2.f, 0.f, 0.f));
        motor.setangle = 777.f;
        motor.setspeed = motor.setcurrent = motor.current = 123;
        uint8_t feedback[CAN1_MOTOR_NUM][8]{};
        uint8_t output[16];
        for (auto& byte : output) byte = 0xA5;
        WriteFeedbackAngle(feedback, ID5, invalid);
        motor.Ontimer(feedback, output);
        Near(motor.setangle, 777.f);
        CHECK(motor.setspeed == 0 && motor.setcurrent == 0 && motor.current == 0);
        CHECK(output[8] == 0 && output[9] == 0);
        WriteFeedbackAngle(feedback, ID5, 3000);
        motor.Ontimer(feedback, output);
        Near(motor.setangle, 3000.f); // 非法首帧不能阻止下一帧正确初始化。
    }
}

void TestSteerInitializationDoesNotAffectOtherMotorRoles()
{
    rc.rc.pause_key = 0;
    for (unsigned int sample = 0; sample < 2; ++sample) {
        Motor motor(sample == 0 ? M6020 : M3508, POS,
                    sample == 0 ? pantile : chassis, ID5, PID(), PID());
        motor.setangle = 600.f;
        uint8_t feedback[CAN1_MOTOR_NUM][8]{};
        uint8_t output[16]{};
        WriteFeedbackAngle(feedback, ID5, 3000);
        motor.Ontimer(feedback, output);
        Near(motor.setangle, 600.f);
    }
}

void TestMotionThenStopHoldsTargetsAndCanResume()
{
    Fixture fixture;
    ctrl.chassis.speedy = 1000.f;
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) {
        Near(fixture.motors[4 + i].setangle, SteerCount(i, 2048.f));
        fixture.motors[4 + i].angle[now] = SteerCount(i, 1850.f);
        fixture.motors[i].setspeed = 200;
    }

    ctrl.chassis.speedy = 0.f;
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) {
        CHECK(fixture.motors[i].setspeed == 0);
        Near(fixture.motors[4 + i].setangle, SteerCount(i, 2048.f));
    }

    ctrl.chassis.speedx = 1000.f; // 新指令应正常改变目标，而不是一直锁定。
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) {
        Near(fixture.motors[4 + i].setangle, SteerCount(i, 0.f));
        const int aligned_speed = DriveSign(i) * fixture.motors[i].setspeed;
        CHECK(aligned_speed > 0);
        CHECK(aligned_speed < 1494);
    }
}

void TestStartupTargetSurvivesZeroCommandAndDisturbance()
{
    Fixture fixture;
    const uint16_t initial_counts[] = {1234, 2345, 3456, 4567};
    uint8_t feedback[CAN1_MOTOR_NUM][8]{};
    uint8_t output[16]{};
    for (unsigned int i = 0; i < 4; ++i) {
        const uint32_t id = static_cast<uint32_t>(ID5) + i;
        WriteFeedbackAngle(feedback, id, initial_counts[i]);
        fixture.motors[4 + i].Ontimer(feedback, output);
        Near(fixture.motors[4 + i].setangle, initial_counts[i]);
    }
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) {
        const uint32_t id = static_cast<uint32_t>(ID5) + i;
        WriteFeedbackAngle(feedback, id, static_cast<uint16_t>(initial_counts[i] + 100));
        fixture.motors[4 + i].Ontimer(feedback, output);
    }
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) {
        CHECK(fixture.motors[i].setspeed == 0);
        Near(fixture.motors[4 + i].setangle, initial_counts[i]);
    }
}

void TestNormalizeChannelValidRangeAndDeadzone()
{
    const struct Case { int16_t channel; float expected; } cases[] = {
        {-660, -1.f}, {-330, -0.5f}, {-9, -0.013636364f},
        {-8, 0.f}, {-1, 0.f}, {0, 0.f}, {1, 0.f}, {8, 0.f},
        {9, 0.013636364f}, {330, 0.5f}, {660, 1.f}
    };
    for (const auto& sample : cases) {
        float normalized = 123.f;
        CHECK(RC::NormalizeChannel(sample.channel, normalized));
        CHECK(std::isfinite(normalized));
        CHECK(normalized >= -1.f && normalized <= 1.f);
        CHECK(std::fabs(normalized - sample.expected) < 1.e-6f);
    }
}

void TestNormalizeChannelInvalidInputClearsOutput()
{
    const int16_t invalid[] = {-661, 661, std::numeric_limits<int16_t>::min(),
                               std::numeric_limits<int16_t>::max()};
    for (int16_t channel : invalid) {
        float normalized = 123.f;
        CHECK(!RC::NormalizeChannel(channel, normalized));
        CHECK(normalized == 0.f);
    }
}

void TestBuildChassisVelocityDirectionsAndUnits()
{
    const struct Case {
        int16_t channels[4];
        float vx, vy, wz;
    } cases[] = {
        {{0, 0, 0, 660}, 1000.f, 0.f, 0.f},
        {{0, 0, 0, -660}, -1000.f, 0.f, 0.f},
        {{0, 0, -660, 0}, 0.f, 1000.f, 0.f},
        {{0, 0, 660, 0}, 0.f, -1000.f, 0.f},
        {{-660, 0, 0, 0}, 0.f, 0.f, 1.f},
        {{660, 0, 0, 0}, 0.f, 0.f, -1.f},
        {{330, 0, -330, 330}, 500.f, 500.f, -0.5f},
        {{8, 0, -8, 8}, 0.f, 0.f, 0.f},
        {{660, 0, -660, 660}, 1000.f, 1000.f, -1.f}
    };
    for (const auto& sample : cases) {
        SWERVE_KINEMATICS::CHASSIS_VELOCITY velocity{};
        CHECK(RC::BuildChassisVelocity(sample.channels, 1000.f, 1.f, velocity));
        Near(velocity.vx, sample.vx);
        Near(velocity.vy, sample.vy);
        Near(velocity.wz, sample.wz);
    }
}

void TestBuildChassisVelocityInvalidChannelClearsAllAxes()
{
    const unsigned int slots[] = {3, 2, 0};
    const int16_t invalid[] = {-661, 661, std::numeric_limits<int16_t>::min(),
                               std::numeric_limits<int16_t>::max()};
    for (unsigned int slot : slots) {
        for (int16_t bad : invalid) {
            int16_t channels[4] = {330, 0, -330, 330};
            channels[slot] = bad;
            SWERVE_KINEMATICS::CHASSIS_VELOCITY velocity{};
            velocity.vx = velocity.vy = velocity.wz = 123.f;
            CHECK(!RC::BuildChassisVelocity(channels, 1000.f, 1.f, velocity));
            CHECK(velocity.vx == 0.f && velocity.vy == 0.f && velocity.wz == 0.f);
        }
    }
}

void TestBuildChassisVelocityInvalidLimitsClearAllAxes()
{
    const int16_t channels[4] = {330, 0, -330, 330};
    const float invalid[] = {0.f, -1.f, std::numeric_limits<float>::quiet_NaN(),
                             std::numeric_limits<float>::infinity(),
                             -std::numeric_limits<float>::infinity()};
    for (float bad : invalid) {
        for (unsigned int parameter = 0; parameter < 2; ++parameter) {
            SWERVE_KINEMATICS::CHASSIS_VELOCITY velocity{};
            velocity.vx = velocity.vy = velocity.wz = 123.f;
            CHECK(!RC::BuildChassisVelocity(channels, parameter == 0 ? bad : 1000.f,
                                           parameter == 1 ? bad : 1.f, velocity));
            CHECK(velocity.vx == 0.f && velocity.vy == 0.f && velocity.wz == 0.f);
        }
    }
}

void CheckSameDecodedInput(const RC& previous)
{
    for (unsigned int i = 0; i < 4; ++i) CHECK(rc.rc.ch[i] == previous.rc.ch[i]);
    for (unsigned int i = 0; i < 2; ++i) {
        CHECK(rc.rc.s[i] == previous.rc.s[i]);
        CHECK(rc.pre_rc.s[i] == previous.pre_rc.s[i]);
    }
    CHECK(rc.pc.x == previous.pc.x && rc.pc.y == previous.pc.y && rc.pc.z == previous.pc.z);
    CHECK(rc.pc.press_l == previous.pc.press_l && rc.pc.press_r == previous.pc.press_r);
    CHECK(rc.pc.key_h == previous.pc.key_h && rc.pc.key_l == previous.pc.key_l);
}

void CheckZeroChassisInput()
{
    Near(ctrl.chassis.speedx, 0.f);
    Near(ctrl.chassis.speedy, 0.f);
    Near(ctrl.chassis.speedz, 0.f);
}

void CheckDrivesStopped(const Fixture& fixture)
{
    CheckZeroChassisInput();
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == 0);
}

void RunRemoteControlCycle()
{
    rc.Update();
    ctrl.chassis.Update();
}

void KeepMotorFeedbackFresh(Fixture& fixture)
{
    for (auto& motor : fixture.motors) motor.MarkFeedbackReceived(test_tick);
}

void TestRemoteDecodeUninitializedAndMissingQueue()
{
    RC uninitialized{};
    uninitialized.Decode();
    CHECK(!uninitialized.HasFreshInput(0, pdMS_TO_TICKS(50)));

    test_uart.UartQueueHandler = nullptr;
    rc.Decode();
    CHECK(!rc.HasFreshInput(0, pdMS_TO_TICKS(50)));
    CHECK(critical_depth == 0);
}

void TestRemoteDecodeKnownPayloadAndPreviousSwitches()
{
    RefreshRemoteInput();
    const int16_t channels[4] = {-660, 660, -330, 330};
    QueueRemoteFrame(channels, UP, MID, 1000);
    const uint8_t payload[] = {0x2E, 0xFB, 0x29, 0x09, 0xFF, 0xFF, 1, 0, 0xCD, 0xAB};
    std::memcpy(test_rx_queue.bytes.data() + 6, payload, sizeof(payload));
    rc.Decode();
    for (unsigned int i = 0; i < 4; ++i) CHECK(rc.rc.ch[i] == channels[i]);
    CHECK(rc.rc.s[0] == UP && rc.rc.s[1] == MID);
    CHECK(rc.pre_rc.s[0] == MID && rc.pre_rc.s[1] == DOWN);
    CHECK(rc.pc.x == -1234 && rc.pc.y == 2345 && rc.pc.z == -1);
    CHECK(rc.pc.press_l == 1 && rc.pc.press_r == 0);
    CHECK(rc.pc.key_l == 0xCD && rc.pc.key_h == 0xAB);
    CHECK(rc.HasFreshInput(1000, pdMS_TO_TICKS(50)));
}

void TestRemoteDecodeDeadzoneEdges()
{
    const int16_t channels[4] = {-8, 8, -9, 9};
    ReceiveRemoteFrame(channels);
    CHECK(rc.rc.ch[0] == 0 && rc.rc.ch[1] == 0);
    CHECK(rc.rc.ch[2] == -9 && rc.rc.ch[3] == 9);
}

void TestRemoteDecodeRejectsWrongLengthsWithoutRefreshing()
{
    const uint32_t lengths[] = {0, 1, 17, 19, UART_MAX_LEN};
    const int16_t changed[4] = {330, -330, 660, -660};
    for (uint32_t length : lengths) {
        ResetRemoteInput();
        RefreshRemoteInput(1000);
        const RC previous(rc);
        QueueRemoteFrame(changed, UP, UP, 1051, length);
        rc.Decode();
        CheckSameDecodedInput(previous);
        CHECK(!rc.HasFreshInput(1051, pdMS_TO_TICKS(50)));
    }
}

void TestRemoteDecodeRejectsAnyInvalidChannelAtomically()
{
    const int16_t invalid[] = {-1024, -661, 661, 1023};
    for (unsigned int axis = 0; axis < 4; ++axis) {
        for (int16_t bad : invalid) {
            ResetRemoteInput();
            RefreshRemoteInput(1000);
            const RC previous(rc);
            int16_t changed[4] = {330, -330, 660, -660};
            changed[axis] = bad;
            QueueRemoteFrame(changed, UP, UP, 1051);
            rc.Decode();
            CheckSameDecodedInput(previous);
            CHECK(!rc.HasFreshInput(1051, pdMS_TO_TICKS(50)));
        }
    }
}

void TestRemoteDecodeRejectsInvalidSwitchesAtomically()
{
    const int16_t changed[4] = {330, -330, 660, -660};
    for (unsigned int axis = 0; axis < 2; ++axis) {
        ResetRemoteInput();
        RefreshRemoteInput(1000);
        const RC previous(rc);
        QueueRemoteFrame(changed, axis == 0 ? 0 : UP, axis == 1 ? 0 : DOWN, 1051);
        rc.Decode();
        CheckSameDecodedInput(previous);
        CHECK(!rc.HasFreshInput(1051, pdMS_TO_TICKS(50)));
    }
}

void TestRemoteEmptyQueueDoesNotReparseOrRefresh()
{
    const int16_t channels[4] = {330, -330, 660, -660};
    ReceiveRemoteFrame(channels, UP, MID, 1000);
    const RC previous(rc);
    // 无队列项时，即使 UART 元数据变化，也不能重新使用上次的帧。
    test_uart.last_rx_tick = 1051;
    test_uart.last_rx_size = 18;
    rc.Decode();
    CheckSameDecodedInput(previous);
    CHECK(!rc.HasFreshInput(1051, pdMS_TO_TICKS(50)));
}

void TestRemoteAllZeroFrameNeverBecomesValid()
{
    const RC previous(rc);
    test_rx_queue.bytes.fill(0);
    test_rx_queue.available = true;
    test_uart.last_rx_size = 18;
    test_uart.last_rx_tick = 1000;
    rc.Decode();
    CheckSameDecodedInput(previous);
    CHECK(!rc.HasFreshInput(1000, pdMS_TO_TICKS(50)));
}

void TestRemoteFreshnessTickZeroBoundaryAndWrap()
{
    CHECK(!rc.HasFreshInput(0, 50));
    RefreshRemoteInput(0);
    CHECK(rc.HasFreshInput(0, 0));
    CHECK(rc.HasFreshInput(50, 50));
    CHECK(!rc.HasFreshInput(51, 50));
    const TickType_t maximum = std::numeric_limits<TickType_t>::max();
    RefreshRemoteInput(static_cast<TickType_t>(maximum - 10));
    CHECK(rc.HasFreshInput(10, 21));
    CHECK(!rc.HasFreshInput(10, 20));
    RefreshRemoteInput(20);
    CHECK(rc.HasFreshInput(20, 0));
}

void TestRemoteQueuedOldFrameUsesReceiveTime()
{
    Fixture fixture(true, false);
    const int16_t forward[4] = {0, 0, 0, 660};
    QueueRemoteFrame(forward, MID, DOWN, 1000);
    test_tick = 1051; // 接收之后延迟解析，不能把解析时间当成接收时间。
    KeepMotorFeedbackFresh(fixture);
    rc.Decode();
    CHECK(!rc.HasFreshInput(test_tick, pdMS_TO_TICKS(50)));
    RunRemoteControlCycle();
    CHECK(ctrl.mode == CONTROL::STOP);
    fixture.CheckStopped();
}

void TestRemoteAxesReachRealChassisTargets()
{
    const struct Case {
        int16_t channels[4];
        float vx, vy, wz;
        float current_steer;
        int rpm[4];
        float target_steer[4];
    } cases[] = {
        {{0, 0, 0, 660}, 1000.f, 0.f, 0.f, 0.f,
         {-1494, 1494, -1494, -1494}, {0.f, 0.f, 0.f, 0.f}},
        {{0, 0, -660, 0}, 0.f, 1000.f, 0.f, 2048.f,
         {-1494, 1494, -1494, -1494}, {2048.f, 2048.f, 2048.f, 2048.f}},
        {{330, 0, 0, 0}, 0.f, 0.f, -0.5f, 0.f,
         {-133, -133, 133, -133}, {7168.f, 1024.f, 7168.f, 1024.f}}
    };
    for (const auto& sample : cases) {
        Fixture fixture;
        for (unsigned int i = 0; i < 4; ++i) {
            fixture.motors[4 + i].angle[now] = SteerCount(i, sample.current_steer);
        }
        ReceiveRemoteFrame(sample.channels);
        rc.Update();
        CHECK(ctrl.mode == CONTROL::SEPARATE);
        Near(ctrl.chassis.speedx, sample.vx);
        Near(ctrl.chassis.speedy, sample.vy);
        Near(ctrl.chassis.speedz, sample.wz);
        ctrl.chassis.Update();
        for (unsigned int i = 0; i < 4; ++i) {
            CHECK(fixture.motors[i].setspeed == sample.rpm[i]);
            Near(fixture.motors[4 + i].setangle, SteerCount(i, sample.target_steer[i]));
        }
    }
}

void TestSbusChannelMappingAndStopSwitch()
{
    Fixture fixture(true, false);
    ResetRemoteInput(RC::PROTOCOL::SBUS);
    uint16_t channels[16] = {988, 1000, 192, 992, 1792, 192, 1000, 1792,
                            772, 1309, 0, 2047, 513, 1541, 1025, 1931};
    QueueSbusFrame(channels, test_tick);
    test_rx_queue.bytes[23] = 3; // 数字通道不影响模拟通道和链路状态。
    rc.Decode();
    RunRemoteControlCycle();
    for (unsigned int i = 0; i < 16; ++i) CHECK(rc.sbus_channels[i] == channels[i]);
    CHECK(ctrl.mode == CONTROL::SEPARATE);
    CheckDrivesStopped(fixture);

    channels[1] = 1811;
    QueueSbusFrame(channels, test_tick);
    rc.Decode();
    RunRemoteControlCycle();
    Near(ctrl.chassis.speedx, 1000.f);
    CHECK(fixture.motors[0].setspeed == -1494);

    channels[0] = 172;
    channels[3] = 1400;
    QueueSbusFrame(channels, test_tick);
    rc.Decode();
    RunRemoteControlCycle();
    Near(ctrl.chassis.speedy, 1000.f);
    Near(ctrl.chassis.speedz, -0.5f);

    for (uint16_t stop_position : {192, 1000}) {
        channels[4] = stop_position;
        QueueSbusFrame(channels, test_tick);
        rc.Decode();
        RunRemoteControlCycle();
        CHECK(ctrl.mode == CONTROL::STOP);
        CheckDrivesStopped(fixture);
    }
}

void TestSbusRejectsBadFramesAndExpires()
{
    Fixture fixture(true, false);
    ResetRemoteInput(RC::PROTOCOL::SBUS);
    const uint16_t forward[16] = {1000, 1800, 192, 1000, 1792};
    const struct { unsigned int index; uint8_t value; uint32_t size; } bad_frames[] = {
        {0, 0, 25}, {24, 4, 25}, {23, 4, 25}, {23, 8, 25},
        {23, 16, 25}, {0, 0x0F, 24}, {0, 0x0F, 26}, {0, 0x0F, 0},
        {1, 0, 25} // 下方同时清除 CH1 的高三位，模拟异常通道。
    };
    for (const auto& frame : bad_frames) {
        QueueSbusFrame(forward, test_tick);
        rc.Decode();
        RunRemoteControlCycle();
        CHECK(ctrl.mode == CONTROL::SEPARATE);
        CHECK(fixture.motors[0].setspeed == -1494);

        QueueSbusFrame(forward, test_tick);
        test_rx_queue.bytes[frame.index] = frame.value;
        if (frame.index == 1) test_rx_queue.bytes[2] &= 0xF8;
        test_uart.last_rx_size = frame.size;
        rc.Decode();
        CHECK(!rc.HasFreshInput(test_tick, 50));
        CHECK(rc.sbus_channels[0] == forward[0]);
        RunRemoteControlCycle();
        CHECK(ctrl.mode == CONTROL::STOP);
        CheckDrivesStopped(fixture);
    }

    QueueSbusFrame(forward, test_tick);
    test_tick += 51; // 时间从 DMA 收到帧算起，即使此时才解码也已经超时。
    KeepMotorFeedbackFresh(fixture);
    rc.Decode();
    RunRemoteControlCycle();
    CHECK(ctrl.mode == CONTROL::STOP);
    CheckDrivesStopped(fixture);
}

void TestRemoteModeChangesClearPreviousMotion()
{
    const struct Case { uint8_t s0, s1; CONTROL::MODE mode; } cases[] = {
        {UP, UP, CONTROL::AUTOAIM}, {UP, MID, CONTROL::ROTATION},
        {UP, DOWN, CONTROL::SPINNING}, {MID, UP, CONTROL::FOLLOW},
        {MID, MID, CONTROL::RESET}, {MID, DOWN, CONTROL::SEPARATE},
        {DOWN, UP, CONTROL::AUTOAIM}, {DOWN, MID, CONTROL::FIRE},
        {DOWN, DOWN, CONTROL::STOP}
    };
    const int16_t forward[4] = {0, 0, 0, 660};
    for (const auto& sample : cases) {
        Fixture fixture;
        ReceiveRemoteFrame(forward);
        RunRemoteControlCycle();
        CHECK(fixture.motors[0].setspeed == -1494);
        ReceiveRemoteFrame(forward, sample.s0, sample.s1);
        RunRemoteControlCycle();
        CHECK(ctrl.mode == sample.mode);
        if (sample.mode != CONTROL::SEPARATE) CheckDrivesStopped(fixture);
        for (unsigned int i = 0; i < 4; ++i) {
            CHECK(fixture.motors[i].setspeed == (sample.mode == CONTROL::SEPARATE ? DriveSign(i) * 1494 : 0));
            Near(fixture.motors[4 + i].setangle, SteerCount(i, 0.f));
        }
    }
}

void TestRemoteNeverReceivedAndPauseStopMotion()
{
    Fixture fixture(true, false);
    ctrl.chassis.speedx = 1000.f;
    RunRemoteControlCycle();
    CHECK(ctrl.mode == CONTROL::STOP);
    fixture.CheckStopped();

    const int16_t forward[4] = {0, 0, 0, 660};
    ReceiveRemoteFrame(forward);
    RunRemoteControlCycle();
    CHECK(fixture.motors[0].setspeed == -1494);
    rc.rc.pause_key = 1;
    RunRemoteControlCycle();
    CHECK(ctrl.mode == CONTROL::STOP);
    CheckDrivesStopped(fixture);
    for (unsigned int i = 0; i < 4; ++i) Near(fixture.motors[4 + i].setangle, SteerCount(i, 0.f));
}

void TestRemoteTimeoutBoundaryWithFreshMotorFeedback()
{
    Fixture fixture;
    const int16_t forward[4] = {0, 0, 0, 660};
    ReceiveRemoteFrame(forward);
    test_tick = 1050;
    KeepMotorFeedbackFresh(fixture);
    rc.Decode(); // 队列为空，不应刷新接收时间。
    RunRemoteControlCycle();
    CHECK(ctrl.mode == CONTROL::SEPARATE);
    CHECK(fixture.motors[0].setspeed == -1494);
    test_tick = 1051;
    KeepMotorFeedbackFresh(fixture);
    RunRemoteControlCycle();
    CHECK(ctrl.mode == CONTROL::STOP);
    CheckDrivesStopped(fixture);
}

void TestRemoteInvalidPacketsDoNotPreventTimeout()
{
    Fixture fixture;
    const int16_t forward[4] = {0, 0, 0, 660};
    ReceiveRemoteFrame(forward);
    RunRemoteControlCycle();
    CHECK(fixture.motors[0].setspeed == -1494);
    test_tick = 1051;
    KeepMotorFeedbackFresh(fixture);
    const int16_t invalid[4] = {0, 661, 0, 660};
    ReceiveRemoteFrame(invalid);
    CHECK(rc.rc.ch[1] == 0); // 非法帧没有覆盖上一帧。
    RunRemoteControlCycle();
    CHECK(ctrl.mode == CONTROL::STOP);
    CheckDrivesStopped(fixture);
}

void TestRemoteRecoveryUsesNewCommand()
{
    Fixture fixture;
    const int16_t forward[4] = {0, 0, 0, 660};
    ReceiveRemoteFrame(forward);
    RunRemoteControlCycle();
    test_tick = 1051;
    KeepMotorFeedbackFresh(fixture);
    RunRemoteControlCycle();
    CheckDrivesStopped(fixture);
    CHECK(rc.rc.ch[3] == 660); // 仍保留旧数据，但已失效，不能再执行。
    RunRemoteControlCycle();
    CHECK(ctrl.mode == CONTROL::STOP);
    CheckDrivesStopped(fixture);

    RefreshRemoteInput();
    RunRemoteControlCycle();
    CHECK(ctrl.mode == CONTROL::SEPARATE);
    CheckDrivesStopped(fixture);
    const int16_t backward[4] = {0, 0, 0, -330};
    ReceiveRemoteFrame(backward);
    RunRemoteControlCycle();
    Near(ctrl.chassis.speedx, -500.f);
    for (unsigned int i = 0; i < 4; ++i) {
        CHECK(fixture.motors[i].setspeed == -DriveSign(i) * 747);
        Near(fixture.motors[4 + i].setangle, SteerCount(i, 0.f));
    }
}

void TestChassisRejectsExpiredRemoteWithoutInputUpdate()
{
    Fixture fixture;
    ctrl.chassis.speedx = 1000.f;
    test_tick = 1051;
    KeepMotorFeedbackFresh(fixture);
    // 即使没有调用 RC::Update，控制层也必须独立挡住过期遥控输入。
    ctrl.chassis.Update();
    fixture.CheckStopped();
}

void TestControlChassisModeGateAndFractionalVelocity()
{
    const CONTROL::MODE modes[] = {
        CONTROL::PC, CONTROL::RC, CONTROL::AUTOAIM, CONTROL::RESET,
        CONTROL::ROTATION, CONTROL::SPINNING, CONTROL::FOLLOW,
        CONTROL::SEPARATE, CONTROL::FIRE, CONTROL::STOP
    };
    SWERVE_KINEMATICS::CHASSIS_VELOCITY velocity{};
    velocity.vx = 1000.f;
    velocity.vy = -500.f;
    velocity.wz = 0.25f;
    for (CONTROL::MODE mode : modes) {
        ctrl.mode = mode;
        ctrl.chassis.speedx = ctrl.chassis.speedy = ctrl.chassis.speedz = 123.f;
        ctrl.Control_Chassis(velocity);
        if (mode == CONTROL::SEPARATE) {
            Near(ctrl.chassis.speedx, 1000.f);
            Near(ctrl.chassis.speedy, -500.f);
            Near(ctrl.chassis.speedz, 0.25f);
        } else {
            CheckZeroChassisInput();
        }
    }
}

struct ShooterFixture {
    Fixture chassis_fixture;
    Motor left = can2_motor[0];
    Motor right = can2_motor[1];

    ShooterFixture()
    {
        ctrl.mode = CONTROL::STOP;
        ctrl.Control_Shooter(false, false); // 用公开停止路径重置函数内的持续状态。
        ctrl.shooter = CONTROL::SHOOTER{};
        heatLimiter.Init();
        judgement.powerheatready = true;
        judgement.judgementready = true;
        judgement.data.robot_status_t.shooter_barrel_heat_limit = 100;
        judgement.data.robot_status_t.shooter_barrel_cooling_value = 10;
        judgement.data.power_heat_data_t.shooter_17mm_1_barrel_heat = 0;
        ctrl.shooter_motor[0] = &left;
        ctrl.shooter_motor[1] = &right;
        left.curspeed = 6000;
        right.curspeed = -6000;
        xuc.fire_auto = 0;
        ctrl.mode = CONTROL::FIRE;
        At(1000);
    }

    ~ShooterFixture()
    {
        ctrl.mode = CONTROL::STOP;
        ctrl.Control_Shooter(false, false);
        ctrl.shooter_motor[0] = ctrl.shooter_motor[1] = nullptr;
    }

    void At(TickType_t tick, bool request = true)
    {
        test_tick = tick;
        const int16_t channels[4] = {0, 0, static_cast<int16_t>(request ? 660 : 0), 0};
        ReceiveRemoteFrame(channels, DOWN, MID, tick);
    }
};

void CheckFeed(const CONTROL::FEED_COMMAND& command, CONTROL::FEED_ACTION action, float scale)
{
    CHECK(command.action == action);
    Near(command.speed_scale, scale);
}

void TestShooterManualFireHoldBoundary()
{
    ShooterFixture fixture;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
    fixture.At(1059, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
    fixture.At(1060, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    fixture.At(1061, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    fixture.At(1062);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
}

void TestShooterSafetyGatesCancelPendingFire()
{
    for (unsigned int gate = 0; gate < 5; ++gate) {
        ShooterFixture fixture;
        CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
        if (gate == 1) ctrl.mode = CONTROL::STOP;
        if (gate == 2) ctrl.mode = CONTROL::RESET;
        if (gate == 3) rc.rc.pause_key = 1;
        if (gate == 4) test_tick = 1051;
        CheckFeed(ctrl.Control_Shooter(gate != 0, false), CONTROL::FEED_ACTION::STOP, 0.f);
        CHECK(!ctrl.shooter.jam_block);
        ctrl.mode = CONTROL::FIRE;
        rc.rc.pause_key = 0;
        fixture.At(test_tick + 1, false);
        CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    }
}

void TestShooterAutoFireRequiresModeEnableAndRequest()
{
    for (unsigned int bits = 0; bits < 8; ++bits) {
        ShooterFixture fixture;
        fixture.At(1000, false);
        ctrl.mode = (bits & 1) ? CONTROL::AUTOAIM : CONTROL::SEPARATE;
        ctrl.shooter.auto_shoot = (bits & 2) != 0;
        xuc.fire_auto = (bits & 4) ? 1 : 0;
        const bool fire = bits == 7;
        CheckFeed(ctrl.Control_Shooter(true, false),
                  fire ? CONTROL::FEED_ACTION::FORWARD : CONTROL::FEED_ACTION::STOP,
                  fire ? 1.f : 0.f);
    }
    ShooterFixture fixture;
    fixture.At(1000, false);
    ctrl.mode = CONTROL::AUTOAIM;
    ctrl.shooter.auto_shoot = true;
    xuc.fire_auto = 2;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
}

void TestShooterFrictionThresholdAndMissingPointers()
{
    for (unsigned int side = 0; side < 2; ++side) {
        const int speeds[] = {0, 4999, 5000, -5000, -4999};
        for (int rpm : speeds) {
            ShooterFixture fixture;
            (side == 0 ? fixture.left : fixture.right).curspeed = rpm;
            CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
        }
        ShooterFixture fixture;
        CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
        ctrl.shooter_motor[side] = nullptr;
        CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    }
    ShooterFixture fixture;
    fixture.left.curspeed = 5001;
    fixture.right.curspeed = -5001;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
}

void TestShooterHeatValidityScalingAndRecovery()
{
    ShooterFixture fixture;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
    judgement.data.power_heat_data_t.shooter_17mm_1_barrel_heat = 65;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 0.65f);
    judgement.data.power_heat_data_t.shooter_17mm_1_barrel_heat = 80;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    judgement.data.power_heat_data_t.shooter_17mm_1_barrel_heat = 65;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    judgement.data.power_heat_data_t.shooter_17mm_1_barrel_heat = 40;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
    judgement.powerheatready = false;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    judgement.powerheatready = true;
    judgement.judgementready = false;
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
}

void TestShooterBlockAndReverseTimeBoundaries()
{
    ShooterFixture fixture;
    CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::FORWARD, 1.f);
    fixture.At(2499);
    CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::FORWARD, 1.f);
    CHECK(!ctrl.shooter.jam_block);
    fixture.At(2500);
    CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::REVERSE, 0.25f);
    CHECK(ctrl.shooter.jam_block);
    fixture.At(4599, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::REVERSE, 0.25f);
    fixture.At(4600, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    CHECK(!ctrl.shooter.jam_block);
    fixture.At(4601, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
}

void TestShooterInterruptedBlockRestartsDetection()
{
    for (unsigned int heat_stop = 0; heat_stop < 2; ++heat_stop) {
        ShooterFixture fixture;
        CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::FORWARD, 1.f);
        fixture.At(2000);
        if (heat_stop) judgement.data.power_heat_data_t.shooter_17mm_1_barrel_heat = 80;
        CheckFeed(ctrl.Control_Shooter(true, heat_stop != 0),
                  heat_stop ? CONTROL::FEED_ACTION::STOP : CONTROL::FEED_ACTION::FORWARD,
                  heat_stop ? 0.f : 1.f);
        judgement.data.power_heat_data_t.shooter_17mm_1_barrel_heat = 0;
        fixture.At(2001);
        CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::FORWARD, 1.f);
        fixture.At(3500);
        CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::FORWARD, 1.f);
        fixture.At(3501);
        CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::REVERSE, 0.25f);
    }
}

void TestShooterStopCancelsReverse()
{
    ShooterFixture fixture;
    ctrl.Control_Shooter(true, true);
    fixture.At(2500);
    CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::REVERSE, 0.25f);
    ctrl.mode = CONTROL::STOP;
    CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::STOP, 0.f);
    CHECK(!ctrl.shooter.jam_block);
    ctrl.mode = CONTROL::FIRE;
    fixture.At(2501, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    fixture.At(2502);
    CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::FORWARD, 1.f);
}

void TestShooterTimersSurviveTickWrap()
{
    ShooterFixture fixture;
    const TickType_t maximum = std::numeric_limits<TickType_t>::max();
    fixture.At(maximum - 30);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
    fixture.At(28, false); // 回绕后经过 59 tick。
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::FORWARD, 1.f);
    fixture.At(29, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
    fixture.At(maximum - 1000);
    CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::FORWARD, 1.f);
    fixture.At(498);
    CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::FORWARD, 1.f);
    fixture.At(499);
    CheckFeed(ctrl.Control_Shooter(true, true), CONTROL::FEED_ACTION::REVERSE, 0.25f);
    fixture.At(2598, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::REVERSE, 0.25f);
    fixture.At(2599, false);
    CheckFeed(ctrl.Control_Shooter(true, false), CONTROL::FEED_ACTION::STOP, 0.f);
}
void TestMotorEmergencyAndOverheatClearOutputBeforePid()
{
    const motor_mode modes[] = {SPD, POS, POS_IMU, SPD_SHOOT, ACE, POS_VEL};
    for (motor_mode mode : modes) {
        for (unsigned int fault = 0; fault < 3; ++fault) {
            Motor motor(M6020, mode, chassis, ID5, PID(10.f, 0.f, 0.f), PID(2.f, 0.f, 0.f));
            uint8_t feedback[CAN1_MOTOR_NUM][8]{};
            uint8_t output[16];
            std::memset(output, 0xA5, sizeof(output));
            WriteFeedbackAngle(feedback, ID5, 2000);
            feedback[4][2] = 0;
            feedback[4][3] = 100;
            feedback[4][6] = fault == 0 ? 71 : 25;
            rc.rc.pause_key = static_cast<uint8_t>(fault);
            motor.angle[pre] = 1000.f;
            motor.setangle = 777.f;
            motor.setspeed = motor.setcurrent = motor.current = 123;
            motor.spinning = true;
            motor.Ontimer(feedback, output);
            CHECK(motor.setspeed == 0 && motor.setcurrent == 0 && motor.current == 0);
            Near(motor.setangle, 777.f);
            Near(motor.angle[now], 2000.f);
            Near(motor.angle[pre], 2000.f);
            CHECK(motor.curspeed == 100);
            CHECK(motor.sum_angle == 1000);
            for (unsigned int byte = 0; byte < sizeof(output); ++byte) {
                CHECK(output[byte] == (byte == 8 || byte == 9 ? 0 : 0xA5));
            }
        }
    }
    rc.rc.pause_key = 0;
}

void TestMotorCoolingAllowsNewSpeedCommand()
{
    Motor motor(M3508, SPD, chassis, ID1, PID(1.f, 0.f, 0.f));
    uint8_t feedback[CAN1_MOTOR_NUM][8]{};
    uint8_t output[16]{};
    WriteFeedbackAngle(feedback, ID1, 1000);
    feedback[0][6] = 71;
    motor.setspeed = 500;
    motor.Ontimer(feedback, output);
    CHECK(motor.current == 0 && motor.setspeed == 0);
    feedback[0][6] = 70;
    motor.setspeed = 500;
    motor.Ontimer(feedback, output);
    CHECK(motor.setspeed == 500);
    CHECK(motor.current > 0);
    CHECK(output[0] != 0 || output[1] != 0);
}

void TestAnyOverheatedChassisMotorStopsAllDrives()
{
    for (unsigned int hot = 0; hot < CAN1_MOTOR_NUM; ++hot) {
        Fixture fixture;
        for (auto& motor : fixture.motors) motor.temperature = 25;
        fixture.motors[hot].temperature = 71;
        ctrl.chassis.speedx = 1000.f;
        ctrl.chassis.speedy = 500.f;
        ctrl.chassis.speedz = 0.5f;
        ctrl.chassis.Update();
        fixture.CheckStopped();
    }
}

void TestChassisTemperatureSeventyRemainsAllowed()
{
    Fixture fixture;
    for (auto& motor : fixture.motors) motor.temperature = 70;
    ctrl.chassis.speedx = 1000.f;
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == DriveSign(i) * 1494);
}

void TestChassisCoolingDoesNotReuseClearedVelocity()
{
    Fixture fixture;
    for (auto& motor : fixture.motors) motor.temperature = 25;
    fixture.motors[7].temperature = 71;
    ctrl.chassis.speedx = 1000.f;
    ctrl.chassis.Update();
    fixture.CheckStopped();
    fixture.motors[7].temperature = 70;
    ctrl.chassis.Update();
    fixture.CheckStopped();
    ctrl.chassis.speedx = 1000.f;
    ctrl.chassis.Update();
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == DriveSign(i) * 1494);
}

BoardControlOutput MakeBoardOutput(uint8_t mode, float vx, float vy, float wz)
{
    BoardControlOutput command{};
    command.torque_inhibited = false;
    command.zero_drive = false;
    command.mode = mode;
    command.vx_mm_s = vx;
    command.vy_mm_s = vy;
    command.wz_rad_s = wz;
    return command;
}

void TestBoardForwardReachesRealKinematics()
{
    Fixture fixture;
    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_FOLLOW, 1000.f, 0.f, 0.f));
    Near(ctrl.chassis.speedx, 1000.f);
    Near(ctrl.chassis.speedy, 0.f);
    Near(ctrl.chassis.speedz, 0.f);
    for (unsigned int i = 0; i < 4; ++i) {
        CHECK(fixture.motors[i].setspeed == DriveSign(i) * 1494);
        Near(fixture.motors[4 + i].setangle, SteerCount(i, 0.f));
    }
}

void TestBoardInhibitAndZeroDriveClearAllDriveTargets()
{
    Fixture fixture;
    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_NO_FOLLOW, 1000.f, 0.f, 0.f));
    CHECK(fixture.motors[0].setspeed != 0);
    BoardControlOutput inhibit = MakeBoardOutput(BOARD_CHASSIS_MODE_FOLLOW, 1000.f, 500.f, 1.f);
    inhibit.torque_inhibited = true;
    ctrl.chassis.UpdateFromBoard(inhibit);
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == 0);
    Near(ctrl.chassis.speedx, 0.f);
    Near(ctrl.chassis.speedy, 0.f);
    Near(ctrl.chassis.speedz, 0.f);
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[4 + i].setangle == SteerCount(i, 0.f)); /* 转向目标保持 */

    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_NO_FOLLOW, 1000.f, 0.f, 0.f));
    CHECK(fixture.motors[0].setspeed != 0);
    BoardControlOutput stopping = MakeBoardOutput(BOARD_CHASSIS_MODE_NO_FOLLOW, 1000.f, 0.f, 0.f);
    stopping.zero_drive = true;
    ctrl.chassis.UpdateFromBoard(stopping);
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[i].setspeed == 0);
    Near(ctrl.chassis.speedx, 0.f);
    Near(ctrl.chassis.speedy, 0.f);
    Near(ctrl.chassis.speedz, 0.f);
}

void TestBoardZeroVelocityHoldsSteerTargetsAndStopsDrives()
{
    Fixture fixture;
    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_NO_FOLLOW, 1000.f, 0.f, 0.f));
    for (unsigned int i = 0; i < 4; ++i) CHECK(fixture.motors[4 + i].setangle == SteerCount(i, 0.f));
    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_FOLLOW, 0.f, 0.f, 0.f));
    for (unsigned int i = 0; i < 4; ++i) {
        CHECK(fixture.motors[i].setspeed == 0);
        Near(fixture.motors[4 + i].setangle, SteerCount(i, 0.f));
    }
    Near(ctrl.chassis.speedx, 0.f);
    Near(ctrl.chassis.speedy, 0.f);
    Near(ctrl.chassis.speedz, 0.f);
}

void TestBoardStaleFeedbackOrOverheatStopsAllDrives()
{
    Fixture fixture;
    fixture.motors[3].temperature = 71;
    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_NO_FOLLOW, 1000.f, 0.f, 0.f));
    fixture.CheckStopped();

    fixture.motors[3].temperature = 25;
    fixture.motors[5].MarkFeedbackReceived(test_tick - pdMS_TO_TICKS(50) - 1U);
    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_NO_FOLLOW, 1000.f, 0.f, 0.f));
    fixture.CheckStopped();

    fixture.motors[5].MarkFeedbackReceived(test_tick);
    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_NO_FOLLOW, 1000.f, 0.f, 0.f));
    CHECK(fixture.motors[0].setspeed != 0);
}

void TestBoardMissingMotorPointerStopsAllDrives()
{
    Fixture fixture;
    ctrl.chassis_motor[STEER_RB] = nullptr;
    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_NO_FOLLOW, 1000.f, 0.f, 0.f));
    fixture.CheckStopped();
}

void TestBoardClampsVelocityAndAngularRateLocally()
{
    Fixture fixture;
    ctrl.chassis.UpdateFromBoard(MakeBoardOutput(BOARD_CHASSIS_MODE_ROTATE, 100000.f, 0.f, 100.f));
    Near(ctrl.chassis.speedx, BOARD_CHASSIS_MAX_LINEAR_MM_S);
    Near(ctrl.chassis.speedz, BOARD_CHASSIS_MAX_ANGULAR_RAD_S);
    CHECK(fixture.motors[0].setspeed != 0);
}

void WriteMotorFeedback(uint8_t (&feedback)[CAN1_MOTOR_NUM][8], uint32_t id,
                        uint16_t angle_count, int16_t rpm, uint8_t temp = 25)
{
    const uint32_t slot = id - ID1;
    feedback[slot][0] = static_cast<uint8_t>((angle_count >> 8) & 0xFF);
    feedback[slot][1] = static_cast<uint8_t>(angle_count & 0xFF);
    feedback[slot][2] = static_cast<uint8_t>((static_cast<uint16_t>(rpm) >> 8) & 0xFF);
    feedback[slot][3] = static_cast<uint8_t>(static_cast<uint16_t>(rpm) & 0xFF);
    feedback[slot][6] = temp;
}

void TestPosVelMotionBrakeHoldAndInhibit()
{
    g_drive_pos_cfg = DrivePosLoopConfig{};
    rc.rc.pause_key = 0;
    Motor motor(M3508, POS_VEL, chassis, ID1,
                PID(10.f, 0.05f, 0.f, 0.f), PID(0.05f, 0.f, 0.f, 0.f));
    uint8_t feedback[CAN1_MOTOR_NUM][8]{};
    uint8_t output[16]{};

    // 1. 首帧对齐：零速静止不产生启动跳变
    WriteMotorFeedback(feedback, ID1, 1000, 0);
    motor.setspeed = 0;
    motor.Ontimer(feedback, output);
    CHECK(motor.sum_angle == 0 && motor.set_sum_angle == 0);
    CHECK(motor.current == 0 && motor.drive_pos_holding);

    // 2. 驻车锁轮：受外力偏离超过死区后输出反向抵抗力矩
    WriteMotorFeedback(feedback, ID1, 1300, 0);
    motor.Ontimer(feedback, output);
    CHECK(motor.sum_angle == 300 && motor.pos_err_counts == -300);
    CHECK(motor.vel_target_rpm < 0 && motor.current < 0);

    // 3. 运动跟踪与换向对齐
    motor.setspeed = 1000;
    WriteMotorFeedback(feedback, ID1, 1300, 800);
    motor.Ontimer(feedback, output);
    CHECK(!motor.drive_pos_holding && motor.vel_target_rpm > 0 && motor.current > 0);
    motor.setspeed = -1000;
    WriteMotorFeedback(feedback, ID1, 1400, 500);
    motor.Ontimer(feedback, output);
    CHECK(motor.pos_err_counts < 0 && motor.vel_target_rpm < 0);

    // 4. 高速刹停防积分饱和：刹停后停稳瞬间不应残留反向积分冲击
    motor.setspeed = 1500;
    for (int i = 0; i < 10; ++i) {
        WriteMotorFeedback(feedback, ID1, static_cast<uint16_t>((1400 + i * 200) & 8191), 1500);
        motor.Ontimer(feedback, output);
    }
    motor.setspeed = 0;
    for (int i = 0; i < 30; ++i) {
        WriteMotorFeedback(feedback, ID1, static_cast<uint16_t>((3400 + i * 100) & 8191), 1500 - i * 45);
        motor.Ontimer(feedback, output);
        CHECK(!motor.drive_pos_holding);
    }
    WriteMotorFeedback(feedback, ID1, 6400, 0);
    motor.Ontimer(feedback, output);
    CHECK(motor.drive_pos_holding && motor.current == 0);
    motor.Ontimer(feedback, output);
    CHECK(motor.drive_pos_holding && motor.current == 0);

    // 5. 失能抑制：同步目标位置并清零输出，恢复使能后无跳变
    motor.SetDriveHoldInhibit(true);
    WriteMotorFeedback(feedback, ID1, 6900, 0);
    motor.Ontimer(feedback, output);
    CHECK(motor.current == 0 && motor.set_sum_angle == motor.sum_angle);
    CHECK(output[0] == 0 && output[1] == 0);
    motor.SetDriveHoldInhibit(false);
    motor.Ontimer(feedback, output);
    CHECK(motor.current == 0 && motor.drive_pos_holding);
}
} // namespace

int main()
{
    const struct Test { const char* name; void (*run)(); } tests[] = {
        {"forward_without_yaw", TestForwardWithoutYaw},
        {"lateral_uses_steer_feedback", TestLateralUsesSteerFeedback},
        {"rotation_and_fractional_angular_velocity", TestRotationAndFractionalAngularVelocity},
        {"stop_reset_and_pause", TestStopResetAndPause},
        {"invalid_command_stops_all_drives", TestInvalidCommandStopsAllDrives},
        {"late_invalid_feedback_no_partial_commit", TestLateInvalidFeedbackDoesNotCommitPartialTargets},
        {"missing_drive_pointer", TestMissingDrivePointer},
        {"missing_steer_pointer", TestMissingSteerPointer},
        {"zero_command_keeps_last_steer_targets", TestZeroCommandKeepsLastSteerTargets},
        {"forward_speed_limit", TestForwardSpeedLimit},
        {"motor_feedback_time_semantics", TestMotorFeedbackTimeSemantics},
        {"never_received_feedback_stops_chassis", TestNeverReceivedFeedbackStopsChassis},
        {"any_expired_motor_stops_all_drives", TestAnyExpiredMotorStopsAllDrives},
        {"exactly_fifty_milliseconds_is_fresh", TestExactlyFiftyMillisecondsIsFresh},
        {"feedback_recovery_does_not_reuse_old_command", TestFeedbackRecoveryDoesNotReuseOldCommand},
        {"chassis_feedback_clock_wrap", TestChassisFeedbackClockWrap},
        {"clear_output_only_selected_slot", TestClearOutputTouchesOnlySelectedSlot},
        {"clear_output_null_buffer", TestClearOutputAcceptsNullBuffer},
        {"clear_output_invalid_ids", TestClearOutputRejectsInvalidIds},
        {"clear_output_preserves_steer_and_feedback", TestClearOutputPreservesSteerAndFeedback},
        {"pid_reset_position_history_and_parameters", TestPidResetPositionHistoryAndParameters},
        {"pid_reset_position1_history", TestPidResetPosition1History},
        {"pid_reset_incremental_history", TestPidResetIncrementalHistory},
        {"pid_reset_filter_history", TestPidResetFilterHistory},
        {"clear_output_resets_incremental_speed_controller", TestClearOutputResetsIncrementalSpeedController},
        {"clear_output_resets_both_controllers_on_every_path", TestClearOutputResetsBothControllersOnEveryPath},
        {"steer_first_feedback_initializes_target", TestSteerFirstFeedbackInitializesTarget},
        {"steer_later_feedback_preserves_target", TestSteerLaterFeedbackDoesNotOverwriteTarget},
        {"invalid_first_steer_feedback_does_not_latch", TestInvalidFirstSteerFeedbackDoesNotLatchInitialization},
        {"steer_initialization_excludes_other_roles", TestSteerInitializationDoesNotAffectOtherMotorRoles},
        {"motion_then_stop_holds_targets_and_can_resume", TestMotionThenStopHoldsTargetsAndCanResume},
        {"startup_target_survives_zero_command_and_disturbance", TestStartupTargetSurvivesZeroCommandAndDisturbance},
        {"normalize_channel_valid_range_and_deadzone", TestNormalizeChannelValidRangeAndDeadzone},
        {"normalize_channel_invalid_input_clears_output", TestNormalizeChannelInvalidInputClearsOutput},
        {"build_chassis_velocity_directions_and_units", TestBuildChassisVelocityDirectionsAndUnits},
        {"build_chassis_velocity_invalid_channel_clears_all_axes", TestBuildChassisVelocityInvalidChannelClearsAllAxes},
        {"build_chassis_velocity_invalid_limits_clear_all_axes", TestBuildChassisVelocityInvalidLimitsClearAllAxes},
        {"remote_decode_uninitialized_and_missing_queue", TestRemoteDecodeUninitializedAndMissingQueue},
        {"remote_decode_known_payload_and_previous_switches", TestRemoteDecodeKnownPayloadAndPreviousSwitches},
        {"remote_decode_deadzone_edges", TestRemoteDecodeDeadzoneEdges},
        {"remote_decode_wrong_lengths_do_not_refresh", TestRemoteDecodeRejectsWrongLengthsWithoutRefreshing},
        {"remote_decode_invalid_channels_are_atomic", TestRemoteDecodeRejectsAnyInvalidChannelAtomically},
        {"remote_decode_invalid_switches_are_atomic", TestRemoteDecodeRejectsInvalidSwitchesAtomically},
        {"remote_empty_queue_does_not_reparse_or_refresh", TestRemoteEmptyQueueDoesNotReparseOrRefresh},
        {"remote_all_zero_frame_never_becomes_valid", TestRemoteAllZeroFrameNeverBecomesValid},
        {"remote_freshness_tick_zero_boundary_and_wrap", TestRemoteFreshnessTickZeroBoundaryAndWrap},
        {"remote_queued_old_frame_uses_receive_time", TestRemoteQueuedOldFrameUsesReceiveTime},
        {"remote_axes_reach_real_chassis_targets", TestRemoteAxesReachRealChassisTargets},
        {"sbus_channel_mapping_and_stop_switch", TestSbusChannelMappingAndStopSwitch},
        {"sbus_bad_frames_and_timeout_stop_motion", TestSbusRejectsBadFramesAndExpires},
        {"remote_mode_changes_clear_previous_motion", TestRemoteModeChangesClearPreviousMotion},
        {"remote_never_received_and_pause_stop_motion", TestRemoteNeverReceivedAndPauseStopMotion},
        {"remote_timeout_boundary_with_fresh_motor_feedback", TestRemoteTimeoutBoundaryWithFreshMotorFeedback},
        {"remote_invalid_packets_do_not_prevent_timeout", TestRemoteInvalidPacketsDoNotPreventTimeout},
        {"remote_recovery_uses_new_command", TestRemoteRecoveryUsesNewCommand},
        {"chassis_rejects_expired_remote_without_input_update", TestChassisRejectsExpiredRemoteWithoutInputUpdate},
        {"control_chassis_mode_gate_and_fractional_velocity", TestControlChassisModeGateAndFractionalVelocity},
        {"shooter_manual_fire_hold_boundary", TestShooterManualFireHoldBoundary},
        {"shooter_safety_gates_cancel_pending_fire", TestShooterSafetyGatesCancelPendingFire},
        {"shooter_auto_fire_requires_mode_enable_and_request", TestShooterAutoFireRequiresModeEnableAndRequest},
        {"shooter_friction_threshold_and_missing_pointers", TestShooterFrictionThresholdAndMissingPointers},
        {"shooter_heat_validity_scaling_and_recovery", TestShooterHeatValidityScalingAndRecovery},
        {"shooter_block_and_reverse_time_boundaries", TestShooterBlockAndReverseTimeBoundaries},
        {"shooter_interrupted_block_restarts_detection", TestShooterInterruptedBlockRestartsDetection},
        {"shooter_stop_cancels_reverse", TestShooterStopCancelsReverse},
        {"shooter_timers_survive_tick_wrap", TestShooterTimersSurviveTickWrap},
        {"motor_emergency_and_overheat_clear_output_before_pid", TestMotorEmergencyAndOverheatClearOutputBeforePid},
        {"motor_cooling_allows_new_speed_command", TestMotorCoolingAllowsNewSpeedCommand},
        {"any_overheated_chassis_motor_stops_all_drives", TestAnyOverheatedChassisMotorStopsAllDrives},
        {"chassis_temperature_seventy_remains_allowed", TestChassisTemperatureSeventyRemainsAllowed},
        {"chassis_cooling_does_not_reuse_cleared_velocity", TestChassisCoolingDoesNotReuseClearedVelocity},
        {"board_forward_reaches_real_kinematics", TestBoardForwardReachesRealKinematics},
        {"board_inhibit_and_zero_drive_clear_targets", TestBoardInhibitAndZeroDriveClearAllDriveTargets},
        {"board_zero_velocity_holds_steer_targets", TestBoardZeroVelocityHoldsSteerTargetsAndStopsDrives},
        {"board_stale_feedback_or_overheat_stops", TestBoardStaleFeedbackOrOverheatStopsAllDrives},
        {"board_missing_motor_pointer_stops", TestBoardMissingMotorPointerStopsAllDrives},
        {"board_local_velocity_and_rate_clamp", TestBoardClampsVelocityAndAngularRateLocally},
        {"pos_vel_motion_brake_hold_and_inhibit", TestPosVelMotionBrakeHoldAndInhibit}
    };
    unsigned int passed = 0, failed = 0;
    for (const auto& test : tests) {
        try {
            critical_depth = 0;
            test_tick = 1000;
            ResetRemoteInput();
            test.run();
            CHECK(critical_depth == 0);
            ++passed;
            std::cout << "[PASS] " << test.name << '\n';
        } catch (const std::exception& error) {
            ++failed;
            std::cerr << "[FAIL] " << test.name << ": " << error.what() << '\n';
        }
    }
    std::cout << "Summary: " << passed << " passed, " << failed << " failed\n";
    return failed == 0 ? 0 : 1;
}
