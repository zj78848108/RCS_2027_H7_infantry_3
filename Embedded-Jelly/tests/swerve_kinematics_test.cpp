// 主机测试：仅链接运动学实现，不加入 STM32 固件工程。
// 所有检查在定义 NDEBUG 时仍然执行，不依赖电机或 STM32 库。
#include "../STM32F405/swerve_kinematics.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace {
using Kinematics = SWERVE_KINEMATICS;
constexpr float kPi = 3.14159265358979323846f;
constexpr unsigned int kCount = Kinematics::MODULE_COUNT;
const float kNaN = std::numeric_limits<float>::quiet_NaN();
const float kInf = std::numeric_limits<float>::infinity();

void Check(bool condition, const char* expression, int line)
{
    if (!condition) {
        std::ostringstream message;
        message << "line " << line << ": " << expression;
        throw std::runtime_error(message.str());
    }
}

void Near(double actual, double expected, double tolerance, int line)
{
    if (!std::isfinite(actual) || std::fabs(actual - expected) > tolerance) {
        std::ostringstream message;
        message << "line " << line << ": expected " << expected
                << ", got " << actual << ", tolerance " << tolerance;
        throw std::runtime_error(message.str());
    }
}

#define CHECK(expression) Check((expression), #expression, __LINE__)
#define NEAR(actual, expected, tolerance) Near((actual), (expected), (tolerance), __LINE__)

void SetSquare(Kinematics::MODULE_CONFIG (&configs)[kCount])
{
    // 左前、右前、右后、左后；坐标单位 mm。
    const float x[kCount] = {179.f, 179.f, -179.f, -179.f};
    const float y[kCount] = {179.f, -179.f, -179.f, 179.f};
    for (unsigned int i = 0; i < kCount; ++i) {
        configs[i] = Kinematics::MODULE_CONFIG{};
        configs[i].x = x[i];
        configs[i].y = y[i];
    }
}

Kinematics::CHASSIS_VELOCITY Velocity(float vx, float vy, float wz)
{
    Kinematics::CHASSIS_VELOCITY value{};
    value.vx = vx;
    value.vy = vy;
    value.wz = wz;
    return value;
}

void SeedStates(Kinematics::MODULE_STATE (&states)[kCount])
{
    for (unsigned int i = 0; i < kCount; ++i) {
        states[i].angle_rad = 1.f;
        states[i].speed_rpm = 123.f;
    }
}

void CheckCleared(const Kinematics::MODULE_STATE (&states)[kCount])
{
    for (unsigned int i = 0; i < kCount; ++i) {
        CHECK(states[i].angle_rad == 0.f);
        CHECK(states[i].speed_rpm == 0.f);
    }
}

// 捕获平移坐标、atan2 参数顺序和 rpm 单位换算错误。
void TestTranslation()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const struct Case { float vx; float vy; float angle; } cases[] = {
        {1000.f, 0.f, 0.f}, {0.f, 1000.f, kPi / 2.f},
        {-1000.f, 0.f, kPi}, {0.f, -1000.f, -kPi / 2.f}
    };
    for (const auto& sample : cases) {
        Kinematics::MODULE_STATE states[kCount]{};
        CHECK(model.Solve(Velocity(sample.vx, sample.vy, 0.f), states));
        for (const auto& state : states) {
            NEAR(state.speed_rpm, 1494.672509, 0.02);
            NEAR(state.angle_rad, sample.angle, 1.e-5);
        }
    }
}

// 捕获旋转叉乘符号、模块顺序错误。
void TestRotation()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const float angles[kCount] = {3.f * kPi / 4.f, kPi / 4.f,
                                 -kPi / 4.f, -3.f * kPi / 4.f};
    Kinematics::MODULE_STATE states[kCount]{};
    CHECK(model.Solve(Velocity(0.f, 0.f, 1.f), states));
    for (unsigned int i = 0; i < kCount; ++i) {
        NEAR(states[i].angle_rad, angles[i], 1.e-5);
        NEAR(states[i].speed_rpm, 378.367718, 0.02);
    }
}

// 特意让最大转速出现在第二轮，捕获“首次超限就缩放并 break”的旧错误。
void TestMixedMotionDesaturation()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 2000.f);
    Kinematics::MODULE_STATE states[kCount]{};
    CHECK(model.Solve(Velocity(2000.f, 400.f, 5.f), states));
    // 独立按四个接地点速度计算出的数值基准。
    const double rpm[kCount] = {1073.559298, 2000.0, 1852.162496, 763.567600};
    const double angle[kCount] = {0.864400061, 0.420625478, -0.169346806, -0.421159332};
    for (unsigned int i = 0; i < kCount; ++i) {
        CHECK(std::fabs(states[i].speed_rpm) <= 2000.001f);
        NEAR(states[i].speed_rpm, rpm[i], 0.02);
        NEAR(states[i].angle_rad, angle[i], 1.e-5);
    }
}

void TestStoppedSolve()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    Kinematics::MODULE_STATE states[kCount]{};
    SeedStates(states);
    CHECK(model.Solve(Velocity(0.f, 0.f, 0.f), states));
    for (const auto& state : states) {
        CHECK(state.speed_rpm == 0.f);
        CHECK(std::isfinite(state.angle_rad));
    }
}

void TestInvalidVelocitiesClearOutputs()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const float invalid[] = {kNaN, kInf, -kInf};
    for (float bad : invalid) {
        for (unsigned int component = 0; component < 3; ++component) {
            auto velocity = Velocity(100.f, 100.f, 1.f);
            if (component == 0) velocity.vx = bad;
            if (component == 1) velocity.vy = bad;
            if (component == 2) velocity.wz = bad;
            Kinematics::MODULE_STATE states[kCount]{};
            SeedStates(states);
            CHECK(!model.Solve(velocity, states));
            CheckCleared(states);
        }
    }
}

void TestInvalidMechanismParameters()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    const float invalid[] = {0.f, -1.f, kNaN, kInf, -kInf};
    for (float bad : invalid) {
        for (unsigned int parameter = 0; parameter < 3; ++parameter) {
            Kinematics model(configs, parameter == 0 ? bad : 57.5f,
                             parameter == 1 ? bad : 9.f,
                             parameter == 2 ? bad : 3800.f);
            Kinematics::MODULE_STATE states[kCount]{};
            SeedStates(states);
            CHECK(!model.Solve(Velocity(100.f, 0.f, 0.f), states));
            CheckCleared(states);
        }
    }
}

void TestInvalidCoordinates()
{
    const float invalid[] = {kNaN, kInf, -kInf};
    for (float bad : invalid) {
        for (unsigned int axis = 0; axis < 2; ++axis) {
            Kinematics::MODULE_CONFIG configs[kCount]{};
            SetSquare(configs);
            if (axis == 0) configs[3].x = bad;
            else configs[3].y = bad;
            Kinematics model(configs, 57.5f, 9.f, 3800.f);
            Kinematics::MODULE_STATE states[kCount]{};
            SeedStates(states);
            CHECK(!model.Solve(Velocity(100.f, 0.f, 1.f), states));
            CheckCleared(states);
        }
    }
}

// 最后一轮溢出，检查前面已经写入的输出也全部撤销。
void TestLateOverflowClearsEarlierWheels()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    configs[3].x = std::numeric_limits<float>::max();
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    Kinematics::MODULE_STATE states[kCount]{};
    SeedStates(states);
    CHECK(!model.Solve(Velocity(100.f, 0.f, 2.f), states));
    CheckCleared(states);
}

void TestConfigurationIsCopied()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    configs[0].steer_zero_count = 2048;
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    configs[0].x = kNaN;
    configs[0].steer_zero_count = 0;
    configs[0].steer_sign = -1;
    float angle = 99.f;
    CHECK(model.EncoderToModuleAngle(0, 4096.f, angle));
    NEAR(angle, kPi / 2.f, 1.e-5);
    Kinematics::MODULE_STATE states[kCount]{};
    CHECK(model.Solve(Velocity(0.f, 0.f, 1.f), states));
    NEAR(states[0].speed_rpm, 378.367718, 0.02);
}

void TestNormalizeBoundaries()
{
    const struct Case { float input; float expected; } cases[] = {
        {0.f, 0.f}, {kPi, -kPi}, {-kPi, -kPi},
        {1.5f * kPi, -0.5f * kPi}, {-1.5f * kPi, 0.5f * kPi},
        {2.f * kPi, 0.f}, {-2.f * kPi, 0.f},
        {kNaN, 0.f}, {kInf, 0.f}, {-kInf, 0.f}
    };
    for (const auto& sample : cases) {
        const float result = Kinematics::NormalizeAngle(sample.input);
        CHECK(result >= -kPi && result < kPi);
        NEAR(result, sample.expected, 1.e-5);
    }
}

// 包含目标角为零但仍需运动、跨零、恰好 90 度、反向驱动和停车。
void TestOptimizeAndCosineCompensation()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const struct Case {
        float current_deg, target_deg, rpm, want_deg, want_error_deg, want_rpm;
    } cases[] = {
        {0.f, 60.f, 1000.f, 60.f, 60.f, 500.f},
        {0.f, 170.f, 1000.f, -10.f, -10.f, -984.80775f},
        {0.f, -170.f, 1000.f, 10.f, 10.f, -984.80775f},
        {170.f, -170.f, 1000.f, -170.f, 20.f, 939.69262f},
        {30.f, 0.f, 1000.f, 0.f, -30.f, 866.02540f},
        {30.f, 40.f, 0.f, 30.f, 0.f, 0.f},
        {0.f, 90.f, 1000.f, 90.f, 90.f, 0.f},
        {0.f, -90.f, 1000.f, -90.f, -90.f, 0.f},
        {0.f, 60.f, -1000.f, 60.f, 60.f, -500.f},
        {0.f, 170.f, -1000.f, -10.f, -10.f, 984.80775f}
    };
    for (const auto& sample : cases) {
        Kinematics::MODULE_STATE target{};
        target.angle_rad = sample.target_deg * kPi / 180.f;
        target.speed_rpm = sample.rpm;
        Kinematics::OPTIMIZED_MODULE_STATE result{};
        CHECK(model.Optimize(target, sample.current_deg * kPi / 180.f, result));
        NEAR(result.angle_rad, sample.want_deg * kPi / 180.f, 1.e-5);
        NEAR(result.angle_error_rad, sample.want_error_deg * kPi / 180.f, 1.e-5);
        NEAR(result.speed_rpm, sample.want_rpm, 0.02);
        CHECK(std::fabs(result.angle_error_rad) <= kPi / 2.f + 1.e-5f);
    }
}

void TestInvalidOptimizeClearsOutput()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const float invalid[] = {kNaN, kInf, -kInf};
    for (float bad : invalid) {
        for (unsigned int field = 0; field < 3; ++field) {
            Kinematics::MODULE_STATE target{};
            target.angle_rad = field == 0 ? bad : 1.f;
            target.speed_rpm = field == 1 ? bad : 1000.f;
            Kinematics::OPTIMIZED_MODULE_STATE result{};
            result.angle_rad = result.angle_error_rad = result.speed_rpm = 123.f;
            CHECK(!model.Optimize(target, field == 2 ? bad : 0.f, result));
            CHECK(result.angle_rad == 0.f);
            CHECK(result.angle_error_rad == 0.f);
            CHECK(result.speed_rpm == 0.f);
        }
    }
}

void SetEncoderFixtures(Kinematics::MODULE_CONFIG (&configs)[kCount])
{
    SetSquare(configs);
    configs[0].steer_zero_count = 2048;
    configs[1].steer_zero_count = 2048;
    configs[1].steer_sign = -1;
    configs[2].steer_zero_count = 8000;
}

void TestKnownEncoderConversions()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetEncoderFixtures(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const struct Case { unsigned int module; float angle, count; } cases[] = {
        {0, 0.f, 2048.f}, {0, kPi / 2.f, 4096.f},
        {1, kPi / 2.f, 0.f}, {2, kPi / 2.f, 1856.f},
        {3, -kPi / 2.f, 6144.f}, {3, -kPi, 4096.f}
    };
    for (const auto& sample : cases) {
        float count = -1.f;
        CHECK(model.ModuleAngleToEncoder(sample.module, sample.angle, count));
        NEAR(count, sample.count, 0.01);
        float angle = 99.f;
        CHECK(model.EncoderToModuleAngle(sample.module, sample.count, angle));
        NEAR(angle, sample.angle, 1.e-5);
    }
    float angle = 99.f;
    CHECK(model.EncoderToModuleAngle(2, 100.f, angle));
    NEAR(angle, 0.223961195, 1.e-5); // 零位 8000 跨过 8191/0 到反馈 100。
    CHECK(model.EncoderToModuleAngle(3, 8191.f, angle));
    NEAR(angle, -0.000766990394, 1.e-6);
}

// 往返性质不能替代上面的独立基准；这里用于补充覆盖多圈和边界。
void TestEncoderRoundTrips()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetEncoderFixtures(configs);
    configs[3].steer_zero_count = 8191;
    configs[3].steer_sign = -1;
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    for (unsigned int module = 0; module < kCount; ++module) {
        for (int step = -20; step <= 20; ++step) {
            const float input = static_cast<float>(step) * 0.37f;
            float count = -1.f, angle = 99.f;
            CHECK(model.ModuleAngleToEncoder(module, input, count));
            CHECK(count >= 0.f && count < 8192.f);
            CHECK(model.EncoderToModuleAngle(module, count, angle));
            // 用独立的周期角度差比较，不调用被测 NormalizeAngle。
            const double delta = static_cast<double>(angle) - input;
            NEAR(std::atan2(std::sin(delta), std::cos(delta)), 0.0, 5.e-6);
        }
        const float boundaries[] = {0.f, kPi, -kPi, -1.e-8f, 2.f * kPi};
        for (float input : boundaries) {
            float count = -1.f;
            CHECK(model.ModuleAngleToEncoder(module, input, count));
            CHECK(count >= 0.f && count < 8192.f);
        }
    }
}

void TestInvalidEncoderInputs()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetEncoderFixtures(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const unsigned int indices[] = {kCount, std::numeric_limits<unsigned int>::max()};
    for (unsigned int index : indices) {
        float output = 123.f;
        CHECK(!model.EncoderToModuleAngle(index, 0.f, output));
        CHECK(output == 0.f);
        output = 123.f;
        CHECK(!model.ModuleAngleToEncoder(index, 0.f, output));
        CHECK(output == 0.f);
    }
    const float counts[] = {-1.f, 8192.f, kNaN, kInf, -kInf};
    for (float count : counts) {
        float output = 123.f;
        CHECK(!model.EncoderToModuleAngle(0, count, output));
        CHECK(output == 0.f);
    }
    const float angles[] = {kNaN, kInf, -kInf};
    for (float angle : angles) {
        float output = 123.f;
        CHECK(!model.ModuleAngleToEncoder(0, angle, output));
        CHECK(output == 0.f);
    }
}

void TestInvalidEncoderConfigurations()
{
    for (unsigned int sample = 0; sample < 5; ++sample) {
        Kinematics::MODULE_CONFIG configs[kCount]{};
        SetSquare(configs);
        if (sample == 0) configs[0].steer_sign = 0;
        if (sample == 1) configs[0].steer_sign = 2;
        if (sample == 2) configs[0].steer_sign = -2;
        if (sample == 3) configs[0].steer_zero_count = 8192;
        if (sample == 4) configs[0].steer_zero_count = 65535;
        Kinematics model(configs, 57.5f, 9.f, 3800.f);
        float output = 123.f;
        CHECK(!model.EncoderToModuleAngle(0, 100.f, output));
        CHECK(output == 0.f);
        output = 123.f;
        CHECK(!model.ModuleAngleToEncoder(0, 1.f, output));
        CHECK(output == 0.f);
    }
}

// 纯逆时针旋转的左前轮：135 度 -> -45 度、驱动反转，再余弦补偿。
void TestCompleteLeftFrontPipeline()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    Kinematics::MODULE_STATE targets[kCount]{};
    CHECK(model.Solve(Velocity(0.f, 0.f, 1.f), targets));
    float current_angle = 99.f;
    CHECK(model.EncoderToModuleAngle(0, 0.f, current_angle));
    Kinematics::OPTIMIZED_MODULE_STATE result{};
    CHECK(model.Optimize(targets[0], current_angle, result));
    NEAR(result.angle_rad, -kPi / 4.f, 1.e-5);
    NEAR(result.angle_error_rad, -kPi / 4.f, 1.e-5);
    NEAR(result.speed_rpm, -267.546379, 0.02);
    float count = -1.f;
    CHECK(model.ModuleAngleToEncoder(0, result.angle_rad, count));
    NEAR(count, 7168.f, 0.01); // -45 度 = -1024 计数，环绕后为 7168。
}

void SeedCommands(Kinematics::MODULE_COMMAND (&commands)[kCount])
{
    for (auto& command : commands) {
        command.drive_rpm = 123.f;
        command.steer_count = 456.f;
    }
}

void CheckCommandsCleared(const Kinematics::MODULE_COMMAND (&commands)[kCount])
{
    for (const auto& command : commands) {
        CHECK(command.drive_rpm == 0.f);
        CHECK(command.steer_count == 0.f);
    }
}

// 批量接口独立于 Motor/HAL，直接输出四组电机单位的目标。
void TestCalculateTargetsRotation()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const float feedback[kCount] = {};
    Kinematics::MODULE_COMMAND commands[kCount]{};
    CHECK(model.CalculateTargets(Velocity(0.f, 0.f, 1.f), feedback, commands));
    const float rpm[kCount] = {-267.546379f, 267.546379f, 267.546379f, -267.546379f};
    const float counts[kCount] = {7168.f, 1024.f, 7168.f, 1024.f};
    for (unsigned int i = 0; i < kCount; ++i) {
        NEAR(commands[i].drive_rpm, rpm[i], 0.02);
        NEAR(commands[i].steer_count, counts[i], 0.01);
    }
}

void TestCalculateTargetsStopped()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const float feedback[kCount] = {100.f, 2000.f, 4096.f, 8000.f};
    Kinematics::MODULE_COMMAND commands[kCount]{};
    SeedCommands(commands);
    CHECK(model.CalculateTargets(Velocity(0.f, 0.f, 0.f), feedback, commands));
    for (unsigned int i = 0; i < kCount; ++i) {
        CHECK(commands[i].drive_rpm == 0.f);
        NEAR(commands[i].steer_count, feedback[i], 0.01);
    }
}

void TestCalculateTargetsLateInvalidFeedback()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const float bad_values[] = {-1.f, 8192.f, kNaN, kInf};
    for (float bad : bad_values) {
        float feedback[kCount] = {};
        feedback[3] = bad;
        Kinematics::MODULE_COMMAND commands[kCount]{};
        SeedCommands(commands);
        CHECK(!model.CalculateTargets(Velocity(1000.f, 0.f, 0.f), feedback, commands));
        CheckCommandsCleared(commands);
    }
}

void TestCalculateTargetsInvalidVelocity()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const float feedback[kCount] = {};
    Kinematics::MODULE_COMMAND commands[kCount]{};
    SeedCommands(commands);
    CHECK(!model.CalculateTargets(Velocity(kNaN, 0.f, 0.f), feedback, commands));
    CheckCommandsCleared(commands);
}

void TestCalculateTargetsLateInvalidConfiguration()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    configs[3].steer_sign = 2;
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const float feedback[kCount] = {};
    Kinematics::MODULE_COMMAND commands[kCount]{};
    SeedCommands(commands);
    CHECK(!model.CalculateTargets(Velocity(1000.f, 0.f, 0.f), feedback, commands));
    CheckCommandsCleared(commands);
}

void TestDriveSignsDoNotChangeWheelGeometry()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    const int8_t signs[kCount] = {1, -1, -1, 1};
    for (unsigned int i = 0; i < kCount; ++i) configs[i].drive_sign = signs[i];
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const auto velocity = Velocity(500.f, 866.0254f, 0.f); // 1000 mm/s、朝向 60 度。
    Kinematics::MODULE_STATE states[kCount]{};
    CHECK(model.Solve(velocity, states));
    for (const auto& state : states) {
        NEAR(state.angle_rad, kPi / 3.f, 1.e-5);
        NEAR(state.speed_rpm, 1494.672509, 0.02);
    }
    const float feedback[kCount] = {};
    Kinematics::MODULE_COMMAND commands[kCount]{};
    CHECK(model.CalculateTargets(velocity, feedback, commands));
    for (unsigned int i = 0; i < kCount; ++i) {
        NEAR(commands[i].drive_rpm, signs[i] * 747.336255, 0.02);
        NEAR(commands[i].steer_count, 1365.333333, 0.01);
    }
}

void TestDriveSignCombinesWithShortestPathAndSteerSign()
{
    Kinematics::MODULE_CONFIG configs[kCount]{};
    SetSquare(configs);
    configs[0].drive_sign = -1;
    configs[0].steer_sign = -1;
    Kinematics model(configs, 57.5f, 9.f, 3800.f);
    const float feedback[kCount] = {};
    Kinematics::MODULE_COMMAND commands[kCount]{};
    CHECK(model.CalculateTargets(Velocity(0.f, 0.f, 1.f), feedback, commands));
    // 左前轮：最短路径反转一次、安装方向再反转一次，驱动最终为正。
    // 车轮目标为 -45 度，负转向安装方向将它换算为编码器 +1024。
    const float rpm[kCount] = {267.546379f, 267.546379f, 267.546379f, -267.546379f};
    const float counts[kCount] = {1024.f, 1024.f, 7168.f, 1024.f};
    for (unsigned int i = 0; i < kCount; ++i) {
        NEAR(commands[i].drive_rpm, rpm[i], 0.02);
        NEAR(commands[i].steer_count, counts[i], 0.01);
    }
}

void TestInvalidDriveSignClearsEntireBatch()
{
    const int8_t invalid[] = {0, 2, -2};
    for (int8_t bad : invalid) {
        Kinematics::MODULE_CONFIG configs[kCount]{};
        SetSquare(configs);
        configs[3].drive_sign = bad;
        Kinematics model(configs, 57.5f, 9.f, 3800.f);
        const float feedback[kCount] = {};
        for (unsigned int stopped = 0; stopped < 2; ++stopped) {
            Kinematics::MODULE_COMMAND commands[kCount]{};
            SeedCommands(commands);
            CHECK(!model.CalculateTargets(Velocity(stopped ? 0.f : 1000.f, 0.f, 0.f),
                                          feedback, commands));
            CheckCommandsCleared(commands);
        }
    }
}
} // namespace

int main()
{
    const struct Test { const char* name; void (*run)(); } tests[] = {
        {"translation_and_units", TestTranslation},
        {"rotation_and_module_order", TestRotation},
        {"mixed_motion_uniform_desaturation", TestMixedMotionDesaturation},
        {"stopped_solve", TestStoppedSolve},
        {"invalid_velocities_clear_outputs", TestInvalidVelocitiesClearOutputs},
        {"invalid_mechanism_parameters", TestInvalidMechanismParameters},
        {"invalid_coordinates", TestInvalidCoordinates},
        {"late_overflow_clears_earlier_wheels", TestLateOverflowClearsEarlierWheels},
        {"configuration_is_copied", TestConfigurationIsCopied},
        {"normalize_boundaries", TestNormalizeBoundaries},
        {"optimize_and_cosine_compensation", TestOptimizeAndCosineCompensation},
        {"invalid_optimize_clears_output", TestInvalidOptimizeClearsOutput},
        {"known_encoder_conversions", TestKnownEncoderConversions},
        {"encoder_round_trips", TestEncoderRoundTrips},
        {"invalid_encoder_inputs", TestInvalidEncoderInputs},
        {"invalid_encoder_configurations", TestInvalidEncoderConfigurations},
        {"complete_left_front_pipeline", TestCompleteLeftFrontPipeline},
        {"calculate_targets_rotation", TestCalculateTargetsRotation},
        {"calculate_targets_stopped", TestCalculateTargetsStopped},
        {"calculate_targets_late_invalid_feedback", TestCalculateTargetsLateInvalidFeedback},
        {"calculate_targets_invalid_velocity", TestCalculateTargetsInvalidVelocity},
        {"calculate_targets_late_invalid_configuration", TestCalculateTargetsLateInvalidConfiguration},
        {"drive_signs_preserve_wheel_geometry", TestDriveSignsDoNotChangeWheelGeometry},
        {"drive_sign_combines_with_optimization_and_steer_sign", TestDriveSignCombinesWithShortestPathAndSteerSign},
        {"invalid_drive_sign_clears_entire_batch", TestInvalidDriveSignClearsEntireBatch}
    };
    unsigned int passed = 0, failed = 0;
    for (const auto& test : tests) {
        try {
            test.run();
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
