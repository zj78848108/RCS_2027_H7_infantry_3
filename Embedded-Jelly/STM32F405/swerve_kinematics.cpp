#include "swerve_kinematics.h"
#include <cmath>

SWERVE_KINEMATICS::SWERVE_KINEMATICS(const MODULE_CONFIG(&configs)[MODULE_COUNT], float wheel_radius_mm, float drive_ratio, float max_motor_rpm)
	: wheel_radius_mm_(wheel_radius_mm)
	, drive_ratio_(drive_ratio)
	, max_motor_rpm_(max_motor_rpm)
{
	for (unsigned int i = 0; i < MODULE_COUNT; ++i)
	{
		module_configs_[i] = configs[i];
	}
}

bool SWERVE_KINEMATICS::Solve(const CHASSIS_VELOCITY& velocity, MODULE_STATE(&states)[MODULE_COUNT]) const {
	for (unsigned int i = 0; i < MODULE_COUNT; ++i)
	{
		states[i] = MODULE_STATE{};
	}

	if (!std::isfinite(velocity.vx) ||
		!std::isfinite(velocity.vy) ||
		!std::isfinite(velocity.wz) ||
		!std::isfinite(wheel_radius_mm_) ||
		wheel_radius_mm_ <= 0.f ||
		!std::isfinite(drive_ratio_) ||
		drive_ratio_ <= 0.f ||
		!std::isfinite(max_motor_rpm_) ||
		max_motor_rpm_ <= 0.f )
	{
		return false;
	}//检查输入

	for (unsigned int i = 0; i < MODULE_COUNT; ++i)
	{
		if (!std::isfinite(module_configs_[i].x) ||
			!std::isfinite(module_configs_[i].y))
		{
			return false;
		}
	}//检查坐标

	for (unsigned int i = 0; i < MODULE_COUNT; ++i)
	{
		float wheel_vx = velocity.vx - velocity.wz * module_configs_[i].y;
		float wheel_vy = velocity.vy + velocity.wz * module_configs_[i].x;

		float angle_rad = std::atan2(wheel_vy, wheel_vx);
		float wheel_speed = hypot(wheel_vx, wheel_vy);
		states[i].angle_rad = angle_rad;
		states[i].speed_rpm = wheel_speed * 60.0f * drive_ratio_ / (2.0f * kPi * wheel_radius_mm_);

		if (!std::isfinite(wheel_vx) ||
			!std::isfinite(wheel_vy) ||
			!std::isfinite(wheel_speed) ||
			!std::isfinite(states[i].angle_rad) ||
			!std::isfinite(states[i].speed_rpm))
		{
			for (unsigned int j = 0; j < MODULE_COUNT; ++j)
			{
				states[j] = MODULE_STATE{};
			}

			return false;
		}//检查计算结果，出错清零
	}

	float peak_speed_rpm = 0.f;
	for (unsigned int i = 0; i < MODULE_COUNT; ++i)
	{
		if (std::fabs(states[i].speed_rpm) > peak_speed_rpm)
		{
			peak_speed_rpm = std::fabs(states[i].speed_rpm);
		}
		
	}
	if (peak_speed_rpm > max_motor_rpm_)
	{
		const float scale = max_motor_rpm_ / peak_speed_rpm;
		for (unsigned int j = 0; j < MODULE_COUNT; ++j)
		{
			states[j].speed_rpm *= scale;
		}
	}

	return true;
}

bool SWERVE_KINEMATICS::CalculateTargets(const CHASSIS_VELOCITY& velocity, const float (&steer_encoder_counts)[MODULE_COUNT], MODULE_COMMAND (&commands)[MODULE_COUNT]) const
{
	for (unsigned int i = 0; i < MODULE_COUNT; ++i)
	{
		commands[i] = MODULE_COMMAND{};
	}

	MODULE_STATE targets[MODULE_COUNT]{};
	if (!Solve(velocity, targets)) return false;

	// 先生成整组临时目标，后轮失败时不会泄漏前轮的部分结果。
	MODULE_COMMAND pending[MODULE_COUNT]{};
	for (unsigned int i = 0; i < MODULE_COUNT; ++i)
	{
		if (module_configs_[i].drive_sign != 1 &&
			module_configs_[i].drive_sign != -1)
		{
			return false;
		}

		float current_angle_rad = 0.f;
		OPTIMIZED_MODULE_STATE optimized{};
		if (!EncoderToModuleAngle(i, steer_encoder_counts[i], current_angle_rad) ||
			!Optimize(targets[i], current_angle_rad, optimized) ||
			!ModuleAngleToEncoder(i, optimized.angle_rad, pending[i].steer_count))
		{
			return false;
		}
		pending[i].drive_rpm = optimized.speed_rpm *
			static_cast<float>(module_configs_[i].drive_sign);
	}

	for (unsigned int i = 0; i < MODULE_COUNT; ++i)
	{
		commands[i] = pending[i];
	}
	return true;
}

float SWERVE_KINEMATICS::NormalizeAngle(float angle_rad) {
	if (!std::isfinite(angle_rad)) {
		return 0.f;
	}

	float wrapped = std::fmod(angle_rad, 2.f * kPi);

	while (wrapped >= kPi) {
		wrapped -= 2.0f * kPi;
	}
	while (wrapped < -kPi) {
		wrapped += 2.0f * kPi;
	}
	return wrapped;
}

bool SWERVE_KINEMATICS::Optimize(const MODULE_STATE& target, float current_angle_rad, OPTIMIZED_MODULE_STATE& result) const {
		result = OPTIMIZED_MODULE_STATE{};

		if (!std::isfinite(target.angle_rad) ||
			!std::isfinite(target.speed_rpm) ||
			!std::isfinite(current_angle_rad))
		{
			return false;
		}

		float current_angle = NormalizeAngle(current_angle_rad);
		float target_angle = NormalizeAngle(target.angle_rad);

		if (target.speed_rpm == 0.f) {
			result.angle_rad = current_angle;
			result.speed_rpm = 0.f;
			result.angle_error_rad = 0.f;
			return true;
		}

		float error_angle = NormalizeAngle(target_angle - current_angle);

		if (std::fabs(error_angle) > kPi / 2.f) {
			result.angle_rad = NormalizeAngle(target_angle + kPi);
			result.speed_rpm = -target.speed_rpm;
			result.angle_error_rad = NormalizeAngle(result.angle_rad - current_angle);
		}
		else {
			result.angle_rad = target_angle;
			result.speed_rpm = target.speed_rpm;
			result.angle_error_rad = error_angle;
		}

		const float k_cos = fmax(0.f, std::cos(result.angle_error_rad));
		result.speed_rpm *= k_cos;

		return true;
}

bool SWERVE_KINEMATICS::EncoderToModuleAngle(unsigned int module_index, float encoder_count, float& angle_rad) const {

	angle_rad = 0.f;

	if (module_index >= MODULE_COUNT) {
		return false;
	}
	if (!std::isfinite(encoder_count) ||
		encoder_count < 0.f ||
		encoder_count >= 8192.0f ||
		(module_configs_[module_index].steer_sign != 1 &&
			module_configs_[module_index].steer_sign != -1) ||
		module_configs_[module_index].steer_zero_count >= 8192.0f)
	{
		return false;
	}

	float encoder_error = encoder_count - static_cast<float>(module_configs_[module_index].steer_zero_count);
	angle_rad = NormalizeAngle(encoder_error * 2 * kPi /8192.0f * static_cast<float>(module_configs_[module_index].steer_sign));

	return true;
}

bool SWERVE_KINEMATICS::ModuleAngleToEncoder(unsigned int module_index, float angle_rad, float& encoder_count) const {

	encoder_count = 0.f;
	if (module_index >= MODULE_COUNT) {
		return false;
	}
	if (!std::isfinite(angle_rad) ||
		(module_configs_[module_index].steer_sign != 1 &&
			module_configs_[module_index].steer_sign != -1) ||
		module_configs_[module_index].steer_zero_count >= 8192.0f)
	{
		return false;
	}

	float encoder_error = NormalizeAngle(angle_rad) * 8192.0f / (2 * kPi) * static_cast<float>(module_configs_[module_index].steer_sign);
	float encoder_value = static_cast<float>(module_configs_[module_index].steer_zero_count) + encoder_error;
	while (encoder_value < 0.f) {
		encoder_value += 8192.f;
	}
	while (encoder_value >= 8192.f) {
		encoder_value -= 8192.f;
	}
	encoder_count = encoder_value;
	return true;
}
