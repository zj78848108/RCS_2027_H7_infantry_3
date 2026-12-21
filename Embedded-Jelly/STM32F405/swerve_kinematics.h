#pragma once
#include <cstdint>

class SWERVE_KINEMATICS
{
public:
    // 四个舵轮模块
    static constexpr unsigned int MODULE_COUNT = 4;

    struct CHASSIS_VELOCITY
    {
        float vx = 0.f;
        float vy = 0.f;
        float wz = 0.f;
    };

	struct MODULE_CONFIG
	{
		float x = 0.f;
		float y = 0.f;
        uint16_t steer_zero_count = 0; //车轮朝前的编码器计数值
        int8_t drive_sign = 1; //驱动方向修正
		int8_t steer_sign = 1; //转向方向修正
	};

	struct MODULE_STATE
	{
		float speed_rpm = 0.f;
		float angle_rad = 0.f;
	};

	struct OPTIMIZED_MODULE_STATE
	{
		float speed_rpm = 0.f;
		float angle_rad = 0.f;
		float angle_error_rad = 0.f;
	};//优化后的模块状态

	// 单个模块最终的电机目标：驱动电机轴 rpm、转向编码器计数。
	struct MODULE_COMMAND
	{
		float drive_rpm = 0.f;
		float steer_count = 0.f;
	};

	SWERVE_KINEMATICS(
		const MODULE_CONFIG(&configs)[MODULE_COUNT],
		float wheel_radius_mm,  //半径
		float drive_ratio,      //传动比
		float max_motor_rpm);   //最大转速

	bool Solve(const CHASSIS_VELOCITY& velocity, MODULE_STATE(&states)[MODULE_COUNT]) const;
	// 统一完成四轮解算、反馈换算、最短路径和余弦补偿。
	// 任一模块失败时返回 false，并将四份 commands 全部清零。
	bool CalculateTargets(const CHASSIS_VELOCITY& velocity,	const float (&steer_encoder_counts)[MODULE_COUNT], MODULE_COMMAND (&commands)[MODULE_COUNT]) const;
	static float NormalizeAngle(float angle_rad); //角度归一化，[-π, π)
	bool Optimize(const MODULE_STATE& target, float current_angle_rad, OPTIMIZED_MODULE_STATE& result) const;//最短转向路径优化函数
	bool EncoderToModuleAngle(unsigned int module_index, float encoder_count, float& angle_rad) const;//编码器计数转舵轮角度
	bool ModuleAngleToEncoder(unsigned int module_index, float angle_rad, float& encoder_count) const;//舵轮角度转编码器计数


private:    
    // 后续放置模块配置和机构参数
	MODULE_CONFIG module_configs_[MODULE_COUNT]{};
	float wheel_radius_mm_ = 0.f;
	float drive_ratio_ = 0.f;
	float max_motor_rpm_ = 0.f;

	static constexpr float kPi = 3.14159265358979323846f;

};
