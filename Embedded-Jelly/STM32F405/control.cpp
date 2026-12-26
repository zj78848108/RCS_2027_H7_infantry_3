#include "control.h"
#include "tim.h"
#include "judgement.h"
#include "HTmotor.h"
#include "RC.h"
#include "Heat_limit.h"
#include "xuc_can.h"
#include "swerve_kinematics.h"

#define CTRL_PERIOD_MS          10      // 控制周期，可按实际循环频率调整
#define JAM_CURRENT_THRESHOLD   9000    // 卡弹电流阈值，需结合实机调参
#define JAM_DETECT_TIME_MS      1500    // 超阈值持续该时间后判定卡弹
#define JAM_BACK_TIME_MS        2100    // 卡弹后反转持续时间

namespace
{
	SWERVE_KINEMATICS CreateChassisKinematics()
	{
		SWERVE_KINEMATICS::MODULE_CONFIG configs[SWERVE_KINEMATICS::MODULE_COUNT]{};

		// 左前
		configs[0].x = 179.f;
		configs[0].y = 179.f;

		// 右前
		configs[1].x = 179.f;
		configs[1].y = -179.f;

		// 右后
		configs[2].x = -179.f;
		configs[2].y = -179.f;

		// 左后
		configs[3].x = -179.f;
		configs[3].y = 179.f;

		constexpr unsigned int count = SWERVE_KINEMATICS::MODULE_COUNT;

		// 顺序：左前、右前、右后、左后。
		// 车轮朝车体正前方的 M6020 读数，按轮位排列：左前 ID6、右前 ID5、右后 ID7、左后 ID8。
		constexpr uint16_t steer_zero_counts[count] = {340, 7161, 4388, 7195};
		constexpr int8_t drive_signs[count] = {-1, 1, -1, -1}; // LF/RB/LB 负转速前进，RF 正转速前进
		constexpr int8_t steer_signs[count] = {-1, -1, -1, -1}; // 俯视逆时针转动时，编码器计数按回绕规律减小

		for (unsigned int i = 0; i < count; ++i)
		{
			configs[i].steer_zero_count = steer_zero_counts[i];
			configs[i].drive_sign = drive_signs[i];
			configs[i].steer_sign = steer_signs[i];
		}

		return SWERVE_KINEMATICS(
			configs,
			57.5f,  // 轮半径，mm
			9.f,    // 电机转数 / 车轮转数
			3800.f  // 电机目标转速上限，rpm
		);
	}

	SWERVE_KINEMATICS chassis_kinematics = CreateChassisKinematics();
}

void CONTROL::Init(std::vector<Motor*> motor)
{
	int num1{}, num2{}, num3{}, num4{};
	for (int i = 0; i < motor.size(); i++)
	{
		switch (motor[i]->function)
		{
		case(function_type::chassis):
			chassis_motor[num1++] = motor[i];
			break;
		case(function_type::pantile):
			pantile_motor[num2++] = motor[i];
			break;
		case(function_type::shooter):
			shooter_motor[num3++] = motor[i];
			break;
		case(function_type::supply):
			supply_motor[num4] = motor[i];
			supply_motor[num4++]->need_curcircle = false;			
		default:
			break;
		}
	}

	Motor* yaw = pantile_motor[PANTILE::YAW];

	if (yaw == nullptr) return;
	else if (yaw->mode == POS) {
		pantile.mark_yaw = para.initial_yaw;
		pantile_motor[PANTILE::TYPE::YAW]->setangle = para.initial_yaw;
	}
	else if (yaw->mode == POS_IMU && xuc.ControlEnabled()) {
		pantile_motor[PANTILE::TYPE::YAW]->setangle = 0.0f;
	}
}

void CONTROL::Control_Chassis(
	const SWERVE_KINEMATICS::CHASSIS_VELOCITY& velocity)
{
	chassis.speedx = 0.f;
	chassis.speedy = 0.f;
	chassis.speedz = 0.f;

	// 当前只开放 SEPARATE 模式下的底盘控制。
	if (mode != CONTROL::SEPARATE) return;

	chassis.speedx = velocity.vx;
	chassis.speedy = velocity.vy;
	chassis.speedz = velocity.wz;
}

void CONTROL::Control_Pantile(float ch_yaw, float ch_pitch)
{
	ch_pitch *= (-1.f);
    ch_yaw *= (1.f);// 修改方向

	Motor* yaw = pantile_motor[PANTILE::YAW];
	if (yaw == nullptr) return;

	DMmotor[2].setSpeed = 1.5;
	if (yaw->mode == POS) {
		ctrl.pantile.mark_yaw -= pantile.sensitivity_yaw * ch_yaw * 30.0f;
		if (ctrl.pantile.mark_yaw > 8192.0)ctrl.pantile.mark_yaw -= 8192.0;
		if (ctrl.pantile.mark_yaw < 0.0)ctrl.pantile.mark_yaw += 8192.0;
		yaw->setangle = ctrl.pantile.mark_yaw;
		DMmotor[2].setPos += ch_pitch * pantile.sensitivity_pitch;
	}
	else if (yaw->mode == POS_IMU && xuc.ControlEnabled()) {
		ApplyAutoAimTarget();
	}
	if (DMmotor[2].setPos >= 0.50f) DMmotor[2].setPos = 0.50f;
	if (DMmotor[2].setPos <= -0.25f) DMmotor[2].setPos = -0.25f;
}

CONTROL::FEED_COMMAND CONTROL::Control_Shooter(bool feeder_ready, bool feeder_blocked){
	static TickType_t last_fire_tick = 0;
	static TickType_t blocked_start_tick = 0;
	static TickType_t reverse_start_tick = 0;

	static bool fire_hold_active = false;
	static bool detecting_block = false;

	FEED_COMMAND command{};
	const TickType_t now_tick = xTaskGetTickCount();

	const TickType_t fire_hold_ticks = pdMS_TO_TICKS(60);
	const TickType_t block_detect_ticks = pdMS_TO_TICKS(1500);
	const TickType_t reverse_ticks = pdMS_TO_TICKS(2100);

	const auto reset_feed = [&]()
		{
			fire_hold_active = false;
			detecting_block = false;
			shooter.jam_block = false;
		};

	heatLimiter.Update();

	// 异常或停止时取消所有供弹状态。
	if (!feeder_ready || !rc.HasFreshInput(now_tick, pdMS_TO_TICKS(50)) ||
		rc.rc.pause_key != 0 ||	mode == CONTROL::STOP || mode == CONTROL::RESET){
		reset_feed();
		return command;
	}

	Motor* left = shooter_motor[0];	Motor* right = shooter_motor[1];

	if (left == nullptr || right == nullptr || !std::isfinite(left->curspeed) ||
		!std::isfinite(right->curspeed) || std::fabs(left->curspeed) <= 5000.f ||
		std::fabs(right->curspeed) <= 5000.f){
		reset_feed();
		return command;
	}

	const bool auto_fire = mode == CONTROL::AUTOAIM && shooter.auto_shoot && xuc.fire_auto == 1;
	const bool manual_fire =mode == CONTROL::FIRE && rc.rc.ch[2] > 330;

	if (auto_fire || manual_fire)
	{
		last_fire_tick = now_tick;
		fire_hold_active = true;
	}

	if (shooter.jam_block)
	{
		const TickType_t elapsed = now_tick - reverse_start_tick;

		if (elapsed >= reverse_ticks)
		{
			reset_feed();
			return command;
		}

		command.action = FEED_ACTION::REVERSE;
		command.speed_scale = 0.25f;
		return command;
	}

	const TickType_t fire_elapsed = now_tick - last_fire_tick;

	if (!fire_hold_active || fire_elapsed >= fire_hold_ticks)
	{
		reset_feed();
		return command;
	}

	if (!heatLimiter.CanFire())
	{
		detecting_block = false;
		return command;
	}

	// 正转期间检查是否持续堵转。
	if (feeder_blocked)
	{
		if (!detecting_block)
		{
			blocked_start_tick = now_tick;
			detecting_block = true;
		}

		const TickType_t elapsed = now_tick - blocked_start_tick;

		if (elapsed >= block_detect_ticks)
		{
			shooter.jam_block = true;
			reverse_start_tick = now_tick;
			detecting_block = false;

			command.action = FEED_ACTION::REVERSE;
			command.speed_scale = 0.25f;
			return command;
		}
	}
	else
	{
		detecting_block = false;
	}

	command.action = FEED_ACTION::FORWARD;
	command.speed_scale = heatLimiter.GetFireSpeedScale();
	return command;
}

bool CONTROL::ApplyAutoAimTarget()
{
	if (!xuc.ControlEnabled()) {
		return false;
	}

	const float target_yaw_rad = xuc.GetTargetYawRad();
	const float target_pitch_rad = xuc.GetTargetPitchRad();
	const float imu_pitch_rad = xuc.GetImuPitchRad();
	if (!std::isfinite(target_yaw_rad) ||
		!std::isfinite(target_pitch_rad) ||
		!std::isfinite(imu_pitch_rad)) {
		return false;
	}
	Motor* yaw = pantile_motor[PANTILE::YAW];
	if (yaw == nullptr) return false;

	yaw->mode = POS_IMU;
	yaw->setangle = xuc.GetTargetYawDeg();

	float pitch_error_rad = target_pitch_rad - imu_pitch_rad;
	while (pitch_error_rad > PI) pitch_error_rad -= 2.0f * PI;
	while (pitch_error_rad < -PI) pitch_error_rad += 2.0f * PI;

	DMmotor[2].setSpeed = 1.5f;
	// DM 电机正方向与 IMU pitch 正方向相反，因此从当前电机位置减去姿态误差。
	DMmotor[2].setPos = DMmotor[2].pos - pitch_error_rad;

	if (DMmotor[2].setPos > 0.50f) DMmotor[2].setPos = 0.50f;
	if (DMmotor[2].setPos < -0.25f) DMmotor[2].setPos = -0.25f;
	return true;
}

void CONTROL::PANTILE::Keep_Pantile(float angleKeep, PANTILE::TYPE type)
{
	float delta = 0;
	if (type == YAW)
	{
		delta = degreeToMechanical(ctrl.GetDelta(angleKeep - xuc.GetImuYawDeg()));
		if (delta <= -4096.f)
			delta += 8192.f;
		else if (delta >= 4096.f)
			delta -= 8192.f;
		if (abs(delta) >= 10.f)
			mark_yaw += pantile_PID[PANTILE::YAW].Delta(delta);
	}
	else if (type == PITCH)
	{
		delta = degreeToMechanical(ctrl.GetDelta(angleKeep - xuc.GetImuPitchDeg()));
		if (delta <= -4096.f)
			delta += 8192.f;
		else if (delta >= 4096.f)
			delta -= 8192.f;

		if (abs(delta) >= 10.f)
		{
			mark_pitch += pantile_PID[PANTILE::PITCH].Delta(delta);
		}
	}
}

void CONTROL::CHASSIS::Keep_Direction()
{
	Motor* yaw = ctrl.pantile_motor[CONTROL::PANTILE::YAW];
	if (yaw == nullptr) {
		speedx = 0;
		speedy = 0;
		speedz = 0;
		return;
	}

	double s_x = speedx, s_y = speedy;
	double theat = ctrl.GetDelta(mechanicalToDegree(yaw->angle[now])
		- mechanicalToDegree(para.initial_yaw)) / 180.f;
	double st = sin(theat*PI);
	double ct = cos(theat*PI);
	speedx = s_x * ct + s_y * st;
	speedy = -s_x * st + s_y * ct;
}

void CONTROL::CHASSIS::Update()
{
	// 失败或停机时同时清除输入，避免恢复后继续使用旧速度指令。
	const auto stop_chassis = [this]()
	{
		speedx = 0.f;
		speedy = 0.f;
		speedz = 0.f;
		for (unsigned int i = 0; i < SWERVE_KINEMATICS::MODULE_COUNT; ++i)
		{
			Motor* drive = ctrl.chassis_motor[DRIVE_LF + i];
			if (drive != nullptr)
			{
				drive->setspeed = 0;
				drive->SetDriveHoldInhibit(true);
			}
		}
	};

	const TickType_t current_tick = xTaskGetTickCount();
	const TickType_t timeout_ticks = pdMS_TO_TICKS(50);

	const TickType_t rc_timeout_ticks = pdMS_TO_TICKS(50);

	if (!rc.HasFreshInput(current_tick, rc_timeout_ticks) || ctrl.mode == CONTROL::STOP ||
		ctrl.mode == CONTROL::RESET || rc.rc.pause_key != 0)
	{
		stop_chassis();
		return;
	}

	// 当前输入已采用车体坐标，不进行依赖 Yaw 的坐标转换。
	SWERVE_KINEMATICS::CHASSIS_VELOCITY velocity{};
	velocity.vx = speedx;
	velocity.vy = speedy;
	velocity.wz = speedz;

	float steer_encoder_counts[SWERVE_KINEMATICS::MODULE_COUNT]{};
	for (unsigned int i = 0; i < SWERVE_KINEMATICS::MODULE_COUNT; ++i)
	{
		Motor* drive = ctrl.chassis_motor[DRIVE_LF + i];
		Motor* steer = ctrl.chassis_motor[STEER_LF + i];
		if (drive == nullptr || steer == nullptr)
		{
			stop_chassis();
			return;
		}
		if (!drive->IsFeedbackFresh(current_tick, timeout_ticks) ||
			!steer->IsFeedbackFresh(current_tick, timeout_ticks))
		{
			stop_chassis();
			return;
		}
		// 任意驱动或转向电机过温，停止整个底盘的驱动。
		if (drive->temperature > 70 || steer->temperature > 70)
		{
			stop_chassis();
			return;
		}

		steer_encoder_counts[i] = steer->angle[now];
	}

	SWERVE_KINEMATICS::MODULE_COMMAND commands[SWERVE_KINEMATICS::MODULE_COUNT]{};
	if (!chassis_kinematics.CalculateTargets(velocity, steer_encoder_counts, commands))
	{
		stop_chassis();
		return;
	}

	if (velocity.vx == 0.f && velocity.vy == 0.f && velocity.wz == 0.f)
	{
		for (unsigned int i = 0; i < SWERVE_KINEMATICS::MODULE_COUNT; ++i)
		{
			ctrl.chassis_motor[DRIVE_LF + i]->setspeed = 0;
			ctrl.chassis_motor[DRIVE_LF + i]->SetDriveHoldInhibit(false);
		}
		return; //零速处理，保持舵向，驱动进入位置环驻车锁轮
	}

	// 转速已经过同比限幅及余弦补偿；转向目标已经换算为编码器计数。
	for (unsigned int i = 0; i < SWERVE_KINEMATICS::MODULE_COUNT; ++i)
	{
		ctrl.chassis_motor[DRIVE_LF + i]->setspeed = static_cast<int32_t>(commands[i].drive_rpm);
		ctrl.chassis_motor[DRIVE_LF + i]->SetDriveHoldInhibit(false);
		ctrl.chassis_motor[STEER_LF + i]->setangle = commands[i].steer_count;
	}
}

void CONTROL::CHASSIS::UpdateFromBoard(const BoardControlOutput& command)
{
	// 与本地 SBUS 路径相同的失效安全：全部验证通过后再一次性提交新目标。
	const auto stop_chassis = [this](bool inhibit_hold)
	{
		speedx = 0.f;
		speedy = 0.f;
		speedz = 0.f;
		for (unsigned int i = 0; i < SWERVE_KINEMATICS::MODULE_COUNT; ++i)
		{
			Motor* drive = ctrl.chassis_motor[DRIVE_LF + i];
			if (drive != nullptr)
			{
				drive->setspeed = 0;
				drive->SetDriveHoldInhibit(inhibit_hold);
			}
		}
	};

	// torque_inhibited / zero_drive 由双板状态机在失能、急停锁存、20~50 ms 停车窗口给出。
	const bool inhibit_hold = command.torque_inhibited ||
		(!command.zero_drive && command.mode == BOARD_CHASSIS_MODE_ZERO_FORCE) ||
		command.mode > BOARD_CHASSIS_MODE_MAX ||
		!std::isfinite(command.vx_mm_s) || !std::isfinite(command.vy_mm_s) || !std::isfinite(command.wz_rad_s) ||
		(BOARD_ZERO_OUTPUT_TEST != 0);
	if (inhibit_hold || command.zero_drive || command.mode == BOARD_CHASSIS_MODE_ZERO_FORCE)
	{
		stop_chassis(inhibit_hold);
		return;
	}

	const TickType_t current_tick = xTaskGetTickCount();
	const TickType_t timeout_ticks = pdMS_TO_TICKS(50);

	SWERVE_KINEMATICS::CHASSIS_VELOCITY velocity{};
	velocity.vx = command.vx_mm_s;
	velocity.vy = command.vy_mm_s;
	velocity.wz = command.wz_rad_s;

	// 状态机已换算到底盘系；这里再限一次幅，防止异常参数表或调试覆盖值越界。
	const float max_linear = BOARD_CHASSIS_MAX_LINEAR_MM_S > 0.0f ? BOARD_CHASSIS_MAX_LINEAR_MM_S : 0.0f;
	const float max_angular = BOARD_CHASSIS_MAX_ANGULAR_RAD_S > 0.0f ? BOARD_CHASSIS_MAX_ANGULAR_RAD_S : 0.0f;
	float linear_magnitude = std::sqrt(velocity.vx * velocity.vx + velocity.vy * velocity.vy);
	if (linear_magnitude > max_linear && linear_magnitude > 0.0f)
	{
		const float scale = max_linear / linear_magnitude;
		velocity.vx *= scale;
		velocity.vy *= scale;
		linear_magnitude = max_linear;
	}
	if (velocity.wz > max_angular) velocity.wz = max_angular;
	else if (velocity.wz < -max_angular) velocity.wz = -max_angular;

	float steer_encoder_counts[SWERVE_KINEMATICS::MODULE_COUNT]{};
	for (unsigned int i = 0; i < SWERVE_KINEMATICS::MODULE_COUNT; ++i)
	{
		Motor* drive = ctrl.chassis_motor[DRIVE_LF + i];
		Motor* steer = ctrl.chassis_motor[STEER_LF + i];
		if (drive == nullptr || steer == nullptr)
		{
			stop_chassis(true);
			return;
		}
		if (!drive->IsFeedbackFresh(current_tick, timeout_ticks) ||
			!steer->IsFeedbackFresh(current_tick, timeout_ticks))
		{
			stop_chassis(true);
			return;
		}
		if (drive->temperature > 70 || steer->temperature > 70)
		{
			stop_chassis(true);
			return;
		}
		steer_encoder_counts[i] = steer->angle[now];
	}

	SWERVE_KINEMATICS::MODULE_COMMAND commands[SWERVE_KINEMATICS::MODULE_COUNT]{};
	if (!chassis_kinematics.CalculateTargets(velocity, steer_encoder_counts, commands))
	{
		stop_chassis(true);
		return;
	}

	speedx = velocity.vx;
	speedy = velocity.vy;
	speedz = velocity.wz;

	// 零指令：保持当前舵向，只把驱动目标清零（POS_VEL 模式下自动刹停并锁轮）。
	if (velocity.vx == 0.f && velocity.vy == 0.f && velocity.wz == 0.f)
	{
		for (unsigned int i = 0; i < SWERVE_KINEMATICS::MODULE_COUNT; ++i)
		{
			ctrl.chassis_motor[DRIVE_LF + i]->setspeed = 0;
			ctrl.chassis_motor[DRIVE_LF + i]->SetDriveHoldInhibit(false);
		}
		return;
	}

	for (unsigned int i = 0; i < SWERVE_KINEMATICS::MODULE_COUNT; ++i)
	{
		ctrl.chassis_motor[DRIVE_LF + i]->setspeed = static_cast<int32_t>(commands[i].drive_rpm);
		ctrl.chassis_motor[DRIVE_LF + i]->SetDriveHoldInhibit(false);
		ctrl.chassis_motor[STEER_LF + i]->setangle = commands[i].steer_count;
	}
}

void CONTROL::PANTILE::Update()
{

	if (mark_yaw > 8192.0)mark_yaw -= 8192.0;
	if (mark_yaw < 0.0)mark_yaw += 8192.0;

	mark_pitch = std::max(std::min(mark_pitch, para.pitch_max), para.pitch_min);

}

void CONTROL::SHOOTER::Update()
{
	if (openRub)
	{
		ctrl.shooter_motor[0]->setspeed = shoot_speed;
		ctrl.shooter_motor[1]->setspeed = -shoot_speed;
	}
	else
	{
		ctrl.shooter_motor[0]->setspeed = 0;
		ctrl.shooter_motor[1]->setspeed = 0;
	}
}

float CONTROL::CHASSIS::Ramp(float setval, float curval, uint32_t RampSlope)
{

	if ((setval - curval) >= 0)
	{
		curval += RampSlope;
		curval = std::min(curval, setval);
	}
	else
	{
		curval -= RampSlope;
		curval = std::max(curval, setval);
	}

	return curval;
}

float CONTROL::GetDelta(float delta)
{
	if (delta <= -180.f)
	{
		delta += 360.f;
	}

	if (delta > 180.f)
	{
		delta -= 360.f;
	}
	return delta;
}

int16_t CONTROL::Setrange(const int16_t original, const int16_t range)
{
	return fmaxf(fminf(range, original), -range);
}

extern uint8_t Power_stsRx[];
