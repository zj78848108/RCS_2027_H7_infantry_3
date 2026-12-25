#pragma once
#include <cinttypes>
#include <cstring>
#include <cmath>
#include "PID.h"
#include "kalman.h"
#include "label.h"
#define WHEEL_RADIUS_MM 47.5f
#define GEAR_RATIO      36.0f

constexpr auto MAXSPEED = 5000;
//constexpr auto ADJUSTSPEED = 3000;

enum { ID1 = 0x201, ID2, ID3, ID4, ID5, ID6, ID7, ID8 };
enum { pre = 0, now };
enum pid_mode { speed = 0, position, speed2 };
enum motor_type { M3508, M3510, M2310, EC60, M6623, M6020, M2006 };
enum motor_mode { SPD, POS, ACE ,POS_IMU,SPD_SHOOT, POS_VEL };
enum function_type { chassis, pantile, shooter, supply };
typedef enum { UNINIT, UNCONNECTED, DISCONNECTED, FINE }motor_status_t;
#define SQRTF(x) ((x)>0?sqrtf(x):-sqrtf(-x))
#define T 1.e-3f

struct DrivePosLoopConfig
{
	bool enable_pos_loop = true;         /* 1: 全时速度积分位置环 + 速度前馈; 0: 退化为纯速度环便于实车对比 */
	float ff_gain = 1.0f;                /* 速度前馈系数（默认 1.0，保持原驾驶响应手感） */
	int32_t max_follow_err_counts = 4096;/* 跟随误差超前限幅（counts，4096 = 0.5 电机圈 ≈ 20 mm 轮程） */
	int32_t hold_deadband_counts = 25;   /* 驻车锁轮死区（counts，≈ 0.12 mm，防静默抖动与啸叫） */
	int32_t max_pos_corr_rpm = 1200;     /* 位置外环最大附加转速修正（rpm） */
	int32_t hold_engage_speed_rpm = 80;  /* 零指令减速至该转速以内后锁存驻车目标，避免急停回弹 */
	float speed_i_limit = 80000.f;       /* 速度内环位置式积分限幅（Ki=0.05 时对应最大积分电流 4000） */
	float pos_i_limit = 0.f;             /* 位置外环积分限幅（默认纯 P 外环，0） */
};
extern DrivePosLoopConfig g_drive_pos_cfg;

class Motor
{
	typedef motor_type type_t;
public:
	uint32_t ID;
	Kalman kalman{ 1.f,40.f };
	Motor(const motor_type type, const motor_mode mode, const function_type function, const uint32_t id, PID _speed, PID _position, PID _speed2);
	Motor(const motor_type type, const motor_mode mode, const function_type function, const uint32_t id, PID _speed, PID _position);//ACE模式
	Motor(const motor_type type, const motor_mode mode, const function_type function, const uint32_t id, PID _speed);
	void recorded_the_Laps();
	void Ontimer(uint8_t idata[][8], uint8_t* odata);
	float K_ROTATION = -0.01;
	void MarkFeedbackReceived(TickType_t tick);
	bool IsFeedbackFresh(TickType_t current_tick,TickType_t timeout_ticks) const;
	void ClearOutput(uint8_t* output_data);
	void SetDriveHoldInhibit(bool inhibit);
	bool IsDriveHoldInhibited() const;
private:
	motor_status_t m_status = UNINIT;
	int32_t old_torque_current = 0;
	int32_t disconnectCount = 0;
	const int32_t disconnectMax = 20;
	void getmax(const type_t type);
	void StatusIdentifier(int32_t torque_current);
	void GetDistanceFromMechanicalAngle();
	static int16_t getword(const uint8_t high, const uint8_t low);
	static int32_t setrange(const int32_t original, const int32_t range);
	type_t type;
	TickType_t last_feedback_tick_ = 0;
	bool feedback_received_ = false;
	bool steer_target_initialized_ = false;
	float pos_target_frac_ = 0.f;
	int32_t last_drive_setspeed_ = 0;
	bool drive_pos_initialized_ = false;
	volatile bool drive_hold_inhibit_ = false;
public:
	function_type function;
	uint16_t need_curcircle;
	static int16_t getdeltaa(int16_t diff);
	static float getAngleDifference(float target, float current);
	uint8_t getStatus()const;
	int32_t current{}, curspeed{}, setcurrent{},setspeed{}, torque_current, motor_status, motor_angle_status, sum_angle{};//这个current用于输出电流或者电压
	int32_t set_sum_angle{}, pos_err_counts{}, vel_target_rpm{};
	bool drive_pos_holding = false;
	int16_t adjspeed{};
	int16_t maxspeed{}, maxcurrent{};
	Kalman currentKalman{ 1.f,40.f };
	int temperature;
	int32_t stopAngle;
	int32_t mode{};
	int round_count;
	bool pd = 0, spinning = 0;//pd:单次拨弹 spinning:一秒八发
	PID pid[2];
	float Torque_constant_2006 = (0.18*10)/10000;
	float setangle{}, angle[2]{},distance{}, initial_x{}, rota_angle{}, reset_rota_angle{}, delta_angle{};
	float Torque_left;
	float Torque_right;
	float const_dx = 0.004974;// m / s  /rpm
};
//此处要根据实际不同can线上的电机数量进行更改
extern Motor can1_motor[CAN1_MOTOR_NUM];
extern Motor can2_motor[CAN2_MOTOR_NUM];
