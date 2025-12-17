//
// Created by mjw on 2022/9/19.
//

#ifndef GIMBALC_H
#define GIMBALC_H

#ifdef __cplusplus
extern "C" {
#endif
#include "stm32f4xx_hal.h"
#include "PIDC.h"
#include "drv_can.h"
#include "slidingmodec.h"
#include "normal_pid.h"
#include "motor_gm6020.h"

enum MeasureFeedbackMode : int8_t {
	ECD_MODE = 0, //ChassisYaw、fric和ram均采用编码器模式
	GYR_MODE = 1  //yaw和pitch均采用陀螺仪模式
};

enum GimbalWhichAngle : int8_t {
	YAW = 0,
	PITCH = 1
};

enum ShootWhichAngle : int8_t {
	RAM = 0,
	FRIC_L = 1,
	FRIC_R = 2
};

enum ControlMode : int8_t {
	KEY_MODE = 1,
	RC_MODE = 2,
	AUTOAIM_MODE = 3,
	NAV_MODE = 4
};

enum ControllerChoose : int8_t {
	NORMAL_PID = 1,
	MATLAB_PID = 2,
	SLIDING = 3 //滑模控制器
};

enum ChassisMotionMode : int8_t
{
	OFF = 1, //测试时可能暂时将key档设置为保护模式，故这里新增OFF模式
	FOLLOW = 3,
	SPIN = 2
};

// lyh留：由于原先保护模式的命名也经常让我看不懂，因此这里作出更改。
// 目前ON对应0、OFF对应1，可能比较反常。如有更好的想法，欢迎继续更改！
enum ProtectFlag : int8_t {
	PROTECT_ON = 0, // 启用保护模式
	PROTECT_OFF = 1, // 关闭保护模式
};

enum RcProtectFlag : int8_t {
	RC_PROTECT_ON = 0,
	RC_PROTECT_OFF = 1
};

enum FireMode : int8_t {
	NO_FIRE = 0,
	CONTINUOUS = 1,
	SINGLE = 2
};

// lyh留：这里由于原先命名较为混乱（其实是我看不懂），暂时没有改成较清晰的枚举类型
#define TOKEY 2 //???
#define OPENFRIC 3
#define CLOSEFRIC 1

enum SetRammerStatus : int8_t {
	CLOSE_RAM = 0,
	OPEN_RAM = 1,
	CRAZY_RAM = 2
};

enum IsFirePermitted : int8_t {
	FIRE_FORBID = 0,
	FIRE_PERMIT = 1
};

enum GetFricStatus : int8_t {
	FRIC_OFF = 0,
	FRIC_ON = 1
};

// MATLAB_PID相关
extern ExtU rtU;
extern ExtY rtY;

#define Pid_In rtU
#define Pid_Out rtY

// 以下是改变随动方向的函数接口
int16_t GetChassisTarget(void);
void SetChassisTarget(int16_t Target);
void SetYawTarget(float Target);

class Gimbalc
{
public:
	float yaw_target_angle_, pitch_target_angle_;

	// 底盘相关
	float chassis_dif_gain_ = 15, chassis_follow_yaw_target_ = 103.0f, yaw_bias_, chassis_vz_;
	float vx_, vy_;

	SetRammerStatus set_ram_status_;

	Motor motors[2]
	{
		{GYR_MODE,SLIDING,&hcan2,1.0,8192.0f,1,CAN_YAW_RCV_ID},
		{GYR_MODE,MATLAB_PID,&hcan1,1.0,8192.0f,-1,CAN_PIH_RCV_ID},
	};

	NormalPID pos_pid[2]
	{
		{1,1,1,1},
		{1,1,1,1}
	};
	NormalPID speed_pid[2]
	{
		{1,1,1,1},
		{1,1,1,1}
	};
	NormalPID ChassisYawPid{0.6,0.0,0.2,1000};

	SMC YawSMC{20, 150, 0, 0.01, 21, 27, 16384, 0.7, 1};

	Gimbalc();

	void PrintfTest(void);
	void ControlLoop(void);

private:
	ProtectFlag protect_flag_, last_protect_flag_;

	int8_t is_gimbal_online_;
	float pih_ecd_up_limit_ = 170, pih_ecd_low_limit_ = 120, pih_gyr_up_limit_ = 24, pih_gyr_low_limit_ = -24;

	bool chassis_comm_status_;
	ChassisMotionMode chassis_motion_mode_, last_chassis_motion_mode_ = FOLLOW;

	// lyh留：以下两个变量语义实在不清晰，暂时保留原命名，如有想法欢迎更改！
	int8_t warning_, last_warning_;

	int8_t last_nav_id_, nav_lost_timer_;

	void TargetInit(void);
	void PitchTargetLimit();
	void YawEcdClean(void);

	void UpdateRcAndNav(void);
	void SetGimbalTarget(void);
	void ChassisHandle(void);
	void ControllerParamChoose(int8_t control_mode);
	void ControllerCompute();

	void ProtectMode();

	void SendChassisData();
	void SendCurrent();
};

extern Gimbalc gimbal;
#ifdef __cplusplus
}

#endif
#endif //GIMBALC_H
