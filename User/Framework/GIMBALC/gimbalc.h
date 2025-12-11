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

////兵种选择
//#define MECANUM1 1 //老麦轮 √ 已退休
//#define MECANUM2 2 //新麦轮 √
//#define OMNI 3 //全向轮
//#define HERO 4 //英雄云台 √
//#define BALANCE 5//平衡步兵
//
//#define GIMBAL OMNI

enum MeasureFeedbackMode : int8_t {
	ECD_MODE = 0, //ChassisYaw、fric和ram均采用编码器模式
	GYR_MODE = 1  //yaw和pitch均采用陀螺仪模式
};

enum GimbalWhichAngle : int8_t { //单云台，不包含发射机构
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

//模式赋值
// #define ZIYOU  1
// #define STOP 1 //急停
// #define FOLLOW  3
// #define SPIN  2

// #define SPIN 4
// #define CAR_PROTECT 5
// #define RC_OFFLINE 6
//

enum ChassisMotionMode : int8_t
{
	OFF = 1, //目前使用vt13遥控器，将该键位设置为保护模式，故这里设置为OFF模式
	FOLLOW = 3,
	SPIN = 2
};

enum ProtectFlag : int8_t {
	PROTECT_ON = 0,
	PROTECT_OFF = 1,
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

//保护模式赋值
// #define PROTECT 4 //咋都没用呢！
#define TOKEY 2 //???
#define OPENFRIC 3
#define CLOSEFRIC 1
// #define PROTECT_ON 0
// #define PROTECT_OFF 1

// //摩擦轮状态
// #define CLOSERAMMER 0
// #define OPENRAMMER 1
// #define CRAZYRAMMER 2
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

//MATLAB_PID相关
extern ExtU rtU;
extern ExtY rtY;

#define Pid_In rtU
#define Pid_Out rtY

//以下是改变随动方向的函数接口
int16_t GetChassisTarget(void);
void SetChassisTarget(int16_t Target);
void SetYawTarget(float Target);

class Gimbalc
{
public:
	// ControlMode control_mode_;

	float yaw_target_angle_, pitch_target_angle_;
	float chassis_dif_gain_ = 15, chassis_follow_yaw_target_ = 64.0f, yaw_bias_, chassis_vz_;
	float vx_, vy_, spin_vz_; //上面的vz不知道有什么用
	//chassis_follow_yaw_target_可以改变随动方向。。。！！！
	SetRammerStatus set_ram_status_;

	Motor motors[2]
	{
		{GYR_MODE,SLIDING,&hcan1,1.0,8192.0f,1,CAN_YAW_RCV_ID}, //这里也要改哇！！！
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
	NormalPID ChassisYawPid{0.6,0.0,0.2,1000}; //这玩意儿是不是没有哇。。。。。

	SMC YawSMC{20, 150, 0, 0.01, 21, 27, 16384, 0.7, 1};

	Gimbalc();

	void PrintfTest(void);
	void ControlLoop(void);

private:
	ProtectFlag protect_flag_, last_protect_flag_;

	int8_t is_gimbal_online_;
	// RcProtectFlag rc_protect_flag_;
	float pih_ecd_up_limit_ = 170, pih_ecd_low_limit_ = 120, pih_gyr_up_limit_ = 24, pih_gyr_low_limit_ = -24;

	//底盘相关
	bool chassis_comm_status_;
	ChassisMotionMode chassis_motion_mode_, last_chassis_motion_mode_ = FOLLOW;

	//发射机构相关
	int8_t warning_, last_warning_; //?

	//小电脑相关
	int8_t last_nav_id_, nav_lost_timer_;

	void TargetInit(void);
	void PitchTargetLimit();
	void YawEcdClean(void);

	void UpdateRcAndNav(void);
	void UpdateGimbalTarget(void);
	void ChassisHandle(void);
	void ControllerParamChoose(int8_t control_mode);
	void ControllerCompute();

	void ProtectMode();

	void SendChassisCmd();
	void SendCurrent();

};

extern Gimbalc gimbal;
#ifdef __cplusplus
}

#endif
#endif //GIMBALC_H
