//
// Created by mjw on 2022/9/19.
//

#ifndef ROBO_TEST_GIMBALC_H
#define ROBO_TEST_GIMBALC_H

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

//电机反馈选择
// #define ECD_MODE 0 //ChassisYaw、fric和ram均采用编码器模式
// #define GYR_MODE 1 //yaw和pitch均采用陀螺仪模式
enum MeasureFeedbackMode : int8_t {
	ECD_MODE = 0,
	GYR_MODE = 1
};

//选择是哪个角
// #define YAW_ANGLE 1
// #define PIH_ANGLE 2
// #define RAM_ANGLE 3
enum GimbalWhichAngle : int8_t { //单云台，不包含发射机构
	YAW = 0,
	PITCH = 1
};

enum ShootWhichAngle : int8_t {
	RAMMER = 0,
	FRIC_L = 1,
	FRIC_R = 2
};

//选择操作模式
// #define KEY_MODE 1
// #define RC_MODE 2
// #define AUTOAIM_MODE 3
enum ControlMode : int8_t {
	KEY_MODE = 1,
	RC_MODE = 2,
	AUTOAIM_MODE = 3
};

//控制器选择
// #define NORMAL_PID 1 //普通PID
// #define MATLAB_PID 2 //MATLAB PID
// #define SLIDING 3 //滑模控制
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

enum ChassisMotionMode : int8_t //先不用这个，要改的比较多
{
	OFF = 1,
	FOLLOW = 3,
	SPIN = 2
};

enum ProtectFlag : int8_t {
	PROTECT_ON = 0,
	PROTECT_OFF = 1,
};

//保护模式赋值
// #define PROTECT 4 //咋都没用呢！
#define TOKEY 2
#define OPENFRIC 3
#define CLOSEFRIC 1
// #define PROTECT_ON 0
// #define PROTECT_OFF 1

//摩擦轮状态
#define CLOSERAMMER 0
#define OPENRAMMER 1
#define CRAZYRAMMER 2

// //舵机状态 为啥在这里啊？
// #define SERVO_OFF 0
// #define SERVO_ON 1

//是否允许发弹
#define SHOOT_FORBID 0
#define SHOOT_PERMIT 1

//实际摩擦轮状态
#define FRIC_OFF 0
#define FRIC_ON 1

extern ExtU rtU;
extern ExtY rtY;

#define Pid_In rtU
#define Pid_Out rtY //matlab生成的PID

//在键盘模式下的部分函数
int16_t GetChassisTarget(void);
void SetChassisTarget(int16_t Target);
void SetYawTarget(float Target);

class gimbalc
{
public:
	ControlMode control_mode_;

	float yaw_target_angle_, pitch_target_angle_;
	float chassis_dif_gain_ = 15, chassis_yaw_target_ = 104.0f, yaw_bias_, chassis_vz_;


	int8_t fric_ram_status_;
	// int8_t auto_aim_, last_vision_id_;

	void Printf_Test(void);
	void ControlLoop(void);

	Motor motors[2]
	{
		{GYR_MODE,SLIDING,&hcan2,1.0,8192.0f,1,CAN_YAW_RCV_ID},
		{GYR_MODE,MATLAB_PID,&hcan1,1.0,8192.0f,-1,CAN_PIH_RCV_ID},
	};
//	NormalPID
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
// 	SMC
	SMC YawSMC{20, 150, 0, 0.01, 21, 27, 16384, 0.7, 1};

	gimbalc();

private:
	int8_t is_gimbal_online_;
	float pih_ecd_up_limit_ = 170, pih_ecd_low_limit_ = 120, pih_gyr_up_limit_ = 24, pih_gyr_low_limit_ = -24;

	//底盘相关
	bool chassis_comm_status_;
	ChassisMotionMode chassis_motion_mode_, last_chassis_motion_mode_;
	// int8_t chassis_motion_mode_, last_chassis_motion_mode_;

	//发射机构相关
	int8_t warning_, last_warning_, protect_flag_, last_protect_flag_;
	//warning好像是shoot相关的？

	//视觉相关
	int8_t last_vision_id_, vision_lost_timer_;

	void TargetInit(void);
	void PitchTargetLimit();
	void YawEcdClean(void);

	void UpdateTarget(void);
	void ControllerParamChoose(int8_t control_mode); //不同操作模式使用不同控制器参数
	void ControllerCompute();

	void ProtectMode();

	void SendChassisData();
	void SendCurrent();

	//诶我靠，这老云台代码咋这么乱，新增一些函数

	// void GetMeasure();
};

extern gimbalc omni;
#ifdef __cplusplus
}

#endif
#endif //ROBO_TEST_GIMBALC_H
