//
// Created by mjw on 2022/10/7.
//

#ifndef GIMBAL_2023_ABOARD_SHOOTC_H
#define GIMBAL_2023_ABOARD_SHOOTC_H
#include "stm32f4xx_hal.h"
#include "stdio.h"
#include "stdarg.h"
#include "stdint.h"
#include "normal_pid.h"
#include "drv_can.h"
#include "gimbalc.h"
#include "vision_packet.hpp"
#include "motor_gm6020.h"
#include "minipc.h"

// enum fire_mode_ : int8_t {
// 	NO_FIRE = 0,
// 	CONTINUOUS = 1,
// 	SINGLE = 2
// };

class Shootc
{
 public:
	void ControlLoop();
	void SpeedClean();

	int8_t rammer_flag_, is_fire_permitted_;
	int16_t reverse_time_max_ = 80; //80*5ms

	//遥控器相关
	int16_t channel_stop_time_ = 0;
	float channel_now_, channel_last_, channel_max_, channel_stop_time_max_;

	float SHOOT_SPEED = 6200;

	Motor motors[3]
	{
		{ECD_MODE,NORMAL_PID,&hcan1,36.0,8192.0f,1,CAN_RAM_ID},
		{ECD_MODE,NORMAL_PID,&hcan1,1.0,8192.0f,1,CAN_FRIC_L_ID},
		{ECD_MODE,NORMAL_PID,&hcan1,1.0,8192.0f,1,CAN_FRIC_R_ID}
	};
	NormalPID ram_pos_pid{1.5,0,0.05,300};
	NormalPID speed_pids[3]
	{
		{200,15,25,10192},//ram
		{20,3,25,10192},//fricl
		{20,3,25,10192} //fricr
	};

	Shootc();
	int8_t GetFricStatus(void);
	void RammerSpeedClean(void);
	void FricSpeedClean(void);
	void FricControl();
	void ShootControl(void);

 private:
	int32_t zero_bullet_timer_ = 0;
	float heat_cal_;
	void HeatCalculate();
	void HeatProtect(void);
	void StuckCheck(void);
	int32_t stack_time_ = 0;
	int32_t reverse_time_ = 0;
	void SetRammerTarget(float ram_speed, int8_t mode);
	void FricUpdateCompute(void);
	void ProtectMode();
};
extern Shootc shoot;
#endif //GIMBAL_2023_ABOARD_SHOOTC_H
