//
// Created by mjw on 2022/10/7.
//
//shootc 增加模式
#include "shootc.h"
#include "drv_can.h"
#include "normal_pid.h"
#include "debugc.h"
#include "remotec.h"
#include "INS_task.h"
#include "math.h"
#include "gimbalc.h"

Shootc shoot;
// extern ReceivePacket vision_packet;

Shootc::Shootc()
{
	ram_pos_pid.ComputeType = PositionPID_e;

	speed_pids[RAM].WorkType = Ramp_e;
	speed_pids[RAM].RampTargetTime = 1;
	speed_pids[RAM].RampTargetStep = 120;
	speed_pids[RAM].ComputeType = IncrementPID_e;

	speed_pids[FRIC_L].WorkType = Normal_e;
	speed_pids[FRIC_L].RampTargetTime = 3;
	speed_pids[FRIC_L].RampTargetStep = 100;
	speed_pids[FRIC_L].ComputeType = IncrementPID_e;

	speed_pids[FRIC_R].WorkType = Normal_e;
	speed_pids[FRIC_R].RampTargetTime = 3;
	speed_pids[FRIC_R].RampTargetStep = 100;
	speed_pids[FRIC_R].ComputeType = IncrementPID_e;

	channel_stop_time_max_ = 50;
}

int8_t Shootc::GetFricStatus(void)
{
	if (abs(speed_pids[FRIC_L].Input) > 5500 && abs(speed_pids[FRIC_R].Input) > 5500)
	{
		return FRIC_ON;
	}
	else return FRIC_OFF;
}

void Shootc::FricUpdateCompute(void)
{
	motors[FRIC_L].UpdateMeasureAngle();
	motors[FRIC_R].UpdateMeasureAngle();

	speed_pids[FRIC_L].Update(motors[FRIC_L].measure_speed_);
	speed_pids[FRIC_R].Update(motors[FRIC_R].measure_speed_);

	speed_pids[FRIC_L].GetOutput();
	speed_pids[FRIC_R].GetOutput();
}

void Shootc::FricSpeedClean(void) //clean不用斜坡
{
	speed_pids[FRIC_L].Target = 0;
	speed_pids[FRIC_R].Target = 0;

	if (abs(speed_pids[FRIC_L].Input) < 1000 || abs(speed_pids[FRIC_R].Input) < 1000) //清除漏电流，防止下载疯转
	{
		speed_pids[FRIC_L].Out = 0;
		speed_pids[FRIC_R].Out = 0;
	}
}

void Shootc::FricControl()
{
	speed_pids[FRIC_L].WorkType = Ramp_e;
	speed_pids[FRIC_L].Target = -SHOOT_SPEED;

	speed_pids[FRIC_R].WorkType = Ramp_e;
	speed_pids[FRIC_R].Target = SHOOT_SPEED;
}

void Shootc::RammerSpeedClean(void)
{
	speed_pids[RAM].WorkType = Normal_e;
	speed_pids[RAM].Target = 0;
}

void Shootc::SetRammerTarget(float ram_speed, int8_t mode) //bug:有时候目标值弹跳 已解决
{
	FricControl();
	if (mode == CONTINUOUS) //连发模式，拨弹轮以一定速度旋转
	{
		speed_pids[RAM].WorkType = Ramp_e;
		speed_pids[RAM].Target = ram_speed;
		rammer_flag_ = 0;
	}
	else if (mode == SINGLE) //单发模式
	{
		if (rammer_flag_ == 0) //掉电初始时还是出现大幅度反转
		{
			//这些东西先都置零
			ram_pos_pid.Err_all = 0;
			ram_pos_pid.LastInput = 0;
			speed_pids[RAM].Err_all = 0;
			motors[RAM].Clear();
		}
		rammer_flag_++; //flag记1，单发模式
		ram_pos_pid.Target = 0 + rammer_flag_ * 45; //只转45度
	}
}

void Shootc::ShootControl(void)
{
	// motors[0].update_angle();
	speed_pids[RAM].Update(motors[RAM].measure_speed_);
	speed_pids[RAM].GetOutput();
#ifdef VT13
	MyRemote.portContinuityHandle(&MyRemote.rc_ctrl_.key.Q);
	MyRemote.portContinuityHandle(&MyRemote.rc_ctrl_.mouse.press_l);
#endif

	int16_t rammer_speed = 10;
	channel_max_ = 120.0f; //最大拨弹速度-遥控器

	switch (MyRemote.control_mode_)
	{
#ifdef VT13
	case KEY_MODE:
	{
		if ( is_fire_permitted_ && GetFricStatus() && motors[FRIC_L].is_motor_online_ && motors[FRIC_R].is_motor_online_ && gimbal.set_ram_status_ == OPEN_RAM)
		{
			speed_pids[RAM].WorkType = Ramp_e;
			speed_pids[RAM].Target = ram_pos_pid.Out;
			if (rammer_flag_ == 0)
			{
				speed_pids[RAM].WorkType = Ramp_e;
				speed_pids[RAM].Target = 0;
				ram_pos_pid.Err_all = 0; //积分项清除
				ram_pos_pid.Target = 0;
			}

			channel_now_ = MyRemote.rc_ctrl_.mouse.press_l.Now_State;
			if (MyRemote.rc_ctrl_.mouse.press_l.Is_Click_Once)
			{
				SetRammerTarget(rammer_speed, SINGLE);
			}

			motors[RAM].UpdateMeasureAngle();
			ram_pos_pid.Update(motors[RAM].measure_angle_);
			ram_pos_pid.GetOutput();

			if (channel_now_ == channel_last_ && channel_now_ != 0)
			{
				if (channel_stop_time_++ >= channel_stop_time_max_) //速度环正常
				{
					rammer_speed = 50;
					if (MyRemote.rc_ctrl_.key.R.Now_State == 1) rammer_speed = 120;//改成与当前热量相关
					SetRammerTarget(rammer_speed, CONTINUOUS);
				}
			}
			else channel_stop_time_ = 0;
			channel_last_ = channel_now_;
		}
		else
		{
			RammerSpeedClean();
			SetRammerTarget(0, CONTINUOUS);
			shoot.speed_pids[RAM].Out = 0;
		}
		break;
	}
#endif

	case RC_MODE:
	{
		if (is_fire_permitted_ & GetFricStatus() && motors[FRIC_L].is_motor_online_ && motors[FRIC_R].is_motor_online_ && gimbal.set_ram_status_ == OPEN_RAM)
		{
			speed_pids[RAM].WorkType = Ramp_e;
			speed_pids[RAM].Target = ram_pos_pid.Out;
			if (rammer_flag_ == 0)
			{
				speed_pids[RAM].WorkType = Ramp_e;
				speed_pids[RAM].Target = 0;
				ram_pos_pid.Target = 0;
				ram_pos_pid.Err_all = 0; //积分项清除
			}

#ifdef VT13
			channel_now_ = abs(MyRemote.rc_ctrl_.rc.wheel * channel_max_ / 660.0f);
			if (channel_now_ == channel_max_ && channel_last_ != channel_max_)
			{
				// ShootSpeedTarget(SHOOT_SPEED, -RammerSpeed, 2);
				SetRammerTarget(rammer_speed, SINGLE);
			}
#elif defined FSI6X
			//TODO：富斯的发弹控制

			// channel_now_ = MyRemote.getSwitch_A();
			if (channel_now_== SINGLE && channel_last_ != SINGLE)
			{
				SetRammerTarget(rammer_speed, SINGLE);
			}
#endif

			motors[RAM].UpdateMeasureAngle();
			ram_pos_pid.Update(motors[RAM].measure_angle_);
			ram_pos_pid.GetOutput();

#ifdef VT13
			if (channel_now_ == channel_last_ && channel_now_ != 0)
			{
				if (channel_stop_time_++ >= channel_stop_time_max_) //速度环正常 英雄：1000000  步兵：50
				{
					rammer_speed = channel_now_;
					SetRammerTarget(rammer_speed, CONTINUOUS);
				}
			}
#elif defined FSI6X
			//TODO：富斯的发弹控制

			if (channel_now_ == channel_last_ && channel_now_ == SINGLE)
			{
				if (channel_stop_time_++ >= channel_stop_time_max_) //速度环正常 英雄：1000000  步兵：50
				{
					rammer_speed = 50;
					SetRammerTarget(rammer_speed, CONTINUOUS);
				}
			}
#endif

			else channel_stop_time_ = 0;
			channel_last_ = channel_now_;
		}
		else
		{
			RammerSpeedClean();
			SetRammerTarget(0, CONTINUOUS);
			shoot.speed_pids[RAM].Out = 0;
		}
		break;
	}

	case NAV_MODE:
	{
		//TODO：导航的发射机构控制
		break;
	}
	}

	if(!motors[FRIC_L].is_motor_online_ && !motors[FRIC_R].is_motor_online_)
	{
		ram_pos_pid.Target = 0;
		ram_pos_pid.Err_all = 0;
		speed_pids[RAM].Err_all = 0;
		rammer_flag_ = 0;
		motors[RAM].Clear();
	}
}

void Shootc::StuckCheck(void)
{
	int16_t Current = motors[RAM].torque_can_;
	// usart_printf("%d,%d\r\n", Current, stack_time);
	if (Current > 5000) //堵转
	{
		stack_time_++;
	}
	if (stack_time_ >= 100) //堵转超过500ms
	{
		ram_pos_pid.Err_all = 0;
		ram_pos_pid.Err_all = 0;
		SetRammerTarget(-20, CONTINUOUS); //卡弹时以100rpm速度反转1s
		reverse_time_++;
	}
	if (reverse_time_ >= reverse_time_max_)
	{
		reverse_time_ = 0;
		stack_time_ = 0;
	}
}

void Shootc::HeatCalculate()
{
	static uint8_t shootspd_drop = 0;
	if (ram_pos_pid.Input > ram_pos_pid.LastInput + 40) //开摩擦轮检测到掉速？？？
	{
		shootspd_drop = 1;
		ram_pos_pid.LastInput = ram_pos_pid.Input;
	}
	if (shootspd_drop == 1)
	{
		heat_cal_ += 10;  //10是一发小弹丸热量
		shootspd_drop = 0;
	}
	heat_cal_ -= (float) judge.cool_rate / 200.0f;  //周期是5ms
	if (heat_cal_ < 0)
	{
		heat_cal_ = 0;
	}
}

void Shootc::HeatProtect(void)
{
	HeatCalculate();
	if (judge.heat_now1 > heat_cal_) //默认是Heat_Now1吗
	{
		heat_cal_ = judge.heat_now1 + 20;
	}
	if(judge.heat_now1 < heat_cal_ - 20)
	{
		zero_bullet_timer_++;
		// Heat_Cal = Heat_Now1;
	}
	else zero_bullet_timer_ = 0;

	if (zero_bullet_timer_ > 200)
	{
		heat_cal_ = judge.heat_now1;
		zero_bullet_timer_ = 0;
	}

	if (heat_cal_ > judge.cool_limit - 30)
	{
		is_fire_permitted_ = FIRE_FORBID; //即将超热量，不允许发弹
	}
	else is_fire_permitted_ = FIRE_PERMIT;
}

void Shootc::ControlLoop(void) //发弹主循环：模式切换和速率测试
{
	if (judge.cool_limit == 0)
	{
		judge.cool_limit = 3000;
		judge.cool_rate = 20;
	}
	FricUpdateCompute();
	HeatProtect(); //热量超限保护 - 可选？
	if (!(gimbal.control_mode_ == AUTOAIM_MODE) || gimbal.control_mode_ == AUTOAIM_MODE && vision_receive.fire == 1){ //自瞄模式下需要上位机发送射击指令
		ShootControl();
	}
	StuckCheck(); //卡弹检测
	// usart_printf("%d\r\n",motors[0].Torque);
	// usart_printf("%f,%f,%f,%f,%d\r\n",ram_pos_pid.Target,ram_pos_pid.Input,speed_pids[0].Target,speed_pids[0].Input,MyRemote.is_online);
}
