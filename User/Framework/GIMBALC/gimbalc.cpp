//
// Created by mjw on 2022/9/19.
//
#include "gimbalc.h"
#include "drv_can.h"
#include "normal_pid.h"
#include "debugc.h"
#include "remotec.h"
#include "INS_task.h"
#include <cmath>
#include "shootc.h"
#include "kalman.h"
#include "iwdgc.h"
// #include "vision_packet.hpp"
#include "servo.h"
#include "slidingmodec.h"
#include <complex.h>
#include "minipc.h"

Gimbalc gimbal;

Gimbalc::Gimbalc()
{
	//matlab pid
	PID_initialize();

	yaw_bias_ = chassis_follow_yaw_target_;

	Pid_In.PihP_MO = 300;
	Pid_In.PihS_MO = 20192;
	Pid_In.YawP_MO = 300;
	Pid_In.YawS_MO = 30192;
	Pid_In.YawP_LO = -Pid_In.YawP_MO;
	Pid_In.YawS_LO = -Pid_In.YawS_MO;
	Pid_In.PihP_LO = -Pid_In.PihP_MO;
	Pid_In.PihS_LO = -Pid_In.PihS_MO;

	pos_pid[2].OutStep = 5000;
	pos_pid[2].OutMax = 300;
	pos_pid[2].ErrAllMax = 30;

	speed_pid[2].OutMax = 30192;
	speed_pid[2].ErrAllMax = 7192;

}

void Gimbalc::YawEcdClean(void)
{
	motors[YAW].angle_all_ = 0;
	motors[YAW].now_angle_ = 0;
	motors[YAW].angle_ecd_ = motors[YAW].angle_can_ * 360.0f / (8192.0f);
	ChassisYawPid.Err_all = 0;
}

void Gimbalc::UpdateRcAndNav(void) {
	MyRemote.Update();

	//记录此时的底盘运动模式
	if (MyRemote.control_mode_ == RC_MODE && MyRemote.chassis_motion_mode_ == SPIN
		|| MyRemote.control_mode_ == NAV_MODE && nav_receive.nav_flag == 0
		|| MyRemote.control_mode_ == NAV_MODE && nav_receive.nav_flag == 1 && nav_receive.spin_vz != 0) {
		chassis_motion_mode_ = SPIN;
	}
	else {
		chassis_motion_mode_ = FOLLOW;
	}
}

void Gimbalc::SetGimbalTarget(void) //根据遥控器或者上位机的数据更新yaw轴和pitch轴的目标角度
{
	// MyRemote.Update(); //移到loop
	// usart_printf("33\r\n"); //OK
	// rc_protect_flag_ = MyRemote.rc_protect_flag_;
	// control_mode_ =  MyRemote.control_mode_;

	//判断是否是小陀螺？？ 移到新函数
	// if (control_mode_ == RC_MODE && MyRemote.chassis_motion_mode_ == SPIN || control_mode_ == NAV_MODE && nav_receive.spin_vz != 0) {
	// 	chassis_motion_mode_ = SPIN;
	// }

	// switch (control_mode_) {
	// 	case KEY_MODE:
	// 	case RC_MODE:
	// 	case AUTOAIM_MODE:
			// chassis_motion_mode_ =  MyRemote.chassis_motion_mode_;
#ifdef VT13
			warning_ = MyRemote.ProtectMode;

			if (MyRemote.portIsAutoAim()) {
				control_mode_ = AUTOAIM_MODE;
			}
#elif defined FSI6X
			warning_ = MyRemote.FricStatus; //?
#endif
	// 		break;
	// 	case NAV_MODE:
	// 		//TODO
	// 		break;
	// }

	chassis_vz_ = -ChassisYawPid.Out; // 移给ChassisHandle?

	//1. 更新目标值
	if (protect_flag_ == PROTECT_OFF) //非保护模式 没必要又这个判断？
	{
		switch (MyRemote.control_mode_) {
			// case KEY_MODE:
			case RC_MODE:
				yaw_target_angle_ += MyRemote.yaw_speed_ * 5 / 1000;
				pitch_target_angle_ += MyRemote.pih_speed_ * 5 / 1000;
				break;

				// case AUTOAIM_MODE:
			case NAV_MODE:
				if (nav_receive.control == 1)
				{
					nav_lost_timer_ = 0;

					if (nav_receive.id != last_nav_id_){ //上位机发来的ID更新
						// //更正上位机1发来的偏移量
						// if(vision_receive.offset_yaw>284) vision_receive.offset_yaw -= 360;
						// if(vision_receive.offset_yaw<-284) vision_receive.offset_yaw += 360;

						//上位机给出角度偏移过大时，视为发生错误，不执行旋转
						if (abs(motors[PITCH].measure_angle_ - nav_receive.pitch ) > 20 || abs(motors[YAW].measure_angle_ - nav_receive.yaw) > 50)
						{

						}

						else //上位机给出数据正确，写入目标角度
						{
							yaw_target_angle_ = nav_receive.yaw;
							pitch_target_angle_ = nav_receive.pitch;
						}
						last_nav_id_ = nav_receive.id ;
					}

					else { //id未更新，不执行旋转

					}

				}
				else //按了自瞄，但上位机没有看到目标，控制指令control=0
				{
					nav_lost_timer_++;
				}
				if (nav_lost_timer_ >= 7)
				{
					nav_receive.fire = 0;
					nav_lost_timer_ = 0;
				}
				break;
		}
		// if (control_mode_ == KEY_MODE || control_mode_ == RC_MODE) //非自瞄模式，使用键鼠或者遥控器控制
		// {
		// 	yaw_target_angle_ += MyRemote.yaw_speed_ * 5 / 1000;
		// 	pitch_target_angle_ += MyRemote.pih_speed_ * 5 / 1000;
		// 	vision_receive.fire = 0;
		// }

		// else if (control_mode_ == AUTOAIM_MODE)
		// {
		// 	if (vision_receive.control == 1)
		// 	{
		// 		//在当前姿态值上加减
		// 		nav_lost_timer_ = 0;
		//
		// 		if (vision_receive.id != last_nav_id_){ //上位机发来的ID更新
		// 			// //更正上位机1发来的偏移量
		// 			// if(vision_receive.offset_yaw>284) vision_receive.offset_yaw -= 360;
		// 			// if(vision_receive.offset_yaw<-284) vision_receive.offset_yaw += 360;
		//
		// 			//上位机给出角度偏移过大时，视为发生错误，不执行旋转
		// 			if (abs(motors[1].measure_angle_ - vision_receive.pitch_target ) > 20 || abs(motors[0].measure_angle_ - vision_receive.yaw_target) > 50)
		// 			{
		//
		// 			}
		//
		// 			else //上位机给出数据正确
		// 			{
		// 				//目标角度设置为 当前角度+上位机给的偏移量
		// 				yaw_target_angle_ = vision_receive.yaw_target;
		// 				pitch_target_angle_ = vision_receive.pitch_target;
		// 			}
		// 			last_nav_id_ = vision_receive.id ;
		// 		}
		//
		// 		else { //id未更新，不执行旋转
		//
		// 		}
		//
		// 	}
		// 	else //按了自瞄，但上位机没有看到目标，控制指令control=0
		// 	{
		// 		nav_lost_timer_++;
		// 	}
		// 	if (nav_lost_timer_ >= 7)
		// 	{
		// 		vision_receive.fire = 0;
		// 		nav_lost_timer_ = 0;
		// 	}
		// }

		//YawTarget限幅，避免疯转
	if (yaw_target_angle_ - motors[YAW].measure_angle_ > 80) yaw_target_angle_ = motors[YAW].measure_angle_ + 80;
	if (yaw_target_angle_ - motors[YAW].measure_angle_ < -80) yaw_target_angle_ = motors[YAW].measure_angle_ - 80;
	}

	// //TODO: 自瞄同时小陀螺时，调整Target模拟前馈补偿
	// // if(CarMode == TUOLUO && Zimiao == 1) YawMotorAllAngel.Algorithml = NOMEL;
	// if (MyRemote.control_mode_ == RC_MODE && MyRemote.chassis_motion_mode_ == SPIN || MyRemote.control_mode_ == NAV_MODE && nav_receive.spin_vz != 0) {
	// 	chassis_motion_mode_ = SPIN;
	// }

	// if(chassis_motion_mode_ == SPIN && MyRemote.control_mode_ == NAV_MODE)
	if ( MyRemote.control_mode_ == NAV_MODE && chassis_motion_mode_ == SPIN && nav_receive.control == 1)
	{
		yaw_target_angle_ = nav_receive.yaw + gimbal.motors[YAW].speed_ecd_ * 0.025;
	}

	// //TODO 怎么改？？ 移到新函数？
	// // //2. 切换不同的底盘运动模式
	// switch (chassis_motion_mode_)
	// {
	// default://随动
	// {
	// 	if (last_chassis_motion_mode_ != FOLLOW)
	// 	{
	// 		YawEcdClean();
	// 	}
	//
	// 	if (chassis_follow_yaw_target_ - motors[YAW].angle_ecd_ > 180) chassis_follow_yaw_target_ -= 360; //加减2π
	// 	if (motors[YAW].angle_ecd_ - chassis_follow_yaw_target_ > 180) chassis_follow_yaw_target_ += 360;//优弧劣弧处理
	// 	// yaw_bias_ = chassis_follow_yaw_target_;
	// 	ChassisYawPid.Target = chassis_follow_yaw_target_; //YAW_Bias
	// 	break;
	// }
	// case SPIN: //小陀螺模式
	// {
	// 	YawEcdClean();
	// 	// chassis_vz_ = -50.0f; //恒速小陀螺
	// 	break;
	// }
	// }

	PitchTargetLimit();

	//将更新完毕的目标角度传给控制器
	Pid_In.YawAngle_set = yaw_target_angle_;
	Pid_In.PihAngle_set = pitch_target_angle_;

	pos_pid[YAW].Target = yaw_target_angle_;
	pos_pid[PITCH].Target = pitch_target_angle_;

	YawSMC.target = yaw_target_angle_;

#ifdef VT13
	if (MyRemote.rc_ctrl_.key.SHIFT.Now_State && chassis_vz_ != -ChassisYawPid.Out) chassis_vz_ = chassis_vz_ * 2.5	; //是否需要分段？ 还是按键定模式
#endif
}

void Gimbalc::ChassisHandle() {

	//TODO 怎么改？？
	// //2. 切换不同的底盘运动模式
	// switch (chassis_motion_mode_)
	// {
	// 	default://随动
	//确认传给底盘的小陀螺速度，并进行yaw编码器重置处理
	if (chassis_motion_mode_ == FOLLOW)
	{
		if (last_chassis_motion_mode_ != FOLLOW)
		{
			YawEcdClean();
		}

		if (chassis_follow_yaw_target_ - motors[YAW].angle_ecd_ > 180) chassis_follow_yaw_target_ -= 360; //加减2π
		if (motors[YAW].angle_ecd_ - chassis_follow_yaw_target_ > 180) chassis_follow_yaw_target_ += 360;//优弧劣弧处理
		ChassisYawPid.Target = chassis_follow_yaw_target_; //YAW_Bias
	}
	else if (MyRemote.control_mode_ == RC_MODE && chassis_motion_mode_ == SPIN
		|| MyRemote.control_mode_ == NAV_MODE && nav_receive.nav_flag == 0)
	{
		YawEcdClean();
		chassis_vz_ = -20.0f; //-50.0f; //恒速小陀螺 要的要的要的
	}
	else if (MyRemote.control_mode_ == NAV_MODE && nav_receive.nav_flag == 1) {
		chassis_vz_ = - nav_receive.spin_vz;
	}

	last_chassis_motion_mode_ = chassis_motion_mode_;

	//确认要传给底盘的x、y速度
	if (MyRemote.control_mode_ == RC_MODE) {
		vx_ = MyRemote.vx_;
		vy_ = MyRemote.vy_;
		// if (MyRemote.chassis_motion_mode_ == FOLLOW) {
		// 	// spin_vz_ = 0;
		// 	chassis_vz_ = 0;
		// }
		// else if (MyRemote.chassis_motion_mode_ == SPIN) {
		// 	spin_vz_ = 100.0f;
		// }
	}
	else if (MyRemote.control_mode_ == NAV_MODE) {
		if (nav_receive.nav_flag == 0) {
			vx_ = 0;
			vy_ = 0;
			// spin_vz_ = 100.0f;
		}
		else if (nav_receive.nav_flag == 1) {
			vx_ = nav_receive.vx * 200.0 / 10.0f;
			vy_ = nav_receive.vy * 200.0 / 10.0f;
			// spin_vz_ = nav_receive.spin_vz / 5.0f;
		}
	}
}


void Gimbalc::PitchTargetLimit() //pitch限位
{
	if ( motors[PITCH].measure_feedback_mode_ == ECD_MODE ) //编码器模式
	{
		if (pitch_target_angle_ > pih_ecd_up_limit_)
		{
			pitch_target_angle_ = pih_ecd_up_limit_;
		}
		if (pitch_target_angle_  < pih_ecd_low_limit_)
		{
			pitch_target_angle_  = pih_ecd_low_limit_;
		}
	}
	else //陀螺仪模式
	{
		if (pitch_target_angle_ > pih_gyr_up_limit_)
		{
			pitch_target_angle_ = pih_gyr_up_limit_;
		}
		if (pitch_target_angle_  < pih_gyr_low_limit_)
		{
			pitch_target_angle_  = pih_gyr_low_limit_;
		}
	}
}

void Gimbalc::TargetInit(void)
{
	yaw_target_angle_ = motors[YAW].measure_angle_;
	pitch_target_angle_ = motors[PITCH].measure_angle_; //PIH好像有点搜索不到
}

//操作模式参数选择：键盘模式、遥控器模式、自瞄模式采用不同参数
void Gimbalc::ControllerParamChoose(int8_t control_mode)
{
	switch (control_mode)
	{
		case KEY_MODE: //键盘模式
		{
			YawSMC.C = 25;
			YawSMC.K = 140;

			Pid_In.PihP_P = 1.8;
			Pid_In.PihP_I = 0;
			Pid_In.PihP_D = 0.15;
			Pid_In.PihP_N = 75;
			Pid_In.Pih_Dif_Gain = 0.12; //前馈一阶差分增益

			Pid_In.PihS_P = 1000;
			Pid_In.PihS_I = 1250;
			Pid_In.PihS_D = 0.001;
			Pid_In.PihS_N = 20;

			break;
		}

		case RC_MODE: //遥控器模式
		// case NAV_MODE:
		{
			YawSMC.C = 20; //23 //25
			YawSMC.K = 170; //160

			Pid_In.PihP_P = 2.5;
			Pid_In.PihP_I = 0;
			Pid_In.PihP_D = 0.1;
			Pid_In.PihP_N = 75;
			Pid_In.Pih_Dif_Gain = 0.12; //前馈一阶差分增益

			Pid_In.PihS_P = 1000;
			Pid_In.PihS_I = 1000;
			Pid_In.PihS_D = 0.001;
			Pid_In.PihS_N = 20;

			break;
		}

		// case AUTOAIM_MODE: //自瞄模式
		case NAV_MODE:
		{
			YawSMC.C = 12;
			YawSMC.K = 120;

			Pid_In.PihP_P = 1.0;
			Pid_In.PihP_I = 0;
			Pid_In.PihP_D = 0.1;
			Pid_In.PihP_N = 75;
			Pid_In.Pih_Dif_Gain = 0.01; //前馈一阶差分增益

			Pid_In.PihS_P = 800;
			Pid_In.PihS_I = 500;
			Pid_In.PihS_D = 0.000;
			Pid_In.PihS_N = 20;

			break;
		}

		// case NAV_MODE:
		// 	//TODO：
		// 	break;
	}
}

void Gimbalc::ControllerCompute()
{
	//先获取测量值
	motors[YAW].UpdateMeasureAngle();
	motors[PITCH].UpdateMeasureAngle();

	// switch (MyRemote.control_mode_) {
	// 	case KEY_MODE:
	// 		ControllerParamChoose(KEY_MODE);
	// 		break;
	// 	case RC_MODE:
	// 		ControllerParamChoose(RC_MODE);
	// 		break;
	// 	case AUTOAIM_MODE:
	// 		ControllerParamChoose(AUTOAIM_MODE);
	// 		break;
	// 	case NAV_MODE:
	// 		ControllerParamChoose(NAV_MODE);
	// }
	ControllerParamChoose(MyRemote.control_mode_);

	//在小陀螺+自瞄模式下进一步更新部分参数
	if(MyRemote.control_mode_ == NAV_MODE && chassis_motion_mode_ == SPIN && nav_receive.control == 1)
	{
		//		YawMotorAllAngel.Algorithml = SLIDE;
		YawSMC.J =0.74;
		YawSMC.C = 10;
	}
	else
	{
		//		YawMotorAllAngel.Algorithml = SLIDE;
		YawSMC.J =0.75;
	}

	//计算控制器输出
	//普通pid
	ChassisYawPid.Update(motors[YAW].angle_ecd_);
	pos_pid[YAW].Update(motors[YAW].measure_angle_);
	pos_pid[PITCH].Update(motors[PITCH].measure_angle_);

	ChassisYawPid.GetOutput();
	pos_pid[YAW].GetOutput();
	pos_pid[PITCH].GetOutput();

	speed_pid[YAW].Target = pos_pid[YAW].Out;
	speed_pid[PITCH].Target = pos_pid[PITCH].Out;

	speed_pid[YAW].Update(motors[YAW].measure_speed_);
	speed_pid[PITCH].Update(motors[PITCH].measure_speed_);

	speed_pid[YAW].GetOutput();
	speed_pid[PITCH].GetOutput();

	//滑模控制
	YawSMC.SMC_Tick(motors[YAW].measure_angle_, motors[YAW].measure_speed_ * 5.99f);

	//Matlab的PID
	Pid_In.YawAngle_Now = motors[YAW].measure_angle_;
	Pid_In.YawSpeed_Now = motors[YAW].measure_speed_;
	Pid_In.PihAngle_Now = motors[PITCH].measure_angle_;
	Pid_In.PihSpeed_Now = motors[PITCH].measure_speed_;
	PID_step(1);

	//底盘随动前馈
	ChassisYawPid.Out = ChassisYawPid.Out - chassis_dif_gain_ * (pos_pid[YAW].Target - pos_pid[YAW].lastTarget);
	pos_pid[YAW].lastTarget = pos_pid[YAW].Target;

}

void Gimbalc::ProtectMode()
{
	if(!motors[YAW].is_motor_online_ || !motors[PITCH].is_motor_online_ || IS_IMU_OK == 0 || MyRemote.is_rc_online_ == false || MyRemote.rc_protect_flag_ == RC_PROTECT_ON)
	{
		protect_flag_ = PROTECT_ON;
	}
	else
	{
		protect_flag_ = PROTECT_OFF;
	}

	//云台非保护模式下，进一步处理发射机构的保护模式
	if (protect_flag_ == PROTECT_OFF)
	{
		if(last_warning_ != TOKEY && warning_ == TOKEY)
		{
			set_ram_status_ = OPEN_RAM;
			warning_ = OPENFRIC;
#ifdef VT13
			MyRemote.LastProtectMode = OPENFRIC;
#elif defined FSI6X
			MyRemote.Last_FricStatus = OPENFRIC;
#endif
		}

		switch (warning_)
		{
			case CLOSEFRIC:
			{
				set_ram_status_ = CLOSE_RAM;
				shoot.speed_pids[RAM].Out = 0;
				shoot.FricSpeedClean();
				break;
			}

			case OPENFRIC:
			{
				if (last_warning_ != OPENFRIC || last_protect_flag_ == PROTECT_ON) //不能在断电的时候由连发切单发，且还是有一定幅度的反转 大概10°
				{
					//rammer电机重置
					shoot.speed_pids[RAM].Err_all = 0;
					shoot.ram_pos_pid.Target = 0;
					shoot.ram_pos_pid.Err_all = 0;
					shoot.rammer_flag_ = 0;
					shoot.ShootControl();//通电时默认连发
					shoot.motors[RAM].Clear();
				}
				shoot.FricControl();
				set_ram_status_ = OPEN_RAM;
				break;
			}
		}
	}

	//云台开启保护模式，发射机构也开启保护模式
	else if (protect_flag_ == PROTECT_ON)
	{
		Pid_Out.YawCurrent = 0;
		Pid_Out.PihCurrent = 0;
		speed_pid[YAW].Target = 0;
		speed_pid[PITCH].Target = 0;
		YawSMC.u = 0;

		shoot.FricSpeedClean();
		shoot.RammerSpeedClean();
		shoot.speed_pids[RAM].Out = 0;

		TargetInit();
		can.YawSendCurrent(0);
		can.PitchSendCurrent(0);

		set_ram_status_ = CLOSE_RAM;
		chassis_motion_mode_ = FOLLOW;
		last_chassis_motion_mode_ = FOLLOW;
		ChassisYawPid.Err_all = 0;
	}
	last_warning_ = warning_;
	last_protect_flag_ = protect_flag_;
}

void Gimbalc::SendChassisData()
{
	is_gimbal_online_ = 0xff;
	if (protect_flag_ == PROTECT_ON)
	{
		MyRemote.vx_ = 0;
		MyRemote.vy_ = 0;
		chassis_vz_ = 0;
		// spin_vz_ = 0;
		is_gimbal_online_ = 0;
	}

	float yaw_relative = motors[YAW].angle_ecd_ - yaw_bias_;
	yaw_relative = yaw_relative - 360.0f * floorf(yaw_relative / 360.0f + 0.5f); //只有一点点小帮助

	// // 修复角度跳变问题
	// static float last_yaw_relative = 0;
	// float yaw_relative_raw = motors[YAW].angle_ecd_ - yaw_bias_;

	// // 将角度规整到[-180, 180)范围
	// yaw_relative_raw = fmodf(yaw_relative_raw, 360.0f);
	// if (yaw_relative_raw >= 180.0f) yaw_relative_raw -= 360.0f;
	// if (yaw_relative_raw < -180.0f) yaw_relative_raw += 360.0f;
	//
	// // 处理角度跳变，确保连续变化
	// float delta_angle = yaw_relative_raw - last_yaw_relative;
	// if (delta_angle > 180.0f) {
	// 	yaw_relative_raw -= 360.0f;
	// } else if (delta_angle < -180.0f) {
	// 	yaw_relative_raw += 360.0f;
	// }
	//
	// float yaw_relative = yaw_relative_raw;
	// last_yaw_relative = yaw_relative; //没效果

	//处理小陀螺速度为int8_t类型，以便通过can通信发送给底盘
	// spin_vz_ = (int8_t) spin_vz_ / 10;

#ifdef VT13
	if (MyRemote.rc_ctrl_.key.R.Now_State) set_ram_status_  = CRAZY_RAM;
#endif

	switch (chassis_comm_status_) //0 1 错开发送，避免挤占can通道
	{
		case 0:
			// can.ChassisSendCmd(MyRemote.vx_*2,MyRemote.vy_*2, chassis_vz_*0.8, chassis_motion_mode_,is_gimbal_online_ ); //错开发送
			can.ChassisSendCmd(vx_*2,vy_*2, chassis_vz_*0.8, 0, is_gimbal_online_ );
			chassis_comm_status_ = 1;
			break;
		case 1:
// #ifdef VT13
			// can.ChassisSendGimbalStatus(-(motors[YAW].angle_ecd_ - yaw_bias_), 0, Servo_GetStatus(), shoot.GetFricStatus() & shoot.motors[FRIC_L].is_motor_online_ & shoot.motors[FRIC_R].is_motor_online_, set_ram_status_ & shoot.is_fire_permitted_, MyRemote.portIsRedrawing());//累计误差消除  portIsToSentry()机间通信没用
			can.ChassisSendGimbalStatus(-(motors[YAW].angle_ecd_ - yaw_bias_), 0, Servo_GetStatus(), shoot.GetFricStatus() & shoot.motors[FRIC_L].is_motor_online_ & shoot.motors[FRIC_R].is_motor_online_, set_ram_status_ & shoot.is_fire_permitted_, 0);
// #elif defined FSI6X
// 			can.ChassisSendGimbalStatus(-(motors[YAW].angle_ecd_ - yaw_bias_), 0, Servo_GetStatus(), shoot.GetFricStatus() & shoot.motors[FRIC_L].is_motor_online_ & shoot.motors[FRIC_R].is_motor_online_, set_ram_status_ & shoot.is_fire_permitted_, 0);//累计误差消除  portIsToSentry()机间通信没用
// #endif
			chassis_comm_status_ = 0;
			break;
	}
	// can.ChassisSendCmd(MyRemote.vx_ * 2 ,MyRemote.vy_ * 2,motors[YAW].angle_ecd_ - yaw_bias_, chassis_motion_mode_, is_gimbal_online_ );
	// can.ChassisSendCmd(MyRemote.vx_ * 2 ,MyRemote.vy_ * 2,yaw_relative, chassis_motion_mode_, is_gimbal_online_ );
	// can.ChassisSendCmd(vx_ * 2 ,vy_ * 2,yaw_relative, spin_vz_, is_gimbal_online_ );
	// usart_printf("%.2f,%.2f\r\n", MyRemote.vx_, MyRemote.vy_); //均-200~199.74
}

void Gimbalc::SendCurrent()
{
	//选择yaw的算法
	switch (motors[YAW].controller_)
	{
	case MATLAB_PID:
		can.YawSendCurrent(motors[YAW].pole_ * Pid_Out.YawCurrent);
		break;
	case SLIDING: //一般使用该模式
		can.YawSendCurrent(motors[YAW].pole_ * YawSMC.u); //正反馈了！
		break;
	case NORMAL_PID:
		can.YawSendCurrent(motors[YAW].pole_ * speed_pid[YAW].Out);
		break;
	}

	// 选择pitch的算法
	 switch (motors[PITCH].controller_)
	 {
	 case MATLAB_PID: //一般使用该模式
	 	can.PitchSendCurrent(motors[PITCH].pole_ * Pid_Out.PihCurrent);
	 	break;
	 case NORMAL_PID:
	 	can.PitchSendCurrent(motors[PITCH].pole_ * speed_pid[PITCH].Out);
	 	break;
	 }

	 can.ShootSendCurrent(shoot.speed_pids[FRIC_L].Out,shoot.speed_pids[FRIC_R].Out,shoot.speed_pids[RAM].Out,0);
}

//matlab生成控制器 先用一个大循环，后期移植到task
void Gimbalc::ControlLoop() {
	FeedDog();
	PrintfTest();

	UpdateRcAndNav();
	SetGimbalTarget();
	ChassisHandle();
	ControllerCompute();
	ProtectMode();

	SendChassisData();
	SendCurrent();
}

void Gimbalc::PrintfTest(void)
{
	// usart_printf("%.2f\r\n", motors[YAW].angle_ecd_);
	usart_printf("%.2f,%.2f\r\n", motors[YAW].angle_imu_,motors[PITCH].angle_imu_);
} //放一些常用的打印

//以下是改变随动方向的函数接口
int16_t GetChassisTarget(void)
{
	return gimbal.chassis_follow_yaw_target_;
}

void SetChassisTarget(int16_t Target)
{
	gimbal.chassis_follow_yaw_target_ = Target;
}

void SetYawTarget(float Target)
{
	gimbal.yaw_target_angle_ += Target;
}