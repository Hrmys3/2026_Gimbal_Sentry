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
#include "packet.hpp"
#include "servo.h"
#include "slidingmodec.h"
#include <complex.h>

gimbalc omni; //全向
extern ReceivePacket vision_packet;

gimbalc::gimbalc() //老构造函数，不放在hpp里方便调整参数
{
	//matlab pid
	PID_initialize();

	yaw_bias_ = chassis_yaw_target_;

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

// void gimbalc::GetMeasure() {
// 	motors[0].update_angle();
// 	motors[1].update_angle();
// }

void gimbalc::YawEcdClean(void) //无问题
{
	motors[0].angle_all_ = 0;
	motors[0].now_angle_ = 0;
	motors[0].angle_ecd_ = motors[0].angle_can_ * 360.0f / (8192.0f);
	ChassisYawPid.Err_all = 0;
} //ecd重置

void gimbalc::UpdateTarget(void) //这个函数太臃肿了，改掉 原名SetWithRC
{
	MyRemote.update();

	chassis_motion_mode_ =  MyRemote.chassis_motion_mode_;
	control_mode_ =  MyRemote.control_mode_;

	warning_ = MyRemote.ProtectMode;
	// auto_aim_ = MyRemote.portIsZimiao(); //暫時不改 ?咋这么乱，改成enum
	if (MyRemote.portIsZimiao()) {
		control_mode_ = AUTOAIM_MODE;
	}

	chassis_vz_ = -ChassisYawPid.Out; //这是啥呀？ 这个为啥在云台这里？

	//1. 更新目标值
	if (protect_flag_ == PROTECT_OFF) //非保护模式
	{
		if (control_mode_ == KEY_MODE || control_mode_ == RC_MODE) //非自瞄模式，使用键鼠或者遥控器控制
		{
			yaw_target_angle_ += MyRemote.yaw_speed * 5 / 1000;
			pitch_target_angle_ += MyRemote.pih_speed * 5 / 1000;
			vision_packet.shoot = 0;
		}

		else if (control_mode_ == AUTOAIM_MODE)
		{
			if (vision_packet.control == 1)
			{
				//在当前姿态值上加减
				vision_lost_timer_ = 0;

				if (vision_packet.id != last_vision_id_){ //上位机发来的ID更新
					// //更正上位机1发来的偏移量
					// if(vision_packet.offset_yaw>284) vision_packet.offset_yaw -= 360;
					// if(vision_packet.offset_yaw<-284) vision_packet.offset_yaw += 360;

					//上位机给出角度偏移过大时，视为发生错误，不执行旋转
					if (abs(motors[1].measure_angle_ - vision_packet.auto_pitch_target ) > 20 || abs(motors[0].measure_angle_ - vision_packet.auto_yaw_target) > 50)
					{

					}

					else //上位机给出数据正确
					{
						//目标角度设置为 当前角度+上位机给的偏移量
						yaw_target_angle_ = vision_packet.auto_yaw_target;
						pitch_target_angle_ = vision_packet.auto_pitch_target;
					}
					last_vision_id_ = vision_packet.id ;
				}

				else { //id未更新，不执行旋转

				}

			}
			else //按了自瞄，但上位机没有看到目标，控制指令control=0
			{
				vision_lost_timer_++;
			}
			if (vision_lost_timer_ >= 7)
			{
				vision_packet.shoot = 0;
				vision_lost_timer_ = 0;
			}
		}

		//YawTarget限幅，避免疯转
		if (yaw_target_angle_ - motors[0].measure_angle_ > 80) yaw_target_angle_ = motors[0].measure_angle_ + 80;
		if (yaw_target_angle_ - motors[0].measure_angle_ < -80) yaw_target_angle_ = motors[0].measure_angle_ - 80;
	}

	// //不同操作模式的参数选择 给controllerCompute
	// if (auto_aim == 0)
	// {
	// 	if(MyRemote.Control_Mode == KEY_MODE) ControllerParamChoose(KEY_MODE);
	// 	else ControllerParamChoose(RC_MODE);
	// }
	// else ControllerParamChoose(AUTOAIM_MODE);

	//自瞄同时小陀螺时，调整控制逻辑和参数
	// if(CarMode == TUOLUO && Zimiao == 1) YawMotorAllAngel.Algorithml = NOMEL;
	if(chassis_motion_mode_ == SPIN && control_mode_ == AUTOAIM_MODE)
	{
// //		YawMotorAllAngel.Algorithml = SLIDE;
// 		YawSMC.J =0.74;
// 		YawSMC.C = 10;
		if (vision_packet.control == 0) { //上位机没有检测到装甲板

		}
		else {
			// YawTarget = vision_packet.auto_yaw_target + 2.0f;
			yaw_target_angle_ = vision_packet.auto_yaw_target + omni.motors[0].speed_ecd_ * 0.025;
		}
	}
// 	else
// 	{
// //		YawMotorAllAngel.Algorithml = SLIDE;
// 		YawSMC.J =0.75;
// 	}

	//2. 切换不同的运动模式
	switch (chassis_motion_mode_)
	{
	default://随动
	{
		if (last_chassis_motion_mode_ != FOLLOW)
		{
			YawEcdClean();
		}
		if (chassis_yaw_target_ - motors[0].angle_ecd_ > 180)chassis_yaw_target_ -= 360; //加减2π
		if (motors[0].angle_ecd_ - chassis_yaw_target_ > 180)chassis_yaw_target_ += 360;//优弧劣弧处理
		ChassisYawPid.Target = chassis_yaw_target_; //YAW_Bias
		break;
	}
	case SPIN: //小陀螺模式
	{
		YawEcdClean();
		chassis_vz_ = -50.0f; //恒速小陀螺
		break;
	}
	}

	PitchTargetLimit();

	{
		Pid_In.YawAngle_set = yaw_target_angle_;
		Pid_In.PihAngle_set = pitch_target_angle_;

		pos_pid[0].Target = yaw_target_angle_;
		pos_pid[1].Target = pitch_target_angle_;

		YawSMC.target = yaw_target_angle_;
	}
	last_chassis_motion_mode_ = chassis_motion_mode_;
	if (MyRemote.rc_ctrl.key.SHIFT.Now_State && chassis_vz_ != -ChassisYawPid.Out) chassis_vz_ = chassis_vz_ * 2.5	; //是否需要分段？ 还是按键定模式
}

void gimbalc::PitchTargetLimit() //pitch限位
{
	if ( motors[1].measure_feedback_mode_ == ECD_MODE ) //编码器模式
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

void gimbalc::TargetInit(void)
{
	yaw_target_angle_ = motors[0].measure_angle_;
	pitch_target_angle_ = motors[1].measure_angle_; //PIH好像有点搜索不到
}

//操作模式参数选择：键盘模式、遥控器模式、自瞄模式采用不同参数
void gimbalc::ControllerParamChoose(int8_t control_mode)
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
		{
			YawSMC.C = 25; //23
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

		case AUTOAIM_MODE: //自瞄模式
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
	}
}

void gimbalc::ControllerCompute()
{
	//先获取测量值
	motors[YAW].UpdateMeasureAngle();
	motors[PITCH].UpdateMeasureAngle();

	//不同操作模式的参数选择
	// if (control_mode_ == KEY_MODE || control_mode_ == RC_MODE)
	// {
	// 	if(MyRemote.Control_Mode == KEY_MODE) ControllerParamChoose(KEY_MODE);
	// 	else ControllerParamChoose(RC_MODE);
	// }
	// else ControllerParamChoose(AUTOAIM_MODE);
	switch (control_mode_) {
		case KEY_MODE:
			ControllerParamChoose(KEY_MODE);
			break;
		case RC_MODE:
			ControllerParamChoose(RC_MODE);
			break;
		case AUTOAIM_MODE:
			ControllerParamChoose(AUTOAIM_MODE);
	}

	//在小陀螺+自瞄模式下进一步更新部分参数
	if(chassis_motion_mode_ == SPIN && control_mode_ == AUTOAIM_MODE)
	{
		//		YawMotorAllAngel.Algorithml = SLIDE;
		YawSMC.J =0.74;
		YawSMC.C = 10;
		// if (vision_packet.control == 0) { //上位机没有检测到装甲板
		//
		// }
		// else {
		// 	// YawTarget = vision_packet.auto_yaw_target + 2.0f;
		// 	yaw_target = vision_packet.auto_yaw_target + omni.motors[0].Speed_Ecd * 0.025;
		// }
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
	pos_pid[1].Update(motors[1].measure_angle_);

	ChassisYawPid.GetOutput();
	pos_pid[YAW].GetOutput();
	pos_pid[1].GetOutput();

	speed_pid[YAW].Target = pos_pid[YAW].Out;
	speed_pid[1].Target = pos_pid[1].Out;

	speed_pid[YAW].Update(motors[YAW].measure_speed_);
	speed_pid[1].Update(motors[1].measure_speed_);

	speed_pid[YAW].GetOutput();
	speed_pid[1].GetOutput();

	//滑模控制
	YawSMC.SMC_Tick(motors[YAW].measure_angle_, motors[YAW].measure_speed_ * 5.99f);

	//Matlab的PID
	Pid_In.YawAngle_Now = motors[YAW].measure_angle_;
	Pid_In.YawSpeed_Now = motors[YAW].measure_speed_;
	Pid_In.PihAngle_Now = motors[1].measure_angle_;
	Pid_In.PihSpeed_Now = motors[1].measure_speed_;
	PID_step(1);

	//底盘随动前馈
	ChassisYawPid.Out = ChassisYawPid.Out - chassis_dif_gain_ * (pos_pid[YAW].Target - pos_pid[YAW].lastTarget);
	pos_pid[YAW].lastTarget = pos_pid[0].Target;

}

void gimbalc::ProtectMode()
{
	if(!motors[YAW].is_motor_online_ || !motors[1].is_motor_online_ || IS_IMU_OK == 0 || !MyRemote.is_online || chassis_motion_mode_ == OFF)
	{
		protect_flag_ = PROTECT_ON;
	}
	else
	{
		protect_flag_ = PROTECT_OFF;
	}

	if (protect_flag_ == PROTECT_OFF)
	{
		if(last_warning_ != TOKEY && warning_ == TOKEY)
		{
			fric_ram_status_ = OPENRAMMER;
			warning_ = OPENFRIC;
			MyRemote.LastProtectMode = OPENFRIC;
		}

		switch (warning_)
		{
			case CLOSEFRIC:
			{
				fric_ram_status_ = CLOSERAMMER;
				shoot.speed_pids[0].Out = 0;
				shoot.FricSpeedClean();
				break;
			}

			case OPENFRIC:
			{
				if (last_warning_ != OPENFRIC || last_protect_flag_ == PROTECT_ON) //不能在断电的时候由连发切单发，且还是有一定幅度的反转 大概10°
				{
					//rammer电机重置
					shoot.speed_pids[0].Err_all = 0;
					shoot.ram_pos_pid.Target = 0;
					shoot.ram_pos_pid.Err_all = 0;
					shoot.rammer_flag = 0;
					shoot.SetRammer();//通电时默认连发
					shoot.motors[0].Clear();
				}
				shoot.FricSpeedReset();
				fric_ram_status_ = OPENRAMMER;
				break;
			}
		}
	}
	else if (protect_flag_ == PROTECT_ON)
	{
		Pid_Out.YawCurrent = 0;
		Pid_Out.PihCurrent = 0;
		speed_pid[0].Target = 0;
		speed_pid[1].Target = 0;
		YawSMC.u = 0;

		shoot.FricSpeedClean();
		shoot.RammerSpeedClean();
		shoot.speed_pids[0].Out = 0;

		TargetInit();
		can.YawSendCurrent(0);
		can.PitchSendCurrent(0);

		fric_ram_status_ = CLOSERAMMER;
		chassis_motion_mode_ = FOLLOW;
		last_chassis_motion_mode_ = FOLLOW;
		ChassisYawPid.Err_all = 0;
	}
	last_warning_ = warning_;
	last_protect_flag_ = protect_flag_;
}

void gimbalc::SendChassisData()
{
	is_gimbal_online_ = 0xff;
	if (protect_flag_ == PROTECT_ON)
	{
		MyRemote.vx = 0;
		MyRemote.vy = 0;
		chassis_vz_ = 0;
		is_gimbal_online_ = 0;
	}

	if (MyRemote.rc_ctrl.key.R.Now_State)fric_ram_status_  = CRAZYRAMMER;
	switch (chassis_comm_status_) //0 1 错开发送，避免挤占can通道
	{
		case 0:
			can.ChassisSendCmd(MyRemote.vx*2,MyRemote.vy*2, chassis_vz_*0.8, 0,is_gimbal_online_ ); //错开发送
			chassis_comm_status_ = 1;
			break;
		case 1:
			can.ChassisSendGimbalStatus(-(motors[0].angle_ecd_ - yaw_bias_), 0, Servo_GetStatus(), shoot.GetFricStatus() & shoot.motors[1].is_motor_online_ & shoot.motors[2].is_motor_online_, fric_ram_status_ & shoot.permit, MyRemote.portIsRedrawing());//累计误差消除  portIsToSentry()机间通信没用
			chassis_comm_status_ = 0;
			break;
	}
}

void gimbalc::SendCurrent()
{
	//选择yaw的算法
	switch (motors[0].controller_)
	{
	case MATLAB_PID:
		can.YawSendCurrent(motors[0].pole_ * Pid_Out.YawCurrent);
		break;
	case SLIDING: //一般使用该模式
		can.YawSendCurrent(motors[0].pole_ * YawSMC.u);
		break;
	case NORMAL_PID:
		can.YawSendCurrent(motors[0].pole_ * speed_pid[0].Out);
		break;
	}

	//选择pitch的算法
	switch (motors[1].controller_)
	{
	case MATLAB_PID: //一般使用该模式
		can.PitchSendCurrent(motors[1].pole_ * Pid_Out.PihCurrent);
		break;
	case NORMAL_PID:
		can.PitchSendCurrent(motors[1].pole_ * speed_pid[1].Out);
		break;
	}

	can.ShootSendCurrent(shoot.speed_pids[1].Out,shoot.speed_pids[2].Out,shoot.speed_pids[0].Out,0);
}

//matlab生成控制器 先用一个大循环，后期移植到task
void gimbalc::ControlLoop()
{
	FeedDog(); //喂狗 √
	Printf_Test(); //√

	// GetMeasure();
	UpdateTarget();
	ControllerCompute();

	ProtectMode();

	SendChassisData();
	SendCurrent();
}

void gimbalc::Printf_Test(void)
{
	//if (MyRemote.portIsZimiao() == 1) usart_printf("111\r\n");
	//usart_printf("%.2f, %.2f, %.2f\r\n", vision_packet.offset_yaw, YawTarget, motors[0].Motor_Angle);
	// usart_printf("%.2f\r\n",omni.motors[0].Speed_Ecd);
	//usart_printf("%.2f\r\n",motors[1].Angle_Ecd);
	//usart_printf("%d \r\n", MyRemote.rc_ctrl.rc.mode_sw);
	//usart_printf("%d\r\n",MyRemote.rc_ctrl.rc.wheel);
	// usart_printf("%d\r\n",MyRemote.rc_ctrl.rc.ch[0]);
	// usart_printf("%f\r\n",Pid_Out.PihCurrent);
	//usart_printf("%.2f %.2f %.2f %.2f\r\n",motors[0].Angle_Ecd, motors[0].Angle_Imu, INS.Yaw, INS.YawTotalAngle);
	// usart_printf("%f,%f,%f,%f,%d,%d\r\n",motors[0].angle_imu_,motors[1].angle_imu_,motors[0].measure_speed_,motors[1].measure_speed_,motors[0].is_motor_online_,motors[1].is_motor_online_);
	usart_printf("%d %.1f\r\n", control_mode_, yaw_target_angle_);
} //放一些常用的打印

//以下是改变随动方向的函数接口
//以下函数均在键盘模式下被调用
int16_t GetChassisTarget(void)
{
	return omni.chassis_yaw_target_;
}

void SetChassisTarget(int16_t Target)
{
	omni.chassis_yaw_target_ = Target;
}

void SetYawTarget(float Target)
{
	omni.yaw_target_angle_ += Target;
}