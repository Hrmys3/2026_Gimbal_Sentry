//
// Created by mjw on 2022/9/23.
//

#include "remotec.h"
#include "usart.h"
#include "debugc.h"
#include "stdlib.h"
#include "cmath"
#include "cstring"
#include "cstdio"
#include "INS_task.h"
#include "gimbalc.h"
#include "normal_pid.h"
#include "shootc.h"
#include "drv_can.h"
#include "servo.h"
#include "vision_packet.hpp"
#include "crc.h"

Remotec MyRemote;

//遥控器1：vt13
#ifdef VT13

//receive data, 21bytes one frame, but set 36 bytes
//接收原始数据，为21个字节，给了36个字节长度，防止DMA传输越界
static uint8_t vt13_rx_buf[2][VT13_RX_BUF_NUM];

/**
  * @brief          remote control init
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          遥控器初始化
  * @param[in]      none
  * @retval         nonehh
  */
void RemotecInit(void)
{
	REMOTEIO_init(vt13_rx_buf[0], vt13_rx_buf[1], VT13_RX_BUF_NUM);
}

void REMOTEC_UartIrqHandler(void)
{
	if (huart6.Instance->SR & UART_FLAG_RXNE)//接收到数据
	{
		__HAL_UART_CLEAR_PEFLAG(&huart6);
	}
	else if (USART6->SR & UART_FLAG_IDLE)
	{
		static uint16_t this_time_rx_len = 0;

		__HAL_UART_CLEAR_PEFLAG(&huart6);

		if ((hdma_usart6_rx.Instance->CR & DMA_SxCR_CT) == RESET)
		{
			/* Current memory buffer used is Memory 0 */

			//disable DMA
			//失效DMA
			__HAL_DMA_DISABLE(&hdma_usart6_rx);

			//get receive data length, length = set_data_length - remain_length
			//获取接收数据长度,长度 = 设定长度 - 剩余长度
			this_time_rx_len = VT13_RX_BUF_NUM - hdma_usart6_rx.Instance->NDTR;

			//reset set_data_lenght
			//重新设定数据长度
			hdma_usart6_rx.Instance->NDTR = VT13_RX_BUF_NUM;

			//set memory buffer 1
			//设定缓冲区1
			hdma_usart6_rx.Instance->CR |= DMA_SxCR_CT;

			//enable DMA
			//使能DMA
			__HAL_DMA_ENABLE(&hdma_usart6_rx);
			if (this_time_rx_len == RC_FRAME_LENGTH)
			{
				MyRemote.GetRcValueFromVt13(vt13_rx_buf[0]);
			}
		}
		else
		{
			/* Current memory buffer used is Memory 1 */
			//disable DMA
			//失效DMA
			__HAL_DMA_DISABLE(&hdma_usart6_rx);

			//get receive data length, length = set_data_length - remain_length
			//获取接收数据长度,长度 = 设定长度 - 剩余长度
			this_time_rx_len = VT13_RX_BUF_NUM - hdma_usart6_rx.Instance->NDTR;

			//reset set_data_lenght
			//重新设定数据长度
			hdma_usart6_rx.Instance->NDTR = VT13_RX_BUF_NUM;

			//set memory buffer 0
			//设定缓冲区0
			hdma_usart6_rx.Instance->CR &= ~(DMA_SxCR_CT);

			//enable DMA
			//使能DMA
			__HAL_DMA_ENABLE(&hdma_usart6_rx);

			if (this_time_rx_len == RC_FRAME_LENGTH)
			{
				//处理遥控器数据
				MyRemote.GetRcValueFromVt13(vt13_rx_buf[1]);
			}
		}
		MyRemote.SmallValueHandle();
	}
}


/**
  * @brief          remote control protocol resolution
  * @param[in]      sbus_buf: raw data point
  * @param[out]     rc_ctrl: remote control data struct point
  * @retval         none
  */
/**
  * @brief          遥控器协议解析
  * @param[in]      vt13_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指针
  * @retval         none
  */
void Remotec::GetRcValueFromVt13( const uint8_t* VT13_buf)
{
	 // 检查输入指针是否为空
    if (VT13_buf == NULL ||  &rc_ctrl_ == NULL)
    {
        return;
    }

    // 检查VT13_buf的前两个字节是否为特定值，并验证CRC16校验和
	if(VT13_buf[0] == 0xa9 && VT13_buf[1] == 0x53 && Verify_CRC16_Check_Sum(VT13_buf, 21))
	{
	// 从VT13_buf中解析通道0的值
		rc_ctrl_.rc.ch[0] = (VT13_buf[2] | (VT13_buf[3] << 8)) & 0x07ff;        //!< Channel 0
	// 从VT13_buf中解析通道1的值
		rc_ctrl_.rc.ch[1] = ((VT13_buf[3] >> 3) | (VT13_buf[4] << 5)) & 0x07ff; //!< Channel 1
	// 从VT13_buf中解析通道2的值
		rc_ctrl_.rc.ch[2] = ((VT13_buf[4] >> 6) | (VT13_buf[5] << 2) |          //!< Channel 2
													(VT13_buf[6] << 10)) & 0x07ff;
	// 从VT13_buf中解析通道3的值
		rc_ctrl_.rc.ch[3] = ((VT13_buf[6] >> 1) | (VT13_buf[7] << 7)) & 0x07ff; //!< Channel 3
	// 从VT13_buf中解析模式开关的值
		rc_ctrl_.rc.mode_sw = ((VT13_buf[7] >> 4) & 0x0003);
	// 从VT13_buf中解析停止按钮的值
		rc_ctrl_.rc.stop = ((VT13_buf[7] >> 6) & 0x01);
	// 从VT13_buf中解析左按钮的值
		rc_ctrl_.rc.left_button = ((VT13_buf[7] >> 7) & 0x01);//fn
	// 从VT13_buf中解析右按钮的值
		rc_ctrl_.rc.right_button = ((VT13_buf[8] >> 0) & 0x01);
	// 从VT13_buf中解析滚轮的值
		rc_ctrl_.rc.wheel = ((VT13_buf[8] >> 1) | (VT13_buf[9] << 7)) & 0x07FF;
	// 从VT13_buf中解析（扳机）的值
		rc_ctrl_.rc.shutter = (VT13_buf[9] >> 4) & 0x01;//扳机

	// 从VT13_buf中解析鼠标X轴的值
		rc_ctrl_.mouse.x = (VT13_buf[10] | (VT13_buf[11] << 8));
	// 从VT13_buf中解析鼠标Y轴的值
		rc_ctrl_.mouse.y = (VT13_buf[12] | (VT13_buf[13] << 8));
	// 从VT13_buf中解析鼠标Z轴的值
		rc_ctrl_.mouse.z = (VT13_buf[14] | (VT13_buf[15] << 8));

	// 从VT13_buf中解析鼠标左键的状态
		rc_ctrl_.mouse.press_l.Now_State = (VT13_buf[16] >> 0) & 0x03;
	// 从VT13_buf中解析鼠标右键的状态
		rc_ctrl_.mouse.press_r.Now_State = (VT13_buf[16] >> 2) & 0x03;
	// 从VT13_buf中解析鼠标中键的状态
		rc_ctrl_.mouse.middle.Now_State = (VT13_buf[16] >> 4) & 0x03;

	// 从VT13_buf中解析键值
		rc_ctrl_.key.value = (VT13_buf[17] | (VT13_buf[18] << 8));
		rc_ctrl_.key.W = (rc_ctrl_.key.value & 0x01);
		rc_ctrl_.key.S = (rc_ctrl_.key.value & 0x02) >> 1;
		rc_ctrl_.key.A = (rc_ctrl_.key.value & 0x04) >> 2;
		rc_ctrl_.key.D = (rc_ctrl_.key.value & 0x08) >> 3;
		rc_ctrl_.key.SHIFT.Now_State = (rc_ctrl_.key.value & 0x10) >> 4;
		rc_ctrl_.key.CONTRL.Now_State = (rc_ctrl_.key.value & 0x20) >> 5;
		rc_ctrl_.key.Q.Now_State = (rc_ctrl_.key.value & 0x40) >> 6;
		rc_ctrl_.key.E.Now_State = (rc_ctrl_.key.value & 0x80) >> 7;
		rc_ctrl_.key.R.Now_State = (rc_ctrl_.key.value & 0x100) >> 8;
		rc_ctrl_.key.F.Now_State = (rc_ctrl_.key.value & 0x200) >> 9;
		rc_ctrl_.key.G.Now_State = (rc_ctrl_.key.value & 0x400) >> 10;
		rc_ctrl_.key.Z.Now_State = (rc_ctrl_.key.value & 0x800) >> 11;
		rc_ctrl_.key.X.Now_State = (rc_ctrl_.key.value & 0x1000) >> 12;
		rc_ctrl_.key.C.Now_State = (rc_ctrl_.key.value & 0x2000) >> 13;
		rc_ctrl_.key.V.Now_State = (rc_ctrl_.key.value & 0x4000) >> 14;
		rc_ctrl_.key.B.Now_State = (rc_ctrl_.key.value & 0x8000) >> 15;
	// 从VT13_buf中解析CRC16校验和
		rc_ctrl_.crc16 = (VT13_buf[19] | (VT13_buf[20] << 8));

	// 对解析出的通道值和滚轮值进行偏移调整
		rc_ctrl_.rc.ch[0] -= RC_CH_VALUE_OFFSET;
		rc_ctrl_.rc.ch[1] -= RC_CH_VALUE_OFFSET;
		rc_ctrl_.rc.ch[2] -= RC_CH_VALUE_OFFSET;
		rc_ctrl_.rc.ch[3] -= RC_CH_VALUE_OFFSET;
		rc_ctrl_.rc.wheel -= RC_CH_VALUE_OFFSET;

		rc_get_new_data_ = 0;
	}
}

void Remotec::SmallValueHandle()
{
	if (abs(rc_ctrl_.rc.ch[0]) < 5)rc_ctrl_.rc.ch[0] = 0;
	if (abs(rc_ctrl_.rc.ch[1]) < 5)rc_ctrl_.rc.ch[1] = 0;
	if (abs(rc_ctrl_.rc.ch[2]) < 5)rc_ctrl_.rc.ch[2] = 0;
	if (abs(rc_ctrl_.rc.ch[3]) < 5)rc_ctrl_.rc.ch[3] = 0;
	if (abs(rc_ctrl_.rc.ch[0]) > 670 || abs(rc_ctrl_.rc.ch[3]) > 670)
	{
		memset(&rc_ctrl_, 0, sizeof(RC_ctrl_t)); //异常值
	}
}

/*
	* @name   portConinuityHandle
	* @brief  非连续键值处理 即上一次是0，本次是1，判断为按了一次，用于处理状态切换等不适用于连续用手按的按键
	* @param  port 键值状态结构体
  	* @retval None
*/
void Remotec::portContinuityHandle(Key_State* port)
{
	if (port->Now_State == 1 && port->Last_State == 0) port->Is_Click_Once = 1;
	else port->Is_Click_Once = 0;
	port->Last_State = port->Now_State;
}

void Remotec::portSetYawSpeed(void)
{
	switch (control_mode_)
	{
	case KEY_MODE:
		if (abs(rc_ctrl_.mouse.x) < 50)
			yaw_speed_ = -rc_ctrl_.mouse.x * 0.5; //这儿后期加等级分档位
		else
			yaw_speed_ = -rc_ctrl_.mouse.x * 2.0; //这儿后期加等级分档位
		break;
	case RC_MODE:
		yaw_speed_ = -rc_ctrl_.rc.ch[0] * 360 / 660.0f;
		break;
	}
}

void Remotec::portSetPihSpeed(void)
{
	switch (control_mode_)
	{
	case KEY_MODE:
		if (abs(rc_ctrl_.mouse.y) < 50)
			pih_speed_ = rc_ctrl_.mouse.y * 0.5;
		else
			pih_speed_ = rc_ctrl_.mouse.y * 1.5;
		break;
	case RC_MODE:
		pih_speed_ = rc_ctrl_.rc.ch[1] * 360 / 660.0f;
		break;
	}
}

void Remotec::portSetVx(void)
{
	switch (control_mode_)
	{
	case KEY_MODE:
		vx_ = (rc_ctrl_.key.D - rc_ctrl_.key.A) * 80.0; //这儿后期加等级分档位
		if (rc_ctrl_.key.SHIFT.Now_State == 1)
			vx_ *= 2.4;
		break;
	case RC_MODE:
		vx_ = rc_ctrl_.rc.ch[3] * 200.0f / 660.0f;
		break;
	}
}

void Remotec::portSetVy(void)
{
	switch (control_mode_)
	{
	case KEY_MODE:
		vy_ = (rc_ctrl_.key.W - rc_ctrl_.key.S) * 80.0;
		if (rc_ctrl_.key.SHIFT.Now_State == 1)
			vy_ *= 2.4;
		break;
	case RC_MODE:
		vy_ = rc_ctrl_.rc.ch[2] * 200.0f / 660.0f;
		break;
	}
}

void Remotec::portSetCarMode(void)
{
	portContinuityHandle(&rc_ctrl_.key.V);
	portContinuityHandle(&rc_ctrl_.key.F);
	switch (control_mode_)
	{
	case KEY_MODE:
		if (rc_ctrl_.key.V.Is_Click_Once && last_chassis_motion_mode_ == FOLLOW)
		{
			chassis_motion_mode_ = SPIN;
		}
		else if (rc_ctrl_.key.V.Is_Click_Once && last_chassis_motion_mode_ == SPIN)
		{
			chassis_motion_mode_ = FOLLOW;
		}
		else chassis_motion_mode_ = last_chassis_motion_mode_;

		break;

	case RC_MODE:
		switch (rc_ctrl_.rc.mode_sw)
		{
		case 0:
			rc_protect_flag_ = RC_PROTECT_OFF;
			chassis_motion_mode_ = SPIN;
			break;
		case 1:
			rc_protect_flag_ = RC_PROTECT_OFF;
			chassis_motion_mode_ = FOLLOW;
			break;
		case 2:
			rc_protect_flag_ = RC_PROTECT_ON;
			chassis_motion_mode_ = OFF;
			break;
		}
		break;
	}
	last_chassis_motion_mode_ = chassis_motion_mode_;
}

void Remotec::portSetProtect(void)
{
	portContinuityHandle(&rc_ctrl_.key.G);
	portContinuityHandle(&rc_ctrl_.key.F);
	switch (control_mode_)
	{
	case KEY_MODE:
		if (rc_ctrl_.key.G.Is_Click_Once && LastProtectMode != OPENFRIC)
		{
			ProtectMode = OPENFRIC;
		}
		else if (rc_ctrl_.key.G.Is_Click_Once && LastProtectMode != CLOSEFRIC)
		{
			ProtectMode = CLOSEFRIC;
		}
		else ProtectMode = LastProtectMode;

		break;

	case RC_MODE:
		if(rc_ctrl_.rc.shutter)
			ProtectMode = OPENFRIC;
		else
			ProtectMode = CLOSEFRIC;
		break;
	}
	LastProtectMode = ProtectMode;
}

uint8_t Remotec::portIsAutoAim(void)
{
	switch (control_mode_)
	{
		case RC_MODE:
		{
			if (rc_ctrl_.rc.right_button == 1)
				return 1;
			else
				return 0;
		}
		case KEY_MODE:
		{
			if (rc_ctrl_.mouse.press_r.Now_State)
				return 0x01;  //带数字的自瞄
			else
				return 0;
		}
	}
}

uint8_t Remotec::portIsRedrawing(void)
{
	portContinuityHandle(&rc_ctrl_.key.B);
	return rc_ctrl_.key.B.Now_State;
}

void Remotec::portSetChassisFollow(void)
{
	int16_t Target = GetChassisTarget();
	portContinuityHandle(&rc_ctrl_.key.X);
	portContinuityHandle(&rc_ctrl_.key.Q);
	portContinuityHandle(&rc_ctrl_.key.E);
	if (rc_ctrl_.key.Q.Is_Click_Once)
	{
		SetChassisTarget(Target + 45);
	}

	if (rc_ctrl_.key.E.Is_Click_Once)
	{
		SetChassisTarget(Target - 45);
	}

	if (rc_ctrl_.key.X.Is_Click_Once)
	{
		SetYawTarget(180);
		SetChassisTarget(Target + 180);
	}
}

void Remotec::SwitchControlMode(void)
{
	switch (rc_ctrl_.rc.mode_sw) //目前调试时先只用遥控器模式，并把原键盘模式按键设置为保护模式
	{
	// case TOKEY:
	// 	//Control_Mode = KEY_MODE;
	// 	break;
	// default:
	// 	Control_Mode = RC_MODE;
	// 	break;
		case 0:
		case 1:
		case 2:
			control_mode_ = RC_MODE;
			break;
	}
}

void Remotec::Update() //最终调用的更新函数
{
	rc_get_new_data_++;
	if (rc_get_new_data_ > 50)
	{
		is_rc_online_ = 0;
	}
	else is_rc_online_ = 1;

	if (rc_get_new_data_ == 1000) {
		rc_get_new_data_ = 51;
	}

	SwitchControlMode();
	portSetProtect();
	portSetCarMode();
	portSetVx();
	portSetVy();
	portSetPihSpeed();
	portSetYawSpeed();
	portSetChassisFollow();
}

#elif defined FSI6X

//TODO：移植工程师计划的遥控器代码

static uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];
enum switch_e
{
	HIGH,
	MIDDLE,
	LOW
};

/**
 * @brief 转换开关状态值为枚举值
 * @param[in] status 原始开关状态值
 * @retval switch_e 转换后的开关状态枚举值
 */
static int16_t ReturnSwitchStatus(int16_t status)
{
	switch (status)
	{
	case -784:
		return HIGH; // 1(这是一个枚举，对应的值就是1，下同)
	case 0:
		return MIDDLE; // 3
	case 783:
		return LOW; // 2
	default:
		return HIGH; // 1
	}
}

/**
 * @brief 初始化遥控器硬件接口
 * @param[in] none
 * @retval none
 */
void RemotecInit(void)
{
	REMOTEIO_init(sbus_rx_buf[0], sbus_rx_buf[1], SBUS_RX_BUF_NUM);
}

/**
 * @brief USART3 中断处理函数，处理遥控器数据接收
 * @param[in] none
 * @retval none
 */
void REMOTEC_UartIrqHandler(void)
{
	// usart_printf("11\r\n"); //OK
	if (huart3.Instance->SR & UART_FLAG_RXNE)//接收到数据
	{
		__HAL_UART_CLEAR_PEFLAG(&huart3);
	}
	else if (USART3->SR & UART_FLAG_IDLE)
	{
		static uint16_t this_time_rx_len = 0;

		__HAL_UART_CLEAR_PEFLAG(&huart3);

		if ((hdma_usart3_rx.Instance->CR & DMA_SxCR_CT) == RESET)
		{
			/* Current memory buffer used is Memory 0 */

			//disable DMA
			//失效DMA
			__HAL_DMA_DISABLE(&hdma_usart3_rx);

			//get receive data length, length = set_data_length - remain_length
			//获取接收数据长度,长度 = 设定长度 - 剩余长度
			this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;

			//reset set_data_length
			//重新设定数据长度
			hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;

			//set memory buffer 1
			//设定缓冲区1
			hdma_usart3_rx.Instance->CR |= DMA_SxCR_CT;

			//enable DMA
			//使能DMA
			__HAL_DMA_ENABLE(&hdma_usart3_rx);

			if (this_time_rx_len == RC_FRAME_LENGTH)
			{
				MyRemote.GetFsi6xValue(sbus_rx_buf[0]);
			}
		}
		else
		{
			/* Current memory buffer used is Memory 1 */
			//disable DMA
			//失效DMA
			__HAL_DMA_DISABLE(&hdma_usart3_rx);

			//get receive data length, length = set_data_length - remain_length
			//获取接收数据长度,长度 = 设定长度 - 剩余长度
			this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;

			//reset set_data_lenght
			//重新设定数据长度
			hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;

			//set memory buffer 0
			//设定缓冲区0
			DMA1_Stream1->CR &= ~(DMA_SxCR_CT);

			//enable DMA
			//使能DMA
			__HAL_DMA_ENABLE(&hdma_usart3_rx);

			if (this_time_rx_len == RC_FRAME_LENGTH)
			{
				//处理遥控器数据
				MyRemote.GetFsi6xValue(sbus_rx_buf[1]);
			}
		}
		MyRemote.SmallValueHandle();
	}
}

/**
 * @brief 将 FSI6 原始数据解析为遥控器控制结构
 * @param[in] rc_data FSI6 原始数据指针
 * @retval none
 */
void Remotec::GetFsi6xValue(const uint8_t* rc_data)
{
    if (rc_data[0] != 0x0F || rc_data[24] != 0x00)
        return;

	this->last_rc_update_tick = HAL_GetTick();

    FSI6X_CHANNEL_1 = static_cast<int16_t>(((rc_data[2] << 8 | rc_data[1]) & 0x7FF) - FSI6X_OFFSET);
    FSI6X_CHANNEL_2 = static_cast<int16_t>(((rc_data[3] << 5 | rc_data[2] >> 3) & 0x7FF) - FSI6X_OFFSET);
    FSI6X_CHANNEL_3 = static_cast<int16_t>(((rc_data[5] << 10 | rc_data[4] << 2 | rc_data[3] >> 6) & 0x7FF) -
        FSI6X_OFFSET);
    FSI6X_CHANNEL_4 = static_cast<int16_t>(((rc_data[6] << 7 | rc_data[5] >> 1) & 0x7FF) - FSI6X_OFFSET);
    FSI6X_CHANNEL_5 = static_cast<int16_t>(((rc_data[7] << 4 | rc_data[6] >> 4) & 0x7FF) - FSI6X_OFFSET);
    FSI6X_CHANNEL_6 = static_cast<int16_t>(((rc_data[9] << 9 | rc_data[8] << 1 | rc_data[7] >> 7) & 0x7FF) -
        FSI6X_OFFSET);
    FSI6X_CHANNEL_7  = static_cast<int16_t>(((rc_data[10] << 6 | rc_data[9] >> 2) & 0x7FF) - FSI6X_OFFSET);
    FSI6X_CHANNEL_8  = static_cast<int16_t>(((rc_data[11] << 3 | rc_data[10] >> 5) & 0x7FF) - FSI6X_OFFSET);
    FSI6X_CHANNEL_9  = static_cast<int16_t>(((rc_data[13] << 8 | rc_data[12]) & 0x7FF) - FSI6X_OFFSET);
    FSI6X_CHANNEL_10 = static_cast<int16_t>(((rc_data[14] << 5 | rc_data[13] >> 3) & 0x7FF) - FSI6X_OFFSET);

    rc_switch_A = ReturnSwitchStatus(rc_switch_A);
    rc_switch_B = ReturnSwitchStatus(rc_switch_B);
    rc_switch_C = ReturnSwitchStatus(rc_switch_C);
    rc_switch_D = ReturnSwitchStatus(rc_switch_D);

	if (rc_data[23] >> 2 & 0x01 || rc_data[23] >> 3 & 0x01)
	{
		is_rc_online_ = false;
	}
	else
	{
		is_rc_online_ = true;
	}

    rc_left_horizontal_last  = rc_left_horizontal;
    rc_left_vertical_last    = rc_left_vertical;
    rc_right_horizontal_last = rc_right_horizontal;
    rc_right_vertical_last   = rc_right_vertical;
    rc_switch_C_last         = rc_switch_C;
	rc_switch_A_Last         = rc_switch_A;
}


/**
 * @brief 遥控器异常数据处理
 * @param[in] none
 * @retval none
 */
void Remotec::SmallValueHandle()
{
	if (abs(rc_right_horizontal) < 5)rc_right_horizontal = 0;
	if (abs(rc_left_horizontal) < 5)rc_left_horizontal = 0;
	if (abs(rc_right_horizontal) < 5)rc_right_horizontal = 0;
	if (abs(rc_right_vertical) < 5)rc_right_vertical = 0;
}

void Remotec::portSetProtect() {
	if (HAL_GetTick() - this->last_rc_update_tick > 100) // <--- 新增 判断接收器是否断连
	{
		is_rc_online_ = false; // 标记为离线
	}

	if (is_rc_online_ == false) {
		rc_protect_flag_ = RC_PROTECT_ON;
		return;
	}

	switch (rc_switch_A) {
		case HIGH:
			rc_protect_flag_ = RC_PROTECT_ON;
			break;
		case LOW:
			rc_protect_flag_ = RC_PROTECT_OFF;
			break;
	}

	// if (control_mode_ == NAV_MODE) {
	// 	if (nav_receive.is_nav_online_ == 1 && rc_switch_A == LOW) {
	// 		rc_protect_flag_ = RC_PROTECT_OFF;
	// 	}
	// 	else {
	// 		rc_protect_flag_ = RC_PROTECT_ON;
	// 	}
	// 	return;
	// }
	//
	// if (control_mode_ == RC_MODE) {
	// 	switch (rc_switch_A) {
	// 		case HIGH:
	// 			rc_protect_flag_ = RC_PROTECT_ON;
	// 			break;
	// 		case LOW:
	// 			rc_protect_flag_ = RC_PROTECT_OFF;
	// 			break;
	// 	}
	// 	return;
	// }

	// if (control_mode_ == NAV_MODE) {
	// 	rc_protect_flag_ = static_cast<RcProtectFlag>(nav_receive.is_nav_online_);
	// }
}



void Remotec::portSetControlMode() {
	switch (rc_switch_D) {
		case HIGH:
			control_mode_ = RC_MODE;
			break;
		case LOW:
			control_mode_ = NAV_MODE;
			break;
	}
}

void Remotec::portSetCarMode(void)
{
	// if (control_mode_ == NAV_MODE) {
	// 	if (nav_receive.chassis_motion_mode_ == 1) {
	// 		chassis_motion_mode_ = FOLLOW;
	// 	}
	// 	// else if (nav_receive.chassis_motion_mode_ == 2) {
	// 	// 	chassis_motion_mode_ = SPIN;
	// 	// }
	// 	// chassis_motion_mode_ = static_cast<ChassisMotionMode>(nav_receive.chassis_motion_mode_);
	// }
	// else {
	//以下原逻辑OK
		switch(rc_switch_B) {
			case HIGH:
				chassis_motion_mode_ = FOLLOW;
				break;
			case LOW:
				chassis_motion_mode_ = SPIN;
				break;
		}
	//done
	// }
	// if (rc_switch_B == HIGH)
	// {
	// 	chassis_motion_mode_ = FOLLOW;
	// }
	// else if (rc_switch_B == LOW)
	// {
	// 	chassis_motion_mode_ = SPIN;
	// }
	last_chassis_motion_mode_ = chassis_motion_mode_;
}

/**
 * @brief 设置云台偏航轴目标速度
 * @param[in] none
 * @retval none
 */
void Remotec::portSetYawSpeed(void)
{
	// if (control_mode_ == NAV_MODE) {
	// 	yaw_speed_ = (float)minipc.nav_vz_ * 360 / 784.0f / 2.0f;
	// 	// usart_printf("%d,%.1f\r\n", minipc.nav_vz_,yaw_speed_); //OK
	// }
	// else {

			yaw_speed_ = -(float)rc_right_horizontal * 360 / 784.0f;

	//
	// }
}

/**
 * @brief 设置云台俯仰轴目标速度
 * @param[in] none
 * @retval none
 */
void Remotec::portSetPihSpeed(void)
{
	// if (control_mode_ == NAV_MODE) {
	//
	// }
	// else {
		pih_speed_ = (float)rc_right_vertical * 360 / 784.0f;
	// }
}

/**
 * @brief 设置底盘 X 轴速度
 * @param[in] none
 * @retval none
 */
void Remotec::portSetVx(void)
{
	// if (control_mode_ == NAV_MODE) {
	// 	vx_ = - (float)minipc.nav_vx_ * 200.0f / 784.0f / 5.0;
	// }
	// else {
		vx_ = (float)rc_left_horizontal * 200.0f / 784.0f; //-200~199.74
	// }
}

/**
 * @brief 设置底盘 Y 轴速度
 * @param[in] none
 * @retval none
 */
void Remotec::portSetVy(void)
{
	// if (control_mode_ == NAV_MODE) {
	// 	vy_ = (float)minipc.nav_vy_ * 200.0f / 784.0f / 5.0;
	// }
	// else {
		vy_ = (float)rc_left_vertical * 200.0f / 784.0f;
	// }
}


/**
 * @brief 设置摩擦轮状态
 * @param[in] none
 * @retval none
 */
void Remotec::portSetFric(void)
{
	// if (rc_switch_D == HIGH)
	// {
	// 	FricStatus = CLOSEFRIC;
	// }
	// else if (rc_switch_D == LOW)
	// {
	// 	FricStatus = OPENFRIC;
	// }
	// Last_FricStatus = FricStatus;
}

/**
 * @brief 设置发射模式
 * @param[in] none
 * @retval none
 */
void Remotec::portSetFireMode(void)
{
	// if (rc_switch_A == HIGH && rc_switch_A_Last == HIGH)
	// {
	// 	fire_mode_ = NO_FIRE;
	// }
	// if (rc_switch_A == LOW && rc_switch_A_Last == HIGH)
	// {
	// 	fire_mode_ = SINGLE;
	// }
	// if (rc_switch_A == LOW && rc_switch_A_Last == LOW)
	// {
	// 	fire_mode_ = CONTINUOUS;
	// }
}

/**
 * @brief 更新遥控器所有状态
 * @param[in] none
 * @retval none
 */
void   Remotec::Update()
{
	// rc_get_new_data_++;
	// if (rc_get_new_data_ > 50)
	// {
	// 	is_rc_online_ = 0;
	// }
	// else is_rc_online_ = 1;
	//
	// if (rc_get_new_data_ == 1000) {
	// 	rc_get_new_data_ = 51;
	// }
	//
	// if (is_rc_online_ == 0) {
	// 	return;
	// }

	// if (HAL_GetTick() - this->last_rc_update_tick > 100) // <--- 新增
	// {
	// 	is_rc_online_ = false; // 标记为离线
	// 	return;
	// } //搬到SetProtect里

	// minipc.GetNavData();
	portSetProtect();
	if (is_rc_online_ == 0 || rc_protect_flag_ == 0) {
		return;
	}

	portSetControlMode();
	if (control_mode_ == RC_MODE) {
		portSetCarMode();
		portSetYawSpeed();
		portSetPihSpeed();
		portSetVx();
		portSetVy();
	}

	portSetFric(); //这个函数还是空的
}

#endif