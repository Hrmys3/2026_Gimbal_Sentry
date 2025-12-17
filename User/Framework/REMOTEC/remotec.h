//
// Created by mjw on 2022/9/23.
//

#ifndef ROBO_TEST_REMOTEC_H
#define ROBO_TEST_REMOTEC_H
#include "minipc.h"
#ifdef __cplusplus
extern "C" {
#endif
#include <cctype>
#include "remoteio.h"
#include "stm32f4xx_hal.h"
#include "gimbalc.h"
// #include "minipc.h"

// //根据实际需要切换遥控器
// // #define VT13
// #define FSI6X

//遥控器1：vt13
#ifdef VT13

#define VT13_RX_BUF_NUM 36u

#define RC_FRAME_LENGTH 21u

#define RC_CH_VALUE_MIN         ((uint16_t)364)
#define RC_CH_VALUE_OFFSET      ((uint16_t)1024)
#define RC_CH_VALUE_MAX         ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP                ((uint16_t)1)
#define RC_SW_MID               ((uint16_t)3)
#define RC_SW_DOWN              ((uint16_t)2)
#define switch_is_down(s)       (s == RC_SW_DOWN)
#define switch_is_mid(s)        (s == RC_SW_MID)
#define switch_is_up(s)         (s == RC_SW_UP)
/* ----------------------- PC Key Definition-------------------------------- */
#define KEY_PRESSED_OFFSET_W            ((uint16_t)1 << 0)
#define KEY_PRESSED_OFFSET_S            ((uint16_t)1 << 1)
#define KEY_PRESSED_OFFSET_A            ((uint16_t)1 << 2)
#define KEY_PRESSED_OFFSET_D            ((uint16_t)1 << 3)
#define KEY_PRESSED_OFFSET_SHIFT        ((uint16_t)1 << 4)
#define KEY_PRESSED_OFFSET_CTRL         ((uint16_t)1 << 5)
#define KEY_PRESSED_OFFSET_Q            ((uint16_t)1 << 6)
#define KEY_PRESSED_OFFSET_E            ((uint16_t)1 << 7)
#define KEY_PRESSED_OFFSET_R            ((uint16_t)1 << 8)
#define KEY_PRESSED_OFFSET_F            ((uint16_t)1 << 9)
#define KEY_PRESSED_OFFSET_G            ((uint16_t)1 << 10)
#define KEY_PRESSED_OFFSET_Z            ((uint16_t)1 << 11)
#define KEY_PRESSED_OFFSET_X            ((uint16_t)1 << 12)
#define KEY_PRESSED_OFFSET_C            ((uint16_t)1 << 13)
#define KEY_PRESSED_OFFSET_V            ((uint16_t)1 << 14)
#define KEY_PRESSED_OFFSET_B            ((uint16_t)1 << 15)
/* ----------------------- Data Struct ------------------------------------- */

typedef __packed struct
{
	uint8_t Last_State: 1;
	uint8_t Now_State: 1;
	uint8_t Is_Click_Once: 1;
} Key_State;

typedef __packed struct
{
	__packed struct
	{
		int16_t ch[4];//摇杆
		uint8_t mode_sw;//中间三档开关 目前自左向右为小陀螺、随动、急停
		uint8_t stop;//暂停键
		uint8_t left_button;//fn;
		uint8_t	right_button;
		int16_t wheel;//拨轮
		uint8_t shutter;//扳机
	} rc;
	__packed struct
	{
		int16_t x;
		int16_t y;
		int16_t z;
//以下为使用到点按键值的键
		Key_State press_l;
		Key_State press_r;
		Key_State middle;
	} mouse;
	__packed struct
	{
		uint16_t value;
		uint8_t W: 1;
		uint8_t S: 1;
		uint8_t A: 1;
		uint8_t D: 1;
//以下为使用到点按键值的键
		Key_State SHIFT;
		Key_State CONTRL;
		Key_State Q;
		Key_State E;
		Key_State R;
		Key_State F;
		Key_State G;
		Key_State Z;
		Key_State X;
		Key_State C;
		Key_State V;
		Key_State B;
	} key;
	uint16_t crc16;
} RC_ctrl_t;//新协议

/* ----------------------- Internal Data ----------------------------------- */

/**
  * @brief          remote control init
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          遥控器初始化
  * @param[in]      none
  * @retval         none
  */
void RemotecInit(void);

class Remotec {
 public:
	//remote control data
	//遥控控制变量
	bool is_rc_online_ = 0;

	RC_ctrl_t rc_ctrl_;
	uint32_t rc_get_new_data_ = 0;//检测键值是否在发送/更新

	RcProtectFlag rc_protect_flag_ = RC_PROTECT_ON;
	ControlMode control_mode_ = RC_MODE;
	ChassisMotionMode chassis_motion_mode_, last_chassis_motion_mode_ = FOLLOW;

	float yaw_speed_;
	float pih_speed_;
	float vx_ = 0;
	float vy_ = 0;

	int8_t ProtectMode ;
	int8_t LastProtectMode = OPENFRIC;

	uint8_t portIsAutoAim(void);
	uint8_t portIsRedrawing(void);

	void ShootSpeedTarget(float shoot_speed, float ram_speed, int8_t mode); //bug:有时候目标值弹跳 已解决
	// void sbus_to_rc( const uint8_t* sbus_buf);
	void GetRcValueFromVt13( const uint8_t* VT13_buf);
	void Update();
	void portContinuityHandle(Key_State* port); //非连续键值处理 即上一次是0，本次是1，判断为按了一次，用于处理状态切换等不适用于连续用手按的按键
	void SmallValueHandle();

 private:
	void portSetYawSpeed(void);
	void portSetPihSpeed(void);
	void portSetVx(void);
	void portSetVy(void);
	void portSetChassisMode(void);
	void portSetProtect(void);
	void portSetChassisFollow(void);
	void SwitchControlMode(void);
};

extern Remotec MyRemote;

//遥控器2：fsi6x
#elif defined(FSI6X)

//TODO：移植工程师计划的遥控器（包含串口配置）

#define SBUS_RX_BUF_NUM 50u
#define RC_FRAME_LENGTH	25u
#define FSI6X_OFFSET	1024

#define FSI6X_CHANNEL_1      rc_right_horizontal
#define FSI6X_CHANNEL_2      rc_right_vertical
#define FSI6X_CHANNEL_3      rc_left_vertical
#define FSI6X_CHANNEL_4      rc_left_horizontal
#define FSI6X_CHANNEL_5      rc_knob_left
#define FSI6X_CHANNEL_6      rc_knob_right
#define FSI6X_CHANNEL_7      rc_switch_A
#define FSI6X_CHANNEL_8      rc_switch_B
#define FSI6X_CHANNEL_9      rc_switch_C
#define FSI6X_CHANNEL_10     rc_switch_D

void RemotecInit(void);

class Remotec
{
public:
	bool is_rc_online_ = 0; //遥控器是否在线
	RcProtectFlag rc_protect_flag_ = RC_PROTECT_ON;
	ControlMode control_mode_ = RC_MODE;

	uint32_t times_ = 0;
	float yaw_speed_ = 0;
	float pih_speed_ = 0;
	float vx_ = 0;
	float vy_ = 0;
	ChassisMotionMode chassis_motion_mode_, last_chassis_motion_mode_ = FOLLOW;
	int8_t FricStatus = CLOSEFRIC;
	int8_t Last_FricStatus = OPENFRIC;

	FireMode fire_mode_ = NO_FIRE;

	void GetFsi6xValue(const uint8_t* rc_data);
	void SmallValueHandle();
	void portSetYawSpeed(void);
	void portSetPihSpeed(void);
	void portSetVx(void);
	void portSetVy(void);
	void portSetChassisMode(void);
	void portSetFric(void);
	void portSetFireMode(void);
	void Update(void);
	int getSwitch_A(void){return rc_switch_A;}
	void portSetProtect(void);
	void portSetControlMode(void);

	int16_t getrc_left_horizontal() const{return rc_left_horizontal;}
	int16_t getrc_left_vertical() const{return rc_left_vertical;}
	int16_t getrc_right_horizontal() const{return rc_right_horizontal;}

	Remotec() : last_rc_update_tick(0) {}

private:
	int16_t rc_left_horizontal       = 0;
	int16_t rc_left_horizontal_last  = 0;
	int16_t rc_left_vertical         = 0;
	int16_t rc_left_vertical_last    = 0;
	int16_t rc_right_horizontal      = 0;
	int16_t rc_right_horizontal_last = 0;
	int16_t rc_right_vertical        = 0;
	int16_t rc_right_vertical_last   = 0;
	int16_t rc_switch_A              = 1;
	int16_t rc_switch_B              = 1;
	int16_t rc_switch_C              = 1;
	int16_t rc_switch_C_last         = 1;
	int16_t rc_switch_A_Last         = 1;
	int16_t rc_switch_D              = 1;
	int16_t rc_knob_left             = 0;
	int16_t rc_knob_right            = 0;

	uint32_t last_rc_update_tick;
};
extern Remotec MyRemote;

#endif

#ifdef __cplusplus
}
#endif
#endif //ROBO_TEST_REMOTEC_H
