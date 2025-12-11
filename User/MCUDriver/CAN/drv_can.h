//
// Created by LENOVO on 2022/9/6.
//

#ifndef ROBO_TEST_CORE_INC_BSP_CAN_H_
#define ROBO_TEST_CORE_INC_BSP_CAN_H_

#include "stm32f4xx_hal.h"
#include "can.h"
//pitch can1
//yaw can2
typedef enum
{
	CAN_YAW_RCV_ID = 0x209, //0x209,
	CAN_PIH_RCV_ID = 0x206, //0x206,//0x204+n

	CAN_YAW_SEND_ID = 0x2FE, //0x2FE,
	CAN_PIH_SEND_ID = 0x1FF, //0x1FF,

	CAN_CHASSIS_VAL_ID = 0x401,//0x401,
	CAN_CHASSIS_YAW_ID = 0x402,

	CAN_FRIC_L_ID = 0x201,
	CAN_FRIC_R_ID = 0x202,
	CAN_RAM_ID = 0X203,

	CAN_SHOOT_SEND_ID = 0x200,

	CAN_JUDGE_REC_ID = 0x405,
	CAN_JUDGE_SUB_ID = 0x407
} CAN_Msg_enum;

class JudgeMessage
{
 public:
	uint16_t heat_now1, heat_now2, cool_limit, cool_rate, shoot_spd_max;
	float shoot_spd_now = 0;
	uint8_t color, smallOrBig;
};

class CAN
{
 public:
	void All_Init();
	void YawSendCurrent(int16_t current);
	void PitchSendCurrent(int16_t current);
	void ChassisSendCmd(int16_t vx, int16_t vy, int16_t vz, int8_t chassis_motion_mode, int8_t is_gimbal_online);
	void ChassisSendGimbalStatus(int16_t yaw, int16_t pitch,int8_t servo_status,int8_t fric_status,int8_t rammer_status ,int8_t is_redrawing);
	void ShootSendCurrent(int16_t friLc, int16_t friRc, int16_t ramc, int16_t friUc);
 private:
	// void Filter_Init(CAN_HandleTypeDef* hcan);

};

extern CAN can;
extern JudgeMessage judge;
#endif //ROBO_TEST_CORE_INC_BSP_CAN_H_