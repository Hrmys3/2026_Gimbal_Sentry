//
// Created by Hrmys3 on 2025/11/20.
//

#include "motor_gm6020.h"

#include <cstring>
#include "drv_can.h"
#include "debugc.h"
#include "shootc.h"
#include "gimbalc.h"
#include "INS_task.h"

void Motor::Clear() {
    last_angle_ = 0;
    now_angle_ = 0;
    incre_angle_ = 0;
    angle_all_ = 0;
    angle_ecd_ = 0;
    speed_ecd_ = 0;
    measure_angle_ = 0;
    measure_speed_ = 0;
}

void Motor::UpdateMeasureAngle() {
    last_angle_ = now_angle_;
    now_angle_ = angle_can_;
    incre_angle_ = GetEncoderContinueAngle();
    angle_all_ += incre_angle_;
    angle_ecd_ = angle_all_ * 360.0f / (encoder_pulse_per_circle_ * ratio_); //2006 减速比1:36，6020 1:1  3508 1:19，
    speed_ecd_ = speed_can_ / ratio_;

    if (can_id_ == CAN_YAW_RCV_ID) {
        //OK
        angle_imu_ = IMU_Angle(YAW);
        speed_imu_ = IMU_Speed(YAW);
        // usart_printf("%.1f\r\n", angle_imu_);
    } else if (can_id_ == CAN_PIH_RCV_ID) {
        angle_imu_ = IMU_Angle(PITCH);
        speed_imu_ = IMU_Speed(PITCH);
    } else {
        angle_imu_ = IMU_Angle(0);
        speed_imu_ = IMU_Speed(0);
    }

    switch (measure_feedback_mode_) {
        case ECD_MODE:
            measure_angle_ = angle_ecd_;
            measure_speed_ = speed_ecd_;
            break;
        case GYR_MODE:
            measure_angle_ = angle_imu_;
            measure_speed_ = speed_imu_;
            break;
    }

    // usart_printf("%d\r\n", timer); 不应该在这里打，应该在实例化yaw电机之后打
    if (timer >= 200) {
        // usart_printf("11\r\n"); 这里
        is_motor_online_ = 0;
    } else {
        is_motor_online_ = 1;
    }
    if(timer == 1000) {
        timer = 201;
    }
}

void Motor::CanRcvLoop(CAN_HandleTypeDef *hcan,uint32_t Stdid, uint8_t *recvData) {
    if (hcan == can_line_) {
        // usart_printf("11\r\n");//OK
        // usart_printf("%d,%d\r\n", Stdid, can_id_);
        if (Stdid == can_id_) //在这里接收数据
        {
            // usart_printf("aa\r\n");
            is_motor_online_ = 1;
            angle_can_ = (int16_t) (recvData[0] << 8 | recvData[1]); // 0~8191
            speed_can_ = (int16_t) (recvData[2] << 8 | recvData[3]); // prm
            torque_can_ = (int16_t) (recvData[4] << 8 | recvData[5]); //转矩电流
            temperature_can_ = (int16_t) (recvData[6]); //温度
            null_can_ = (int16_t) (recvData[7]);
            timer = 0;
            // usart_printf("timer\r\n");
            return;
        }
    }
}
