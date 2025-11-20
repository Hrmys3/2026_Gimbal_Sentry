//
// Created by Hrmys3 on 2025/11/20.
//

#ifndef MOTOR_GM6020_H
#define MOTOR_GM6020_H

// #include "stdint.h"
#include <cstdint>
#include "drv_can.h"

class Motor
{
public:
    //检测是否掉线
    uint16_t is_motor_online_ = 0;
    uint32_t timer = 0;

    //实际控制时用到的变量
    double measure_angle_;
    double measure_speed_;

    double angle_ecd_;
    double speed_ecd_;
    double angle_imu_;
    double speed_imu_;

    //can反馈获得的数据
    int16_t angle_can_;
    int16_t speed_can_;
    int16_t torque_can_;
    uint8_t temperature_can_;
    uint8_t null_can_;

    //CAN反馈时，连续化用到的变量
    int64_t angle_all_; //这是什么？总角度
    uint16_t now_angle_;
    uint16_t last_angle_;
    int16_t incre_angle_;

    float ratio_ = 19.0f; //减速比
    float encoder_pulse_per_circle_ = 8192.0f; //单圈脉冲数
    int8_t pole_ = 1; //极性

    uint8_t measure_feedback_mode_; //反馈模式
    uint8_t controller_; //控制器（普通PID、MATLAB PID、滑模）

    CAN_HandleTypeDef *can_line_ = &hcan1; //CAN1 还是 CAN2
    uint16_t can_id_ = 0x000;

    Motor(uint8_t measure_feedback_mode, uint8_t controller, CAN_HandleTypeDef *can_line,float ratio ,float encoder_pulse_per_circle, int8_t pole,uint16_t can_id):measure_feedback_mode_(measure_feedback_mode),controller_(controller),can_line_(can_line),ratio_(ratio),encoder_pulse_per_circle_(encoder_pulse_per_circle),pole_(pole),can_id_(can_id){};

    void CanRcvLoop(CAN_HandleTypeDef *hcan,uint32_t Stdid, uint8_t *recvData);
    void UpdateMeasureAngle();
    void Clear();
    //	int *send();

private:
    const int16_t continue_angle_max_ = 5000; //角度连续化比较角度
    int16_t GetEncoderContinueAngle()
    { // 角度连续化，并判断方向
        int16_t incre_angle = 0;
        incre_angle = now_angle_ - last_angle_; //单次角度变化量
        if (incre_angle >= 0 && incre_angle < continue_angle_max_)
        { //正转
            incre_angle += 0;
        }
        if (incre_angle < -continue_angle_max_)
        { //正转，并且不连续
            incre_angle += 8192;
        }
        if (incre_angle <= 0 && incre_angle > -continue_angle_max_)
        { //反转
            incre_angle += 0;
        }
        if (incre_angle > continue_angle_max_)
        { //反转，并且不连续
            incre_angle -= 8192;
        }
        return incre_angle;
    }
};

#endif //MOTOR_GM6020_H
