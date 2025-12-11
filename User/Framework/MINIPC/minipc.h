//
// Created by Hrmys3 on 2025/11/22.
//

#ifndef MINIPC_H
#define MINIPC_H

#include <algorithm>
#include <cstdint>
#include <vector>
#include "QuaternionEKF.h"
#include "crc.h"
#include "drv_can.h"
#include "INS_task.h"
#include "remotec.h"
#include "gimbalc.h"

class MiniPC {
public:
    // Nested structs for Vision packets
    // struct __attribute__((packed)) VisionReceivePacket {
    //     uint8_t head[2] = {'E', 'G'};        // 数据包头，用于标识数据包开始
    //     uint8_t control;                     // 控制指令（如自瞄开关、小陀螺模式等）
    //     uint8_t fire;                       // 射击指令（0-不射击，1-射击）
    //     float yaw_target;               // 目标yaw角度（单位：0.01度）
    //     float pitch_target;             // 目标pitch角度（单位：0.01度）
    //     float horizon_distance;              // 目标水平距离（单位：cm）
    //     uint8_t id;                          // packet_id，自增，用来标记小电脑发来的数据
    //     uint16_t crc16;                      // CRC16校验值，用于验证数据完整性
    // };

    struct __attribute__((packed)) NavSendPacket {
        uint8_t head[2] = {'E', 'G'};        // 数据包头，用于标识数据包开始
        // uint8_t data_type;                   // 数据类型标识（0-四元数，1-状态信息） (Commented out as in original)
        struct __attribute__((packed)) {
            int16_t qw, qx, qy, qz;          // 四元数数据（w,x,y,z分量），用于表示云台姿态
        } quaternion_data;
        struct __attribute__((packed)) {
            int16_t bullet_speed;            // 子弹速度（单位：0.01m/s）
            uint8_t mode;                    // 当前模式
            uint8_t fire_mode;              // 射击模式（如单发、连发等）
            int16_t ft_angle;                // 云台pitch角度（单位：0.01度）
        } status_data;
        uint16_t crc16;                      // CRC16校验值，用于验证数据完整性
    };

    // Placeholders for Navigation packets (TODO: Define actual structures based on requirements)
    // Assuming similar structure; replace with actual fields as needed.
    // struct __attribute__((packed)) NavReceivePacket {
    //     int8_t is_nav_online_;
    //     int8_t chassis_motion_mode_;
    //     int8_t vy_h_; //y轴速度高八位
    //     uint8_t vy_l_; //y轴速度低八位
    //     int8_t vx_h_; //x轴速度高八位
    //     uint8_t vx_l_; //x轴速度低八位
    //     int8_t vz_h_; //z轴速度高八位
    //     uint8_t vz_l_; //z轴速度低八位
    // };
    struct __attribute__((packed)) NavReceivePacket {
        uint8_t head[2] = {'E', 'G'};
        uint8_t control;
        uint8_t fire;
        float yaw;
        float pitch;
        float horizon_distance;
        uint8_t id;
        uint8_t nav_flag;
        float vy;     // 导航线速度y 没有映射到-784~784
        float vx;     // 导航线速度x
        float spin_vz;     // 导航角速度z
        uint16_t crc16;
    };

    // struct __attribute__((packed)) NavSendPacket {
    //     // uint8_t head[2] = {'N', 'V'};        // 示例头部，用于导航数据包（可修改）
    //     // float current_x;                     // 示例：当前X坐标（单位：cm）
    //     // float current_y;                     // 示例：当前Y坐标（单位：cm）
    //     // float current_orientation;           // 示例：当前方向（单位：度）
    //     // uint8_t status;                      // 示例：导航状态
    //     // uint16_t crc16;                      // CRC16校验值
    //     // TODO: Add more fields as per navigation requirements
    // };

    // Methods for Vision Receive Packet
    // static VisionReceivePacket fromVectorVisionReceive(const uint8_t* data) {
    //     VisionReceivePacket packet;
    //     std::copy(data, data + sizeof(VisionReceivePacket), reinterpret_cast<uint8_t*>(&packet));
    //     return packet;
    // }

    // // Methods for Vision Send Packet
    // static std::vector<uint8_t> toVectorVisionSend(const NavSendPacket& data) {
    //     std::vector<uint8_t> packet(sizeof(NavSendPacket));
    //     std::copy(
    //         reinterpret_cast<const uint8_t*>(&data),
    //         reinterpret_cast<const uint8_t*>(&data) + sizeof(NavSendPacket),
    //         packet.begin());
    //     return packet;
    // }

    // Methods for Navigation Receive Packet
    static NavReceivePacket fromVectorNavReceive(const uint8_t* data) {
        NavReceivePacket packet;
        std::copy(data, data + sizeof(NavReceivePacket), reinterpret_cast<uint8_t*>(&packet));
        return packet;
    }

    // Methods for Navigation Send Packet (placeholders, similar to toVector)
    static std::vector<uint8_t> toVectorNavSend(const NavSendPacket& data) {
        std::vector<uint8_t> packet(sizeof(NavSendPacket));
        std::copy(
            reinterpret_cast<const uint8_t*>(&data),
            reinterpret_cast<const uint8_t*>(&data) + sizeof(NavSendPacket),
            packet.begin());
        return packet;
    }

    // TODO: Add more methods as needed, e.g., for processing or integrating with USART

    // 填充并序列化 NavSendPacket（整合填充、CRC、拷贝逻辑）
    static std::vector<uint8_t> PrepareNavSendPacket(uint8_t mode) {
        NavSendPacket packet;  // 局部实例，代替全局 send_packet

        // 填充逻辑（从原代码迁移）
        packet.head[0] = 'E';
        packet.head[1] = 'G';

        // 四元数数据
        packet.quaternion_data.qw = (int16_t)(QEKF_INS.q[0] * 1000);
        packet.quaternion_data.qx = (int16_t)(QEKF_INS.q[1] * 1000);
        packet.quaternion_data.qy = (int16_t)(QEKF_INS.q[2] * 1000);
        packet.quaternion_data.qz = (int16_t)(QEKF_INS.q[3] * 1000);

        // 状态数据
        packet.status_data.bullet_speed = (int16_t)(judge.shoot_spd_now * 100);
        // if (packet.status_data.bullet_speed == 0) packet.status_data.bullet_speed = (int16_t)3000; // 测试用

        // if (MyRemote.control_mode_ == RC_MODE) {
        //     packet.status_data.mode = 0;
        // }
        // else if (MyRemote.control_mode_ == NAV_MODE) {
        //     packet.status_data.mode = 1;
        // }
        packet.status_data.mode = mode;

        packet.status_data.fire_mode = 1; //？？？
        packet.status_data.ft_angle = (int16_t)(IMU_NaiveAngle().pitch * 100);

        // 计算 CRC（调用外部函数）
        Append_CRC16_Check_Sum(reinterpret_cast<uint8_t*>(&packet), sizeof(NavSendPacket));

        // 序列化（代替 Buf 和 New_Buf）
        return toVectorNavSend(packet);  // 返回 vector，内部已拷贝
    }

    // void GetNavData();
    // int16_t nav_vx_;
    // int16_t nav_vy_;
    // int16_t nav_vz_;
};

extern MiniPC minipc;

// extern MiniPC::VisionReceivePacket vision_receive;
// extern MiniPC::NavSendPacket vision_send;

extern MiniPC::NavReceivePacket nav_receive;
extern MiniPC::NavSendPacket nav_send;

#endif //MINIPC_H
