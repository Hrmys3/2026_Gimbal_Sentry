//
// Created by Hrmys3 on 2025/11/22.
//

#include "minipc.h"

MiniPC minipc;

// MiniPC::VisionReceivePacket vision_receive;
// MiniPC::NavSendPacket vision_send;

MiniPC::NavReceivePacket nav_receive;
MiniPC::NavSendPacket nav_send;

// void MiniPC::GetNavData() {
//     nav_vx_ = (static_cast<int16_t>(nav_receive.vx_h_) << 8) | nav_receive.vx_l_;
//     nav_vy_ = (static_cast<int16_t>(nav_receive.vy_h_) << 8) | nav_receive.vy_l_;
//     nav_vz_ = (static_cast<int16_t>(nav_receive.vz_h_) << 8) | nav_receive.vz_l_;
//
//     // usart_printf("%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n", nav_receive.is_nav_online_, nav_receive.chassis_motion_mode_, nav_receive.vy_h_, nav_receive.vy_l_, nav_receive.vx_h_, nav_receive.vx_l_, nav_receive.vz_h_, nav_receive.vz_l_, nav_vz_);
// }
