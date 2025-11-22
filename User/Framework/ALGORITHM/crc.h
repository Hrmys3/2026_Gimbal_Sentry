//
// Created by Hrmys3 on 2025/11/22.
//

#ifndef CRC_H
#define CRC_H

#include <cstdint>
uint16_t Get_CRC16_Check_Sum(const uint8_t* pchMessage, uint32_t dwLength, uint16_t wCRC);
uint32_t Verify_CRC16_Check_Sum(const uint8_t* pchMessage, uint32_t dwLength);
void Append_CRC16_Check_Sum(uint8_t* pchMessage, uint32_t dwLength);

#endif //CRC_H
