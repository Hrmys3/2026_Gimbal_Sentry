//
// Updated by 2b-superman on 2025/10/04.
//

#include "crc.h"
#include "minipc_com_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "QuaternionEKF.h"
#include "cmsis_os.h"
#include "remotec.h"
#include "INS_task.h"
#include "drv_can.h"
#include "debugc.h"
#include "main.h"
#include "usart.h"  // 串口头文件，用于串口通信
#include "usartio.h"
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"
#include "minipc.h"

/**
  * @brief 视觉通信循环函数
  * @param mode: 当前工作模式，决定发送数据类型
  * @return None
  * @note 此函数负责填充发送数据包并通过串口发送给上位机
  */
void MinipcComLoop()
{
    uint8_t control_mode;
    if (MyRemote.control_mode_ == RC_MODE) {
        control_mode = 0;
    }
    else if (MyRemote.control_mode_ == NAV_MODE) {
        control_mode = 1;
    }
    auto send_data = MiniPC::PrepareNavSendPacket(control_mode);  // 封装以上所有逻辑

    // 调试打印（如果需要）
    // print_packet_debug(send_data.data(), send_data.size());

    // 发送
    CDC_Transmit_FS(send_data.data(), send_data.size());
}

/**
  * @brief 视觉通信任务函数
  * @param argument: FreeRTOS任务参数
  * @return None
  * @note 此函数是FreeRTOS任务，负责周期性地处理视觉通信
  */
void MinipcComTask(void const* argument)
{
    /* USER CODE BEGIN MinipcComTask */
    portTickType CurrentTime;

    //static uint32_t print_time_debug = 0;   //调试用

    /* Infinite loop */
    for (;;)
    {
        CurrentTime = xTaskGetTickCount();
        MinipcComLoop();

        //调试用打印
        // if (CurrentTime - print_time_debug > 100) // 100ms间隔
        // {
        //     print_time_debug = CurrentTime;
        //
        //     print_packet_debug((uint8_t*)&vision_receive, sizeof(vision_receive));
        // }

        vTaskDelayUntil(&CurrentTime, 10 / portTICK_RATE_MS);
    }
    /* USER CODE END MinipcComTask */
}

//新增数据包打印函数（调试用）
/*
void print_packet_debug(const uint8_t* packet_data, size_t packet_size) {
    char debug_msg[100];
    char hex_buf[4];

    //打印数据包大小
    sprintf(debug_msg, "Size: %d\r\n", packet_size);
    HAL_UART_Transmit(&huart1, (uint8_t*)debug_msg, strlen(debug_msg), 100);

    //打印数据包内容（十六进制格式）
    for (size_t i = 0; i < packet_size; i++) {
        sprintf(hex_buf, "%02X ", packet_data[i]);
        HAL_UART_Transmit(&huart1, (uint8_t*)hex_buf, 3, 100);
    }
    HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 4, 100);
}
*/
/*
//使用方法：
#include "minipc_com_task.h"

print_packet_debug((uint8_t*)&packet, sizeof(packet));
*/