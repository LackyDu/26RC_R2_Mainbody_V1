#ifndef VISION_UART_H
#define VISION_UART_H

#include "stdint.h"

#ifdef __cplusplus
extern "C" {
#endif

// 数据结构体
typedef struct 
{
    float turn;    // 0停止 1左转 2右转
    float dist;    // 移动距离
    float grab;    // 0不抓 1抓
    float judge;   // 0不判断 1要判断
    float again;   // 0空 1重抓 2不重抓
    float updown;  // 0空 1上 2下
    float diff;   // 差值
    
    float valid;   // 数据有效标志
} Vision_Data_t;


// 声明反馈函数
void Send_Vision_Feedback(float motor_pos, uint8_t grab_state, uint8_t err_code);
void UART7_Send_All_To_Vision(float, float, float, float, float, float, float);


// 视觉数据解析
extern Vision_Data_t vision_data;

#ifdef __cplusplus
}
#endif

#endif