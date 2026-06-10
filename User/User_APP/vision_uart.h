#ifndef VISION_UART_H
#define VISION_UART_H

#include "stdint.h"
#include "tsk_config_and_callback.h"

#ifdef __cplusplus
extern "C" {
#endif

// 视觉数据结构体
typedef struct
{
    float turn;    // 0停止 1左转 2右转
    float dist;    // 移动距离
    float grab;    // 0不抓 1抓
    float judge;   // 0不判断 1要判断
    float again;   // 0空 1重抓 2不重抓
    float weapon;  // 0空 1上 2下
    float diff;    // 差值
    float valid;   // 数据有效标志

} Vision_Data_t;

// 动作状态枚举
typedef enum {
    ACTION_WAIT = 0,
    ACTION_RUNNING = 1,
    ACTION_DONE = 2
} Action_State;

// 全局视觉数据（外部可调用）
extern Vision_Data_t vision_data;

// 函数声明
void UART7_Send_All_To_Vision(float, float, float, float, float, float, float);
void Vision_UART2_Parse(uint8_t *data, uint16_t len);
void Vision_UART7_Parse(uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif