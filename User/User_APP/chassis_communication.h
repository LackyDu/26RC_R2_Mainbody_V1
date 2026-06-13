#ifndef CHASSIS_COMMUNICATION_H
#define CHASSIS_COMMUNICATION_H

// 接收底盘帧头帧尾
#define RX_HEADER 0x5A
#define RX_TAIL   0xA5
// 发送底盘帧头帧尾
#define TX_HEADER 0x55
#define TX_TAIL   0xAA
//坐标系：向前x轴 向右y轴 向上z轴

#include "usart.h"
#include "tsk_config_and_callback.h"

typedef struct
{
    float Vision_Pos_x;
    float Vision_Pos_y;
    float Vision_Pos_z;
} Vision_Pos_struct;

/* 下次吸取坐标高度定义 */
enum Enum_Next_Target_z
{
    HEIGHT_0,
    HEIGHT_200,
    HEIGHT_400,
    HEIGHT_NEG200,
};

extern Vision_Pos_struct Vision_Pos;
extern enum Enum_Next_Target_z Next_Target_z;
extern uint8_t flag_vision_receive;
extern uint8_t flag_catch_begin;
extern uint8_t flag_catch_over;
extern uint8_t flag_zone;
extern uint8_t chassis_cmd;
extern uint8_t flag_put_begin;
extern uint8_t flag_put_over;
extern uint8_t allow;
extern uint8_t mode;
void get_chassis_data(uint8_t* buffer, uint8_t length); //视觉数据解码函数
void transmit_chassis_data(); //视觉数据发送函数
extern uint8_t finish;
extern uint8_t grab_state;
extern uint8_t last_allow;
extern uint8_t last_mode;
#endif
