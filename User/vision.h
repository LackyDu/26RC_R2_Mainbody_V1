#ifndef VISION_H
#define VISION_H

#define VISION_HEADER_1 0x0B
#define VISION_HEADER_2 0x1C
#define VISION_TAIL_1   0x1A
#define VISION_TAIL_2   0x0C
//坐标系：向前x轴 向右y轴 向上z轴
#include "main.h"
#include "arm_math.h"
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

void vision_get_data(uint8_t* buffer, uint8_t length); //视觉数据解码函数

#endif
