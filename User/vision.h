#ifndef VISION_H
#define VISION_H

#define VISION_HEADER 0x0B
#define VISION_TAIL   0x1A
//坐标系：向前x轴 向右y轴 向上z轴
#include "main.h"
#include "arm_math.h"
#include "tsk_config_and_callback.h"

typedef struct
{
    float KFS_Pos_x;
    float KFS_Pos_y;
    float KFS_Pos_z;
}KFS_Pos_struct;

extern KFS_Pos_struct KFS_Pos;
extern uint8_t flag_vision_receive;

void vision_get_data(uint8_t *buffer, uint8_t length);//视觉数据解码函数

#endif
