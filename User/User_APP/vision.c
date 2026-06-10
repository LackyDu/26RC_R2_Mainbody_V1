#include "vision.h"

void vision_get_data(uint8_t* buffer, uint8_t length)
{
    if (length != 14) return; // 视觉数据帧固定长度为 13
    if (buffer[0] != VISION_HEADER_1 || buffer[1] != VISION_HEADER_2 || buffer[12] != VISION_TAIL_1 || buffer[13] != VISION_TAIL_2) //帧头帧尾判断
        return;
    memcpy(&Vision_Pos, buffer + 2, 8);
    Next_Target_z = (enum Enum_Next_Target_z)buffer[10];
    flag_catch_begin = buffer[11];
    flag_vision_receive = 1;
}
