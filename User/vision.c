#include "vision.h"

void vision_get_data(uint8_t* buffer, uint8_t length)
{
    if (length != 14) return; // 视觉数据帧固定长度为 10
    if (buffer[0] != VISION_HEADER || buffer[13] != VISION_TAIL) //帧头帧尾判断
        return;
    flag_vision_receive = 1;
    memcpy(&KFS_Pos, buffer + 1, 12);
}
