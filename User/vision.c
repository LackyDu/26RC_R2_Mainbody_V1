#include "vision.h"

void vision_get_data(uint8_t* buffer, uint8_t length)
{
    if (length != 17) return; // 视觉数据帧固定长度为 13
    if (buffer[0] != VISION_HEADER_1 || buffer[1] != VISION_HEADER_2 || buffer[15] != VISION_TAIL_1 || buffer[16] != VISION_TAIL_2) //帧头帧尾判断
        return;
    memcpy(&Vision_Pos, buffer + 2, 12);
    Vision_Cmd = buffer[14];
    flag_vision_receive = 1;
}
