#include "chassis_communication.h"

uint8_t chassis_cmd;

void get_chassis_data(uint8_t* buffer, uint8_t length)
{
    if (length != 4) return; // 视觉数据帧固定长度为 4
    if (buffer[0] == RX_HEADER && buffer[3] == RX_TAIL) //帧头帧尾判断
    {
        flag_zone = buffer[1];
        chassis_cmd = buffer[2];
        if (chassis_cmd == 0x25)
        {
            Next_Target_z = HEIGHT_200;
            flag_catch_begin = 1;
        }
        else if (chassis_cmd == 0x26)
        {
            Next_Target_z = HEIGHT_400;
            flag_catch_begin = 1;
        }
        else if (chassis_cmd == 0x27)
        {
            Next_Target_z = HEIGHT_NEG200;
            flag_catch_begin = 1;
        }
        else if (chassis_cmd == 0x31)
        {
            flag_put_begin = 1;
        }
        // flag_vision_receive = 1;
    }
    else if (buffer[0] == 0x33 && buffer[3] == 0x88) //帧头帧尾判断
    {
        allow=buffer[1];
        mode=buffer[2];
        if ((allow == 0x01 && mode == 0x00)&&(!(last_allow == 0x01 && last_mode == 0x00))) finish = 1;
        last_allow=allow;
        last_mode=mode;
    }

}

void transmit_chassis_data()
{
    uint8_t buffer[4];
    buffer[0] = TX_HEADER;
    if (flag_zone == 3)
    {
        buffer[1] = flag_put_begin;
    }
    else
    {
        buffer[1] = flag_catch_begin;
    }
    if (flag_catch_over || flag_put_over)
    {
        buffer[2] = chassis_cmd;
        flag_catch_begin = 0;
        flag_put_begin = 0;
    }
    else
    {
        buffer[2] = 0x00;
    }
    buffer[3] = TX_TAIL;

    HAL_UART_Transmit(&huart10, buffer, 4, 0xff);
}
