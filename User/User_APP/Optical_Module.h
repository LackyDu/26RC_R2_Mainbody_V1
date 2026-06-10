//
// Created by fankunpeng on 26-5-24.
//

#ifndef OPTICAL_MODULE_H
#define OPTICAL_MODULE_H

#include "tsk_config_and_callback.h"
#include "stm32h7xx_hal.h"
#include "usart.h"

//光通信模块状态
enum Enum_Optical_Module_Status
{
    Optical_Module_Receive = 0,
    Optical_Module_Transimit = 1
};

//双车通信结构体
struct Optical_Module_Data_Struct
{
    //注意帧头放起始，校验字节定义在最后，完全按一个数据包的先后顺序来定义
    uint8_t Frame_Header = 0x55;// 帧头字节
    float a=66;
    bool Is_Connected = false;
    //000 还未对接
    //100 开始对接
    //010 对接完成
    //011 需要重新取头

    uint8_t docking_start=0;
    uint8_t docking_end=0;
    uint8_t docking_failure=0;
    uint8_t Frame_Tail = 0xAA;// 帧头字节

}__attribute__((packed));


class Class_Optical_Module
{
public:
    //光通信模块状态，R1默认发送
    Enum_Optical_Module_Status Optical_Module_Status = Optical_Module_Transimit;

    //设置光通信模块状态
    void Set_Status(Enum_Optical_Module_Status value);

    //获取光通信模块状态
    Enum_Optical_Module_Status Get_Status();

    void Transmit();

    void Receive(uint8_t *buffer, uint8_t length);

    Optical_Module_Data_Struct Optical_Module_Tx_Data;

    Optical_Module_Data_Struct Optical_Module_Rx_Data;

};



#endif //OPTICAL_MODULE_H
