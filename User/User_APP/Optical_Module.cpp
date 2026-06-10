//
// Created by fankunpeng on 26-5-24.
//

#include "Optical_Module.h"

//设置光通信模块状态
void Class_Optical_Module::Set_Status(Enum_Optical_Module_Status value)
{
    Optical_Module_Status = value;
}

//获取光通信模块状态
Enum_Optical_Module_Status Class_Optical_Module::Get_Status()
{
    return (Optical_Module_Status);
}

//光通信模块发送数据
void Class_Optical_Module::Transmit()
{
    // //暂时关闭接收屏蔽（禁止接收使能位 RE）
    // huart2.Instance->CR1 &= ~USART_CR1_RE;

    Optical_Module_Tx_Data.Is_Connected = true;
    //调用原来的发送函数，现在发出去的数据包里 Check_Sum 就是正确的了
    if (HAL_UART_Transmit_DMA(&huart2, (uint8_t*)(&Optical_Module_Tx_Data), sizeof(Optical_Module_Tx_Data)) == HAL_OK)
    {
    }


    // //清除发送期间产生的潜在错误标志
    // __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_OREF | UART_CLEAR_FEF);

    // //重新开启接收使能
    // huart2.Instance->CR1 |= USART_CR1_RE;

    // // 6. 如果发现 DMA 状态不正常，可以顺手重启一下（可选）
    // if (huart2.RxState != HAL_UART_STATE_BUSY_RX) {
    //     HAL_UART_Receive_DMA(&huart2, buffer_receive_2, buffer_receive_length_2);
}

//光通信模块接收数据
void Class_Optical_Module::Receive(uint8_t *buffer, uint8_t length)
{
    Optical_Module_Rx_Data = *( (Optical_Module_Data_Struct*)buffer );
}