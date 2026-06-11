/**
****************************(C)SWJTU_ROBOTCON2026****************************
  * @file       uart_dma_h7.c/h
  * @brief      通用 UART + DMA 接收驱动（仅适配 STM32H7 系列）
  * @note
  *             本文件实现串口空闲中断 + DMA 环形接收机制，
  *             针对 STM32H7 的 DMA 与 USART 外设寄存器差异进行了适配。
  *             注意：在 CubeMX 生成代码时，应确保 DMA 初始化在 UART 初始化之前。
  *
  * @history
  *  Version    Date          Author          Modification
  *  V1.0.0     2022-01-12     ZDYukino        First release for STM32F4
  *  V2.0.0     2025-11-06     boli235     Ported and optimized for STM32H7(DMA/USART register fix)
  *
  @verbatim
  ==============================================================================
  - 支持功能：
      • 空闲中断 + DMA 自动接收机制
      • 自动重启 DMA，防止数据丢失
      • 统一回调接口，方便多串口扩展
  - 注意事项：
      • 注意事项：HAL生成代码时，务必让DMA_init()在USART_init()之前！！！
      • 在中断回调中调用 UART_DMA_Receive_IT()
      • H7 平台需使用 USARTx->ISR / RDR 替代 SR / DR 寄存器访问
      • 仅适用于 STM32H7 平台（F4 需使用V1.0.0旧版）
  ==============================================================================
  @endverbatim
  ****************************(C)SWJTU_ROBOTCON2026****************************
  **/

#include "main.h"
#include "usart.h"
#include "UART_DMA_h7.h"
#include "string.h"
#include "vofa.h"
#include "tsk_config_and_callback.h"
#include "chassis_communication.h"
#include "vision_uart.h"
#include <stdio.h>
#include "core_cm7.h"   // 提供 SCB_InvalidateDCache_by_Addr 函数

/*缓存数组预定义*/
uint8_t buffer_receive_1[buffer_receive_length_1];
uint8_t buffer_receive_2[buffer_receive_length_2];
uint8_t buffer_receive_3[buffer_receive_length_3];
uint8_t buffer_receive_4[buffer_receive_length_4];
uint8_t buffer_receive_5[buffer_receive_length_5];
uint8_t buffer_receive_6[buffer_receive_length_6];
uint8_t buffer_receive_7[buffer_receive_length_7];
uint8_t buffer_receive_8[buffer_receive_length_8];
uint8_t buffer_receive_9[buffer_receive_length_9];
uint8_t buffer_receive_10[buffer_receive_length_10];
/**
  * @brief          UART1-10中断接收服务函数
  * @param[in]      接收数组
  * @param[in]      长度值【0-128】
  * @retval         none
  */
static void UART1_Receive_Serve(uint8_t *buffer, uint8_t length);
static void UART2_Receive_Serve(uint8_t *buffer, uint8_t length);
static void UART3_Receive_Serve(uint8_t *buffer, uint8_t length);
static void UART4_Receive_Serve(uint8_t *buffer, uint8_t length);
static void UART5_Receive_Serve(uint8_t *buffer, uint8_t length);
static void UART6_Receive_Serve(uint8_t *buffer, uint8_t length);
static void UART7_Receive_Serve(uint8_t *buffer, uint8_t length);
static void UART8_Receive_Serve(uint8_t *buffer, uint8_t length);
static void UART9_Receive_Serve(uint8_t *buffer, uint8_t length);
static void UART10_Receive_Serve(uint8_t *buffer, uint8_t length);


static uint16_t uart2_last_pos = 0;
static uint16_t uart7_last_pos = 0;


/**
  * @brief          初始化串口DMA接收
  * @param[in]      UART接口
  * @param[in]      缓存数组->推荐使用已定义数组
  * @param[in]      长度  【1-128】
  * @retval         none
  */
void UART_DMA_Receive_init(UART_HandleTypeDef *usart, uint8_t *buffer, uint8_t length)
{
    // 1. 强行清除溢出错误 (ORE) 标志位，防止之前的积压锁死 DMA
    __HAL_UART_CLEAR_FLAG(usart, UART_CLEAR_OREF);

    // 2. 清除可能误触发的空闲标志位
    __HAL_UART_CLEAR_IDLEFLAG(usart);

    __HAL_UART_ENABLE_IT(usart,UART_IT_IDLE);
    HAL_UART_Receive_DMA(usart,buffer,length);//打开DMA接收
}
/**
  * @brief          串口DMA接收中断函数->放入《USER CODE BEGIN USARTX_IRQn 1》 中
  * @param[in]      UART接口
  * @param[in]      UART DMA接口
  * @param[in]      缓存数组->推荐使用已定义数组
  * @param[in]      长度  【1-128】
  * @retval         none
  */
// void UART_DMA_Receive_IT(UART_HandleTypeDef *usart, DMA_HandleTypeDef *DMA, uint8_t *buffer, uint8_t length)
// {
//  if(__HAL_UART_GET_FLAG(usart, UART_FLAG_IDLE))
//  {
//      __HAL_UART_CLEAR_IDLEFLAG(usart);
//      HAL_UART_DMAStop(usart);
//      uint8_t real_length = length - (uint8_t)(((DMA_Stream_TypeDef *)DMA->Instance)->NDTR);
//
//       if(usart == &huart1) UART1_Receive_Serve(buffer, real_length);//选择解码程序
//       // if(usart == &huart2) UART2_Receive_Serve(buffer, real_length);//选择解码程序
//       // if(usart == &huart3) UART3_Receive_Serve(buffer, real_length);//选择解码程序
//       // if(usart == &huart4) UART4_Receive_Serve(buffer, real_length);//选择解码程序
//       // if(usart == &huart5) UART5_Receive_Serve(buffer, real_length);//选择解码程序
//       // if(usart == &huart6) UART6_Receive_Serve(buffer, real_length);//选择解码程序
//       if(usart == &huart7) UART7_Receive_Serve(buffer, real_length);//选择解码程序
//       // if(usart == &huart8) UART8_Receive_Serve(buffer, real_length);//选择解码程序
//       // if(usart == &huart9) UART9_Receive_Serve(buffer, real_length);//选择解码程序
//       if(usart == &huart10) UART10_Receive_Serve(buffer, real_length);//选择解码程序
// 	  HAL_UART_Receive_DMA(usart, buffer, length);//重新打开DMA接收
//  }
//}
void UART_DMA_Receive_IT(UART_HandleTypeDef *usart, DMA_HandleTypeDef *DMA, uint8_t *buffer, uint8_t length)
{
    if(__HAL_UART_GET_FLAG(usart, UART_FLAG_IDLE))
    {
        /* ==================== UART2：环形DMA ==================== */
        if(usart == &huart2)
        {
            /* 先读NDTR（锁定当前位置） */
            uint16_t curr_pos = buffer_receive_length_2 - __HAL_DMA_GET_COUNTER(usart->hdmarx);

            /* 再清IDLE（顺序非常关键） */
            __HAL_UART_CLEAR_IDLEFLAG(usart);

            uint16_t data_len;

            if(curr_pos >= uart2_last_pos)
            {
                data_len = curr_pos - uart2_last_pos;
                Vision_UART2_Parse(&buffer_receive_2[uart2_last_pos], data_len);
            }
            else
            {
                /* 环形回绕 */
                data_len = buffer_receive_length_2 - uart2_last_pos;
                Vision_UART2_Parse(&buffer_receive_2[uart2_last_pos], data_len);

                if(curr_pos > 0)
                {
                    Vision_UART2_Parse(&buffer_receive_2[0], curr_pos);
                }
            }

            uart2_last_pos = curr_pos;
        }
        else if(usart == &huart7)
        {
            uint16_t curr_pos = buffer_receive_length_7 - __HAL_DMA_GET_COUNTER(usart->hdmarx);
            __HAL_UART_CLEAR_IDLEFLAG(usart);
            uint16_t data_len;

            if(curr_pos >= uart7_last_pos)
            {
                data_len = curr_pos - uart7_last_pos;
                if(data_len) Vision_UART7_Parse(&buffer_receive_7[uart7_last_pos], data_len);
            }
            else
            {
                data_len = buffer_receive_length_7 - uart7_last_pos;
                if(data_len) Vision_UART7_Parse(&buffer_receive_7[uart7_last_pos], data_len);
                if(curr_pos > 0) Vision_UART7_Parse(&buffer_receive_7[0], curr_pos);
            }
            uart7_last_pos = curr_pos;
        }
        else
        {
            /* 先Stop DMA */
            HAL_UART_DMAStop(usart);

            /* 读取长度 */
            uint8_t real_length = length - (uint8_t)(((DMA_Stream_TypeDef *)DMA->Instance)->NDTR);

            /* 清IDLE（放这里更安全） */
            __HAL_UART_CLEAR_IDLEFLAG(usart);

            if(usart == &huart1) UART1_Receive_Serve(buffer, real_length);//选择解码程序
            //if(usart == &huart3) UART3_Receive_Serve(buffer, real_length);//选择解码程序
            //if(usart == &huart4) UART4_Receive_Serve(buffer, real_length);//选择解码程序
            //if(usart == &huart5) UART5_Receive_Serve(buffer, real_length);//选择解码程序
            //if(usart == &huart6) UART6_Receive_Serve(buffer, real_length);//选择解码程序
            if(usart == &huart7) UART7_Receive_Serve(buffer, real_length);//选择解码程序
            //if(usart == &huart8) UART8_Receive_Serve(buffer, real_length);//选择解码程序
            //if(usart == &huart9) UART9_Receive_Serve(buffer, real_length);//选择解码程序
            if(usart == &huart10) UART10_Receive_Serve(buffer, real_length);//选择解码程序

            /* 重新开启DMA */
            HAL_UART_Receive_DMA(usart, buffer, length);
        }
    }
}

/**
  * @brief          串口异常的处理
  * @param[in]      UART接口
  * @retval         none
  */
void HAL_UART_ErrorCallback (UART_HandleTypeDef *huart)
{
    __HAL_UNLOCK(huart);

	if(__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE) != RESET)
	{
		__HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF);      		//清除溢出中断
	    volatile uint32_t tmp;
	    tmp = huart->Instance->RDR; // 读出数据寄存器清空错误
	    (void)tmp;
		__HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
	}
}
//UART1中断接收函数
static void UART1_Receive_Serve(uint8_t *buffer, uint8_t length)
{
    Vofa_UART_Receive(buffer, length);

}
// //UART2中断接收函数
// static void UART2_Receive_Serve(uint8_t *buffer, uint8_t length)
// {
//     IMU_get_measer(buffer,length);
// }
// //UART3中断接收函数
// static void UART3_Receive_Serve(uint8_t *buffer, uint8_t length)
// {
//     if (VS_Receive_flag==0)
//     {
//         Visual_Get_Convert(buffer,length);
//         VS_Receive_flag=1;
//     }
// }
// //UART4中断接收函数
// static void UART4_Receive_Serve(uint8_t *buffer, uint8_t length)
// {
//     HAL_UART_Transmit(&huart4,buffer,length,0xff);
// }
// //UART5中断接收函数
// static void UART5_Receive_Serve(uint8_t *buffer, uint8_t length)
// {
//     IMU_get_measer(buffer,length);
// }
// //UART6中断接收函数
// static void UART6_Receive_Serve(uint8_t *buffer, uint8_t length)
// {
//
//     //HAL_UART_Transmit(&huart6,buffer,length,0xff);
// }

//UART8中断接收函数
// static void UART8_Receive_Serve(uint8_t *buffer, uint8_t length)
// {
//
//     //HAL_UART_Transmit(&huart8,buffer,length,0xff);
// }
//UART9中断接收函数
// static void UART9_Receive_Serve(uint8_t *buffer, uint8_t length)
// {
//
//     //HAL_UART_Transmit(&huart9,buffer,length,0xff);
// }
//UART10中断接收函数
static void UART10_Receive_Serve(uint8_t *buffer, uint8_t length)
{
    get_chassis_data(buffer, length);
}

