/**
 * @file tsk_config_and_callback.cpp
 * @brief 临时任务调度测试用函数, 后续用来存放个人定义的回调函数以及若干任务
 *
 */

/* Includes ------------------------------------------------------------------*/

// .Cpp file:
#include "tsk_config_and_callback.h"         // 包含自定义的头文件

// 添加 .cpp 的头文件（通常放置在此处）
#include "drv_tim_h7.h"
#include "dvc_motor_dm_h7.h"
#include "drv_fdcan_h7.h"
#include "dvc_vesc_h7.h"
#include "alg_slope.h"
#include "app_arm.h"

// .C file:
extern "C" {
// 使用 C 语言链接方式
#include "UART_DMA_h7.h"
#include "vofa.h"
#include "vofa_setting.h"
#include "stdio.h"
#include "stdint.h"
#include "arm_math.h"
// 包含 CubeMX 生成的 main.c 的头文件
// ...... 将 CubeMX 生成的 main.c 的默认头文件引用复制
// 并添加引用的 .c 的头文件
}

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

// 全局初始化完成标志位
bool init_finished = false;
//控制算法类
Class_Arm_Control Arm_Control;
// 按键
char button[8];
char last_button[8];
// 标志位
uint8_t flag_zero;
/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief CAN1回调函数
 *
 * @param CAN_RxMessage CAN1收到的消息
 */
void Device_CAN1_Callback(Struct_FDCAN_Rx_Buffer* CAN_RxMessage)
{
    switch (CAN_RxMessage->Header.Identifier)
    {
    case(0x202):
        {
            motor_3508.FDCAN_RxCpltCallback(CAN_RxMessage->Data);
            break;
        }
    }
}

/**
 * @brief CAN2回调函数
 *
 * @param CAN_RxMessage CAN2收到的消息
 */
void Device_CAN2_Callback(Struct_FDCAN_Rx_Buffer* CAN_RxMessage)
{
    switch (CAN_RxMessage->Header.Identifier)
    {
    case(0x10):
        {
            motor_dm[0].FDCAN_RxCpltCallback(CAN_RxMessage->Data);
            break;
        }
    case(0x11):
        {
            motor_dm[1].FDCAN_RxCpltCallback(CAN_RxMessage->Data);
            break;
        }
    case(0x12):
        {
            motor_dm[2].FDCAN_RxCpltCallback(CAN_RxMessage->Data);
            break;
        }
    case(0x13):
        {
            motor_dm[3].FDCAN_RxCpltCallback(CAN_RxMessage->Data);
            break;
        }
    }
}

/**
 * @brief UART2串口绘图回调函数
 *
 * @param Buffer UART2收到的消息
 * @param Length 长度
 */
void Vofa_UART6_Callback()
{
}

/**
 * @brief TIM5任务回调函数,每1ms进入一次
 *
 */
void Task1ms_TIM5_Callback()
{
    // 2Hz → 500ms
    static int alive_mod500 = 0;
    alive_mod500++;
    if (alive_mod500 == 500)
    {
        alive_mod500 = 0;
        if (VofaData[8])
        {
            Arm_Control.Arm_Catch_KFS();
        }
        else
        {
            Arm_Control.Arm_Get_Ready();
        }
    }
    // 10Hz → 100ms
    static int alive_mod100 = 0;
    alive_mod100++;
    if (alive_mod100 == 100)
    {
        alive_mod100 = 0;

        //开关1控制使能
        if (VofaData[6])
        {
            flag_slope_en = 1;
            motor_dm[0].FDCAN_Send_Enter();
            motor_dm[1].FDCAN_Send_Enter();
            motor_dm[2].FDCAN_Send_Enter();
            motor_dm[3].FDCAN_Send_Enter();
        }
        else
        {
            flag_slope_en = 0;
            motor_dm[0].FDCAN_Send_Exit();
            motor_dm[1].FDCAN_Send_Exit();
            motor_dm[2].FDCAN_Send_Exit();
            motor_dm[3].FDCAN_Send_Exit();
        }

        //开关2清零
        if (flag_zero)
        {
            motor_dm[0].FDCAN_Send_Save_Zero();
            motor_dm[1].FDCAN_Send_Save_Zero();
            motor_dm[2].FDCAN_Send_Save_Zero();
            motor_dm[3].FDCAN_Send_Save_Zero();
        }

        // 按键状态更新
        last_button[1] = button[1];
        button[1] = VofaData[7];

        // 上升沿判断
        flag_zero = !last_button[1] && button[1];
    }

    //200Hz → 5ms
    static int interaction_mod5 = 0;
    interaction_mod5++;
    if (interaction_mod5 == 5)
    {
        interaction_mod5 = 0;
        Arm_Control.TIM_5ms_PeriodElapsedCallback();
    }

    //1000Hz → 1ms
    static int data_mod1 = 0;
    data_mod1++;
    if (data_mod1 == 1)
    {
        data_mod1 = 0;
        Arm_Control.TIM_1ms_PeriodElapsedCallback();
    }
}

/**
 * @brief 初始化任务
 *
 */
void Task_Init()
{
    HAL_Delay(1000);
    // UART初始化
    UART_DMA_Receive_init(&huart1, buffer_receive_1, buffer_receive_length_1);
    UART_DMA_Receive_init(&huart10, buffer_receive_10, buffer_receive_length_10);

    // CAN总线初始化
    FDCAN_Init(&hfdcan1, Device_CAN1_Callback);
    FDCAN_Init(&hfdcan2, Device_CAN2_Callback);

    // 定时器初始化
    TIM_Init(&htim5, Task1ms_TIM5_Callback);

    // 使能调度时钟
    HAL_TIM_Base_Start_IT(&htim5);

    Arm_Control.Init();

    //初始化完成
    init_finished = true;

    while (1)
    {
        up_mode = (Enum_Up_Mode)Vofa_Slider4;

        //打印电机旋转情况
        tempFloat[0] = slope_x.Get_Out(); // 目标位置
        tempFloat[1] = slope_y.Get_Out();
        tempFloat[2] = Arm_Control.Get_Now_Position_x(); // 实际位置
        tempFloat[3] = Arm_Control.Get_Now_Position_y();
        tempFloat[4] = Arm_Control.Get_Now_Position_z();
        tempFloat[5] = motor_dm[0].Get_Now_Angle();
        tempFloat[6] = motor_dm[1].Get_Now_Angle();
        tempFloat[7] = motor_dm[2].Get_Now_Angle();
        tempFloat[8] = Arm_Control.delta_z;
        tempFloat[9] = KFS_Pos.KFS_Pos_x;
        tempFloat[10] = KFS_Pos.KFS_Pos_y;
        tempFloat[11] = KFS_Pos.KFS_Pos_z;

        Vofa_Transmit(&huart1, 12);
    }
}

void H7_TIM_CALLBACK(TIM_HandleTypeDef* htim)
{
    H7_HAL_TIM_PeriodElapsedCallback(htim);
}
