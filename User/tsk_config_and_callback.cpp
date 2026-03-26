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

//定义电机类
Class_Motor_DM_Normal Motor_DM_4310; //定义达妙电机类示例
Class_Motor_DM_Normal Motor_DM_8006;
Class_Motor_DM_Normal Motor_DM_3507;
//定义斜坡函数类
Class_Slope slope_4310;
Class_Slope slope_8006;
Class_Slope slope_3507;
Class_Slope slope_x;
Class_Slope slope_y;
//控制算法类
Class_Arm_Control Arm_Control;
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
    case(0x200):
        {
            break;
        }
    case (0x201):
        {
            break;
        }
    case (0x202):
        {
            break;
        }
    case (0x203):
        {
            break;
        }
    case (0x204):
        {
            break;
        }
    case (0x205):
        {
            break;
        }
    case (0x206):
        {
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
    case (0x00):
        {
            break;
        }
    case(0x11):
        {
            Motor_DM_4310.FDCAN_RxCpltCallback(CAN_RxMessage->Data);
            break;
        }
    case(0x14):
        {
            Motor_DM_8006.FDCAN_RxCpltCallback(CAN_RxMessage->Data);
            break;
        }
    case(0x05):
        {
            Motor_DM_3507.FDCAN_RxCpltCallback(CAN_RxMessage->Data);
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
    // 10Hz → 100ms
    static int alive_mod100 = 0;
    alive_mod100++;
    if (alive_mod100 == 100)
    {
        alive_mod100 = 0;

        //开关1控制使能
        if (VofaData[6] == 1)
        {
            Motor_DM_4310.FDCAN_Send_Enter();
            Motor_DM_8006.FDCAN_Send_Enter();
            Motor_DM_3507.FDCAN_Send_Enter();
        }
        else
        {
            Motor_DM_4310.FDCAN_Send_Exit();
            Motor_DM_8006.FDCAN_Send_Exit();
            Motor_DM_3507.FDCAN_Send_Exit();
        }

        //开关2清零
        if (VofaData[7] == 1)
        {
            Motor_DM_4310.FDCAN_Send_Save_Zero();
            Motor_DM_8006.FDCAN_Send_Save_Zero();
            Motor_DM_3507.FDCAN_Send_Save_Zero();
        }
    }

    //100Hz → 10ms
    static int interaction_mod10 = 0;
    interaction_mod10++;
    if (interaction_mod10 == 10)
    {
        interaction_mod10 = 0;
        //斜坡计算
        slope_4310.TIM_Calculate_PeriodElapsedCallback();
        slope_8006.TIM_Calculate_PeriodElapsedCallback();
        slope_3507.TIM_Calculate_PeriodElapsedCallback();

        slope_x.Set_Now_Real(Arm_Control.Get_Now_Position_x());
        slope_y.Set_Now_Real(Arm_Control.Get_Now_Position_x());
        slope_x.TIM_Calculate_PeriodElapsedCallback();
        slope_y.TIM_Calculate_PeriodElapsedCallback();

        // 电机输出目标角度逆解算
        Arm_Control.Set_Target_Position_x(slope_x.Get_Out());
        Arm_Control.Set_Target_Position_y(slope_y.Get_Out());
        Arm_Control.Set_Target_Position_x(slope_x.Get_Out());
        Arm_Control.Set_Target_Position_y(slope_y.Get_Out());
        Arm_Control.Arm_Solve_IK();
        Arm_Control.Arm_Drive_Motors();
    }

    //1000Hz → 1ms
    static int data_mod1 = 0;
    data_mod1++;
    if (data_mod1 == 1)
    {
        data_mod1 = 0;

        //斜坡输出给电机
        Motor_DM_4310.Set_Control_Angle(slope_4310.Get_Out());
        Motor_DM_8006.Set_Control_Angle(slope_8006.Get_Out());
        Motor_DM_3507.Set_Control_Angle(slope_3507.Get_Out());

        //TIM定时器中断发送回调函数
        TIM_1ms_FDCAN_PeriodElapsedCallback();

        // 1ms 一次：把当前 Control_Omega 等目标值通过 CAN 发给达妙电机
        Motor_DM_4310.TIM_Send_PeriodElapsedCallback();
        Motor_DM_8006.TIM_Send_PeriodElapsedCallback();
        Motor_DM_3507.TIM_Send_PeriodElapsedCallback();

        // 实际xy位置解算
        Arm_Control.Set_Now_Angle_Upper(Motor_DM_8006.Get_Now_Angle());
        Arm_Control.Set_Now_Angle_Fore(Motor_DM_4310.Get_Now_Angle());
        Arm_Control.Set_Now_Angle_End(Motor_DM_3507.Get_Now_Angle());
        Arm_Control.Arm_Solve_FK();
    }
}

/**
 * @brief 初始化任务
 *
 */
void Task_Init()
{
    // CAN总线初始化
    FDCAN_Init(&hfdcan1, Device_CAN1_Callback);
    FDCAN_Init(&hfdcan2, Device_CAN2_Callback);

    // UART初始化
    UART_DMA_Receive_init(&huart1, buffer_receive_1, buffer_receive_length_1); //配置串口1用于VOFA+

    // 定时器初始化
    TIM_Init(&htim5, Task1ms_TIM5_Callback);

    // 使能调度时钟
    HAL_TIM_Base_Start_IT(&htim5);

    //电机初始化
    // 4. 达妙电机初始化（MIT模式）
    uint8_t DM_Master_ID = 0x11;
    uint8_t DM_CAN_ID = 0x01;

    uint8_t DM_8006_Master_ID = 0x14;
    uint8_t DM_8006_CAN_ID = 0x04;

    uint8_t DM_3507_Master_ID = 0x05;
    uint8_t DM_3507_CAN_ID = 0x06;

    Motor_DM_4310.Init(&hfdcan2, DM_Master_ID, DM_CAN_ID, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 45.0f, 10.0f,
                       10.261194f);
    Motor_DM_8006.Init(&hfdcan2, DM_8006_Master_ID, DM_8006_CAN_ID, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 45.0f,
                       20.0f,
                       41.044777f);
    Motor_DM_3507.Init(&hfdcan2, DM_3507_Master_ID, DM_3507_CAN_ID, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 50.0f,
                       5.0f,
                       10.261194f);
    Motor_DM_4310.Set_K_P(20.0f);
    Motor_DM_4310.Set_K_D(1.5f);

    Motor_DM_8006.Set_K_P(20.0f);
    Motor_DM_8006.Set_K_D(2.5f);

    Motor_DM_3507.Set_K_P(4.0f);
    Motor_DM_3507.Set_K_D(0.4f);

    //斜坡函数初始化
    slope_4310.Init(0.05f, 0.05f, Slope_First_TARGET);
    slope_8006.Init(0.05f, 0.05f, Slope_First_TARGET);
    slope_3507.Init(0.05f, 0.05f, Slope_First_TARGET);
    slope_x.Init(2.0f, 2.0f, Slope_First_TARGET);
    slope_y.Init(2.0f, 2.0f, Slope_First_TARGET);

    //初始化完成
    init_finished = true;

    while (1)
    {
        slope_x.Set_Target(Vofa_Slider1);
        slope_y.Set_Target(Vofa_Slider2);

        //打印电机旋转情况
        tempFloat[0] = slope_x.Get_Out(); // 目标位置
        tempFloat[1] = slope_y.Get_Out();
        tempFloat[2] = Arm_Control.Get_Now_Position_x(); // 实际位置
        tempFloat[3] = Arm_Control.Get_Now_Position_y();
        tempFloat[4] = VofaData[6];
        tempFloat[5] = VofaData[7];
        Vofa_Transmit(&huart1, 6);
    }
}

void H7_TIM_CALLBACK(TIM_HandleTypeDef* htim)
{
    H7_HAL_TIM_PeriodElapsedCallback(htim);
}
