/**
 * @file tsk_config_and_callback.cpp
 * @brief 用来存放初始化个人定义的回调函数
 *
 */
/* Includes start ------------------------------------------------------------------*/


// .Cpp file:
#include "tsk_config_and_callback.h"         // 包含自定义的头文件

// 添加 .cpp 的头文件（通常放置在此处）
#include "drv_tim_h7.h"
#include "dvc_motor_dji_h7.h"
#include "drv_fdcan_h7.h"
#include "dvc_vesc_h7.h"
#include "Robot.h"
#include "app_arm.h"
#include "version_uart.h"
#include "alg_slope.h"
#include "app_weaponhead.h"

// .C file:
extern "C" {
// 使用 C 语言链接方式
#include "UART_DMA_h7.h"
#include "vofa.h"
#include "vofa_setting.h"
#include "stdio.h"
#include "stdint.h"
#include "arm_math.h"
#include "cmsis_os.h"
#include "chassis_communication.h"
}

/* Includes end ------------------------------------------------------------------*/

/* 全局初始化完成标志位 ---------------------------------------------------------*/
volatile bool init_finished = false;
volatile bool music_flag = 0;
volatile bool init_flag = 0;
volatile bool ring_flag = 0;
/* 全局共享变量 ---------------------------------------------------------*/
float b[4];
/* 最后一次成功接收遥控器数据的时间,上电还没接收到任何数据,初值为0 */
volatile TickType_t rc_last_rx_tick = 0;

//机器人战车 ———— R2！
Class_Robot R2;

uint8_t turn = 0;
uint8_t grab = 0;
uint8_t grab_state = 0;
uint8_t weapon = 0;

uint8_t allow = 0;
uint8_t mode = 0;
uint8_t finish = 0;
uint8_t last_allow=0;
uint8_t last_mode = 0;
/**
 * @brief FDCAN1 回调函数
 * @param FDCAN_RxMessage FDCAN1 收到的消息
 */
void Device_FDCAN1_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage) //存放大疆
{
    // FDCAN: 标准帧 = FDCAN_STANDARD_ID，扩展帧 = FDCAN_EXTENDED_ID
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID) //判断是否为标准帧 —— RM2006/3508/6020,DM电机
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x201):
            {
                R2.WeaponHead.motor_2006.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case (0x202):
            {
                R2.WeaponHead.motor_2006_2.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case 0x203:
            {
                motor_3508.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }

        default:
            break;
        }
    }
    else if (FDCAN_RxMessage->Header.IdType == FDCAN_EXTENDED_ID) //判断是否为扩展帧（VESC）
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        default:
            break;
        }
    }
}

/**
 * @brief FDCAN2 回调函数
 * @param FDCAN_RxMessage FDCAN2 收到的消息
 */
void Device_FDCAN2_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage) //存放夹杆机构达妙
{
    // FDCAN: 标准帧 = FDCAN_STANDARD_ID，扩展帧 = FDCAN_EXTENDED_ID
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID) //判断是否为标准帧 —— RM2006/3508/6020,DM电机
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case(0x10):
            {
                motor_dm[0].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case(0x11):
            {
                motor_dm[1].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case(0x12):
            {
                motor_dm[2].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case(0x13):
            {
                motor_dm[3].FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case(0x04):
            {
                R2.WeaponHead.Motor_DM.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
            }
        default:
            break;
        }
    }
    else if (FDCAN_RxMessage->Header.IdType == FDCAN_EXTENDED_ID) //判断是否为扩展帧（VESC）
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        default:
            break;
        }
    }
}

void Device_FDCAN3_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage) //存放机械臂达妙
{
    // FDCAN: 标准帧 = FDCAN_STANDARD_ID，扩展帧 = FDCAN_EXTENDED_ID
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID) //判断是否为标准帧 —— RM2006/3508/6020,DM电机
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x01):
            {
                //  编码器数据
                R2.WeaponHead.Briter_Encoder.CAN_Decode(FDCAN_RxMessage->Data);
                break;
            }
        case (0x02):
            {
                //  编码器2数据
                R2.WeaponHead.Briter_Encoder_2.CAN_Decode(FDCAN_RxMessage->Data);
                break;
            }
        default:
            break;
        }
    }
    else if (FDCAN_RxMessage->Header.IdType == FDCAN_EXTENDED_ID) //判断是否为扩展帧（VESC）
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        default:
            break;
        }
    }
}

/**
 * @brief UART6串口回调函数
 */
void Vofa_UART6_Callback()
{
}

/**
 * @brief 初始化任务
 */
void Task_Init()
{
    HAL_Delay(1000);

    // FDCAN 总线初始化
    FDCAN_Init(&hfdcan1, Device_FDCAN1_Callback);
    FDCAN_Init(&hfdcan2, Device_FDCAN2_Callback);
    FDCAN_Init(&hfdcan3, Device_FDCAN3_Callback);

    // UART DMA初始化
    UART_DMA_Receive_init(&huart1, buffer_receive_1, buffer_receive_length_1); //配置串口1接收VOFA+
    UART_DMA_Receive_init(&huart2, buffer_receive_2, buffer_receive_length_2); //485发射端
    UART_DMA_Receive_init(&huart7, buffer_receive_7, buffer_receive_length_7); //取头臂视觉
    UART_DMA_Receive_init(&huart10, buffer_receive_10, buffer_receive_length_10); //机械臂视觉

    //将USART2的485设置为发送模式
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_SET);

    // 使能调度时钟
    HAL_TIM_Base_Start_IT(&htim5);

    // PWM初始化
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);

    // 机器人战车!初始化
    R2.Init();

    // 编码器初始化
    R2.WeaponHead.Briter_Encoder.Init();
    R2.WeaponHead.Briter_Encoder_2.Init();
    while (R2.WeaponHead.Briter_Encoder.first_run == false || R2.WeaponHead.Briter_Encoder_2.first_run == false)
    {
    }
    HAL_Delay(1500);
    // 同步编码器初始值到斜坡
    float enc1_cur = R2.WeaponHead.Briter_Encoder.Get_Final_Angle();
    R2.WeaponHead.Briter_pos_slope.Now_Real = enc1_cur;
    R2.WeaponHead.Briter_pos_slope.Out = enc1_cur;
    R2.WeaponHead.Briter_pos_slope.Now_Planning = enc1_cur;
    R2.WeaponHead.Briter_pos_slope.Target = enc1_cur;

    float enc2_cur = R2.WeaponHead.Briter_Encoder_2.Get_Final_Angle();
    R2.WeaponHead.Briter_pos_slope_2.Now_Real = enc2_cur;
    R2.WeaponHead.Briter_pos_slope_2.Out = enc2_cur;
    R2.WeaponHead.Briter_pos_slope_2.Now_Planning = enc2_cur;
    R2.WeaponHead.Briter_pos_slope_2.Target = enc2_cur;

    // 上电归位目标角度
    R2.WeaponHead.Briter_pos_slope.Set_Target(48.98f);
    R2.WeaponHead.Briter_pos_slope_2.Set_Target(47.0f);

    // 内部状态变量清零
    R2.WeaponHead.speed_mode = 0;
    R2.WeaponHead.grab_state = 0;
    R2.WeaponHead.grab_timer = 0;
    R2.WeaponHead.cnt = 0;

    HAL_Delay(500);
    init_finished = true;
    init_flag = true;
    music_flag = true;
}

/**
 * @brief 控制函数50Hz
 */
void Control_Task(void* argument)
{
    /* 初始化为当前系统时间 */
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1)
    {// 1ms 一次：把当前 Control_Omega 等目标值通过 CAN 发给达妙电机
        motor_dm[0].TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
        motor_dm[1].TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
        motor_dm[2].TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
        motor_dm[3].TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
        R2.WeaponHead.Motor_DM.TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
    }
}

/**
 * @brief 存活检测函数10Hz
 */
void Alive_Detect_Task(void* argument)
{
    /* 初始化为当前系统时间 */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        /*--------------------------code begin--------------------------*/
        if (init_finished)
        {
            R2.Task_100ms_Alive_PeriodElapsedCallback();
        }
        /*--------------------------code end--------------------------*/
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(100));
    }
}

/**
 * @brief PID计算及CAN发送任务,1000Hz
 */
void PID_Calculate_Task(void* argument)
{
    /* 初始化为当前系统时间 */
    for (;;)
    {
        /*--------------------------code begin--------------------------*/

        //机械臂PID计算
        R2.Arm_Control.TIM_1ms_PeriodElapsedCallback();
        //取头PID计算
        R2.WeaponHead.PID_Calc();

        //TIM定时器中断发送回调函数
        TIM_1ms_FDCAN_PeriodElapsedCallback();
        vTaskDelay(1);
        /*--------------------------code end--------------------------*/
    }
}

/**
 * @brief Vofa串口数据发送任务 50Hz
 */
void Vofa_Transmit_Task(void* argument)
{
    /* 初始化为当前系统时间 */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
#ifdef DUUSE//杜在用

        //打印电机旋转情况
        tempFloat[0] = R2.Arm_Control.Get_Now_Position_x(); // 实际位置
        tempFloat[1] = R2.Arm_Control.Get_Now_Position_y();
        tempFloat[2] = R2.Arm_Control.Get_Now_Position_z();
        tempFloat[3] = motor_dm[0].Get_Now_Angle();
        tempFloat[4] = motor_dm[1].Get_Now_Angle();
        tempFloat[5] = motor_dm[2].Get_Now_Angle();
        tempFloat[6] = motor_dm[3].Get_Now_Angle();
        tempFloat[7] = motor_dm[3].Get_Now_Torque();
        // 收到的
        tempFloat[8] = flag_catch_over;
        tempFloat[9] = flag_put_over;
        tempFloat[10] = Is_Received;
        tempFloat[11] = allow;
        tempFloat[12] = mode;
        Vofa_Transmit(&huart1, 13);

#else
        //盘
        tempFloat[0] = R2.WeaponHead.Briter_pos_slope.Target;
        tempFloat[1] = R2.WeaponHead.Briter_Encoder.Get_Final_Angle();
        tempFloat[2] = R2.WeaponHead.Briter_pos_slope.Get_Out();
        tempFloat[3] = R2.WeaponHead.BriterPID.Now;
        tempFloat[4] = R2.WeaponHead.BriterPID.Target;
        tempFloat[5] = R2.WeaponHead.Briter_pos_slope_2.Target;
        tempFloat[6] = R2.WeaponHead.Briter_Encoder_2.Get_Final_Angle();
        tempFloat[7] = R2.WeaponHead.Briter_pos_slope_2.Get_Out();
        tempFloat[8] = R2.WeaponHead.BriterPID_2.Now;
        tempFloat[9] = R2.WeaponHead.BriterPID_2.Target; //(flo7at)R2.WeaponHead.Briter_Encoder_2.raw_value;
        tempFloat[10] = R2.WeaponHead.Motor_DM.Get_Now_Angle();
        tempFloat[11] = R2.WeaponHead.Motor_DM.Get_Control_Angle();
        tempFloat[12] = grab;
        tempFloat[13] = turn;
        tempFloat[14] = grab_state;
        tempFloat[15] = weapon;
        tempFloat[16] = R2.Optical_Module.Optical_Module_Rx_Data.docking_start; //R2.Optical_Module.Optical_Module_Rx_Data.docking_end;
        tempFloat[17] = R2.Optical_Module.Optical_Module_Rx_Data.docking_end; //R2.Optical_Module.Optical_Module_Rx_Data.docking_failure;
        tempFloat[18] = R2.Optical_Module.Optical_Module_Rx_Data.docking_failure;
        Vofa_Transmit(&huart1, 19);

#endif

        //光通信模块发送
        // R2.Optical_Module.Transmit();
        // UART_DMA_Receive_init(&huart2, buffer_receive_2, buffer_receive_length_2);//485发射端

        /*--------------------------code end--------------------------*/
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(20));
    }
}

/**
 * @brief 蜂鸣器任务,阴乐任务
 */
void Buzzer_Task(void* argument)
{
    while (1)
    {
        if (init_flag)
        {
            R2.Buzzer.After_Initialization();
            init_flag = 0;
        }
        if (music_flag)
        {
            R2.Buzzer.See_You_Again();
            music_flag = 0;
        }
        if (ring_flag)
        {
            R2.Buzzer.Ring_once();
            ring_flag = 0;
        }
        vTaskDelay(50);
    }
}

/**
 * @斜坡计算 200Hz
 */
void Slope_Calculate_Task(void* argument)
{
    /* 初始化为当前系统时间 */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        /*--------------------------code begin--------------------------*/
        //取头斜坡
        R2.WeaponHead.Slope_Calc();
        R2.WeaponHead.Motor_Output_Send();

        //机械臂斜坡
        R2.Arm_Control.TIM_5ms_PeriodElapsedCallback();
        /*--------------------------code end--------------------------*/
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * @VOFA控制臂 10Hz
 */
void Vofa_Control_Task(void* argument)
{
    while (1)
    {
        /*--------------------------code begin--------------------------*/
        R2.WeaponHead.Motor_DM.FDCAN_Send_Enter();

        // 开关2清零
        if (VofaData[16])
        {
            motor_dm[0].FDCAN_Send_Save_Zero();
            motor_dm[1].FDCAN_Send_Save_Zero();
            motor_dm[2].FDCAN_Send_Save_Zero();
            motor_dm[3].FDCAN_Send_Save_Zero();
        }

        // // 开关4控制气泵
        // if (VofaData[18])
        // {
        //     Pump_Enable;
        // }
        // else
        // {
        //     Pump_Disable;
        // }
        /*--------------------------code end--------------------------*/
        vTaskDelay(100);
    }
}

/**
 * @状态机控制机械臂 200Hz
 */
void Arm_FSM_Control_Task(void* argument)
{
    /* 初始化为当前系统时间 */
    while (1)
    {
        /*--------------------------code begin--------------------------*/
        R2.Arm_Control.TIM_Task_PeriodElapsedCallback();
        /*--------------------------code end--------------------------*/
        vTaskDelay(5);
    }
}

/**
 * @取头逻辑 200Hz
 */
void Get_Weapon_Head_FSM_Task(void* argument)
{
    /* 初始化为当前系统时间 */
    while (1)
    {
        /*--------------------------code begin--------------------------*/
        turn = vision_data.turn;
        grab = vision_data.grab;
        weapon = vision_data.weapon;
        R2.WeaponHead.Weapon_State_Machine();
        if(allow==0x01 && mode==0x01)
        {
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
            grab_state = 0;
        }

        vTaskDelay(5);
        /*--------------------------code end--------------------------*/
    }
}
void Get_Weapon_Head_sd_Task(void *argument)
{
    while (1)
    {
        if (finish)
        {
            R2.WeaponHead.Briter_pos_slope.Set_Target(48.98f);
            R2.WeaponHead.Briter_pos_slope_2.Set_Target(34.5f);
            vTaskDelay(450);
            R2.WeaponHead.slope_4310.Set_Target(-1.61f);
            vTaskDelay(450);
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_SET);
            vTaskDelay(350);
            R2.WeaponHead.slope_4310.Set_Target(0.04f);
            R2.WeaponHead.Briter_pos_slope.Set_Target(48.98f);
            R2.WeaponHead.Briter_pos_slope_2.Set_Target(50.0f);
            vTaskDelay(350);
            finish=0;
        }
        vTaskDelay(5);
    }

}
//C++ 接口————.c内执行.cpp的接口函数，勿删
void cpp_H7_HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    H7_HAL_TIM_PeriodElapsedCallback(htim);
}

//C++ 接口————.c内执行.cpp的接口函数，勿删
void cpp_get_optical_module_data(uint8_t* buffer, uint8_t length)
{
    R2.Optical_Module.Receive(buffer, length);
}
