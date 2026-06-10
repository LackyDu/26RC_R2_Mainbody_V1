/**
 * @file ita_robot.h
 * @brief 人机交互控制逻辑
 *
 */

#ifndef ITA_ROBOT_H
#define ITA_ROBOT_H

/* Includes ------------------------------------------------------------------*/
#include "dvc_motor_dji_h7.h"
#include "dvc_motor_dm_h7.h"

#include "drv_buzzer.h"
#include "Optical_Module.h"
#include "app_arm.h"
#include "app_weaponhead.h"

// .C file:
extern "C" {              // 使用 C 语言链接方式
#include "UART_DMA_h7.h"
#include "vofa.h"
#include "vofa_setting.h"
#include "stdio.h"
#include "stdint.h"
#include "arm_math.h"
}

/**
 * @brief 控制对象
 *
 */
class Class_Robot
{
public:

    // 485光通信模块
    Class_Optical_Module Optical_Module;
    //蜂鸣器
    Class_Buzzer Buzzer;
    //机械臂
    Class_Arm_Control Arm_Control;
    //武器头
    Class_WeaponHead WeaponHead;



    /*存放R1和R2之间通信的相关值*/

    void Init();

    void Task_100ms_Alive_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 常量

    // 内部变量

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数

};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

#endif
