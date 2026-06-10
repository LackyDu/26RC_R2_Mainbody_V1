/**
 * @file robot.cpp
 * @brief 人机交互控制逻辑
 *
 */

/* Includes ------------------------------------------------------------------*/
#include "Robot.h"

/**
 * @brief 控制交互端初始化
 */
void Class_Robot::Init()
{
    //机械臂初始化
    Arm_Control.Init();

    //取头初始化
    WeaponHead.Init();
}

/**
 * @brief TIM定时器中断定期检测模块是否存活
 *
 */
void Class_Robot::Task_100ms_Alive_PeriodElapsedCallback()
{

}

