/**
* @file tsk_config_and_callback
 * @brief 临时任务调度测试用函数, 后续用来存放个人定义的回调函数以及若干任务
 *
 */

#ifndef TSK_CONFIG_AND_CALLBACK_H
#define TSK_CONFIG_AND_CALLBACK_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
/* Exported macros -----------------------------------------------------------*/

#define DUUSE

/* Exported types ------------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

#ifdef __cplusplus
extern "C" {
#endif

    void Task_Init();

    /*________________C++接口函数_______________*/
    void cpp_H7_HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
    void cpp_get_optical_module_data(uint8_t *buffer, uint8_t length);
    void transmit_chassis_data();
    /*________________C++接口函数_______________*/

    /*________________任务函数_______________*/
    void Control_Task(void *argument);
    void Alive_Detect_Task(void *argument);
    void Vofa_Transmit_Task(void *argument);
    void Buzzer_Task(void *argument);
    void PID_Calculate_Task(void *argument);
    void Slope_Calculate_Task(void *argument);
    void Vofa_Control_Task(void *argument);
    void Arm_FSM_Control_Task(void *argument);
    void Get_Weapon_Head_FSM_Task(void *argument);
    void Get_Weapon_Head_sd_Task(void *argument);
    /*________________任务函数_______________*/

#ifdef __cplusplus
}
#endif
#endif

