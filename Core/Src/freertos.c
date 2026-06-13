/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for Start_INS_Task */
osThreadId_t Start_INS_TaskHandle;
uint32_t Start_INS_TaskBuffer[ 2048 ];
osStaticThreadDef_t Start_INS_TaskControlBlock;
const osThreadAttr_t Start_INS_Task_attributes = {
  .name = "Start_INS_Task",
  .cb_mem = &Start_INS_TaskControlBlock,
  .cb_size = sizeof(Start_INS_TaskControlBlock),
  .stack_mem = &Start_INS_TaskBuffer[0],
  .stack_size = sizeof(Start_INS_TaskBuffer),
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for Start_Control_Task */
osThreadId_t Start_Control_TaskHandle;
uint32_t Start_Control_TaskBuffer[ 2048 ];
osStaticThreadDef_t Start_Control_TaskControlBlock;
const osThreadAttr_t Start_Control_Task_attributes = {
  .name = "Start_Control_Task",
  .cb_mem = &Start_Control_TaskControlBlock,
  .cb_size = sizeof(Start_Control_TaskControlBlock),
  .stack_mem = &Start_Control_TaskBuffer[0],
  .stack_size = sizeof(Start_Control_TaskBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Start_Alive_Detect_Task */
osThreadId_t Start_Alive_Detect_TaskHandle;
uint32_t Start_Detect_TaskBuffer[ 2048 ];
osStaticThreadDef_t Start_Detect_TaskControlBlock;
const osThreadAttr_t Start_Alive_Detect_Task_attributes = {
  .name = "Start_Alive_Detect_Task",
  .cb_mem = &Start_Detect_TaskControlBlock,
  .cb_size = sizeof(Start_Detect_TaskControlBlock),
  .stack_mem = &Start_Detect_TaskBuffer[0],
  .stack_size = sizeof(Start_Detect_TaskBuffer),
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for Start_Vofa_Transmit_Task */
osThreadId_t Start_Vofa_Transmit_TaskHandle;
uint32_t Start_Vofa_Transmit_TaskBuffer[ 512 ];
osStaticThreadDef_t Start_Vofa_Transmit_TaskControlBlock;
const osThreadAttr_t Start_Vofa_Transmit_Task_attributes = {
  .name = "Start_Vofa_Transmit_Task",
  .cb_mem = &Start_Vofa_Transmit_TaskControlBlock,
  .cb_size = sizeof(Start_Vofa_Transmit_TaskControlBlock),
  .stack_mem = &Start_Vofa_Transmit_TaskBuffer[0],
  .stack_size = sizeof(Start_Vofa_Transmit_TaskBuffer),
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Start_Buzzer_Task */
osThreadId_t Start_Buzzer_TaskHandle;
uint32_t Start_Buzzer_TaskBuffer[ 256 ];
osStaticThreadDef_t Start_Buzzer_TaskControlBlock;
const osThreadAttr_t Start_Buzzer_Task_attributes = {
  .name = "Start_Buzzer_Task",
  .cb_mem = &Start_Buzzer_TaskControlBlock,
  .cb_size = sizeof(Start_Buzzer_TaskControlBlock),
  .stack_mem = &Start_Buzzer_TaskBuffer[0],
  .stack_size = sizeof(Start_Buzzer_TaskBuffer),
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for Start_PID_Calculate_Task */
osThreadId_t Start_PID_Calculate_TaskHandle;
uint32_t Start_PID_Calculate_TaskBuffer[ 2048 ];
osStaticThreadDef_t Start_PID_Calculate_TaskControlBlock;
const osThreadAttr_t Start_PID_Calculate_Task_attributes = {
  .name = "Start_PID_Calculate_Task",
  .cb_mem = &Start_PID_Calculate_TaskControlBlock,
  .cb_size = sizeof(Start_PID_Calculate_TaskControlBlock),
  .stack_mem = &Start_PID_Calculate_TaskBuffer[0],
  .stack_size = sizeof(Start_PID_Calculate_TaskBuffer),
  .priority = (osPriority_t) osPriorityBelowNormal7,
};
/* Definitions for Start_Slope_Calculate_Task */
osThreadId_t Start_Slope_Calculate_TaskHandle;
uint32_t Start_Slope_Calculate_TaskBuffer[ 2048 ];
osStaticThreadDef_t Start_Slope_Calculate_TaskControlBlock;
const osThreadAttr_t Start_Slope_Calculate_Task_attributes = {
  .name = "Start_Slope_Calculate_Task",
  .cb_mem = &Start_Slope_Calculate_TaskControlBlock,
  .cb_size = sizeof(Start_Slope_Calculate_TaskControlBlock),
  .stack_mem = &Start_Slope_Calculate_TaskBuffer[0],
  .stack_size = sizeof(Start_Slope_Calculate_TaskBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Start_Vofa_Control_Task */
osThreadId_t Start_Vofa_Control_TaskHandle;
uint32_t Start_Arm_Vofa_Control_TaskBuffer[ 1024 ];
osStaticThreadDef_t Start_Arm_Vofa_Control_TaskControlBlock;
const osThreadAttr_t Start_Vofa_Control_Task_attributes = {
  .name = "Start_Vofa_Control_Task",
  .cb_mem = &Start_Arm_Vofa_Control_TaskControlBlock,
  .cb_size = sizeof(Start_Arm_Vofa_Control_TaskControlBlock),
  .stack_mem = &Start_Arm_Vofa_Control_TaskBuffer[0],
  .stack_size = sizeof(Start_Arm_Vofa_Control_TaskBuffer),
  .priority = (osPriority_t) osPriorityNormal3,
};
/* Definitions for Start_Arm_FSM_Control_Task */
osThreadId_t Start_Arm_FSM_Control_TaskHandle;
uint32_t Start_Arm_FSM_Control_TaskBuffer[ 4096 ];
osStaticThreadDef_t Start_Arm_FSM_Control_TaskControlBlock;
const osThreadAttr_t Start_Arm_FSM_Control_Task_attributes = {
  .name = "Start_Arm_FSM_Control_Task",
  .cb_mem = &Start_Arm_FSM_Control_TaskControlBlock,
  .cb_size = sizeof(Start_Arm_FSM_Control_TaskControlBlock),
  .stack_mem = &Start_Arm_FSM_Control_TaskBuffer[0],
  .stack_size = sizeof(Start_Arm_FSM_Control_TaskBuffer),
  .priority = (osPriority_t) osPriorityNormal7,
};
/* Definitions for Start_Get_Weapon_Head_FSM_Task */
osThreadId_t Start_Get_Weapon_Head_FSM_TaskHandle;
uint32_t Start_Get_Weapon_Head_FSM_TaskBuffer[ 8192 ];
osStaticThreadDef_t Start_Get_Weapon_Head_FSM_TaskControlBlock;
const osThreadAttr_t Start_Get_Weapon_Head_FSM_Task_attributes = {
  .name = "Start_Get_Weapon_Head_FSM_Task",
  .cb_mem = &Start_Get_Weapon_Head_FSM_TaskControlBlock,
  .cb_size = sizeof(Start_Get_Weapon_Head_FSM_TaskControlBlock),
  .stack_mem = &Start_Get_Weapon_Head_FSM_TaskBuffer[0],
  .stack_size = sizeof(Start_Get_Weapon_Head_FSM_TaskBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal7,
};
/* Definitions for Start_Get_Weapon_Head_sd_Task */
osThreadId_t Start_Get_Weapon_Head_sd_TaskHandle;
uint32_t Start_Get_Weapon_Head_sd_TaskBuffer[ 1024 ];
osStaticThreadDef_t Start_Get_Weapon_Head_sd_TaskControlBlock;
const osThreadAttr_t Start_Get_Weapon_Head_sd_Task_attributes = {
  .name = "Start_Get_Weapon_Head_sd_Task",
  .cb_mem = &Start_Get_Weapon_Head_sd_TaskControlBlock,
  .cb_size = sizeof(Start_Get_Weapon_Head_sd_TaskControlBlock),
  .stack_mem = &Start_Get_Weapon_Head_sd_TaskBuffer[0],
  .stack_size = sizeof(Start_Get_Weapon_Head_sd_TaskBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void INS_Task(void *argument);
extern void Control_Task(void *argument);
extern void Alive_Detect_Task(void *argument);
extern void Vofa_Transmit_Task(void *argument);
extern void Buzzer_Task(void *argument);
extern void PID_Calculate_Task(void *argument);
extern void Slope_Calculate_Task(void *argument);
extern void Vofa_Control_Task(void *argument);
extern void Arm_FSM_Control_Task(void *argument);
extern void Get_Weapon_Head_FSM_Task(void *argument);
extern void Get_Weapon_Head_sd_Task(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Start_INS_Task */
  Start_INS_TaskHandle = osThreadNew(INS_Task, NULL, &Start_INS_Task_attributes);

  /* creation of Start_Control_Task */
  Start_Control_TaskHandle = osThreadNew(Control_Task, NULL, &Start_Control_Task_attributes);

  /* creation of Start_Alive_Detect_Task */
  Start_Alive_Detect_TaskHandle = osThreadNew(Alive_Detect_Task, NULL, &Start_Alive_Detect_Task_attributes);

  /* creation of Start_Vofa_Transmit_Task */
  Start_Vofa_Transmit_TaskHandle = osThreadNew(Vofa_Transmit_Task, NULL, &Start_Vofa_Transmit_Task_attributes);

  /* creation of Start_Buzzer_Task */
  Start_Buzzer_TaskHandle = osThreadNew(Buzzer_Task, NULL, &Start_Buzzer_Task_attributes);

  /* creation of Start_PID_Calculate_Task */
  Start_PID_Calculate_TaskHandle = osThreadNew(PID_Calculate_Task, NULL, &Start_PID_Calculate_Task_attributes);

  /* creation of Start_Slope_Calculate_Task */
  Start_Slope_Calculate_TaskHandle = osThreadNew(Slope_Calculate_Task, NULL, &Start_Slope_Calculate_Task_attributes);

  /* creation of Start_Vofa_Control_Task */
  Start_Vofa_Control_TaskHandle = osThreadNew(Vofa_Control_Task, NULL, &Start_Vofa_Control_Task_attributes);

  /* creation of Start_Arm_FSM_Control_Task */
  Start_Arm_FSM_Control_TaskHandle = osThreadNew(Arm_FSM_Control_Task, NULL, &Start_Arm_FSM_Control_Task_attributes);

  /* creation of Start_Get_Weapon_Head_FSM_Task */
  Start_Get_Weapon_Head_FSM_TaskHandle = osThreadNew(Get_Weapon_Head_FSM_Task, NULL, &Start_Get_Weapon_Head_FSM_Task_attributes);

  /* creation of Start_Get_Weapon_Head_sd_Task */
  Start_Get_Weapon_Head_sd_TaskHandle = osThreadNew(Get_Weapon_Head_sd_Task, NULL, &Start_Get_Weapon_Head_sd_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_INS_Task */
/**
  * @brief  Function implementing the Start_INS_Task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_INS_Task */
__weak void INS_Task(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN INS_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END INS_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

