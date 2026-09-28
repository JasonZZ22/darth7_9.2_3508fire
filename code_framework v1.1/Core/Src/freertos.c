/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "INS_task.h"
#include "chassis_task.h"
#include "ps2_task.h"
#include "shoot_task.h"
#include "aim_task.h"
#include "load_task.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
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
osThreadId defaultTaskHandle;
osThreadId INS_TASKHandle;
osThreadId SHOOT_TASKHandle;
osThreadId AIM_TASKHandle;
osThreadId LOAD_TASKHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void INS_Task(void const * argument);
void SHOOT_Task(void const * argument);
void AIM_Task(void const * argument);
void LOAD_Task(void const * argument);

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
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of INS_TASK */
  osThreadDef(INS_TASK, INS_Task, osPriorityRealtime, 0, 512);
  INS_TASKHandle = osThreadCreate(osThread(INS_TASK), NULL);

  /* definition and creation of SHOOT_TASK */
  osThreadDef(SHOOT_TASK, SHOOT_Task, osPriorityAboveNormal, 0, 512);
  SHOOT_TASKHandle = osThreadCreate(osThread(SHOOT_TASK), NULL);

  /* Yaw M3508 runs in SHOOT_task; legacy CAN2 GM6020 task is not started. */

  /* definition and creation of LOAD_TASK */
  osThreadDef(LOAD_TASK, LOAD_Task, osPriorityAboveNormal, 0, 512);
  LOAD_TASKHandle = osThreadCreate(osThread(LOAD_TASK), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_INS_Task */
/**
* @brief Function implementing the ins_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_INS_Task */
void INS_Task(void const * argument)
{
  /* USER CODE BEGIN INS_Task */

  /* Infinite loop */
  for(;;)
  {
    INS_task();		
  }
  /* USER CODE END INS_Task */
}

/* USER CODE BEGIN Header_SHOOT_Task */
/**
* @brief Function implementing the SHOOT_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_SHOOT_Task */
void SHOOT_Task(void const * argument)
{
  /* USER CODE BEGIN SHOOT_Task */
  /* Infinite loop */
  for(;;)
  {
   SHOOT_task();
  }
  /* USER CODE END SHOOT_Task */
}

/* USER CODE BEGIN Header_AIM_Task */
/**
* @brief Function implementing the AIM_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_AIM_Task */
void AIM_Task(void const * argument)
{
  /* USER CODE BEGIN AIM_Task */
  /* Infinite loop */
  for(;;)
  {
    AIM_task();
  }
  /* USER CODE END AIM_Task */
}

/* USER CODE BEGIN Header_LOAD_Task */
/**
* @brief Function implementing the LOAD_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_LOAD_Task */
void LOAD_Task(void const * argument)
{
  /* USER CODE BEGIN LOAD_Task */
  /* Infinite loop */
  for(;;)
  {
    LOAD_task();
  }
  /* USER CODE END LOAD_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
