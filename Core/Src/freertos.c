/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "iwdg.h"
#include "tim.h"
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
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for canTask */
osThreadId_t canTaskHandle;
uint32_t canTaskBuffer[ 128 ];
osStaticThreadDef_t canTaskControlBlock;
const osThreadAttr_t canTask_attributes = {
  .name = "canTask",
  .cb_mem = &canTaskControlBlock,
  .cb_size = sizeof(canTaskControlBlock),
  .stack_mem = &canTaskBuffer[0],
  .stack_size = sizeof(canTaskBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for vofaTask */
osThreadId_t vofaTaskHandle;
uint32_t vofaTaskBuffer[ 256 ];
osStaticThreadDef_t vofaTaskControlBlock;
const osThreadAttr_t vofaTask_attributes = {
  .name = "vofaTask",
  .cb_mem = &vofaTaskControlBlock,
  .cb_size = sizeof(vofaTaskControlBlock),
  .stack_mem = &vofaTaskBuffer[0],
  .stack_size = sizeof(vofaTaskBuffer),
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Chassis_Control */
osThreadId_t Chassis_ControlHandle;
uint32_t Chassis_ControlBuffer[ 512 ];
osStaticThreadDef_t Chassis_ControlControlBlock;
const osThreadAttr_t Chassis_Control_attributes = {
  .name = "Chassis_Control",
  .cb_mem = &Chassis_ControlControlBlock,
  .cb_size = sizeof(Chassis_ControlControlBlock),
  .stack_mem = &Chassis_ControlBuffer[0],
  .stack_size = sizeof(Chassis_ControlBuffer),
  .priority = (osPriority_t) osPriorityHigh1,
};
/* Definitions for Safety_Monitor */
osThreadId_t Safety_MonitorHandle;
uint32_t Safety_MonitorBuffer[ 256 ];
osStaticThreadDef_t Safety_MonitorControlBlock;
const osThreadAttr_t Safety_Monitor_attributes = {
  .name = "Safety_Monitor",
  .cb_mem = &Safety_MonitorControlBlock,
  .cb_size = sizeof(Safety_MonitorControlBlock),
  .stack_mem = &Safety_MonitorBuffer[0],
  .stack_size = sizeof(Safety_MonitorBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal2,
};
/* Definitions for Comm_Service */
osThreadId_t Comm_ServiceHandle;
uint32_t Comm_ServiceBuffer[ 256 ];
osStaticThreadDef_t Comm_ServiceControlBlock;
const osThreadAttr_t Comm_Service_attributes = {
  .name = "Comm_Service",
  .cb_mem = &Comm_ServiceControlBlock,
  .cb_size = sizeof(Comm_ServiceControlBlock),
  .stack_mem = &Comm_ServiceBuffer[0],
  .stack_size = sizeof(Comm_ServiceBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal6,
};
/* Definitions for IMU */
osThreadId_t IMUHandle;
uint32_t IMUBuffer[ 256 ];
osStaticThreadDef_t IMUControlBlock;
const osThreadAttr_t IMU_attributes = {
  .name = "IMU",
  .cb_mem = &IMUControlBlock,
  .cb_size = sizeof(IMUControlBlock),
  .stack_mem = &IMUBuffer[0],
  .stack_size = sizeof(IMUBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal4,
};
/* Definitions for Gimbal_Control */
osThreadId_t Gimbal_ControlHandle;
uint32_t Gimbal_ControlBuffer[ 512 ];
osStaticThreadDef_t Gimbal_ControlControlBlock;
const osThreadAttr_t Gimbal_Control_attributes = {
  .name = "Gimbal_Control",
  .cb_mem = &Gimbal_ControlControlBlock,
  .cb_size = sizeof(Gimbal_ControlControlBlock),
  .stack_mem = &Gimbal_ControlBuffer[0],
  .stack_size = sizeof(Gimbal_ControlBuffer),
  .priority = (osPriority_t) osPriorityHigh2,
};
/* Definitions for Shooter_Control */
osThreadId_t Shooter_ControlHandle;
uint32_t Shooter_ControlBuffer[ 512 ];
osStaticThreadDef_t Shooter_ControlControlBlock;
const osThreadAttr_t Shooter_Control_attributes = {
  .name = "Shooter_Control",
  .cb_mem = &Shooter_ControlControlBlock,
  .cb_size = sizeof(Shooter_ControlControlBlock),
  .stack_mem = &Shooter_ControlBuffer[0],
  .stack_size = sizeof(Shooter_ControlBuffer),
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartCanTask(void *argument);
void StartVofaTask(void *argument);
void Chassis_Control_Task(void *argument);
void Safety_Monitor_Task(void *argument);
void Comm_Service_Task(void *argument);
void IMU_Task(void *argument);
void Gimbal_Control_Task(void *argument);
void Shooter_Control_Task(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 1 */
/* RTOS statistics are relative to scheduler startup. */
static uint32_t runtime_stats_start_tick;
__weak void configureTimerForRunTimeStats(void)
{
    runtime_stats_start_tick = __HAL_TIM_GET_COUNTER(&htim2);
}

__weak unsigned long getRunTimeCounterValue(void)
{
    /* FreeRTOS 在任务切换等场景读取这个值。 */
    return (uint32_t)(__HAL_TIM_GET_COUNTER(&htim2) - runtime_stats_start_tick);
}
/* USER CODE END 1 */

/* USER CODE BEGIN 4 */
volatile xTaskHandle rtos_stack_overflow_task = NULL;
volatile const char *rtos_stack_overflow_task_name = NULL;

void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
   rtos_stack_overflow_task = xTask;
   rtos_stack_overflow_task_name = (const char *)pcTaskName;
   taskDISABLE_INTERRUPTS();
   for (;;)
   {
   }
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
volatile uint32_t rtos_malloc_failed_count = 0U;

void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails.
   pvPortMalloc() is called internally by the kernel whenever a task, queue,
   timer or semaphore is created. It is also called by various parts of the
   demo application. If heap_1.c or heap_2.c are used, then the size of the
   heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
   FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
   to query the size of free heap space that remains (although it does not
   provide information on how the remaining heap might be fragmented). */
   rtos_malloc_failed_count = rtos_malloc_failed_count + 1U;
   taskDISABLE_INTERRUPTS();
   for (;;)
   {
   }
}
/* USER CODE END 5 */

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
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of canTask */
  canTaskHandle = osThreadNew(StartCanTask, NULL, &canTask_attributes);

  /* creation of vofaTask */
  vofaTaskHandle = osThreadNew(StartVofaTask, NULL, &vofaTask_attributes);

  /* creation of Chassis_Control */
  Chassis_ControlHandle = osThreadNew(Chassis_Control_Task, NULL, &Chassis_Control_attributes);

  /* creation of Safety_Monitor */
  Safety_MonitorHandle = osThreadNew(Safety_Monitor_Task, NULL, &Safety_Monitor_attributes);

  /* creation of Comm_Service */
  Comm_ServiceHandle = osThreadNew(Comm_Service_Task, NULL, &Comm_Service_attributes);

  /* creation of IMU */
  IMUHandle = osThreadNew(IMU_Task, NULL, &IMU_attributes);

  /* creation of Gimbal_Control */
  Gimbal_ControlHandle = osThreadNew(Gimbal_Control_Task, NULL, &Gimbal_Control_attributes);

  /* creation of Shooter_Control */
  Shooter_ControlHandle = osThreadNew(Shooter_Control_Task, NULL, &Shooter_Control_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  uint32_t previousWakeTime = osKernelGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    previousWakeTime += pdMS_TO_TICKS(500);
    osDelayUntil(previousWakeTime);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartCanTask */
/**
* @brief Function implementing the canTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCanTask */
__weak void StartCanTask(void *argument)
{
  /* USER CODE BEGIN StartCanTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartCanTask */
}

/* USER CODE BEGIN Header_StartVofaTask */
/**
* @brief Function implementing the vofaTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartVofaTask */
__weak void StartVofaTask(void *argument)
{
  /* USER CODE BEGIN StartVofaTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartVofaTask */
}

/* USER CODE BEGIN Header_Chassis_Control_Task */
/**
* @brief Function implementing the Chassis_Control thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Chassis_Control_Task */
__weak void Chassis_Control_Task(void *argument)
{
  /* USER CODE BEGIN Chassis_Control_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Chassis_Control_Task */
}

/* USER CODE BEGIN Header_Safety_Monitor_Task */
/**
* @brief Function implementing the Safety_Monitor thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Safety_Monitor_Task */
__weak void Safety_Monitor_Task(void *argument)
{
  /* USER CODE BEGIN Safety_Monitor_Task */
  /* 默认弱实现：供未覆写安全监控任务的调参固件定时喂狗，避免 IWDG 误复位。 */
  uint32_t wake_tick = osKernelGetTickCount();
  for(;;)
  {
    HAL_IWDG_Refresh(&hiwdg);
    wake_tick += pdMS_TO_TICKS(50);
    if (osDelayUntil(wake_tick) != osOK)
    {
      osDelay(pdMS_TO_TICKS(50));
      wake_tick = osKernelGetTickCount();
    }
  }
  /* USER CODE END Safety_Monitor_Task */
}

/* USER CODE BEGIN Header_Comm_Service_Task */
/**
* @brief Function implementing the Comm_Service thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Comm_Service_Task */
__weak void Comm_Service_Task(void *argument)
{
  /* USER CODE BEGIN Comm_Service_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Comm_Service_Task */
}

/* USER CODE BEGIN Header_IMU_Task */
/**
* @brief Function implementing the IMU thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_IMU_Task */
__weak void IMU_Task(void *argument)
{
  /* USER CODE BEGIN IMU_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END IMU_Task */
}

/* USER CODE BEGIN Header_Gimbal_Control_Task */
/**
* @brief Function implementing the Gimbal_Control thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Gimbal_Control_Task */
__weak void Gimbal_Control_Task(void *argument)
{
  /* USER CODE BEGIN Gimbal_Control_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1000);
  }
  /* USER CODE END Gimbal_Control_Task */
}

/* USER CODE BEGIN Header_Shooter_Control_Task */
/**
* @brief Function implementing the Shooter_Control thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Shooter_Control_Task */
__weak void Shooter_Control_Task(void *argument)
{
  /* USER CODE BEGIN Shooter_Control_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1000);
  }
  /* USER CODE END Shooter_Control_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

