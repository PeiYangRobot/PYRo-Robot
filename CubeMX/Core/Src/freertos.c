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
osThreadId demo_taskHandle;
osThreadId mission_planer_Handle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void start_demo_task(void const * argument);
void start_mission_planer_task(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* Hook prototypes */
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);

/* USER CODE BEGIN 1 */
/* Functions needed when configGENERATE_RUN_TIME_STATS is on */
#if configGENERATE_RUN_TIME_STATS
#define DWT_RUN_TIME_STATS_HZ 10000U

static BaseType_t runTimeStatsStarted;
static uint32_t lastDwtCycle;
static uint32_t dwtCyclesPerStatsTick;
static uint64_t elapsedDwtCycles;

__weak void configureTimerForRunTimeStats(void)
{
    dwtCyclesPerStatsTick = SystemCoreClock / DWT_RUN_TIME_STATS_HZ;
}

void startDwtRunTimeStats(void)
{
    const uint32_t interruptMask = __get_PRIMASK();
    __disable_irq();
    lastDwtCycle = DWT->CYCCNT;
    runTimeStatsStarted = pdTRUE;
    __set_PRIMASK(interruptMask);
}

static uint64_t readDwtRunTimeCycles(void)
{
    const uint32_t interruptMask = __get_PRIMASK();
    __disable_irq();
    if (runTimeStatsStarted == pdTRUE)
    {
        const uint32_t currentCycle = DWT->CYCCNT;
        /* Unsigned subtraction accounts for a 32-bit wrap between samples. */
        elapsedDwtCycles += (uint32_t)(currentCycle - lastDwtCycle);
        lastDwtCycle = currentCycle;
    }
    const uint64_t cycles = elapsedDwtCycles;
    __set_PRIMASK(interruptMask);
    return cycles;
}

void sampleDwtRunTimeStats(void)
{
    (void)readDwtRunTimeCycles();
}

__weak unsigned long getRunTimeCounterValue(void)
{
    return (uint32_t)(readDwtRunTimeCycles() / dwtCyclesPerStatsTick);
}
#endif
/* USER CODE END 1 */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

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

  /* definition and creation of demo_task */
  osThreadDef(demo_task, start_demo_task, osPriorityIdle, 0, 128);
  demo_taskHandle = osThreadCreate(osThread(demo_task), NULL);

  /* definition and creation of mission_planer_ */
  osThreadDef(mission_planer_, start_mission_planer_task, osPriorityRealtime, 0, 128);
  mission_planer_Handle = osThreadCreate(osThread(mission_planer_), NULL);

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
__weak void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_start_demo_task */
/**
* @brief Function implementing the demo_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_start_demo_task */
__weak void start_demo_task(void const * argument)
{
  /* USER CODE BEGIN start_demo_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END start_demo_task */
}

/* USER CODE BEGIN Header_start_mission_planer_task */
/**
* @brief Function implementing the mission_planer_ thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_start_mission_planer_task */
__weak void start_mission_planer_task(void const * argument)
{
  /* USER CODE BEGIN start_mission_planer_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END start_mission_planer_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
