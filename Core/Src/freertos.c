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
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <string.h>
#include "../../BSP/cmd.h"
#include "usart.h"
#include "../../BSP/air_cylinder.h"
#include "../../BSP/ads8688.h"
#include "../../BSP/filter.h"
#include "../../BSP/flow.h"
#include "dwt.h"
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
/* Definitions for AirCylinder */
osThreadId_t AirCylinderHandle;
const osThreadAttr_t AirCylinder_attributes = {
  .name = "AirCylinder",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Board_LED */
osThreadId_t Board_LEDHandle;
const osThreadAttr_t Board_LED_attributes = {
  .name = "Board_LED",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Flow_controller */
osThreadId_t Flow_controllerHandle;
const osThreadAttr_t Flow_controller_attributes = {
  .name = "Flow_controller",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void AirCylinderTask(void *argument);
void Board_LED_Start(void *argument);
void Flow_controller_Start(void *argument);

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
  /* creation of AirCylinder */
  AirCylinderHandle = osThreadNew(AirCylinderTask, NULL, &AirCylinder_attributes);

  /* creation of Board_LED */
  Board_LEDHandle = osThreadNew(Board_LED_Start, NULL, &Board_LED_attributes);

  /* creation of Flow_controller */
  Flow_controllerHandle = osThreadNew(Flow_controller_Start, NULL, &Flow_controller_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_AirCylinderTask */
/**
  * @brief  Function implementing the AirCylinder thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_AirCylinderTask */
void AirCylinderTask(void *argument)
{
  /* USER CODE BEGIN AirCylinderTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END AirCylinderTask */
}

/* USER CODE BEGIN Header_Board_LED_Start */
/**
* @brief Function implementing the Board_LED thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Board_LED_Start */
void Board_LED_Start(void *argument)
{
  /* USER CODE BEGIN Board_LED_Start */

  /* Infinite loop */
  for(;;)
  {
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_0);
    osDelay(500);
  }
  /* USER CODE END Board_LED_Start */
}

/* USER CODE BEGIN Header_Flow_controller_Start */
/**
* @brief Function implementing the Flow_controller thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Flow_controller_Start */
void Flow_controller_Start(void *argument)
{
  /* USER CODE BEGIN Flow_controller_Start */
  /* Infinite loop */
  uint16_t len = 0;
  uint8_t print_div = 0;


  DWT_Init();
  ADS8688_Init();
  App_Moter_Init();


  for(;;)
  {
    if (g_usart_rx_sta & 0x8000)
    {
      len = g_usart_rx_sta & 0x3fff;
      ProcessUartCommand(g_usart_rx_buf, len);
      g_usart_rx_sta = 0;
    }

    Flow_ControlUpdateAll();

    if (++print_div >= 10U)
    {
      print_div = 0;

      int f1_sp_x10 = (int)(Flow_GetTarget(FLOW_CH_1) * 10.0f + 0.5f);
      int f1_fb_x10 = (int)(Flow_GetFeedback(FLOW_CH_1) * 10.0f + 0.5f);
      int f2_sp_x10 = (int)(Flow_GetTarget(FLOW_CH_2) * 10.0f + 0.5f);
      int f2_fb_x10 = (int)(Flow_GetFeedback(FLOW_CH_2) * 10.0f + 0.5f);
      char msg[220];
      snprintf(msg, sizeof(msg),
           "f1 sp=%d.%d/%d fb=%d.%d raw=0x%04X filt=0x%04X %dmV %dmA, f2 sp=%d.%d/%d fb=%d.%d raw=0x%04X filt=0x%04X %dmV %dmA out=%dmV hz=%d\r\n",
           f1_sp_x10 / 10,
           f1_sp_x10 % 10,
           (int)Flow_GetMaxFlow(FLOW_CH_1),
           f1_fb_x10 / 10,
           f1_fb_x10 % 10,
           Flow_GetRawAdc(FLOW_CH_1),
           Flow_GetFiltAdc(FLOW_CH_1),
           (int)Flow_GetFeedbackMv(FLOW_CH_1),
           (int)Flow_GetFeedbackMa(FLOW_CH_1),
           f2_sp_x10 / 10,
           f2_sp_x10 % 10,
           (int)Flow_GetMaxFlow(FLOW_CH_2),
           f2_fb_x10 / 10,
           f2_fb_x10 % 10,
           Flow_GetRawAdc(FLOW_CH_2),
           Flow_GetFiltAdc(FLOW_CH_2),
           (int)Flow_GetFeedbackMv(FLOW_CH_2),
           (int)Flow_GetFeedbackMa(FLOW_CH_2),
           (int)Flow_GetOutputMv(FLOW_CH_2),
           (int)Flow_GetOutputHz(FLOW_CH_2));
      UartSendString(msg);
    }

    osDelay(FLOW_CONTROL_PERIOD_MS);
  }
  /* USER CODE END Flow_controller_Start */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */


/* USER CODE END Application */

