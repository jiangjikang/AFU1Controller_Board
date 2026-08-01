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
#include "../../BSP/modbusSlave.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "usart.h"
#include "../../BSP/ads8688.h"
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
/* Definitions for Host_Protocol */
osThreadId_t Host_ProtocolHandle;
const osThreadAttr_t Host_Protocol_attributes = {
  .name = "Host_Protocol",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void AirCylinderTask(void *argument);
void Board_LED_Start(void *argument);
void Flow_controller_Start(void *argument);
void Host_Protocol_Start(void *argument);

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

  /* creation of Host_Protocol */
  Host_ProtocolHandle = osThreadNew(Host_Protocol_Start, NULL, &Host_Protocol_attributes);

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
  DWT_Init();
  ADS8688_Init();
  App_Moter_Init();


  for(;;)
  {
    Flow_ControlUpdateAll();

    osDelay(FLOW_CONTROL_PERIOD_MS);
  }
  /* USER CODE END Flow_controller_Start */
}

/* USER CODE BEGIN Header_Host_Protocol_Start */
/**
* @brief Function implementing the Host_Protocol thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Host_Protocol_Start */
void Host_Protocol_Start(void *argument)
{
  /* USER CODE BEGIN Host_Protocol_Start */
  uint8_t response[MODBUS_RTU_WRITE_SINGLE_REGISTER_LENGTH];

  for (;;)
  {
    uint32_t flags = osThreadFlagsWait(MODBUS_RTU_FRAME_READY_FLAG,
                                       osFlagsWaitAny,
                                       osWaitForever);
    if ((flags & osFlagsError) == 0U)
    {
      uint16_t request_length = g_usart_rx_sta & 0x3FFFU;
      uint16_t response_length = ModbusSlave_ProcessRtuFrame(g_usart_rx_buf,
                                                              request_length,
                                                              response,
                                                              sizeof(response));

      if (response_length > 0U)
      {
        (void)HAL_UART_Transmit(&huart1, response, response_length, 10U);
      }

      g_usart_rx_sta = 0U;
    }
  }
  /* USER CODE END Host_Protocol_Start */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */


/* USER CODE END Application */

