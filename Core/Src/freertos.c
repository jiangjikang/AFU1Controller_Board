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

#include "dac.h"
#include "usart.h"
#include "../../BSP/air_cylinder.h"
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
/* Definitions for UartShow */
osThreadId_t UartShowHandle;
const osThreadAttr_t UartShow_attributes = {
  .name = "UartShow",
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
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void ProcessUartCommand(uint8_t *cmd, uint16_t len);
static uint8_t ParseSetCylinderCommand(const uint8_t *cmd, Cylinder_t *cyl);
static uint8_t IsCommandSpace(uint8_t ch);
static void UartSendString(const char *str);

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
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
  /* creation of UartShow */
  UartShowHandle = osThreadNew(StartDefaultTask, NULL, &UartShow_attributes);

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

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  uint16_t len = 0;
  /* Infinite loop */
  for(;;)
  {
    if (g_usart_rx_sta & 0x8000)
    {
      len = g_usart_rx_sta & 0x3fff;
      ProcessUartCommand(g_usart_rx_buf, len);
      g_usart_rx_sta = 0;
      osDelay(1);
      continue;
    }

    if (g_usart_rx_sta & 0x8000)        /* 接收完了一次数据 */
    {
      len = g_usart_rx_sta & 0x3fff;  /* 得到此次接收到的数据长度 */
      HAL_UART_Transmit(&huart1, (uint8_t *)"set value:", 10, 1000);   /* 发送接收到的数据 */
      HAL_UART_Transmit(&huart1, (uint8_t *)g_usart_rx_buf, len, 1000);   /* 发送接收到的数据 */
      while(__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) != SET);           /* 等待发送完成 */
      g_usart_rx_sta = 0;
    }
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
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
  for(;;)
  {
    osDelay(1000);
  }
  /* USER CODE END Flow_controller_Start */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void ProcessUartCommand(uint8_t *cmd, uint16_t len)
{
  Cylinder_t cyl = CYL_NONE;

  if (len >= 200)
  {
    len = 199;
  }
  cmd[len] = '\0';

  if (ParseSetCylinderCommand(cmd, &cyl) != 0)
  {
    char ok_msg[] = "OK: cyl 1\r\n";

    if (cyl == CYL_NONE)
    {
      Cylinder_CloseAll();
    }
    else
    {
      Cylinder_Open(cyl);
    }
    ok_msg[8] = (char)('0' + (uint8_t)cyl);
    UartSendString(ok_msg);
  }
  else
  {
    UartSendString("ERR: use set cyl 0-7\r\n");
  }
}

static uint8_t ParseSetCylinderCommand(const uint8_t *cmd, Cylinder_t *cyl)
{
  const uint8_t set_kw[] = "set";
  const uint8_t cyl_kw[] = "cyl";
  uint8_t i = 0;

  while (IsCommandSpace(*cmd))
  {
    cmd++;
  }

  for (i = 0; i < sizeof(set_kw) - 1; i++)
  {
    if (cmd[i] != set_kw[i])
    {
      return 0;
    }
  }
  cmd += sizeof(set_kw) - 1;

  if (!IsCommandSpace(*cmd))
  {
    return 0;
  }
  while (IsCommandSpace(*cmd))
  {
    cmd++;
  }

  for (i = 0; i < sizeof(cyl_kw) - 1; i++)
  {
    if (cmd[i] != cyl_kw[i])
    {
      return 0;
    }
  }
  cmd += sizeof(cyl_kw) - 1;

  if (!IsCommandSpace(*cmd))
  {
    return 0;
  }
  while (IsCommandSpace(*cmd))
  {
    cmd++;
  }

  if ((*cmd < '0') || (*cmd > '7'))
  {
    return 0;
  }

  *cyl = (Cylinder_t)(*cmd - '0');
  cmd++;

  while (IsCommandSpace(*cmd))
  {
    cmd++;
  }

  return (*cmd == '\0') ? 1 : 0;
}

static uint8_t IsCommandSpace(uint8_t ch)
{
  return (ch == ' ') || (ch == '\t');
}



static void UartSendString(const char *str)
{
  HAL_UART_Transmit(&huart1, (const uint8_t *)str, (uint16_t)strlen(str), 1000);
}

/* USER CODE END Application */

