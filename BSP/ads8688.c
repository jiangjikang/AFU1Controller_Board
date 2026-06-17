//
// Created by Jack on 2026/6/16.
//

#include "ads8688.h"
#include <stdint.h>

#include "spi.h"


/**
 * @brief 向ADS8688发送16位命令
 * @param comm 要发送的命令字
 * @retval HAL状态
 */
HAL_StatusTypeDef ads8688_write_command(uint16_t comm)
{
    uint8_t send_buf[2];

    send_buf[0] = (uint8_t)(comm >> 8);
    send_buf[1] = (uint8_t)(comm & 0x00FF);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_StatusTypeDef send_status = HAL_SPI_Transmit(&hspi4, send_buf, 2, 100);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET);
    return send_status;
}



