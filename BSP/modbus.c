//
// Created by Jack on 2026/7/23.
//

#include "modbus.h"

#include "crc16.h"
#include "stm32h7xx_hal_uart.h"

/**
 * @brief  通过 Modbus RTU 读取从机的一个保持寄存器。
 * @param  huart       UART 句柄。
 * @param  slave_addr  从机地址。
 * @param  reg_addr    寄存器地址。
 * @param  value       用于保存读取到的寄存器值。
 * @return 0：读取成功；
 *         -1：发送失败；
 *         -2：接收失败；
 *         -3：响应帧格式错误；
 *         -4：CRC 校验错误。
 */
static int Modbus_ReadOneRegister(UART_HandleTypeDef *huart, uint8_t slave_addr, uint16_t reg_addr, uint16_t *value)
{
    uint8_t tx[8];
    uint8_t rx[7];

    tx[0] = slave_addr;
    tx[1] = 0x03;
    tx[2] = reg_addr >> 8;
    tx[3] = reg_addr & 0xFF;
    tx[4] = 0x00;
    tx[5] = 0x01;

    uint16_t crc = crc_16(tx, 6);
    tx[6] = crc & 0xFF;
    tx[7] = crc >> 8;

    if (HAL_UART_Transmit(huart, tx, sizeof(tx), 100) != HAL_OK)
        return -1;

    if (HAL_UART_Receive(huart, rx, sizeof(rx), 200) != HAL_OK)
        return -2;

    if (rx[0] != slave_addr ||
        rx[1] != 0x03 ||
        rx[2] != 0x02)
    {
        return -3;
    }

    uint16_t received_crc =
        (uint16_t)rx[5] |
        ((uint16_t)rx[6] << 8);

    if (received_crc != crc_16(rx, 5))
        return -4;

    *value =
        ((uint16_t)rx[3] << 8) |
        rx[4];

    return 0;
}


extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart4;
/**
 * @brief  分别从三个传感器读取同一个保持寄存器。
 * @param  reg_addr  要读取的寄存器地址。
 * @param  values    用于保存三个传感器的寄存器值。
 * @return 错误位掩码：0 表示全部读取成功；
 *         bit0、bit1、bit2 分别表示对应传感器读取失败。
 */
static int Sensor_ReadThree(uint16_t reg_addr, uint16_t values[3])
{
    UART_HandleTypeDef *ports[3] =
    {
        &huart7,
        &huart3,
        &huart4
    };

    int result = 0;

    for (uint8_t i = 0; i < 3; i++)
    {
        if (Modbus_ReadOneRegister(
                ports[i],
                0x01,
                reg_addr,
                &values[i]) != 0)
        {
            values[i] = 0xFFFF;
            result |= 1U << i;
        }
    }

    return result;
}
