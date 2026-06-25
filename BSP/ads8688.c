//
// Created by Jack on 2026/6/16.
//

#include "ads8688.h"
#include <stdint.h>
#include "spi.h"


/**
 * @brief  向 ADS8688 发送命令字
 * @param  comm 要发送的16位命令
 * @retval HAL_StatusTypeDef
 *         - HAL_OK       : 发送成功
 *         - HAL_ERROR    : 发送失败
 *         - HAL_BUSY     : SPI忙
 *         - HAL_TIMEOUT  : 通信超时
 * @note   该函数仅发送命令，不读取返回数据。
 */
HAL_StatusTypeDef ads8688_write_command(const uint16_t comm)
{
    uint8_t send_buf[2];

    send_buf[0] = (uint8_t)(comm >> 8);
    send_buf[1] = (uint8_t)(comm & 0x00FF);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_StatusTypeDef send_status = HAL_SPI_Transmit(&hspi4, send_buf, 2, 100);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET);
    return send_status;
}

/**
 * @brief  向 ADS8688 寄存器写入配置数据
 * @param  addr 寄存器地址
 * @param  data 写入的数据
 * @retval HAL_StatusTypeDef
 *         - HAL_OK       : 写入成功
 *         - HAL_ERROR    : 写入失败
 *         - HAL_BUSY     : SPI忙
 *         - HAL_TIMEOUT  : 通信超时
 * @note   用于配置输入量程、功耗模式、自动扫描等寄存器。
 */
HAL_StatusTypeDef ads8688_write_program(uint8_t addr,uint8_t data)
{
    uint8_t send_buf[2] = {0,0};

    send_buf[0] = addr << 1 | 0x01;
    send_buf[1] = data;

    const HAL_StatusTypeDef send_status = HAL_SPI_Transmit(&hspi4, send_buf, 2, 100);
    return send_status;
}

/**
 * @brief  读取指定通道的转换结果
 * @param  ch    手动通道选择命令
 *               例如：MAN_CH_0 ~ MAN_CH_7
 * @param  data  用于存放ADC转换结果的指针
 * @retval HAL_StatusTypeDef
 *         - HAL_OK       : 读取成功
 *         - HAL_ERROR    : 读取失败
 *         - HAL_BUSY     : SPI忙
 *         - HAL_TIMEOUT  : 通信超时
 * @note
 *         1. 先发送通道选择命令；
 *         2. 等待转换完成；
 *         3. 发送NOP并读取16位转换结果。
 *         4. 返回数据格式为ADS8688原始ADC码值。
 */
HAL_StatusTypeDef ads8688_get_man_ch_data(uint16_t ch, uint16_t *data)
{
    uint8_t recv_buf[2]={0,0};
    uint8_t send_buf[2]={0,0};

    ads8688_write_command(ch);
    HAL_Delay(1);

    const HAL_StatusTypeDef err = HAL_SPI_TransmitReceive(&hspi4, send_buf, recv_buf, 2, 100);

    if(err == HAL_OK)
    {
        *data = ((uint16_t)recv_buf[0] << 8) | recv_buf[1];
    }

    return err;
}

/**
 * @brief  ADS8688初始化
 * @retval None
 * @note
 *         初始化过程如下：
 *         1. 硬件复位ADS8688；
 *         2. 配置非菊花链模式；
 *         3. 软件复位；
 *         4. 配置CH0输入量程；
 *         5. 使能所有通道；
 *         6. 选择手动采样模式CH0。
 *
 *         调用本函数前需确保：
 *         - SPI4已完成初始化；
 *         - CS、RST、DAISY引脚已配置完成；
 *         - HAL库已启动。
 */
void ADS8688_Init(void)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

    HAL_Delay(1);

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET);

    ads8688_write_command(RST);

    HAL_Delay(1);

    ads8688_write_program(CH0_INPUT_RANGE, VREF_B_25);

    ads8688_write_program(CH_PWR_DN, 0x00);

    ads8688_write_command(MAN_CH_0);
}


