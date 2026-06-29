#include "ads8688.h"

#include "spi.h"

/**
 * @brief 配置 ADS8688 控制引脚。
 *
 * PE4 用作软件片选 CS，PE3 用作 DAISY，PC13 用作 RESET。
 * SPI 时钟、MISO、MOSI 引脚由 MX_SPI4_Init() 配置。
 */
void GPIO_ADS8688_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitStructure.Pin = GPIO_PIN_3 | GPIO_PIN_4;
    GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStructure.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStructure);

    GPIO_InitStructure.Pin = GPIO_PIN_13;
    GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStructure.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStructure);

    CS_H;
    DAISY_L;
    RST_H;
}

/**
 * @brief 复位并初始化 ADS8688。
 *
 * 当前驱动默认使用手动通道读取模式。CH0 配置为单极性
 * 0 ~ 2.5 * VREF 量程，可用于采集 499 欧姆采样电阻上的
 * 4~20 mA 信号，对应电压约为 1.996 V ~ 9.980 V。
 */
void ADS8688_Init(void)
{
    GPIO_ADS8688_Configuration();

    RST_L;
    HAL_Delay(1);
    RST_H;
    HAL_Delay(1);

    ADS8688_Write_Command(RST);
    HAL_Delay(1);

    ADS8688_Write_Program(CH0_INPUT_RANGE, VREF_U_25);
    // ADS8688_Write_Program(CH1_INPUT_RANGE, VREF_B_25);
    // ADS8688_Write_Program(CH2_INPUT_RANGE, VREF_B_25);
    // ADS8688_Write_Program(CH3_INPUT_RANGE, VREF_B_25);
    // ADS8688_Write_Program(CH4_INPUT_RANGE, VREF_B_25);
    // ADS8688_Write_Program(CH5_INPUT_RANGE, VREF_B_25);
    // ADS8688_Write_Program(CH6_INPUT_RANGE, VREF_B_25);
    // ADS8688_Write_Program(CH7_INPUT_RANGE, VREF_B_25);
    ADS8688_Write_Program(CH_PWR_DN, 0x00);
    ADS8688_Write_Program(AUTO_SEQ_EN, 0x00);

    ADS8688_Write_Command(MAN_CH_0);

    /* 丢弃首次转换结果，确保后续读数为有效值 */
    {
        uint16_t dummy = 0;
        HAL_Delay(1);
        Get_MAN_CH_Data(MAN_CH_0, &dummy);
    }
}

/**
 * @brief 向 ADS8688 发送 16 位命令字。
 * @param com 命令字，例如 RST、MAN_CH_0 或 AUTO_RST。
 */
void ADS8688_Write_Command(uint16_t com)
{
    uint8_t rx_data[4] = {0};
    uint8_t wr_data[4];

    wr_data[0] = (uint8_t)(com >> 8);
    wr_data[1] = (uint8_t)(com & 0x00FF);
    wr_data[2] = 0x00;
    wr_data[3] = 0x00;

    CS_L;
    (void)HAL_SPI_TransmitReceive(&hspi4, wr_data, rx_data, 4, 0xFFFF);
    CS_H;
}

/**
 * @brief 写入一个 ADS8688 程序寄存器。
 * @param addr 程序寄存器地址。
 * @param data 要写入的寄存器值。
 *
 * 程序寄存器访问需要 24 个 SCLK，因此本函数在 CS 拉低期间发送 3 字节。
 */
void ADS8688_Write_Program(uint8_t addr, uint8_t data)
{
    uint8_t wr_data[3];

    wr_data[0] = (uint8_t)((addr << 1) | 0x01);
    wr_data[1] = data;
    wr_data[2] = 0x00;

    CS_L;
    (void)HAL_SPI_Transmit(&hspi4, wr_data, 3, 0xFFFF);
    CS_H;
}

/**
 * @brief 读取一个 ADS8688 程序寄存器。
 * @param addr 程序寄存器地址。
 * @return ADS8688 返回的寄存器值。
 *
 * 程序寄存器访问需要 24 个 SCLK，回读数据位于 SPI 帧的第 3 个字节。
 */
uint8_t ADS8688_Read_Program(uint8_t addr)
{
    uint8_t rx_data[3] = {0};
    uint8_t wr_data[3] = {0};

    wr_data[0] = (uint8_t)(addr << 1);

    CS_L;
    (void)HAL_SPI_TransmitReceive(&hspi4, wr_data, rx_data, 3, 0xFFFF);
    CS_H;

    return rx_data[2];
}

/**
 * @brief 在 AUTO_RST 自动扫描模式下读取转换结果。
 * @param ch_num 需要读取的自动扫描通道数量。
 * @param data 数据存放缓冲区，长度至少为 ch_num。
 *
 * 每个转换数据帧需要 32 个 SCLK，16 位 ADC 结果位于每帧最后 2 个字节。
 */
void Get_AUTO_RST_Mode_ADC_Data(uint8_t ch_num, uint16_t *data)
{
    uint8_t rx_data[4];
    uint8_t wr_data[4] = {0x00, 0x00, 0x00, 0x00};

    for (uint8_t i = 0; i < ch_num; i++)
    {
        CS_L;
        (void)HAL_SPI_TransmitReceive(&hspi4, wr_data, rx_data, 4, 0xFFFF);
        CS_H;

        data[i] = (uint16_t)rx_data[2] << 8 | rx_data[3];
    }
}

/**
 * @brief 读取一个手动通道的转换结果。
 * @param ch 手动通道选择命令，例如 MAN_CH_0 ~ MAN_CH_7。
 * @param data 用于返回 16 位 ADC 原始码值的指针。
 *
 * 本函数在同一个 CS 低电平帧内发送 4 字节：前 16 个 SCLK 发送通道命令，
 * 后 16 个 SCLK 读取该通道转换结果。
 */
void Get_MAN_CH_Data(uint16_t ch, uint16_t *data)
{
    uint8_t Rxdata[4];
    uint8_t wr_data[4] = {0x00, 0x00, 0x00, 0x00};

    ADS8688_Write_Command(ch);
    CS_L;
    HAL_SPI_TransmitReceive(&hspi4, (uint8_t *)wr_data, (uint8_t *)Rxdata, 4, 0xFFFF);
    CS_H;
    *data = ((uint16_t)Rxdata[2] << 8) | Rxdata[3];
}
