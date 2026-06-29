/**
 * @file ads8688.h
 * @brief ADS8688 SPI 驱动接口。
 *
 * 硬件连接：
 * - SPI4_SCK  : PE2
 * - SPI4_MISO : PE5
 * - SPI4_MOSI : PE6
 * - CS        : PE4
 * - DAISY     : PE3
 * - RESET     : PC13
 */

#ifndef AFU1_CAIL_BOARD_ADS8688_H
#define AFU1_CAIL_BOARD_ADS8688_H

#include <stdint.h>

#include "stm32h7xx_hal.h"

/* ADS8688 命令字。 */
#define NO_OP                   0x0000U
#define STDBY                   0x8200U
#define PWR_DN                  0x8300U
#define RST                     0x8500U
#define AUTO_RST                0xA000U
#define MAN_CH_0                0xC000U
#define MAN_CH_1                0xC400U
#define MAN_CH_2                0xC800U
#define MAN_CH_3                0xCC00U
#define MAN_CH_4                0xD000U
#define MAN_CH_5                0xD400U
#define MAN_CH_6                0xD800U
#define MAN_CH_7                0xDC00U
#define MAN_AUX                 0xE000U

/* ADS8688 程序寄存器地址。 */
#define AUTO_SEQ_EN             0x01U
#define CH_PWR_DN               0x02U
#define FEATURE_SELECT          0x03U
#define CH0_INPUT_RANGE         0x05U
#define CH1_INPUT_RANGE         0x06U
#define CH2_INPUT_RANGE         0x07U
#define CH3_INPUT_RANGE         0x08U
#define CH4_INPUT_RANGE         0x09U
#define CH5_INPUT_RANGE         0x0AU
#define CH6_INPUT_RANGE         0x0BU
#define CH7_INPUT_RANGE         0x0CU
#define CH0_HYSTERESIS          0x15U
#define CH0_HIGH_THRESHOLD_MSB  0x16U
#define CH0_HIGH_THRESHOLD_LSB  0x17U
#define CH0_LOW_THRESHOLD_MSB   0x18U
#define CH0_LOW_THRESHOLD_LSB   0x19U
#define CH7_HYSTERESIS          0x38U
#define CH7_HIGH_THRESHOLD_MSB  0x39U
#define CH7_HIGH_THRESHOLD_LSB  0x3AU
#define CH7_LOW_THRESHOLD_MSB   0x3BU
#define CH7_LOW_THRESHOLD_LSB   0x3CU
#define COMMAND_READ_BACK       0x3FU

/* 通道输入量程配置值。VREF = 4.096 V。 */
#define VREF_B_25               0x00U  /* 双极性 +-2.5 * VREF，约 +-10.24 V。 */
#define VREF_B_125              0x01U  /* 双极性 +-1.25 * VREF，约 +-5.12 V。 */
#define VREF_B_0625             0x02U  /* 双极性 +-0.625 * VREF，约 +-2.56 V。 */
#define VREF_U_25               0x05U  /* 单极性 0 ~ 2.5 * VREF，约 0 ~ 10.24 V。 */
#define VREF_U_125              0x06U  /* 单极性 0 ~ 1.25 * VREF，约 0 ~ 5.12 V。 */

/* ADS8688 控制引脚。 */
#define RST_L                   HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET)
#define RST_H                   HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET)
#define DAISY_L                 HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET)
#define DAISY_H                 HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET)
#define CS_L                    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET)
#define CS_H                    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET)

void GPIO_ADS8688_Configuration(void);
void ADS8688_Init(void);
void ADS8688_Write_Command(uint16_t com);
void ADS8688_Write_Program(uint8_t addr, uint8_t data);
uint8_t ADS8688_Read_Program(uint8_t addr);
void Get_AUTO_RST_Mode_ADC_Data(uint8_t ch_num, uint16_t *data);
void Get_MAN_CH_Data(uint16_t ch, uint16_t *data);

#endif /* AFU1_CAIL_BOARD_ADS8688_H */
