//
// Created by Jack on 2026/6/17.
//

#ifndef AFU1_CAIL_BOARD_CMD_H
#define AFU1_CAIL_BOARD_CMD_H
#include <stdint.h>

typedef enum
{
    CMD_UNKNOWN = 0,
    CMD_SET_CYL,
    CMD_SET_FLOW,
} CmdType_t;

typedef struct
{
    CmdType_t type;
    uint8_t channel;
    uint16_t value;
} Command_t;

void UartSendString(const char *str);
uint8_t IsCommandSpace(uint8_t ch);
uint8_t ParseCommand(const char *str, Command_t *cmd);
void ProcessUartCommand(uint8_t *rx_buf, uint16_t len);

#endif //AFU1_CAIL_BOARD_CMD_H
