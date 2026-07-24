//
// Created by Jack on 2026/7/23.
//

#ifndef AFU1_CAIL_BOARD_HOST_PROTOCOL_H
#define AFU1_CAIL_BOARD_HOST_PROTOCOL_H
#include <stdint.h>
#include "crc16.h"

typedef struct
{
    uint8_t function;
    uint16_t command;
    const uint8_t *params;
    uint8_t param_length;
} host_request_t;




int host_parse_request(const uint8_t *rx, uint16_t length, host_request_t *request);
uint16_t host_build_read_response(uint16_t command, const uint16_t *values, uint16_t value_count, uint8_t *tx, uint16_t capacity);

#endif //AFU1_CAIL_BOARD_HOST_PROTOCOL_H