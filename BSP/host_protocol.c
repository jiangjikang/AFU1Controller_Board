//
// Created by Jack on 2026/7/23.
//

#include "host_protocol.h"

/**
 * @brief  解析主机请求帧并校验帧格式和 CRC。
 * @param  rx       接收数据缓冲区。
 * @param  length   接收数据长度。
 * @param  request  解析后的请求信息。
 * @return 0：解析成功；
 *         -1：数据长度错误；
 *         -2：设备地址错误；
 *         -3：帧长度字段错误；
 *         -4：CRC 校验错误。
 */
int host_parse_request(const uint8_t *rx, uint16_t length, host_request_t *request)
{
    if (length < 7)
        return -1;

    if (rx[0] != 0x01)
        return -2;

    if (rx[2] + 5 != length)
        return -3;

    uint16_t received_crc = (uint16_t)rx[length - 1] << 8 | rx[length - 2];

    if (received_crc != crc_16(rx, length - 2))
        return -4;

    request->function = rx[1];
    request->command = (uint16_t)rx[3] << 8 | rx[4];
    request->params = &rx[5];
    request->param_length = rx[2] - 2;

    return 0;
}

/**
 * @brief  构建主机读命令响应帧。
 * @param  command      命令码。
 * @param  values       待读取的数据数组。
 * @param  value_count  数据数量，单位为 uint16_t。
 * @param  tx           发送缓冲区。
 * @param  capacity     发送缓冲区容量。
 * @return 响应帧实际长度；返回 0 表示缓冲区空间不足。
 */
uint16_t host_build_read_response(uint16_t command, const uint16_t *values, uint16_t value_count, uint8_t *tx, uint16_t capacity)
{
    uint16_t required = 7 + value_count * 2;

    if (capacity < required)
        return 0;

    uint16_t p = 0;

    tx[p++] = 0x01;
    tx[p++] = 0x03;
    tx[p++] = 2 + value_count * 2;

    tx[p++] = command >> 8;
    tx[p++] = command & 0xFF;

    for (uint16_t i = 0; i < value_count; i++)
    {
        tx[p++] = values[i] >> 8;
        tx[p++] = values[i] & 0xFF;
    }

    uint16_t crc = crc_16(tx, p);

    tx[p++] = crc & 0xFF;
    tx[p++] = crc >> 8;

    return p;
}


