#include "modbusSlave.h"

#include "air_cylinder.h"
#include "crc16.h"
#include "flow.h"

#define MODBUS_EXCEPTION_ILLEGAL_FUNCTION    0x01U
#define MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS 0x02U
#define MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE   0x03U
#define MODBUS_EXCEPTION_RESPONSE_LENGTH      5U
#define MODBUS_READ_ONE_REGISTER_RESPONSE_LENGTH 7U

/**
 * @brief 获取夹具逻辑状态
 *
 * 根据气缸输出掩码判断夹具是否已进入夹紧指令状态：
 * - 任意气缸输出已打开，返回夹紧状态
 * - 所有气缸输出关闭，返回松开状态
 *
 * 该状态表示控制输出状态，不表示机械夹具已实际到位。
 *
 * @return uint16_t
 *         - 0：夹具松开
 *         - 1：夹具夹紧输出已使能
 */
static uint16_t ModbusSlave_GetFixtureStatus(void)
{
    /* This is the commanded clamp state, not a mechanical position feedback. */
    return (Cylinder_GetMask() != 0U) ? 1U : 0U;
}

/**
 * @brief 构建 Modbus RTU 异常响应帧
 *
 * 根据请求从站地址、功能码和异常码生成标准 Modbus RTU 异常响应，
 * 并在响应帧末尾写入 CRC16 校验值。
 *
 * @param slave_address     从站地址
 * @param function          请求功能码
 * @param exception_code    Modbus 异常码
 * @param response          响应数据缓冲区指针
 * @param response_capacity 响应缓冲区容量，单位为字节
 *
 * @return uint16_t
 *         - MODBUS_EXCEPTION_RESPONSE_LENGTH：异常帧构建成功
 *         - 0：响应缓冲区空间不足
 */
static uint16_t ModbusSlave_BuildException(uint8_t slave_address,
                                           uint8_t function,
                                           uint8_t exception_code,
                                           uint8_t *response,
                                           uint16_t response_capacity)
{
    uint16_t crc;

    if (response_capacity < MODBUS_EXCEPTION_RESPONSE_LENGTH)
    {
        return 0U;
    }

    response[0] = slave_address;
    response[1] = function | 0x80U;
    response[2] = exception_code;
    crc = crc_16(response, 3U);
    response[3] = (uint8_t)(crc & 0xFFU);
    response[4] = (uint8_t)(crc >> 8);

    return MODBUS_EXCEPTION_RESPONSE_LENGTH;
}

/**
 * @brief 处理 Modbus 读保持寄存器请求
 *
 * 解析功能码 0x03 的单寄存器读取请求。当前支持读取夹具状态寄存器
 * 0x0015，返回值为 0 表示松开，1 表示夹紧输出已使能。
 *
 * @param request           已通过地址和 CRC 校验的 Modbus 请求帧
 * @param response          响应数据缓冲区指针
 * @param response_capacity 响应缓冲区容量，单位为字节
 *
 * @return uint16_t
 *         - MODBUS_READ_ONE_REGISTER_RESPONSE_LENGTH：读取成功
 *         - MODBUS_EXCEPTION_RESPONSE_LENGTH：寄存器地址或数量非法
 *         - 0：响应缓冲区空间不足
 */
static uint16_t ModbusSlave_ProcessReadHoldingRegisters(const uint8_t *request,
                                                         uint8_t *response,
                                                         uint16_t response_capacity)
{
    uint16_t register_address;
    uint16_t register_count;
    uint16_t register_value;
    uint16_t crc;

    if (response_capacity < MODBUS_READ_ONE_REGISTER_RESPONSE_LENGTH)
    {
        return 0U;
    }

    register_address = ((uint16_t)request[2] << 8) | request[3];
    register_count = ((uint16_t)request[4] << 8) | request[5];
    if (register_count != 1U)
    {
        return ModbusSlave_BuildException(request[0], request[1],
                                          MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE,
                                          response, response_capacity);
    }

    if (register_address != MODBUS_REG_FIXTURE_STATUS)
    {
        return ModbusSlave_BuildException(request[0], request[1],
                                          MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS,
                                          response, response_capacity);
    }

    register_value = ModbusSlave_GetFixtureStatus();
    response[0] = request[0];
    response[1] = request[1];
    response[2] = 2U;
    response[3] = (uint8_t)(register_value >> 8);
    response[4] = (uint8_t)(register_value & 0xFFU);
    crc = crc_16(response, 5U);
    response[5] = (uint8_t)(crc & 0xFFU);
    response[6] = (uint8_t)(crc >> 8);

    return MODBUS_READ_ONE_REGISTER_RESPONSE_LENGTH;
}

/**
 * @brief 解析上位机 Modbus RTU 数据帧
 *
 * 根据 Modbus RTU 协议解析接收到的上位机数据，包括：
 * - 数据长度检查
 * - 从站地址检查
 * - CRC16 校验
 * - 功能码和寄存器地址解析
 * - 读保持寄存器和写单个保持寄存器处理
 *
 * 当前支持的功能码和寄存器：
 * - 0x03：读取 0x0015 夹具状态寄存器
 * - 0x06：写入 0x0001 流量设定寄存器
 * - 0x06：写入 0x0032 气缸控制寄存器
 *
 * @param request           接收数据缓冲区指针
 * @param request_length    接收数据长度，单位为字节
 * @param response          响应数据缓冲区指针
 * @param response_capacity 响应缓冲区容量，单位为字节
 *
 * @return uint16_t
 *         - 8：写单寄存器成功，返回请求回显帧长度
 *         - 7：读单个保持寄存器成功，返回响应帧长度
 *         - 5：请求参数或功能码非法，返回异常帧长度
 *         - 0：数据长度、从站地址或 CRC 校验错误，或广播请求无需响应
 */
uint16_t ModbusSlave_ProcessRtuFrame(const uint8_t *request, uint16_t request_length, uint8_t *response, uint16_t response_capacity)
{
    uint16_t received_crc;
    uint16_t calculated_crc;
    uint16_t register_address;
    uint16_t register_value;
    uint8_t is_broadcast;

    if ((request == NULL) || (response == NULL) ||
        (request_length != MODBUS_RTU_WRITE_SINGLE_REGISTER_LENGTH))
    {
        return 0U;
    }

    is_broadcast = (request[0] == 0U);
    if ((!is_broadcast) && (request[0] != MODBUS_SLAVE_ADDRESS))
    {
        return 0U;
    }

    received_crc = (uint16_t)request[6] | ((uint16_t)request[7] << 8);
    calculated_crc = crc_16(request, 6U);
    if (received_crc != calculated_crc)
    {
        return 0U;
    }

    if (request[1] == MODBUS_FUNC_READ_HOLDING_REGISTERS)
    {
        return is_broadcast ? 0U :
               ModbusSlave_ProcessReadHoldingRegisters(request, response,
                                                        response_capacity);
    }

    if (request[1] != MODBUS_FUNC_WRITE_SINGLE_REGISTER)
    {
        return is_broadcast ? 0U :
               ModbusSlave_BuildException(request[0], request[1],
                                          MODBUS_EXCEPTION_ILLEGAL_FUNCTION,
                                          response, response_capacity);
    }

    register_address = ((uint16_t)request[2] << 8) | request[3];
    register_value = ((uint16_t)request[4] << 8) | request[5];

    switch (register_address)
    {
    case MODBUS_REG_FLOW_SETPOINT:
        if (register_value > (uint16_t)(FLOW_CH_1_MAX_FLOW * MODBUS_FLOW_SETPOINT_SCALE))
        {
            return is_broadcast ? 0U :
                   ModbusSlave_BuildException(request[0], request[1],
                                              MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE,
                                              response, response_capacity);
        }

        (void)Flow_SetTarget(FLOW_CH_1,
                             (float)register_value / MODBUS_FLOW_SETPOINT_SCALE);
        break;

    case MODBUS_REG_CYLINDER_CONTROL:
        if (register_value > 7U)
        {
            return is_broadcast ? 0U :
                   ModbusSlave_BuildException(request[0], request[1],
                                              MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE,
                                              response, response_capacity);
        }

        if (register_value == 0U)
        {
            Cylinder_CloseAll();
        }
        else
        {
            Cylinder_Open((Cylinder_t)register_value);
        }
        break;

    default:
        return is_broadcast ? 0U :
               ModbusSlave_BuildException(request[0], request[1],
                                          MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS,
                                          response, response_capacity);
    }

    if (is_broadcast)
    {
        return 0U;
    }

    if (response_capacity < MODBUS_RTU_WRITE_SINGLE_REGISTER_LENGTH)
    {
        return 0U;
    }

    for (uint16_t i = 0U; i < 6U; i++)
    {
        response[i] = request[i];
    }

    calculated_crc = crc_16(response, 6U);
    response[6] = (uint8_t)(calculated_crc & 0xFFU);
    response[7] = (uint8_t)(calculated_crc >> 8);

    return MODBUS_RTU_WRITE_SINGLE_REGISTER_LENGTH;
}
