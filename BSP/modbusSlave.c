#include "modbusSlave.h"

#include "air_cylinder.h"
#include "crc16.h"
#include "flow.h"

#define MODBUS_EXCEPTION_ILLEGAL_FUNCTION    0x01U
#define MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS 0x02U
#define MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE   0x03U
#define MODBUS_EXCEPTION_RESPONSE_LENGTH      5U
#define MODBUS_READ_TWO_REGISTERS_COUNT        2U
#define MODBUS_READ_TWO_REGISTERS_BYTE_COUNT   4U

/**
 * @brief Build one Modbus RTU exception response frame.
 *
 * @param slave_address     Slave address from the request.
 * @param function          Request function code.
 * @param exception_code    Modbus exception code.
 * @param response          Response buffer.
 * @param response_capacity Response buffer capacity in bytes.
 *
 * @return uint16_t
 *         - 5: Exception response length
 *         - 0: Response buffer is too small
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
 * @brief Build a Modbus RTU response containing two holding registers.
 *
 * @param slave_address     Slave address from the request.
 * @param first_register    Value of the first holding register.
 * @param second_register   Value of the second holding register.
 * @param response          Response buffer.
 * @param response_capacity Response buffer capacity in bytes.
 *
 * @return uint16_t
 *         - 9: Read response length
 *         - 0: Response buffer is too small
 */
static uint16_t ModbusSlave_BuildReadTwoRegistersResponse(uint8_t slave_address,
                                                           uint16_t first_register,
                                                           uint16_t second_register,
                                                           uint8_t *response,
                                                           uint16_t response_capacity)
{
    uint16_t crc;

    if (response_capacity < MODBUS_RTU_READ_TWO_REGISTERS_RESPONSE_LENGTH)
    {
        return 0U;
    }

    response[0] = slave_address;
    response[1] = MODBUS_FUNC_READ_HOLDING_REGISTERS;
    response[2] = MODBUS_READ_TWO_REGISTERS_BYTE_COUNT;
    response[3] = (uint8_t)(first_register >> 8);
    response[4] = (uint8_t)(first_register & 0xFFU);
    response[5] = (uint8_t)(second_register >> 8);
    response[6] = (uint8_t)(second_register & 0xFFU);
    crc = crc_16(response, 7U);
    response[7] = (uint8_t)(crc & 0xFFU);
    response[8] = (uint8_t)(crc >> 8);

    return MODBUS_RTU_READ_TWO_REGISTERS_RESPONSE_LENGTH;
}

/**
 * @brief Convert a flow value to the Modbus register representation.
 *
 * @param flow Flow value in L/min.
 *
 * @return uint16_t Flow value in 0.1 L/min units.
 */
static uint16_t ModbusSlave_FlowToRegister(float flow)
{
    if (flow <= 0.0f)
    {
        return 0U;
    }

    if (flow >= (65535.0f / MODBUS_FLOW_SETPOINT_SCALE))
    {
        return 65535U;
    }

    return (uint16_t)(flow * MODBUS_FLOW_SETPOINT_SCALE + 0.5f);
}

/**
 * @brief Select the flow-control channel from the current cylinder state.
 *
 * If cylinder 1 or cylinder 2 is open, the second inverter is selected.
 * All other cylinder combinations use the first inverter.
 *
 * @return FlowChannel_t
 *         - FLOW_CH_2: Cylinder 1 or cylinder 2 is open
 *         - FLOW_CH_1: Neither cylinder 1 nor cylinder 2 is open
 */
static FlowChannel_t ModbusSlave_SelectFlowChannel(void)
{
    const uint8_t cylinder_1_or_2_mask = (uint8_t)((1U << (CYL_1 - 1U)) |
                                                    (1U << (CYL_2 - 1U)));

    return ((Cylinder_GetMask() & cylinder_1_or_2_mask) != 0U) ?
           FLOW_CH_2 :
           FLOW_CH_1;
}

/**
 * @brief Parse and execute one Modbus RTU request frame.
 *
 * Supported holding registers:
 * - 0x0000 to 0x0001: real-time flow of channel 1 and channel 2,
 *   function 0x03, unit 0.1 L/min
 * - 0x0001: flow setpoint, function 0x06, unit 0.1 L/min
 * - 0x0032: cylinder control, function 0x06, value 0 to 7
 *
 * @param request           Request buffer.
 * @param request_length    Request length in bytes.
 * @param response          Response buffer.
 * @param response_capacity Response buffer capacity in bytes.
 *
 * @return uint16_t
 *         - 9: Successful read response length
 *         - 8: Successful write response length
 *         - 5: Exception response length
 *         - 0: Invalid request or no response is required
 */
uint16_t ModbusSlave_ProcessRtuFrame(const uint8_t *request,
                                     uint16_t request_length,
                                     uint8_t *response,
                                     uint16_t response_capacity)
{
    uint16_t received_crc;
    uint16_t calculated_crc;
    uint16_t register_address;
    uint16_t register_value;
    uint8_t is_broadcast;
    FlowChannel_t selected_flow_channel;

    if ((request == NULL) || (response == NULL) ||
        (request_length != MODBUS_RTU_REQUEST_LENGTH))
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

    register_address = ((uint16_t)request[2] << 8) | request[3];
    register_value = ((uint16_t)request[4] << 8) | request[5];

    if (request[1] == MODBUS_FUNC_READ_HOLDING_REGISTERS)
    {
        if (is_broadcast)
        {
            return 0U;
        }

        if ((register_address != MODBUS_REG_REALTIME_FLOW_CH_1) ||
            (register_value != MODBUS_READ_TWO_REGISTERS_COUNT))
        {
            return ModbusSlave_BuildException(request[0], request[1],
                                              MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS,
                                              response, response_capacity);
        }

        return ModbusSlave_BuildReadTwoRegistersResponse(
            request[0],
            ModbusSlave_FlowToRegister(Flow_GetFeedback(FLOW_CH_1)),
            ModbusSlave_FlowToRegister(Flow_GetFeedback(FLOW_CH_2)),
            response,
            response_capacity);
    }

    if (request[1] != MODBUS_FUNC_WRITE_SINGLE_REGISTER)
    {
        return is_broadcast ? 0U :
               ModbusSlave_BuildException(request[0], request[1],
                                          MODBUS_EXCEPTION_ILLEGAL_FUNCTION,
                                          response, response_capacity);
    }

    switch (register_address)
    {
    case MODBUS_REG_FLOW_SETPOINT:
        selected_flow_channel = ModbusSlave_SelectFlowChannel();

        if (register_value > (uint16_t)(Flow_GetMaxFlow(selected_flow_channel) *
                                        MODBUS_FLOW_SETPOINT_SCALE))
        {
            return is_broadcast ? 0U :
                   ModbusSlave_BuildException(request[0], request[1],
                                              MODBUS_EXCEPTION_ILLEGAL_DATA_VALUE,
                                              response, response_capacity);
        }

        (void)Flow_SetTarget((selected_flow_channel == FLOW_CH_1) ? FLOW_CH_2 : FLOW_CH_1,
                             0.0f);
        (void)Flow_SetTarget(selected_flow_channel,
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
