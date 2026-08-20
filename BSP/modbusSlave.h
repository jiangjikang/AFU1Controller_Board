//
// Modbus RTU slave interface for the host computer.
//

#ifndef AFU1_CAIL_BOARD_MODBUS_SLAVE_H
#define AFU1_CAIL_BOARD_MODBUS_SLAVE_H

#include <stdint.h>

#define MODBUS_SLAVE_ADDRESS                         0x01U
#define MODBUS_FUNC_READ_HOLDING_REGISTERS            0x03U
#define MODBUS_FUNC_WRITE_SINGLE_REGISTER            0x06U
#define MODBUS_RTU_REQUEST_LENGTH                     8U
#define MODBUS_RTU_WRITE_SINGLE_REGISTER_LENGTH      8U
#define MODBUS_RTU_READ_TWO_REGISTERS_RESPONSE_LENGTH 9U
#define MODBUS_RTU_MAX_RESPONSE_LENGTH                MODBUS_RTU_READ_TWO_REGISTERS_RESPONSE_LENGTH
#define MODBUS_RTU_FRAME_READY_FLAG                  (1UL << 0)

/* Holding register addresses defined by the host protocol. */
#define MODBUS_REG_REALTIME_FLOW_CH_1                 0x0000U
#define MODBUS_REG_REALTIME_FLOW_CH_2                 0x0001U
#define MODBUS_REG_FLOW_SETPOINT                     0x0001U
#define MODBUS_REG_CYLINDER_CONTROL                  0x0032U
#define MODBUS_FLOW_SETPOINT_SCALE                   10.0f

/**
 * @brief Validate and execute one Modbus RTU request.
 * @return Number of response bytes. Zero means that no response is required.
 */
uint16_t ModbusSlave_ProcessRtuFrame(const uint8_t *request,
                                     uint16_t request_length,
                                     uint8_t *response,
                                     uint16_t response_capacity);

#endif /* AFU1_CAIL_BOARD_MODBUS_SLAVE_H */
