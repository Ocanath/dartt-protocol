#ifndef DARTT_MODBUS_H
#define DARTT_MODBUS_H
#include <stdint.h>
#include <stddef.h>
#include "dartt.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
	MODBUS-RTU compatibility layer.

	Takes a complete, already framed MODBUS-RTU frame ([addr][function][data][crc]) and maps it onto
	a virtual DARTT payload layer message, which is then serviced by the normal DARTT parser against a dartt_mem_t.
	Frame delimiting (3.5 character idle gap, IDLE line detection, COBS, etc) is the transport's problem and is
	NOT handled here, same as the rest of DARTT.

	Register r (16 bit) maps to byte offset r*2 of the dartt memory block.
	DARTT indexes are 32 bit aligned, so only EVEN start registers are supported.
*/

#define MODBUS_RTU_MIN_LENGTH	(NUM_BYTES_ADDRESS + 1 + NUM_BYTES_CHECKSUM)	//address, function code, crc. Smallest possible frame (an exception reply is 5 bytes)
#define MODBUS_BROADCAST_ADDRESS	0x00
#define MODBUS_MAX_READ_REGISTERS	125
#define MODBUS_MAX_WRITE_REGISTERS	123
#define MODBUS_NUM_BYTES_PER_REGISTER	2

//Supported function codes
#define MODBUS_FC_READ_HOLDING_REGISTERS	0x03
#define MODBUS_FC_READ_INPUT_REGISTERS		0x04	//serviced identically to 0x03
#define MODBUS_FC_WRITE_SINGLE_REGISTER		0x06
#define MODBUS_FC_WRITE_MULTIPLE_REGISTERS	0x10
#define MODBUS_FC_EXCEPTION_FLAG			0x80

//Exception codes
#define MODBUS_EX_NONE					0x00
#define MODBUS_EX_ILLEGAL_FUNCTION		0x01
#define MODBUS_EX_ILLEGAL_DATA_ADDRESS	0x02
#define MODBUS_EX_ILLEGAL_DATA_VALUE	0x03
#define MODBUS_EX_SLAVE_DEVICE_FAILURE	0x04

/*
Decoded MODBUS request. Kept alongside the virtual DARTT message because the MODBUS
reply needs fields that the DARTT message doesn't carry (function code, register start/count/value).
 */
typedef struct dartt_modbus_req_t
{
	unsigned char address;		//MODBUS unit address (0 is broadcast)
	unsigned char function;		//function code
	uint16_t start_reg;			//first register, as it appeared in the request
	uint16_t num_regs;			//number of registers read or written
	uint16_t value;				//only used by write single register: the value written (host order), echoed in the reply
	unsigned char exception;	//MODBUS_EX_NONE if the request failed silently (or succeeded). Otherwise the exception that the reply should carry
} dartt_modbus_req_t;

int dartt_modbus_rtu_to_payload(dartt_buffer_t * rtu, dartt_modbus_req_t * req, payload_layer_msg_t * pld);
int dartt_modbus_handle_rtu(dartt_buffer_t * rtu_in, unsigned char address, const dartt_mem_t * mem_base, dartt_buffer_t * rtu_out);

#ifdef __cplusplus
}
#endif

#endif
