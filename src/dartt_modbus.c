#include <stdint.h>
#include "dartt.h"
#include "dartt_modbus.h"
#include "dartt_check_buffer.h"
#include "dartt_assert.h"

/**
 * @brief Load a big-endian 16-bit word from a byte pointer.
 */
static uint16_t load_be16(const unsigned char * p)
{
	uint16_t v = 0;
	v |= ((uint16_t)p[0]) << 8;
	v |= (uint16_t)p[1];
	return v;
}

/**
 * @brief Swap the byte order of each 16-bit register in a block, in place.
 * 
 * MODBUS registers are big-endian on the wire, DARTT memory is raw (little-endian) host memory.
 * 
 * @param p Start of the block
 * @param num_bytes Size of the block in bytes. Must be a multiple of MODBUS_NUM_BYTES_PER_REGISTER
 */
static void swap_registers(unsigned char * p, size_t num_bytes)
{
	for(size_t i = 0; i + 1 < num_bytes; i += MODBUS_NUM_BYTES_PER_REGISTER)
	{
		unsigned char tmp = p[i];
		p[i] = p[i + 1];
		p[i + 1] = tmp;
	}
}

/**
 * @brief Load a MODBUS exception reply frame: [address][function | 0x80][code][crc]
 * 
 * @param out Buffer to load the reply into
 * @param address Address to put in the reply
 * @param function Function code of the request that failed (exception flag is added here)
 * @param code MODBUS exception code
 * 
 * @return DARTT_PROTOCOL_SUCCESS or error code from append_crc()
 */
static int load_exception(dartt_buffer_t * out, unsigned char address, unsigned char function, unsigned char code)
{
	out->len = 0;
	if(out->size < MODBUS_RTU_MIN_LENGTH + 1)
	{
		return DARTT_ERROR_MEMORY_OVERRUN;
	}
	out->buf[out->len++] = address;
	out->buf[out->len++] = function | MODBUS_FC_EXCEPTION_FLAG;
	out->buf[out->len++] = code;
	return append_crc(out);
}

/**
 * @brief Map a DARTT error code returned by the payload parser to a MODBUS exception code.
 */
static unsigned char exception_from_error(int rc)
{
	if(rc == DARTT_ERROR_MEMORY_OVERRUN)
	{
		return MODBUS_EX_ILLEGAL_DATA_ADDRESS;
	}
	else if(rc == DARTT_ERROR_MALFORMED_MESSAGE)
	{
		return MODBUS_EX_ILLEGAL_DATA_VALUE;
	}
	return MODBUS_EX_SLAVE_DEVICE_FAILURE;
}

/**
 * @brief Convert a MODBUS-RTU frame to a virtual DARTT payload layer message (slave side).
 * 
 * Validates the CRC and decodes the request. The resulting payload layer message is the same thing that 
 * dartt_frame_to_payload() would have produced, and can be passed directly to dartt_parse_base_serial_message().
 * 
 * Supported functions:
 * - 0x03/0x04 read registers -> DARTT read, index = start_reg/2, num_bytes = num_regs*2
 * - 0x06 write single register -> DARTT write of 2 bytes, index = start_reg/2
 * - 0x10 write multiple registers -> DARTT write, index = start_reg/2
 * 
 * @param rtu Complete MODBUS-RTU frame, including address and CRC. 
 * @param req Decoded request, needed to build the reply
 * @param pld Virtual payload layer message. msg aliases the rtu buffer (like PAYLOAD_ALIAS)
 * 
 * @return DARTT_PROTOCOL_SUCCESS, or error code:
 *         - DARTT_ERROR_INVALID_ARGUMENT if the buffer is invalid, or the start register is odd (unaligned)
 *         - DARTT_ERROR_MALFORMED_MESSAGE if the frame is too short, the function is unsupported or the lengths/counts are invalid
 *         - DARTT_ERROR_CHECKSUM_MISMATCH if the CRC is invalid
 *         On failure, req->exception is nonzero iff a MODBUS exception reply is appropriate.
 *         A CRC failure or truncated frame should always be dropped silently.
 * 
 * @note The rtu buffer is MODIFIED IN PLACE, and is not valid MODBUS afterwards. Write data is byte swapped
 *       to host order, and for reads the register count field is overwritten with the 16-bit little-endian byte count.
 * @note req->address is only valid after the CRC check has passed. Address filtering is the caller's responsibility
 */
int dartt_modbus_rtu_to_payload(dartt_buffer_t * rtu, dartt_modbus_req_t * req, payload_layer_msg_t * pld)
{
	DARTT_ASSERT(req != NULL);
	DARTT_ASSERT(pld != NULL);
	req->address = 0;
	req->function = 0;
	req->start_reg = 0;
	req->num_regs = 0;
	req->value = 0;
	req->exception = MODBUS_EX_NONE;

	int cb = check_buffer(rtu);
	if(cb != DARTT_PROTOCOL_SUCCESS)
	{
		return cb;
	}
	if(rtu->len < MODBUS_RTU_MIN_LENGTH)
	{
		return DARTT_ERROR_MALFORMED_MESSAGE;
	}
	int rc = validate_crc(rtu);
	if(rc != DARTT_PROTOCOL_SUCCESS)
	{
		return rc;
	}

	unsigned char * b = rtu->buf;
	req->address = b[0];
	req->function = b[1];

	if(req->function == MODBUS_FC_READ_HOLDING_REGISTERS || req->function == MODBUS_FC_READ_INPUT_REGISTERS)
	{
		//[addr][fc][start 2][count 2][crc 2]
		if(rtu->len != 8)
		{
			req->exception = MODBUS_EX_ILLEGAL_DATA_VALUE;
			return DARTT_ERROR_MALFORMED_MESSAGE;
		}
		req->start_reg = load_be16(&b[2]);
		req->num_regs = load_be16(&b[4]);
		if(req->num_regs < 1 || req->num_regs > MODBUS_MAX_READ_REGISTERS)
		{
			req->exception = MODBUS_EX_ILLEGAL_DATA_VALUE;
			return DARTT_ERROR_MALFORMED_MESSAGE;
		}
		uint16_t num_bytes = req->num_regs * MODBUS_NUM_BYTES_PER_REGISTER;
		b[4] = (unsigned char)(num_bytes & 0x00FF);	//the count field now holds the DARTT read request argument
		b[5] = (unsigned char)((num_bytes & 0xFF00) >> 8);
		pld->rw_bit = READ_WRITE_BITMASK;
		pld->msg.buf = &b[4];
		pld->msg.len = NUM_BYTES_NUMWORDS_READREQUEST;
		pld->msg.size = NUM_BYTES_NUMWORDS_READREQUEST;
	}
	else if(req->function == MODBUS_FC_WRITE_SINGLE_REGISTER)
	{
		//[addr][fc][reg 2][value 2][crc 2]
		if(rtu->len != 8)
		{
			req->exception = MODBUS_EX_ILLEGAL_DATA_VALUE;
			return DARTT_ERROR_MALFORMED_MESSAGE;
		}
		req->start_reg = load_be16(&b[2]);
		req->num_regs = 1;
		req->value = load_be16(&b[4]);
		swap_registers(&b[4], MODBUS_NUM_BYTES_PER_REGISTER);
		pld->rw_bit = 0;
		pld->msg.buf = &b[4];
		pld->msg.len = MODBUS_NUM_BYTES_PER_REGISTER;
		pld->msg.size = MODBUS_NUM_BYTES_PER_REGISTER;
	}
	else if(req->function == MODBUS_FC_WRITE_MULTIPLE_REGISTERS)
	{
		//[addr][fc][start 2][count 2][byte count 1][data][crc 2]
		if(rtu->len < 9 + MODBUS_NUM_BYTES_PER_REGISTER)
		{
			req->exception = MODBUS_EX_ILLEGAL_DATA_VALUE;
			return DARTT_ERROR_MALFORMED_MESSAGE;
		}
		req->start_reg = load_be16(&b[2]);
		req->num_regs = load_be16(&b[4]);
		size_t byte_count = b[6];
		if(req->num_regs < 1 || req->num_regs > MODBUS_MAX_WRITE_REGISTERS ||
			byte_count != ((size_t)req->num_regs) * MODBUS_NUM_BYTES_PER_REGISTER ||
			rtu->len != 9 + byte_count)
		{
			req->exception = MODBUS_EX_ILLEGAL_DATA_VALUE;
			return DARTT_ERROR_MALFORMED_MESSAGE;
		}
		swap_registers(&b[7], byte_count);
		pld->rw_bit = 0;
		pld->msg.buf = &b[7];
		pld->msg.len = byte_count;
		pld->msg.size = byte_count;
	}
	else
	{
		req->exception = MODBUS_EX_ILLEGAL_FUNCTION;
		return DARTT_ERROR_MALFORMED_MESSAGE;
	}

	if(req->start_reg & 0x0001)	//dartt indexes are 32bit words, so odd registers can't be addressed
	{
		req->exception = MODBUS_EX_ILLEGAL_DATA_ADDRESS;
		return DARTT_ERROR_INVALID_ARGUMENT;
	}
	pld->address = req->address;
	pld->index_arg = req->start_reg / (sizeof(uint32_t) / MODBUS_NUM_BYTES_PER_REGISTER);
	return DARTT_PROTOCOL_SUCCESS;
}

/**
 * @brief Service a MODBUS-RTU request against a DARTT memory block and generate the MODBUS-RTU reply frame (slave side).
 * 
 * This is the MODBUS counterpart to dartt_frame_to_payload() followed by dartt_parse_general_message().
 * The request is converted to a virtual DARTT message with dartt_modbus_rtu_to_payload(), serviced by
 * dartt_parse_base_serial_message(), and the result is re-wrapped as a MODBUS reply.
 * 
 * @param rtu_in Complete MODBUS-RTU request frame. Modified in place, see dartt_modbus_rtu_to_payload()
 * @param address This device's MODBUS unit address. Broadcast (0) requests are also accepted
 * @param mem_base Memory block that registers map onto (register r = byte offset r*2)
 * @param rtu_out Buffer to receive the reply frame. Must not alias rtu_in. len == 0 on return means no reply is to be sent
 * 
 * @return DARTT_PROTOCOL_SUCCESS if the request was serviced, or error code:
 *         - DARTT_ADDRESS_FILTERED if the frame is not addressed to this device, or is a broadcast read
 *         - DARTT_ERROR_CHECKSUM_MISMATCH, DARTT_ERROR_MALFORMED_MESSAGE etc. if the request failed. 
 *           If rtu_out->len != 0 then an exception reply has been loaded and should be sent.
 * 
 * @note Reply formatting:
 *       - read: [address][function][byte count][data (big-endian registers)][crc]
 *       - write single/multiple: echo of [address][function][start][value or count][crc]
 *       - failure: [address][function | 0x80][exception code][crc]
 * @note Broadcast writes are serviced but never replied to
 * @note Exceptions: out of range -> illegal data address (0x02), bad lengths/counts -> illegal data value (0x03), 
 *       unsupported function -> illegal function (0x01), odd start register -> illegal data address (0x02)
 */
int dartt_modbus_handle_rtu(dartt_buffer_t * rtu_in, unsigned char address, const dartt_mem_t * mem_base, dartt_buffer_t * rtu_out)
{
	int cb = check_mem_base(mem_base);
	if(cb != DARTT_PROTOCOL_SUCCESS)
	{
		return cb;
	}
	cb = check_buffer(rtu_out);
	if(cb != DARTT_PROTOCOL_SUCCESS)
	{
		return cb;
	}
	rtu_out->len = 0;

	dartt_modbus_req_t req;
	payload_layer_msg_t pld;
	int rc = dartt_modbus_rtu_to_payload(rtu_in, &req, &pld);
	if(rc != DARTT_PROTOCOL_SUCCESS && req.exception == MODBUS_EX_NONE)
	{
		return rc;	//bad crc, truncated frame, or invalid arguments: no reply
	}

	int broadcast = (req.address == MODBUS_BROADCAST_ADDRESS);
	if(req.address != address && !broadcast)
	{
		return DARTT_ADDRESS_FILTERED;
	}

	if(rc != DARTT_PROTOCOL_SUCCESS)
	{
		if(!broadcast)
		{
			int lc = load_exception(rtu_out, req.address, req.function, req.exception);
			if(lc != DARTT_PROTOCOL_SUCCESS)
			{
				rtu_out->len = 0;
			}
		}
		return rc;
	}

	if(broadcast && pld.rw_bit != 0)
	{
		return DARTT_ADDRESS_FILTERED;	//broadcast is write only
	}

	/*
	The dartt read reply is [index 2][data]. Aim it at byte 1 of the output so that the data lands at byte 3, 
	where it belongs in the MODBUS reply [addr][fc][byte count][data]. The index bytes are overwritten with fc and byte count.
	*/
	dartt_buffer_t reply_base = {
		.buf = rtu_out->buf + NUM_BYTES_ADDRESS,
		.size = rtu_out->size - NUM_BYTES_ADDRESS,
		.len = 0
	};
	rc = dartt_parse_base_serial_message(&pld, mem_base, &reply_base);
	if(rc != DARTT_PROTOCOL_SUCCESS)
	{
		if(!broadcast)
		{
			int lc = load_exception(rtu_out, req.address, req.function, exception_from_error(rc));
			if(lc != DARTT_PROTOCOL_SUCCESS)
			{
				rtu_out->len = 0;
			}
		}
		return rc;
	}
	if(broadcast)
	{
		return DARTT_PROTOCOL_SUCCESS;	//no reply to broadcasts
	}

	if(pld.rw_bit != 0)
	{
		size_t num_bytes = reply_base.len - NUM_BYTES_INDEX;
		swap_registers(&rtu_out->buf[3], num_bytes);
		rtu_out->buf[0] = req.address;
		rtu_out->buf[1] = req.function;
		rtu_out->buf[2] = (unsigned char)num_bytes;	//<= 250, since num_regs <= MODBUS_MAX_READ_REGISTERS
		rtu_out->len = 3 + num_bytes;
	}
	else
	{
		//echo the request. Single write echoes the value, multiple write echoes the count
		uint16_t echo = (req.function == MODBUS_FC_WRITE_SINGLE_REGISTER) ? req.value : req.num_regs;
		if(rtu_out->size < 6 + NUM_BYTES_CHECKSUM)
		{
			return DARTT_ERROR_MEMORY_OVERRUN;
		}
		rtu_out->buf[0] = req.address;
		rtu_out->buf[1] = req.function;
		rtu_out->buf[2] = (unsigned char)((req.start_reg & 0xFF00) >> 8);
		rtu_out->buf[3] = (unsigned char)(req.start_reg & 0x00FF);
		rtu_out->buf[4] = (unsigned char)((echo & 0xFF00) >> 8);
		rtu_out->buf[5] = (unsigned char)(echo & 0x00FF);
		rtu_out->len = 6;
	}
	rc = append_crc(rtu_out);
	if(rc != DARTT_PROTOCOL_SUCCESS)
	{
		rtu_out->len = 0;
	}
	return rc;
}
