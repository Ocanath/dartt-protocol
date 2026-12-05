#include "dartt_crc.h"
#include "dartt.h"
#include "dartt_modbus.h"
#include "unity.h"
#include <string.h>

#define TEST_UNIT_ADDRESS	0x11
#define TEST_MEM_SIZE		16
#define TEST_BUF_SIZE		64

static unsigned char mem[TEST_MEM_SIZE];
static unsigned char in_buf[TEST_BUF_SIZE];
static unsigned char out_buf[TEST_BUF_SIZE];
static dartt_mem_t dmem = {.buf = mem, .size = TEST_MEM_SIZE};

void setUp(void)
{
	memset(mem, 0, sizeof(mem));
	mem[0] = 0x34;
	mem[1] = 0x12;
	mem[2] = 0x78;
	mem[3] = 0x56;
	memset(in_buf, 0, sizeof(in_buf));
	memset(out_buf, 0, sizeof(out_buf));
}

void tearDown(void)
{
}

/*
Test helper: load a request (without crc) into the input buffer, append the crc, and run it through the handler.
Reply is left in out (out.len == 0 means no reply)
*/
static int run_request(const unsigned char * req, size_t len, dartt_buffer_t * out)
{
	memcpy(in_buf, req, len);
	dartt_buffer_t in = {.buf = in_buf, .size = sizeof(in_buf), .len = len};
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, append_crc(&in));
	out->buf = out_buf;
	out->size = sizeof(out_buf);
	out->len = 0;
	return dartt_modbus_handle_rtu(&in, TEST_UNIT_ADDRESS, &dmem, out);
}

void test_read_registers(void)
{
	unsigned char req[] = {TEST_UNIT_ADDRESS, MODBUS_FC_READ_HOLDING_REGISTERS, 0, 0, 0, 2};
	dartt_buffer_t out;
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, run_request(req, sizeof(req), &out));
	TEST_ASSERT_EQUAL(9, out.len);
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, validate_crc(&out));
	unsigned char expected[] = {TEST_UNIT_ADDRESS, MODBUS_FC_READ_HOLDING_REGISTERS, 4, 0x12, 0x34, 0x56, 0x78};	//registers are big-endian on the wire
	TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, out.buf, sizeof(expected));
}

void test_write_single_register(void)
{
	unsigned char req[] = {TEST_UNIT_ADDRESS, MODBUS_FC_WRITE_SINGLE_REGISTER, 0, 2, 0xAB, 0xCD};
	dartt_buffer_t out;
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, run_request(req, sizeof(req), &out));
	TEST_ASSERT_EQUAL(0xCD, mem[4]);
	TEST_ASSERT_EQUAL(0xAB, mem[5]);
	TEST_ASSERT_EQUAL(8, out.len);
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, validate_crc(&out));
	TEST_ASSERT_EQUAL_UINT8_ARRAY(req, out.buf, sizeof(req));	//echo of the request
}

void test_write_multiple_registers(void)
{
	unsigned char req[] = {TEST_UNIT_ADDRESS, MODBUS_FC_WRITE_MULTIPLE_REGISTERS, 0, 4, 0, 2, 4, 1, 2, 3, 4};
	dartt_buffer_t out;
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, run_request(req, sizeof(req), &out));
	unsigned char expected_mem[] = {2, 1, 4, 3};
	TEST_ASSERT_EQUAL_UINT8_ARRAY(expected_mem, &mem[8], sizeof(expected_mem));
	TEST_ASSERT_EQUAL(8, out.len);
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, validate_crc(&out));
	unsigned char expected_reply[] = {TEST_UNIT_ADDRESS, MODBUS_FC_WRITE_MULTIPLE_REGISTERS, 0, 4, 0, 2};	//echo start and count
	TEST_ASSERT_EQUAL_UINT8_ARRAY(expected_reply, out.buf, sizeof(expected_reply));
}

void test_odd_start_register_exception(void)
{
	unsigned char req[] = {TEST_UNIT_ADDRESS, MODBUS_FC_READ_HOLDING_REGISTERS, 0, 1, 0, 1};
	dartt_buffer_t out;
	TEST_ASSERT_EQUAL(DARTT_ERROR_INVALID_ARGUMENT, run_request(req, sizeof(req), &out));
	TEST_ASSERT_EQUAL(5, out.len);
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, validate_crc(&out));
	TEST_ASSERT_EQUAL(MODBUS_FC_READ_HOLDING_REGISTERS | MODBUS_FC_EXCEPTION_FLAG, out.buf[1]);
	TEST_ASSERT_EQUAL(MODBUS_EX_ILLEGAL_DATA_ADDRESS, out.buf[2]);
}

void test_out_of_bounds_exception(void)
{
	unsigned char req[] = {TEST_UNIT_ADDRESS, MODBUS_FC_READ_HOLDING_REGISTERS, 0, 8, 0, 1};	//byte offset 16 == mem size
	dartt_buffer_t out;
	TEST_ASSERT_EQUAL(DARTT_ERROR_MEMORY_OVERRUN, run_request(req, sizeof(req), &out));
	TEST_ASSERT_EQUAL(5, out.len);
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, validate_crc(&out));
	TEST_ASSERT_EQUAL(MODBUS_EX_ILLEGAL_DATA_ADDRESS, out.buf[2]);
}

void test_unsupported_function_exception(void)
{
	unsigned char req[] = {TEST_UNIT_ADDRESS, 0x2B, 0, 0};
	dartt_buffer_t out;
	TEST_ASSERT_EQUAL(DARTT_ERROR_MALFORMED_MESSAGE, run_request(req, sizeof(req), &out));
	TEST_ASSERT_EQUAL(5, out.len);
	TEST_ASSERT_EQUAL(0x2B | MODBUS_FC_EXCEPTION_FLAG, out.buf[1]);
	TEST_ASSERT_EQUAL(MODBUS_EX_ILLEGAL_FUNCTION, out.buf[2]);
}

void test_other_address_filtered(void)
{
	unsigned char req[] = {TEST_UNIT_ADDRESS + 1, MODBUS_FC_READ_HOLDING_REGISTERS, 0, 0, 0, 1};
	dartt_buffer_t out;
	TEST_ASSERT_EQUAL(DARTT_ADDRESS_FILTERED, run_request(req, sizeof(req), &out));
	TEST_ASSERT_EQUAL(0, out.len);
}

void test_broadcast_write_no_reply(void)
{
	unsigned char req[] = {MODBUS_BROADCAST_ADDRESS, MODBUS_FC_WRITE_SINGLE_REGISTER, 0, 6, 0x11, 0x22};
	dartt_buffer_t out;
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, run_request(req, sizeof(req), &out));
	TEST_ASSERT_EQUAL(0, out.len);
	TEST_ASSERT_EQUAL(0x22, mem[12]);
	TEST_ASSERT_EQUAL(0x11, mem[13]);
}

void test_bad_crc_dropped(void)
{
	unsigned char req[] = {TEST_UNIT_ADDRESS, MODBUS_FC_READ_HOLDING_REGISTERS, 0, 0, 0, 1};
	memcpy(in_buf, req, sizeof(req));
	dartt_buffer_t in = {.buf = in_buf, .size = sizeof(in_buf), .len = sizeof(req)};
	TEST_ASSERT_EQUAL(DARTT_PROTOCOL_SUCCESS, append_crc(&in));
	in.buf[in.len - 1] ^= 0xFF;
	dartt_buffer_t out = {.buf = out_buf, .size = sizeof(out_buf), .len = 0};
	TEST_ASSERT_EQUAL(DARTT_ERROR_CHECKSUM_MISMATCH, dartt_modbus_handle_rtu(&in, TEST_UNIT_ADDRESS, &dmem, &out));
	TEST_ASSERT_EQUAL(0, out.len);
}
