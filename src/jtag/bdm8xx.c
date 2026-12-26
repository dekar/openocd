// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * Development port (BDM) of the Motorola / Freescale / NXP MPC8xx PowerPC
 * family, documented in the chapter "Development Support" of
 * https://www.nxp.com/docs/en/user-guide/MPC821UM.pdf
 *
 * In debug mode the core fetches every instruction from the port. The host
 * reads and writes registers and memory by feeding instructions; data goes
 * through the special register DPDR, that is mapped on the port itself.
 *
 * The status returned with each frame refers to the previous ones, so every
 * operation is completed with a "nop" that collects its result.
 *
 * The port has to be ready before each frame. Checking that costs one exchange
 * with the adapter per frame, much longer than the frame itself. Most of the
 * instructions take less than the idle time between two frames, so sequences of
 * them are queued and executed at once. The answer to each frame starts with
 * the ready bit: if one was sent too early, the rest of the sequence is sent
 * again frame by frame.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "adapter.h"
#include "bdm8xx.h"
#include "interface.h"
#include <helper/binarybuffer.h>
#include <helper/command.h>
#include <helper/log.h>
#include <helper/time_support.h>
#include <transport/transport.h>

/* Frame: start bit, mode bit, control bit, then 7 or 32 data bits, MSB first */
#define BDM8XX_HEADER_BITS      3
#define BDM8XX_FRAME_BITS_MAX   (BDM8XX_HEADER_BITS + 32)
#define BDM8XX_FRAME_BYTES_MAX  DIV_ROUND_UP(BDM8XX_FRAME_BITS_MAX, 8)

enum bdm8xx_frame_type {
	/* mode and control bits */
	BDM8XX_FRAME_INSN    = 0x0,
	BDM8XX_FRAME_DATA    = 0x1,
	BDM8XX_FRAME_TRAP    = 0x2,
	BDM8XX_FRAME_COMMAND = 0x3,
};

enum bdm8xx_status {
	/* two status bits, sent by the target after the ready bit */
	BDM8XX_STATUS_DATA      = 0x0,
	BDM8XX_STATUS_SEQ_ERROR = 0x1,
	BDM8XX_STATUS_EXCEPTION = 0x2,
	BDM8XX_STATUS_NULL      = 0x3,
};

/* 7 bit answer without data: freeze, download, then all ones */
#define BDM8XX_ANSWER_FREEZE    BIT(6)
#define BDM8XX_ANSWER_ONES      0x1f

struct bdm8xx_frame {
	enum bdm8xx_frame_type type;
	uint32_t out;
	enum bdm8xx_status expected;
	/* Where to store the answer, can be NULL */
	uint32_t *value;
	uint8_t in[BDM8XX_FRAME_BYTES_MAX];
};

/* Time for the core to execute an instruction before the next queued frame */
#define BDM8XX_IDLE_US          1

/*
 * Memory accesses are queued in blocks that don't cross this boundary, the
 * smallest page of the MMU. The banks of the memory controller are larger.
 */
#define BDM8XX_BLOCK_SIZE       4096
#define BDM8XX_BLOCK_UNITS_MAX  512
#define BDM8XX_READ_FRAMES      2
#define BDM8XX_WRITE_FRAMES     3

#define BDM8XX_READY_TIMEOUT_MS 100
#define BDM8XX_SYNC_RETRIES     4
#define BDM8XX_RESET_HOLD_MS    10

#define SPR_DPDR                630

#define PPC_MTSPR(spr, rs)      (0x7c0003a6 | ((uint32_t)(rs) << 21) | ppc_spr_field(spr))
#define PPC_MFSPR(rt, spr)      (0x7c0002a6 | ((uint32_t)(rt) << 21) | ppc_spr_field(spr))
#define PPC_NOP                 0x60000000
#define PPC_RFI                 0x4c000064
#define PPC_SYNC                0x7c0004ac

/* Load and store with update, r0 is the data and r1 is the address */
#define PPC_UPDATE_R0_R1(op, d) (((uint32_t)(op) << 26) | (1 << 16) | (d))
#define PPC_OP_LWZU             33
#define PPC_OP_LBZU             35
#define PPC_OP_STWU             37
#define PPC_OP_STBU             39
#define PPC_OP_LHZU             41
#define PPC_OP_STHU             45

/* The two halves of the register number are swapped in the instruction */
static uint32_t ppc_spr_field(unsigned int spr)
{
	return ((spr & 0x1f) << 16) | ((spr >> 5) << 11);
}

/* Level of DSDO after the last frame, the port stays ready until the next one */
static bool bdm8xx_ready;

static int bdm8xx_run(void)
{
	bool dsdo;

	int retval = adapter_driver->bdm8xx_ops->run(&dsdo);
	bdm8xx_ready = retval == ERROR_OK && !dsdo;

	return retval;
}

static int bdm8xx_wait_ready(void)
{
	int64_t timeout = timeval_ms() + BDM8XX_READY_TIMEOUT_MS;

	while (!bdm8xx_ready) {
		bool expired = timeval_ms() > timeout;

		int retval = bdm8xx_run();
		if (retval != ERROR_OK)
			return retval;

		if (!bdm8xx_ready && expired) {
			LOG_DEBUG("port is not ready");
			return ERROR_TIMEOUT_REACHED;
		}
	}

	return ERROR_OK;
}

/* An instruction for the core */
static struct bdm8xx_frame bdm8xx_insn(uint32_t insn)
{
	return (struct bdm8xx_frame) {
		.type = BDM8XX_FRAME_INSN,
		.out = insn,
		.expected = BDM8XX_STATUS_NULL,
	};
}

/* An instruction sent while the value written in DPDR by the previous one comes out */
static struct bdm8xx_frame bdm8xx_insn_get(uint32_t insn, uint32_t *value)
{
	return (struct bdm8xx_frame) {
		.type = BDM8XX_FRAME_INSN,
		.out = insn,
		.expected = BDM8XX_STATUS_DATA,
		.value = value,
	};
}

/* Data for an instruction that reads DPDR */
static struct bdm8xx_frame bdm8xx_data(uint32_t value)
{
	return (struct bdm8xx_frame) {
		.type = BDM8XX_FRAME_DATA,
		.out = value,
		.expected = BDM8XX_STATUS_NULL,
	};
}

static unsigned int bdm8xx_data_bits(const struct bdm8xx_frame *frame)
{
	return (frame->type & 0x2) ? 7 : 32;
}

static void bdm8xx_queue_frame(struct bdm8xx_frame *frame)
{
	unsigned int data_bits = bdm8xx_data_bits(frame);
	uint8_t out_buf[BDM8XX_FRAME_BYTES_MAX] = { 0 };

	buf_set_u32(out_buf, 0, 1, 1);
	buf_set_u32(out_buf, 1, 1, frame->type >> 1);
	buf_set_u32(out_buf, 2, 1, frame->type & 1);
	buf_set_u32(out_buf, BDM8XX_HEADER_BITS, data_bits, flip_u32(frame->out, data_bits));

	memset(frame->in, 0, sizeof(frame->in));
	adapter_driver->bdm8xx_ops->shift(out_buf, frame->in,
		BDM8XX_HEADER_BITS + data_bits, BDM8XX_IDLE_US);
}

/* Decode the answer to a frame, return false if the port was not ready for it */
static bool bdm8xx_get_answer(const struct bdm8xx_frame *frame,
	enum bdm8xx_status *status, uint32_t *in)
{
	unsigned int data_bits = bdm8xx_data_bits(frame);
	bool ready = !buf_get_u32(frame->in, 0, 1);

	*status = (buf_get_u32(frame->in, 1, 1) << 1) | buf_get_u32(frame->in, 2, 1);
	*in = flip_u32(buf_get_u32(frame->in, BDM8XX_HEADER_BITS, data_bits), data_bits);

	LOG_DEBUG_IO("type %d out 0x%08" PRIx32 " ready %d status %d in 0x%08" PRIx32,
		frame->type, frame->out, ready, *status, *in);

	return ready;
}

/* Send one frame when the port is ready */
static int bdm8xx_transfer(enum bdm8xx_frame_type type, uint32_t out,
	enum bdm8xx_status *status, uint32_t *in)
{
	struct bdm8xx_frame frame = { .type = type, .out = out };

	int retval = bdm8xx_wait_ready();
	if (retval != ERROR_OK)
		return retval;

	bdm8xx_queue_frame(&frame);
	retval = bdm8xx_run();
	if (retval != ERROR_OK)
		return retval;

	if (!bdm8xx_get_answer(&frame, status, in)) {
		LOG_ERROR("Lost synchronization with the debug port");
		return ERROR_FAIL;
	}

	return ERROR_OK;
}

int bdm8xx_sync(bool *frozen)
{
	assert(adapter_driver->bdm8xx_ops);

	/* The target may have been reset or switched off in the meantime */
	bdm8xx_ready = false;

	for (unsigned int i = 0; i < BDM8XX_SYNC_RETRIES; i++) {
		enum bdm8xx_status status;
		uint32_t in;

		int retval = bdm8xx_transfer(BDM8XX_FRAME_COMMAND, BDM8XX_COMMAND_NOP,
			&status, &in);
		if (retval != ERROR_OK)
			return retval;

		/* The trailing ones tell a real answer from a pin stuck low */
		if (status == BDM8XX_STATUS_NULL &&
				(in & BDM8XX_ANSWER_ONES) == BDM8XX_ANSWER_ONES) {
			*frozen = in & BDM8XX_ANSWER_FREEZE;
			return ERROR_OK;
		}
	}

	LOG_DEBUG("no valid answer from the port");
	return ERROR_FAIL;
}

int bdm8xx_port_command(uint8_t command)
{
	enum bdm8xx_status status;
	uint32_t in;
	bool frozen;

	/* A command is ignored while the port reports an error */
	int retval = bdm8xx_sync(&frozen);
	if (retval != ERROR_OK)
		return retval;

	return bdm8xx_transfer(BDM8XX_FRAME_COMMAND, command, &status, &in);
}

static void bdm8xx_log_error(enum bdm8xx_status status)
{
	switch (status) {
	case BDM8XX_STATUS_EXCEPTION:
		LOG_ERROR("Exception in debug mode, the cause is in ICR (SPR 148)");
		break;
	case BDM8XX_STATUS_SEQ_ERROR:
		LOG_ERROR("Sequencing error, is the core in debug mode?");
		break;
	default:
		LOG_ERROR("Unexpected answer from the debug port");
		break;
	}
}

/* Send one frame that is part of an operation in debug mode */
static int bdm8xx_send(enum bdm8xx_frame_type type, uint32_t out,
	enum bdm8xx_status expected, uint32_t *in)
{
	enum bdm8xx_status status;
	uint32_t value;
	bool frozen;

	int retval = bdm8xx_transfer(type, out, &status, &value);
	if (retval != ERROR_OK)
		return retval;

	if (status == expected) {
		if (in)
			*in = value;
		return ERROR_OK;
	}

	bdm8xx_log_error(status);

	/* Frames are ignored until all the errors have been reported */
	bdm8xx_sync(&frozen);
	return ERROR_FAIL;
}

/* Send the frames one by one, each of them when the port is ready */
static int bdm8xx_send_frames(const struct bdm8xx_frame *frames, unsigned int count)
{
	for (unsigned int i = 0; i < count; i++) {
		int retval = bdm8xx_send(frames[i].type, frames[i].out,
			frames[i].expected, frames[i].value);
		if (retval != ERROR_OK)
			return retval;
	}

	return ERROR_OK;
}

/* Get the core back to waiting for an instruction, with no error pending */
static int bdm8xx_recover(void)
{
	enum bdm8xx_status status;
	uint32_t in;
	bool frozen;

	/* If the core waits for data, this ends the wait with a sequencing error */
	int retval = bdm8xx_transfer(BDM8XX_FRAME_INSN, PPC_NOP, &status, &in);
	if (retval != ERROR_OK)
		return retval;

	return bdm8xx_sync(&frozen);
}

/*
 * Send all the frames at once. Return ERROR_WAIT if the port was not ready for
 * one of them; it is not known if that frame and the following ones have been
 * executed. On any error the index of the first wrong answer is in failed.
 */
static int bdm8xx_queue_frames(struct bdm8xx_frame *frames, unsigned int count,
	unsigned int *failed)
{
	*failed = 0;

	int retval = bdm8xx_wait_ready();
	if (retval != ERROR_OK)
		return retval;

	for (unsigned int i = 0; i < count; i++)
		bdm8xx_queue_frame(&frames[i]);

	retval = bdm8xx_run();
	if (retval != ERROR_OK)
		return retval;

	for (unsigned int i = 0; i < count; i++) {
		enum bdm8xx_status status;
		uint32_t in;

		*failed = i;

		if (!bdm8xx_get_answer(&frames[i], &status, &in)) {
			LOG_DEBUG("the port was not ready for the frame %u of %u", i, count);
			retval = bdm8xx_recover();
			return retval != ERROR_OK ? retval : ERROR_WAIT;
		}

		if (status != frames[i].expected) {
			bdm8xx_log_error(status);
			bdm8xx_recover();
			return ERROR_FAIL;
		}

		if (frames[i].value)
			*frames[i].value = in;
	}

	return ERROR_OK;
}

/* Send a sequence that can be repeated from the beginning without side effects */
static int bdm8xx_run_frames(struct bdm8xx_frame *frames, unsigned int count)
{
	unsigned int failed;

	assert(adapter_driver->bdm8xx_ops);

	int retval = bdm8xx_queue_frames(frames, count, &failed);
	if (retval == ERROR_WAIT)
		retval = bdm8xx_send_frames(frames, count);

	return retval;
}

int bdm8xx_exec(uint32_t insn)
{
	assert(adapter_driver->bdm8xx_ops);

	int retval = bdm8xx_send(BDM8XX_FRAME_INSN, insn, BDM8XX_STATUS_NULL, NULL);
	if (retval != ERROR_OK)
		return retval;

	return bdm8xx_send(BDM8XX_FRAME_INSN, PPC_NOP, BDM8XX_STATUS_NULL, NULL);
}

int bdm8xx_read_gpr(unsigned int num, uint32_t *value)
{
	struct bdm8xx_frame frames[] = {
		bdm8xx_insn(PPC_MTSPR(SPR_DPDR, num)),
		bdm8xx_insn_get(PPC_NOP, value),
	};

	return bdm8xx_run_frames(frames, ARRAY_SIZE(frames));
}

int bdm8xx_write_gpr(unsigned int num, uint32_t value)
{
	struct bdm8xx_frame frames[] = {
		bdm8xx_insn(PPC_MFSPR(num, SPR_DPDR)),
		bdm8xx_data(value),
		bdm8xx_insn(PPC_NOP),
	};

	return bdm8xx_run_frames(frames, ARRAY_SIZE(frames));
}

int bdm8xx_exec_get(uint32_t insn, uint32_t *value)
{
	uint32_t r0;

	int retval = bdm8xx_read_gpr(0, &r0);
	if (retval != ERROR_OK)
		return retval;

	retval = bdm8xx_exec(insn);
	if (retval == ERROR_OK)
		retval = bdm8xx_read_gpr(0, value);

	int retval2 = bdm8xx_write_gpr(0, r0);
	return retval != ERROR_OK ? retval : retval2;
}

int bdm8xx_exec_set(uint32_t insn, uint32_t value)
{
	uint32_t r0;

	int retval = bdm8xx_read_gpr(0, &r0);
	if (retval != ERROR_OK)
		return retval;

	retval = bdm8xx_write_gpr(0, value);
	if (retval == ERROR_OK)
		retval = bdm8xx_exec(insn);

	int retval2 = bdm8xx_write_gpr(0, r0);
	return retval != ERROR_OK ? retval : retval2;
}

int bdm8xx_read_spr(unsigned int num, uint32_t *value)
{
	return bdm8xx_exec_get(PPC_MFSPR(0, num), value);
}

int bdm8xx_write_spr(unsigned int num, uint32_t value)
{
	return bdm8xx_exec_set(PPC_MTSPR(num, 0), value);
}

int bdm8xx_resume(void)
{
	bool frozen;

	assert(adapter_driver->bdm8xx_ops);

	int retval = bdm8xx_send(BDM8XX_FRAME_INSN, PPC_RFI, BDM8XX_STATUS_NULL, NULL);
	if (retval != ERROR_OK)
		return retval;

	/* The next answer can still have the freeze bit of before the "rfi" */
	return bdm8xx_sync(&frozen);
}

static int bdm8xx_save_r0_r1(uint32_t *regs)
{
	int retval = bdm8xx_read_gpr(0, &regs[0]);
	if (retval != ERROR_OK)
		return retval;

	return bdm8xx_read_gpr(1, &regs[1]);
}

static int bdm8xx_restore_r0_r1(const uint32_t *regs)
{
	int retval = bdm8xx_write_gpr(0, regs[0]);
	int retval2 = bdm8xx_write_gpr(1, regs[1]);

	return retval != ERROR_OK ? retval : retval2;
}

/* Number of units, from the address on, that can be accessed in one block */
static unsigned int bdm8xx_block_units(uint32_t address, uint32_t size, uint32_t count)
{
	uint32_t units = (BDM8XX_BLOCK_SIZE - address % BDM8XX_BLOCK_SIZE) / size;

	units = MIN(units, BDM8XX_BLOCK_UNITS_MAX);

	return MIN(units, count);
}

/*
 * Read a block, with r1 at the unit before it. The data of each unit comes out
 * during the frame that follows its "mtspr DPDR".
 */
static int bdm8xx_read_block(struct bdm8xx_frame *frames, uint32_t address,
	uint32_t size, unsigned int units, uint32_t *values)
{
	unsigned int op = size == 4 ? PPC_OP_LWZU : size == 2 ? PPC_OP_LHZU : PPC_OP_LBZU;
	const unsigned int count = BDM8XX_READ_FRAMES * units + 1;
	const unsigned int first = BDM8XX_READ_FRAMES + 1;
	unsigned int failed;

	for (unsigned int i = 0; i <= units; i++) {
		struct bdm8xx_frame *frame = &frames[BDM8XX_READ_FRAMES * i];
		uint32_t insn = i < units ? PPC_UPDATE_R0_R1(op, size) : PPC_NOP;

		frame[0] = i > 0 ? bdm8xx_insn_get(insn, &values[i - 1]) : bdm8xx_insn(insn);
		if (i < units)
			frame[1] = bdm8xx_insn(PPC_MTSPR(SPR_DPDR, 0));
	}

	/* If nothing answers at this address, find it out before the others */
	int retval = bdm8xx_send_frames(frames, first);
	if (retval != ERROR_OK || count == first)
		return retval;

	retval = bdm8xx_queue_frames(&frames[first], count - first, &failed);
	if (retval != ERROR_WAIT)
		return retval;

	/* Go on from the first unit without data */
	unsigned int done = (first + failed - 1) / BDM8XX_READ_FRAMES;
	unsigned int next = BDM8XX_READ_FRAMES * done;

	retval = bdm8xx_write_gpr(1, address + done * size - size);
	if (retval != ERROR_OK)
		return retval;

	/* There is no data from the unit before */
	frames[next] = bdm8xx_insn(frames[next].out);

	return bdm8xx_send_frames(&frames[next], count - next);
}

int bdm8xx_read_mem(uint32_t address, uint32_t size, uint32_t count,
	uint8_t *buffer)
{
	uint32_t regs[2];

	if (count == 0)
		return ERROR_OK;

	const unsigned int units_max = MIN(count, BDM8XX_BLOCK_UNITS_MAX);
	struct bdm8xx_frame *frames = calloc(BDM8XX_READ_FRAMES * units_max + 1,
		sizeof(*frames));
	uint32_t *values = calloc(units_max, sizeof(*values));
	if (!frames || !values) {
		LOG_ERROR("Out of memory");
		free(values);
		free(frames);
		return ERROR_FAIL;
	}

	int retval = bdm8xx_save_r0_r1(regs);
	if (retval != ERROR_OK)
		goto free_buffers;

	retval = bdm8xx_write_gpr(1, address - size);

	while (count > 0 && retval == ERROR_OK) {
		unsigned int units = bdm8xx_block_units(address, size, count);

		retval = bdm8xx_read_block(frames, address, size, units, values);
		if (retval != ERROR_OK)
			break;

		for (unsigned int i = 0; i < units; i++) {
			if (size == 4)
				h_u32_to_be(buffer, values[i]);
			else if (size == 2)
				h_u16_to_be(buffer, values[i]);
			else
				*buffer = values[i];
			buffer += size;
		}

		address += units * size;
		count -= units;
		keep_alive();
	}

	int retval2 = bdm8xx_restore_r0_r1(regs);
	if (retval == ERROR_OK)
		retval = retval2;

free_buffers:
	free(values);
	free(frames);

	return retval;
}

/* Write a block, with r1 at the unit before it */
static int bdm8xx_write_block(struct bdm8xx_frame *frames, uint32_t address,
	uint32_t size, unsigned int units, const uint8_t *buffer)
{
	unsigned int op = size == 4 ? PPC_OP_STWU : size == 2 ? PPC_OP_STHU : PPC_OP_STBU;
	const unsigned int count = BDM8XX_WRITE_FRAMES * units;
	const unsigned int first = BDM8XX_WRITE_FRAMES;
	unsigned int failed;

	for (unsigned int i = 0; i < units; i++) {
		struct bdm8xx_frame *frame = &frames[BDM8XX_WRITE_FRAMES * i];
		uint32_t value;

		if (size == 4)
			value = be_to_h_u32(buffer);
		else if (size == 2)
			value = be_to_h_u16(buffer);
		else
			value = *buffer;
		buffer += size;

		frame[0] = bdm8xx_insn(PPC_MFSPR(0, SPR_DPDR));
		frame[1] = bdm8xx_data(value);
		frame[2] = bdm8xx_insn(PPC_UPDATE_R0_R1(op, size));
	}

	/*
	 * If nothing answers at this address, find it out before the others. The
	 * "sync" waits for the access and collects its result.
	 */
	int retval = bdm8xx_send_frames(frames, first);
	if (retval == ERROR_OK)
		retval = bdm8xx_exec(PPC_SYNC);
	if (retval != ERROR_OK || count == first)
		return retval;

	retval = bdm8xx_queue_frames(&frames[first], count - first, &failed);
	if (retval == ERROR_WAIT) {
		/*
		 * The unit before the one that failed is repeated too, because its
		 * result was not reported yet. The first unit is already checked.
		 */
		unsigned int done = MAX(failed / BDM8XX_WRITE_FRAMES, 1);
		unsigned int next = BDM8XX_WRITE_FRAMES * done;

		retval = bdm8xx_write_gpr(1, address + done * size - size);
		if (retval == ERROR_OK)
			retval = bdm8xx_send_frames(&frames[next], count - next);
	}
	if (retval != ERROR_OK)
		return retval;

	return bdm8xx_exec(PPC_SYNC);
}

int bdm8xx_write_mem(uint32_t address, uint32_t size, uint32_t count,
	const uint8_t *buffer)
{
	uint32_t regs[2];

	if (count == 0)
		return ERROR_OK;

	struct bdm8xx_frame *frames = calloc(MIN(count, BDM8XX_BLOCK_UNITS_MAX),
		BDM8XX_WRITE_FRAMES * sizeof(*frames));
	if (!frames) {
		LOG_ERROR("Out of memory");
		return ERROR_FAIL;
	}

	int retval = bdm8xx_save_r0_r1(regs);
	if (retval != ERROR_OK) {
		free(frames);
		return retval;
	}

	retval = bdm8xx_write_gpr(1, address - size);

	while (count > 0 && retval == ERROR_OK) {
		unsigned int units = bdm8xx_block_units(address, size, count);

		retval = bdm8xx_write_block(frames, address, size, units, buffer);

		buffer += units * size;
		address += units * size;
		count -= units;
		keep_alive();
	}

	int retval2 = bdm8xx_restore_r0_r1(regs);
	free(frames);

	return retval != ERROR_OK ? retval : retval2;
}

int bdm8xx_reset_assert(void)
{
	assert(adapter_driver->bdm8xx_ops);

	if (!(jtag_get_reset_config() & RESET_HAS_SRST)) {
		LOG_ERROR("Debug mode can only be enabled by a reset, but srst is not configured");
		return ERROR_FAIL;
	}

	/*
	 * DSCK high while SRESET is negated enables debug mode; still high after
	 * that, it stops the core at once. DSDI low selects the clocked mode.
	 */
	int retval = adapter_driver->bdm8xx_ops->set_pins(true, false);
	if (retval != ERROR_OK)
		return retval;

	return adapter_assert_reset();
}

int bdm8xx_reset_deassert(void)
{
	bool frozen;

	assert(adapter_driver->bdm8xx_ops);

	jtag_sleep(BDM8XX_RESET_HOLD_MS * 1000);
	int retval = adapter_deassert_reset();

	/* The target extends the reset by itself, don't touch DSCK too early */
	jtag_sleep(BDM8XX_RESET_HOLD_MS * 1000);
	int retval2 = adapter_driver->bdm8xx_ops->set_pins(false, false);
	if (retval == ERROR_OK)
		retval = retval2;
	if (retval != ERROR_OK)
		return retval;

	retval = bdm8xx_sync(&frozen);
	if (retval != ERROR_OK) {
		LOG_ERROR("The debug port doesn't answer after reset");
		return retval;
	}

	if (!frozen) {
		LOG_ERROR("The core didn't enter debug mode after reset");
		return ERROR_FAIL;
	}

	return ERROR_OK;
}

COMMAND_HANDLER(handle_bdm8xx_newtap_command)
{
	/* There is no scan chain, but the target needs a virtual TAP */
	if (CMD_ARGC != 2)
		return ERROR_COMMAND_SYNTAX_ERROR;

	struct jtag_tap *tap = calloc(1, sizeof(*tap));
	if (!tap) {
		LOG_ERROR("Out of memory");
		return ERROR_FAIL;
	}

	tap->chip = strdup(CMD_ARGV[0]);
	tap->tapname = strdup(CMD_ARGV[1]);
	tap->dotted_name = alloc_printf("%s.%s", CMD_ARGV[0], CMD_ARGV[1]);
	if (!tap->chip || !tap->tapname || !tap->dotted_name) {
		LOG_ERROR("Out of memory");
		free(tap->dotted_name);
		free(tap->tapname);
		free(tap->chip);
		free(tap);
		return ERROR_FAIL;
	}

	tap->enabled = true;
	jtag_tap_init(tap);

	return ERROR_OK;
}

COMMAND_HANDLER(handle_bdm8xx_status_command)
{
	bool frozen;

	if (CMD_ARGC != 0)
		return ERROR_COMMAND_SYNTAX_ERROR;

	int retval = bdm8xx_sync(&frozen);
	if (retval == ERROR_TIMEOUT_REACHED)
		command_print(CMD, "not ready, DSDO is high");
	else if (retval != ERROR_OK)
		command_print(CMD, "no valid answer");
	else
		command_print(CMD, "%s", frozen ? "debug mode" : "running");

	return retval;
}

COMMAND_HANDLER(handle_bdm8xx_reset_halt_command)
{
	if (CMD_ARGC != 0)
		return ERROR_COMMAND_SYNTAX_ERROR;

	int retval = bdm8xx_reset_assert();
	int retval2 = bdm8xx_reset_deassert();

	return retval != ERROR_OK ? retval : retval2;
}

COMMAND_HANDLER(handle_bdm8xx_read_gpr_command)
{
	unsigned int num;
	uint32_t value;

	if (CMD_ARGC != 1)
		return ERROR_COMMAND_SYNTAX_ERROR;

	COMMAND_PARSE_NUMBER(uint, CMD_ARGV[0], num);
	if (num > 31)
		return ERROR_COMMAND_ARGUMENT_INVALID;

	int retval = bdm8xx_read_gpr(num, &value);
	if (retval == ERROR_OK)
		command_print(CMD, "0x%08" PRIx32, value);

	return retval;
}

COMMAND_HANDLER(handle_bdm8xx_read_spr_command)
{
	unsigned int num;
	uint32_t value;

	if (CMD_ARGC != 1)
		return ERROR_COMMAND_SYNTAX_ERROR;

	COMMAND_PARSE_NUMBER(uint, CMD_ARGV[0], num);
	if (num > 1023)
		return ERROR_COMMAND_ARGUMENT_INVALID;

	int retval = bdm8xx_read_spr(num, &value);
	if (retval == ERROR_OK)
		command_print(CMD, "0x%08" PRIx32, value);

	return retval;
}

COMMAND_HANDLER(handle_bdm8xx_write_spr_command)
{
	unsigned int num;
	uint32_t value;

	if (CMD_ARGC != 2)
		return ERROR_COMMAND_SYNTAX_ERROR;

	COMMAND_PARSE_NUMBER(uint, CMD_ARGV[0], num);
	COMMAND_PARSE_NUMBER(u32, CMD_ARGV[1], value);
	if (num > 1023)
		return ERROR_COMMAND_ARGUMENT_INVALID;

	return bdm8xx_write_spr(num, value);
}

COMMAND_HANDLER(handle_bdm8xx_read_mem32_command)
{
	uint32_t address;
	uint32_t count = 1;

	if (CMD_ARGC < 1 || CMD_ARGC > 2)
		return ERROR_COMMAND_SYNTAX_ERROR;

	COMMAND_PARSE_NUMBER(u32, CMD_ARGV[0], address);
	if (CMD_ARGC == 2)
		COMMAND_PARSE_NUMBER(u32, CMD_ARGV[1], count);
	if (address & 3 || count == 0)
		return ERROR_COMMAND_ARGUMENT_INVALID;

	uint8_t *buffer = calloc(count, 4);
	if (!buffer) {
		LOG_ERROR("Out of memory");
		return ERROR_FAIL;
	}

	int retval = bdm8xx_read_mem(address, 4, count, buffer);
	if (retval == ERROR_OK)
		for (uint32_t i = 0; i < count; i++)
			command_print(CMD, "0x%08" PRIx32, be_to_h_u32(buffer + 4 * i));

	free(buffer);
	return retval;
}

COMMAND_HANDLER(handle_bdm8xx_write_mem32_command)
{
	uint32_t address, value;

	if (CMD_ARGC != 2)
		return ERROR_COMMAND_SYNTAX_ERROR;

	COMMAND_PARSE_NUMBER(u32, CMD_ARGV[0], address);
	COMMAND_PARSE_NUMBER(u32, CMD_ARGV[1], value);
	if (address & 3)
		return ERROR_COMMAND_ARGUMENT_INVALID;

	uint8_t buffer[4];
	h_u32_to_be(buffer, value);

	return bdm8xx_write_mem(address, 4, 1, buffer);
}

static const struct command_registration bdm8xx_transport_subcommand_handlers[] = {
	{
		.name = "newtap",
		.handler = handle_bdm8xx_newtap_command,
		.mode = COMMAND_CONFIG,
		.help = "Create a new TAP instance named basename.tap_type, "
				"and appends it to the scan chain.",
		.usage = "basename tap_type",
	},
	{
		.name = "status",
		.handler = handle_bdm8xx_status_command,
		.mode = COMMAND_EXEC,
		.help = "Check the debug port and tell if the core is in debug mode.",
		.usage = "",
	},
	{
		.name = "reset_halt",
		.handler = handle_bdm8xx_reset_halt_command,
		.mode = COMMAND_EXEC,
		.help = "Hard reset the target and stop it in debug mode "
				"before the first instruction.",
		.usage = "",
	},
	{
		.name = "read_gpr",
		.handler = handle_bdm8xx_read_gpr_command,
		.mode = COMMAND_EXEC,
		.help = "Read a general purpose register.",
		.usage = "number",
	},
	{
		.name = "read_spr",
		.handler = handle_bdm8xx_read_spr_command,
		.mode = COMMAND_EXEC,
		.help = "Read a special purpose register.",
		.usage = "number",
	},
	{
		.name = "write_spr",
		.handler = handle_bdm8xx_write_spr_command,
		.mode = COMMAND_EXEC,
		.help = "Write a special purpose register.",
		.usage = "number value",
	},
	{
		.name = "read_mem32",
		.handler = handle_bdm8xx_read_mem32_command,
		.mode = COMMAND_EXEC,
		.help = "Read 32 bit words from memory.",
		.usage = "address [count]",
	},
	{
		.name = "write_mem32",
		.handler = handle_bdm8xx_write_mem32_command,
		.mode = COMMAND_EXEC,
		.help = "Write a 32 bit word to memory.",
		.usage = "address value",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration bdm8xx_transport_command_handlers[] = {
	{
		.name = "bdm8xx",
		.mode = COMMAND_ANY,
		.help = "MPC8xx debug port actions",
		.usage = "",
		.chain = bdm8xx_transport_subcommand_handlers,
	},
	COMMAND_REGISTRATION_DONE
};

static int bdm8xx_transport_select(struct command_context *cmd_ctx)
{
	LOG_DEBUG(__func__);

	return register_commands(cmd_ctx, NULL, bdm8xx_transport_command_handlers);
}

static int bdm8xx_transport_init(struct command_context *cmd_ctx)
{
	bool frozen;

	LOG_DEBUG(__func__);

	int retval = adapter_deassert_reset();
	if (retval != ERROR_OK)
		return retval;

	/* A target without power or without debug mode enabled is not an error */
	if (bdm8xx_sync(&frozen) != ERROR_OK)
		LOG_WARNING("The MPC8xx debug port doesn't answer, check power and wiring");
	else
		LOG_INFO("MPC8xx debug port found, the core is %s",
			frozen ? "in debug mode" : "running");

	return ERROR_OK;
}

static struct transport bdm8xx_transport = {
	.id = TRANSPORT_BDM8XX,
	.select = bdm8xx_transport_select,
	.init = bdm8xx_transport_init,
};

static void bdm8xx_constructor(void) __attribute__ ((constructor));
static void bdm8xx_constructor(void)
{
	transport_register(&bdm8xx_transport);
}

bool transport_is_bdm8xx(void)
{
	return get_current_transport() == &bdm8xx_transport;
}
