/* SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * @file
 * This file implements support for the development port of the Motorola /
 * Freescale / NXP MPC8xx PowerPC family, commonly known as BDM (Background
 * Debug Mode).
 */

#ifndef OPENOCD_JTAG_BDM8XX_H
#define OPENOCD_JTAG_BDM8XX_H

#include <stdbool.h>
#include <stdint.h>

/** Pin level operations provided by the adapter driver. */
struct bdm8xx_driver {
	/**
	 * Drive DSCK and DSDI to a static level. The target samples both of them
	 * around the negation of SRESET to enable debug mode and to select the
	 * clock mode.
	 *
	 * @param dsck Level of DSCK.
	 * @param dsdi Level of DSDI.
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*set_pins)(bool dsck, bool dsdi);

	/**
	 * Queue a shift of data through the port. DSCK idles low; DSDI is set up
	 * while DSCK is low and DSDO is sampled on the rising edge of DSCK. DSCK
	 * and DSDI are left low. Errors are reported by run().
	 *
	 * @param out Data for DSDI, bit n of the buffer is the n-th bit sent. The
	 *	buffer can be reused at once.
	 * @param in Data from DSDO, in the same order. Valid only after run().
	 * @param num_bits Number of bits to shift.
	 * @param idle_us Minimum time without clock after the last bit, in us.
	 */
	void (*shift)(const uint8_t *out, uint8_t *in, unsigned int num_bits,
		unsigned int idle_us);

	/**
	 * Execute the queued shifts, if any, then sample DSDO without clocking the
	 * port. Low level means "ready".
	 *
	 * @param dsdo On return, level of DSDO.
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*run)(bool *dsdo);
};

/**
 * Clear any pending status and check that the port answers.
 *
 * @param frozen On return, true if the core is in debug mode.
 * @return ERROR_OK on success, else a fault code.
 */
int bdm8xx_sync(bool *frozen);

/* Port commands, valid also while the core is running */
#define BDM8XX_COMMAND_NOP              0x00
#define BDM8XX_COMMAND_NEGATE_BREAK     0x1f
#define BDM8XX_COMMAND_MASKABLE_BREAK   0x3f
#define BDM8XX_COMMAND_NONMASKABLE_BREAK 0x7f

/** Send a command to the port. */
int bdm8xx_port_command(uint8_t command);

/**
 * Assert the hard reset of the target.
 *
 * @return ERROR_OK on success, else a fault code.
 */
int bdm8xx_reset_assert(void);

/**
 * Release the hard reset with debug mode enabled. The core stops in debug mode
 * before it fetches the reset vector.
 *
 * @return ERROR_OK on success, else a fault code.
 */
int bdm8xx_reset_deassert(void);

/*
 * The functions below require the core to be in debug mode. Core registers used
 * internally are saved and restored.
 */

/** Execute one instruction that doesn't exchange data with the port. */
int bdm8xx_exec(uint32_t insn);

/** Execute one instruction and get the value it leaves in r0. */
int bdm8xx_exec_get(uint32_t insn, uint32_t *value);

/** Execute one instruction with a value in r0. */
int bdm8xx_exec_set(uint32_t insn, uint32_t value);

/** Execute "rfi" to leave debug mode. */
int bdm8xx_resume(void);

int bdm8xx_read_gpr(unsigned int num, uint32_t *value);
int bdm8xx_write_gpr(unsigned int num, uint32_t value);
int bdm8xx_read_spr(unsigned int num, uint32_t *value);
int bdm8xx_write_spr(unsigned int num, uint32_t value);

/**
 * Read target memory.
 *
 * @param address Start address, aligned to size.
 * @param size Bytes in each data unit, 1, 2 or 4.
 * @param count Number of units (size units, not bytes) to read.
 * @param buffer Data buffer, in target (big endian) byte order.
 * @return ERROR_OK on success, else a fault code.
 */
int bdm8xx_read_mem(uint32_t address, uint32_t size, uint32_t count,
	uint8_t *buffer);

/** Write target memory, see bdm8xx_read_mem() for the parameters. */
int bdm8xx_write_mem(uint32_t address, uint32_t size, uint32_t count,
	const uint8_t *buffer);

#endif /* OPENOCD_JTAG_BDM8XX_H */
