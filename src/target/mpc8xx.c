// SPDX-License-Identifier: GPL-2.0-or-later

/*
 * Motorola / Freescale / NXP MPC8xx PowerPC core, debugged through its
 * development port (BDM). See the chapter "Development Support" of
 * https://www.nxp.com/docs/en/user-guide/MPC821UM.pdf
 *
 * Debug mode can only be enabled while the target is reset, so a target that
 * was started without the debugger can't be halted.
 *
 * On entry to debug mode the core saves PC and MSR in SRR0 and SRR1, like it
 * does for an exception; the values these registers had before are lost.
 *
 * The core runs with the MMU off in debug mode, so its accesses are physical.
 * Addresses of the program are translated here, with the entries that are in
 * the TLBs. The layout of the page tables belongs to the operating system, an
 * address that is only there can't be translated.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "algorithm.h"
#include "breakpoints.h"
#include "register.h"
#include "target.h"
#include "target_type.h"
#include <helper/binarybuffer.h>
#include <helper/command.h>
#include <helper/log.h>
#include <helper/time_support.h>
#include <jtag/bdm8xx.h>
#include <jtag/jtag.h>
#include <transport/transport.h>

#define SPR_XER                 1
#define SPR_LR                  8
#define SPR_CTR                 9
#define SPR_DSISR               18
#define SPR_DAR                 19
#define SPR_DEC                 22
#define SPR_SRR0                26
#define SPR_SRR1                27
#define SPR_CMPA                144
#define SPR_ICR                 148
#define SPR_DER                 149
#define SPR_CMPE                152
#define SPR_LCTRL1              156
#define SPR_LCTRL2              157
#define SPR_ICTRL               158
#define SPR_BAR                 159
#define SPR_SPRG0               272
#define SPR_PVR                 287
#define SPR_IC_CST              560
#define SPR_IMMR                638
#define SPR_MI_CTR              784
#define SPR_MD_CTR              792
#define SPR_M_CASID             793
#define SPR_MI_DBCAM            816
#define SPR_MD_DBCAM            824

#define PPC_MFCR_R0             0x7c000026
#define PPC_MTCR_R0             0x7c0ff120
#define PPC_MFMSR_R0            0x7c0000a6
#define PPC_EIEIO               0x7c0006ac

#define MSR_RI                  0x00000002
#define MSR_DR                  0x00000010
#define MSR_IR                  0x00000020
#define MSR_IP                  0x00000040
#define MSR_SE                  0x00000400
#define MSR_ME                  0x00001000

#define ICR_TR                  0x00020000
#define ICR_LBRK                0x00000008
#define ICR_IBRK                0x00000004
#define ICR_EBRK                0x00000002
#define ICR_DPI                 0x00000001

/* Compare types and access types of the comparators E (0) and F (1) */
#define LCTRL1_CT(n, type)      ((uint32_t)(type) << (29 - 3 * (n)))
#define LCTRL1_CT_EQUAL         4
#define LCTRL1_CT_LESS          5
#define LCTRL1_CT_GREATER       6
#define LCTRL1_CRW(n, type)     ((uint32_t)(type) << (18 - 2 * (n)))
#define LCTRL1_CRW_READ         2
#define LCTRL1_CRW_WRITE        3

/* Load/store watchpoint 0: selection of the address match */
#define LCTRL2_LW0EN            0x80000000
#define LCTRL2_LW0LA(match)     ((uint32_t)(match) << 26)
#define LCTRL2_LA_E             0
#define LCTRL2_LA_F             1
#define LCTRL2_LA_E_AND_F       2
#define LCTRL2_LA_E_OR_F        3
#define LCTRL2_LW0LADC          0x02000000
/* Recognize breakpoints also when MSR[RI] is zero */
#define LCTRL2_BRKNOMSK         0x00000800
/* Load/store watchpoint 0 is a breakpoint */
#define LCTRL2_SLW0EN           0x00000002

/* Serialization and show cycles, this belongs to the user */
#define ICTRL_ISCT_SER_MASK     0x00000007

/* Every event stops the core, none is an exception for the program */
#define DER_ALL                 0x73e67c0f

#define IC_CST_ENABLED          0x80000000
/* Commands */
#define IC_CST_ENABLE           0x02000000
#define IC_CST_DISABLE          0x04000000
#define IC_CST_UNLOCK_ALL       0x0a000000
#define IC_CST_INVALIDATE_ALL   0x0c000000

/* Index of the TLB entry to access, in MI_CTR and MD_CTR */
#define MMU_CTR_INDEX(n)        ((uint32_t)(n) << 8)
#define MMU_CTR_INDEX_MASK      0x00001f00

/* Some members of the family have less entries, the index wraps then */
#define MPC8XX_NUM_TLB_ENTRIES  32

#define MPC8XX_NUM_BREAKPOINTS  4
#define MPC8XX_NUM_WATCHPOINTS  2

#define MPC8XX_HALT_TIMEOUT_MS  50
#define MPC8XX_STEP_TIMEOUT_MS  500

enum mpc8xx_reg_kind {
	MPC8XX_REG_GPR,
	MPC8XX_REG_SPR,
	MPC8XX_REG_CR,
};

enum mpc8xx_reg_num {
	/* 0 .. 31 are the general purpose registers */
	MPC8XX_PC = 32,
	MPC8XX_MSR,
	MPC8XX_CR,
	MPC8XX_LR,
	MPC8XX_CTR,
	MPC8XX_XER,
	MPC8XX_NUM_CORE_REGS,

	MPC8XX_DSISR = MPC8XX_NUM_CORE_REGS,
	MPC8XX_DAR,
	MPC8XX_DEC,
	MPC8XX_SPRG0,
	MPC8XX_SPRG1,
	MPC8XX_SPRG2,
	MPC8XX_SPRG3,
	MPC8XX_IMMR,
	MPC8XX_NUM_REGS,
};

static const struct {
	const char *name;
	enum mpc8xx_reg_kind kind;
	unsigned int spr;
	enum reg_type type;
} mpc8xx_special_regs[] = {
	/* in the order of enum mpc8xx_reg_num */
	{ "pc",    MPC8XX_REG_SPR, SPR_SRR0,      REG_TYPE_CODE_PTR },
	{ "msr",   MPC8XX_REG_SPR, SPR_SRR1,      REG_TYPE_UINT32   },
	{ "cr",    MPC8XX_REG_CR,  0,             REG_TYPE_UINT32   },
	{ "lr",    MPC8XX_REG_SPR, SPR_LR,        REG_TYPE_CODE_PTR },
	{ "ctr",   MPC8XX_REG_SPR, SPR_CTR,       REG_TYPE_UINT32   },
	{ "xer",   MPC8XX_REG_SPR, SPR_XER,       REG_TYPE_UINT32   },
	{ "dsisr", MPC8XX_REG_SPR, SPR_DSISR,     REG_TYPE_UINT32   },
	{ "dar",   MPC8XX_REG_SPR, SPR_DAR,       REG_TYPE_DATA_PTR },
	{ "dec",   MPC8XX_REG_SPR, SPR_DEC,       REG_TYPE_UINT32   },
	{ "sprg0", MPC8XX_REG_SPR, SPR_SPRG0,     REG_TYPE_UINT32   },
	{ "sprg1", MPC8XX_REG_SPR, SPR_SPRG0 + 1, REG_TYPE_UINT32   },
	{ "sprg2", MPC8XX_REG_SPR, SPR_SPRG0 + 2, REG_TYPE_UINT32   },
	{ "sprg3", MPC8XX_REG_SPR, SPR_SPRG0 + 3, REG_TYPE_UINT32   },
	{ "immr",  MPC8XX_REG_SPR, SPR_IMMR,      REG_TYPE_UINT32   },
};

struct mpc8xx_reg {
	struct target *target;
	enum mpc8xx_reg_kind kind;
	/* number of the GPR or of the SPR */
	unsigned int num;
	char name[4];
	struct reg_data_type data_type;
	uint8_t value[4];
};

struct mpc8xx_common {
	struct reg_cache *core_cache;
	struct mpc8xx_reg regs[MPC8XX_NUM_REGS];
	struct breakpoint *breakpoints[MPC8XX_NUM_BREAKPOINTS];
	/* By address comparator, a watchpoint can take both */
	struct watchpoint *watchpoints[MPC8XX_NUM_WATCHPOINTS];
	/* Address of the access that hit a watchpoint */
	uint32_t hit_address;
	/* The entries of the instruction and data TLB found last */
	unsigned int tlb_hint[2];

	/* The last reset was done with debug mode enabled */
	bool debug_enabled;
	/* The core is still at the reset vector */
	bool at_reset;
	/* The instruction cache can be stale */
	bool memory_written;
};

struct mpc8xx_tlb_entry {
	uint32_t address;
	uint32_t physical;
	/* Page size, 0 if the entry is not valid */
	uint32_t size;
	/* Valid quarters of the page, bit 3 is the first one */
	uint8_t subpages;
	uint8_t asid;
	bool shared;
	bool cache_inhibited;
};

static struct reg_feature mpc8xx_feature_core = {
	.name = "org.gnu.gdb.power.core",
};

static struct reg_feature mpc8xx_feature_spr = {
	.name = "org.openocd.mpc8xx.spr",
};

static struct mpc8xx_common *target_to_mpc8xx(struct target *target)
{
	return target->arch_info;
}

static int mpc8xx_read_reg(struct target *target, unsigned int num)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	struct mpc8xx_reg *info = &mpc8xx->regs[num];
	uint32_t value;
	int retval;

	switch (info->kind) {
	case MPC8XX_REG_GPR:
		retval = bdm8xx_read_gpr(info->num, &value);
		break;
	case MPC8XX_REG_CR:
		retval = bdm8xx_exec_get(PPC_MFCR_R0, &value);
		break;
	default:
		retval = bdm8xx_read_spr(info->num, &value);
		break;
	}
	if (retval != ERROR_OK)
		return retval;

	buf_set_u32(info->value, 0, 32, value);
	mpc8xx->core_cache->reg_list[num].valid = true;
	mpc8xx->core_cache->reg_list[num].dirty = false;

	return ERROR_OK;
}

/* Registers are written at once, there are never dirty values in the cache */
static int mpc8xx_write_reg(struct target *target, unsigned int num, uint32_t value)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	struct mpc8xx_reg *info = &mpc8xx->regs[num];
	int retval;

	switch (info->kind) {
	case MPC8XX_REG_GPR:
		retval = bdm8xx_write_gpr(info->num, value);
		break;
	case MPC8XX_REG_CR:
		retval = bdm8xx_exec_set(PPC_MTCR_R0, value);
		break;
	default:
		retval = bdm8xx_write_spr(info->num, value);
		break;
	}
	if (retval != ERROR_OK) {
		mpc8xx->core_cache->reg_list[num].valid = false;
		return retval;
	}

	buf_set_u32(info->value, 0, 32, value);
	mpc8xx->core_cache->reg_list[num].valid = true;
	mpc8xx->core_cache->reg_list[num].dirty = false;

	return ERROR_OK;
}

static uint32_t mpc8xx_cached_reg(struct target *target, unsigned int num)
{
	return buf_get_u32(target_to_mpc8xx(target)->regs[num].value, 0, 32);
}

static int mpc8xx_get_core_reg(struct reg *reg)
{
	struct mpc8xx_reg *info = reg->arch_info;

	if (info->target->state != TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;

	/* The core may have the values of the debugger, see mpc8xx_debug_entry() */
	if ((reg->number == MPC8XX_DAR || reg->number == MPC8XX_DSISR) && reg->valid)
		return ERROR_OK;

	return mpc8xx_read_reg(info->target, reg->number);
}

static int mpc8xx_set_core_reg(struct reg *reg, uint8_t *buf)
{
	struct mpc8xx_reg *info = reg->arch_info;

	if (info->target->state != TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;

	return mpc8xx_write_reg(info->target, reg->number, buf_get_u32(buf, 0, 32));
}

static const struct reg_arch_type mpc8xx_reg_type = {
	.get = mpc8xx_get_core_reg,
	.set = mpc8xx_set_core_reg,
};

static enum target_debug_reason mpc8xx_debug_reason(uint32_t icr)
{
	if (icr & ICR_IBRK)
		return DBG_REASON_BREAKPOINT;
	if (icr & ICR_LBRK)
		return DBG_REASON_WATCHPOINT;
	if (icr & (ICR_EBRK | ICR_DPI))
		return DBG_REASON_DBGRQ;
	if (icr & ICR_TR)
		return DBG_REASON_SINGLESTEP;
	if (icr)
		return DBG_REASON_EXC_CATCH;
	return DBG_REASON_UNDEFINED;
}

/* The core is in debug mode, get its state */
static int mpc8xx_debug_entry(struct target *target)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	uint32_t icr;

	/* Withdraw the request that may have stopped the core */
	int retval = bdm8xx_port_command(BDM8XX_COMMAND_NEGATE_BREAK);
	if (retval != ERROR_OK)
		return retval;

	register_cache_invalidate(mpc8xx->core_cache);
	mpc8xx->debug_enabled = true;

	/* An error in the accesses done by the debugger changes these two */
	retval = mpc8xx_read_reg(target, MPC8XX_DAR);
	if (retval != ERROR_OK)
		return retval;
	retval = mpc8xx_read_reg(target, MPC8XX_DSISR);
	if (retval != ERROR_OK)
		return retval;

	/* This also clears ICR */
	retval = bdm8xx_read_spr(SPR_ICR, &icr);
	if (retval != ERROR_OK)
		return retval;
	target->debug_reason = mpc8xx_debug_reason(icr);

	if (icr & ICR_LBRK) {
		retval = bdm8xx_read_spr(SPR_BAR, &mpc8xx->hit_address);
		if (retval != ERROR_OK)
			return retval;
	}

	if (mpc8xx->at_reset) {
		uint32_t msr;

		/* SRR0 and SRR1 are undefined in this case */
		mpc8xx->at_reset = false;
		retval = bdm8xx_exec_get(PPC_MFMSR_R0, &msr);
		if (retval != ERROR_OK)
			return retval;
		retval = mpc8xx_write_reg(target, MPC8XX_PC,
			msr & MSR_IP ? 0xfff00100 : 0x00000100);
		if (retval != ERROR_OK)
			return retval;
		retval = mpc8xx_write_reg(target, MPC8XX_MSR, msr);
	} else {
		retval = mpc8xx_read_reg(target, MPC8XX_PC);
		if (retval != ERROR_OK)
			return retval;
		retval = mpc8xx_read_reg(target, MPC8XX_MSR);
		if (retval == ERROR_OK && mpc8xx_cached_reg(target, MPC8XX_MSR) & MSR_SE)
			retval = mpc8xx_write_reg(target, MPC8XX_MSR,
				mpc8xx_cached_reg(target, MPC8XX_MSR) & ~MSR_SE);
	}
	if (retval != ERROR_OK)
		return retval;

	LOG_TARGET_DEBUG(target, "debug entry, ICR 0x%08" PRIx32 " pc 0x%08" PRIx32,
		icr, mpc8xx_cached_reg(target, MPC8XX_PC));

	return ERROR_OK;
}

static int mpc8xx_debug_exit(struct target *target)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	uint32_t icr;

	int retval = mpc8xx_write_reg(target, MPC8XX_DAR,
		mpc8xx_cached_reg(target, MPC8XX_DAR));
	if (retval != ERROR_OK)
		return retval;
	retval = mpc8xx_write_reg(target, MPC8XX_DSISR,
		mpc8xx_cached_reg(target, MPC8XX_DSISR));
	if (retval != ERROR_OK)
		return retval;

	if (mpc8xx->memory_written) {
		retval = bdm8xx_write_spr(SPR_IC_CST, IC_CST_INVALIDATE_ALL);
		if (retval != ERROR_OK)
			return retval;
		mpc8xx->memory_written = false;
	}

	/* A pending cause would stop the core again */
	retval = bdm8xx_read_spr(SPR_ICR, &icr);
	if (retval != ERROR_OK)
		return retval;

	register_cache_invalidate(mpc8xx->core_cache);
	target->debug_reason = DBG_REASON_NOTHALTED;

	return bdm8xx_resume();
}

static int mpc8xx_wait_frozen(unsigned int timeout_ms, bool *frozen)
{
	int64_t timeout = timeval_ms() + timeout_ms;

	for (;;) {
		bool expired = timeval_ms() > timeout;

		int retval = bdm8xx_sync(frozen);
		if (retval != ERROR_OK || *frozen || expired)
			return retval;
		keep_alive();
	}
}

static int mpc8xx_request_halt(struct target *target)
{
	/*
	 * The maskable request leaves the program restartable, but it is only
	 * recognized when MSR[RI] is set. Not all the programs do it.
	 */
	static const uint8_t requests[] = {
		BDM8XX_COMMAND_MASKABLE_BREAK,
		BDM8XX_COMMAND_NONMASKABLE_BREAK,
	};
	bool frozen;

	for (unsigned int i = 0; i < ARRAY_SIZE(requests); i++) {
		int retval = bdm8xx_port_command(requests[i]);
		if (retval == ERROR_OK)
			retval = mpc8xx_wait_frozen(MPC8XX_HALT_TIMEOUT_MS, &frozen);
		if (retval != ERROR_OK)
			return retval;
		if (frozen)
			return ERROR_OK;
	}

	bdm8xx_port_command(BDM8XX_COMMAND_NEGATE_BREAK);
	return ERROR_TARGET_TIMEOUT;
}

static int mpc8xx_poll(struct target *target)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	enum target_state prev_state = target->state;
	bool frozen;

	if (prev_state == TARGET_RESET)
		return ERROR_OK;

	int retval = bdm8xx_sync(&frozen);
	if (retval != ERROR_OK) {
		target->state = TARGET_UNKNOWN;
		mpc8xx->debug_enabled = false;
		return retval;
	}

	if (!frozen) {
		if (prev_state == TARGET_HALTED) {
			LOG_TARGET_WARNING(target, "was reset while halted, is the watchdog enabled?");
			register_cache_invalidate(mpc8xx->core_cache);
			mpc8xx->debug_enabled = false;
			target->debug_reason = DBG_REASON_NOTHALTED;
		}
		if (prev_state != TARGET_DEBUG_RUNNING)
			target->state = TARGET_RUNNING;
		return ERROR_OK;
	}

	if (prev_state == TARGET_HALTED)
		return ERROR_OK;

	retval = mpc8xx_debug_entry(target);
	if (retval != ERROR_OK)
		return retval;

	target->state = TARGET_HALTED;
	target_call_event_callbacks(target, prev_state == TARGET_DEBUG_RUNNING ?
		TARGET_EVENT_DEBUG_HALTED : TARGET_EVENT_HALTED);

	return ERROR_OK;
}

static int mpc8xx_halt(struct target *target)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);

	if (target->state == TARGET_HALTED || target->state == TARGET_RESET)
		return ERROR_OK;

	/* Without debug mode the request would be an exception for the program */
	if (!mpc8xx->debug_enabled) {
		LOG_TARGET_ERROR(target, "debug mode wasn't enabled at reset, use 'reset halt'");
		return ERROR_TARGET_FAILURE;
	}

	/* The next poll does the rest */
	int retval = mpc8xx_request_halt(target);
	if (retval == ERROR_TARGET_TIMEOUT) {
		LOG_TARGET_ERROR(target, "can't be halted, use 'reset halt'");
		mpc8xx->debug_enabled = false;
	}

	return retval;
}

/*
 * In word and half-word accesses the core ignores the low bits of the address
 * and of the comparators. So "equal" finds every aligned access that includes
 * the byte at the address, but not the accesses to the bytes that follow it.
 */
static void mpc8xx_watchpoint_config(struct mpc8xx_common *mpc8xx,
	uint32_t cmp[MPC8XX_NUM_WATCHPOINTS], uint32_t *lctrl1, uint32_t *lctrl2)
{
	const struct watchpoint *first = mpc8xx->watchpoints[0];
	unsigned int type[MPC8XX_NUM_WATCHPOINTS] = { LCTRL1_CT_EQUAL, LCTRL1_CT_EQUAL };
	unsigned int match;
	bool any_address = false;

	if (first && first == mpc8xx->watchpoints[1]) {
		uint32_t address = first->address;
		uint32_t end = address + first->length;

		if (first->length == 2) {
			cmp[0] = address;
			cmp[1] = address + 1;
			match = LCTRL2_LA_E_OR_F;
		} else {
			cmp[0] = address - 1;
			cmp[1] = end;
			type[0] = LCTRL1_CT_GREATER;
			type[1] = LCTRL1_CT_LESS;
			match = LCTRL2_LA_E_AND_F;
			/* There is nothing to compare with at the ends of the memory */
			if (address == 0)
				match = LCTRL2_LA_F;
			else if (end == 0)
				match = LCTRL2_LA_E;
			any_address = address == 0 && end == 0;
		}
	} else {
		for (unsigned int i = 0; i < MPC8XX_NUM_WATCHPOINTS; i++)
			cmp[i] = mpc8xx->watchpoints[i] ? mpc8xx->watchpoints[i]->address : 0;
		if (first && mpc8xx->watchpoints[1])
			match = LCTRL2_LA_E_OR_F;
		else
			match = first ? LCTRL2_LA_E : LCTRL2_LA_F;
	}

	*lctrl1 = 0;
	*lctrl2 = 0;
	for (unsigned int i = 0; i < MPC8XX_NUM_WATCHPOINTS; i++) {
		if (!mpc8xx->watchpoints[i])
			continue;

		*lctrl1 |= LCTRL1_CT(i, type[i]);
		if (mpc8xx->watchpoints[i]->rw == WPT_READ)
			*lctrl1 |= LCTRL1_CRW(i, LCTRL1_CRW_READ);
		else if (mpc8xx->watchpoints[i]->rw == WPT_WRITE)
			*lctrl1 |= LCTRL1_CRW(i, LCTRL1_CRW_WRITE);

		*lctrl2 = LCTRL2_LW0EN | LCTRL2_LW0LA(match) |
			LCTRL2_BRKNOMSK | LCTRL2_SLW0EN;
		if (!any_address)
			*lctrl2 |= LCTRL2_LW0LADC;
	}
}

/*
 * Breakpoints and watchpoints are written when the core is started, so a reset
 * can't lose them. Watchpoints stay enabled when breakpoints are not.
 */
static int mpc8xx_write_breakpoints(struct target *target, bool enable)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	uint32_t cmp[MPC8XX_NUM_WATCHPOINTS];
	uint32_t ictrl, lctrl1, lctrl2;

	int retval = bdm8xx_read_spr(SPR_ICTRL, &ictrl);
	if (retval != ERROR_OK)
		return retval;
	ictrl &= ICTRL_ISCT_SER_MASK;

	mpc8xx_watchpoint_config(mpc8xx, cmp, &lctrl1, &lctrl2);
	if (lctrl2) {
		for (unsigned int i = 0; i < MPC8XX_NUM_WATCHPOINTS; i++) {
			retval = bdm8xx_write_spr(SPR_CMPE + i, cmp[i]);
			if (retval != ERROR_OK)
				return retval;
		}
		retval = bdm8xx_write_spr(SPR_LCTRL1, lctrl1);
		if (retval != ERROR_OK)
			return retval;
	}

	for (unsigned int i = 0; i < MPC8XX_NUM_BREAKPOINTS && enable; i++) {
		if (!mpc8xx->breakpoints[i])
			continue;

		retval = bdm8xx_write_spr(SPR_CMPA + i, mpc8xx->breakpoints[i]->address);
		if (retval != ERROR_OK)
			return retval;

		ictrl |= 0x80000000 >> (3 * i);         /* comparator: equal */
		ictrl |= 0x00080000 >> (2 * i);         /* watchpoint: this comparator */
		ictrl |= 0x00000800 >> i;               /* watchpoint is a breakpoint */
		lctrl2 |= LCTRL2_BRKNOMSK;
	}

	retval = bdm8xx_write_spr(SPR_LCTRL2, lctrl2);
	if (retval != ERROR_OK)
		return retval;

	return bdm8xx_write_spr(SPR_ICTRL, ictrl);
}

/*
 * Interrupts are not masked, a pending one is served before the core stops.
 * Breakpoints are disabled, but the instruction can hit a watchpoint.
 */
static int mpc8xx_single_step(struct target *target)
{
	bool frozen;

	int retval = mpc8xx_write_breakpoints(target, false);
	if (retval != ERROR_OK)
		return retval;

	retval = mpc8xx_write_reg(target, MPC8XX_MSR,
		mpc8xx_cached_reg(target, MPC8XX_MSR) | MSR_SE);
	if (retval != ERROR_OK)
		return retval;

	target->state = TARGET_RUNNING;
	retval = mpc8xx_debug_exit(target);
	if (retval == ERROR_OK)
		retval = mpc8xx_wait_frozen(MPC8XX_STEP_TIMEOUT_MS, &frozen);
	if (retval != ERROR_OK)
		return retval;

	if (!frozen) {
		LOG_TARGET_WARNING(target, "step didn't complete, halting");
		retval = mpc8xx_request_halt(target);
		if (retval != ERROR_OK)
			return retval;
	}

	retval = mpc8xx_debug_entry(target);
	if (retval != ERROR_OK)
		return retval;

	target->state = TARGET_HALTED;
	return ERROR_OK;
}

static int mpc8xx_resume(struct target *target, bool current,
	target_addr_t address, bool handle_breakpoints, bool debug_execution)
{
	int retval;

	if (target->state != TARGET_HALTED) {
		LOG_TARGET_ERROR(target, "not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	if (!debug_execution)
		target_free_all_working_areas(target);

	if (!current) {
		retval = mpc8xx_write_reg(target, MPC8XX_PC, address);
		if (retval != ERROR_OK)
			return retval;
	}

	if (handle_breakpoints &&
			breakpoint_find(target, mpc8xx_cached_reg(target, MPC8XX_PC))) {
		retval = mpc8xx_single_step(target);
		if (retval != ERROR_OK)
			return retval;

		if (target->debug_reason == DBG_REASON_WATCHPOINT && !debug_execution) {
			target_call_event_callbacks(target, TARGET_EVENT_RESUMED);
			target_call_event_callbacks(target, TARGET_EVENT_HALTED);
			return ERROR_OK;
		}
	}

	retval = mpc8xx_write_breakpoints(target, true);
	if (retval != ERROR_OK)
		return retval;

	retval = mpc8xx_debug_exit(target);
	if (retval != ERROR_OK)
		return retval;

	if (debug_execution) {
		target->state = TARGET_DEBUG_RUNNING;
		target_call_event_callbacks(target, TARGET_EVENT_DEBUG_RESUMED);
	} else {
		target->state = TARGET_RUNNING;
		target_call_event_callbacks(target, TARGET_EVENT_RESUMED);
	}

	return ERROR_OK;
}

static int mpc8xx_step(struct target *target, bool current,
	target_addr_t address, bool handle_breakpoints)
{
	int retval;

	if (target->state != TARGET_HALTED) {
		LOG_TARGET_ERROR(target, "not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	if (!current) {
		retval = mpc8xx_write_reg(target, MPC8XX_PC, address);
		if (retval != ERROR_OK)
			return retval;
	}

	target_call_event_callbacks(target, TARGET_EVENT_RESUMED);

	retval = mpc8xx_single_step(target);
	if (retval != ERROR_OK)
		return retval;

	target_call_event_callbacks(target, TARGET_EVENT_HALTED);
	return ERROR_OK;
}

static int mpc8xx_assert_reset(struct target *target)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);

	int retval = bdm8xx_reset_assert();
	if (retval != ERROR_OK)
		return retval;

	register_cache_invalidate(mpc8xx->core_cache);
	mpc8xx->debug_enabled = false;
	mpc8xx->memory_written = false;
	target->state = TARGET_RESET;
	target->debug_reason = DBG_REASON_NOTHALTED;

	return ERROR_OK;
}

static int mpc8xx_deassert_reset(struct target *target)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);

	int retval = bdm8xx_reset_deassert();
	target->state = TARGET_RUNNING;
	if (retval != ERROR_OK)
		return retval;

	/*
	 * If the port didn't answer before the reset, examine the target now: the
	 * event handlers that run when it halts need access to the memory
	 */
	if (!target_was_examined(target) && !target->defer_examine) {
		retval = target_examine_one(target);
		if (retval != ERROR_OK)
			return retval;
	}

	mpc8xx->at_reset = true;

	if (target->reset_halt)
		return mpc8xx_poll(target);

	/* The core always stops, that is the only way to enable debug mode */
	retval = mpc8xx_debug_entry(target);
	if (retval == ERROR_OK)
		retval = mpc8xx_write_breakpoints(target, true);
	if (retval == ERROR_OK)
		retval = mpc8xx_debug_exit(target);

	return retval;
}

/* MI_CTR or MD_CTR has to be restored by the caller */
static int mpc8xx_read_tlb_entry(bool data, uint32_t ctr, unsigned int index,
	struct mpc8xx_tlb_entry *entry)
{
	unsigned int spr_cam = data ? SPR_MD_DBCAM : SPR_MI_DBCAM;
	uint32_t cam, ram0, ram1;

	int retval = bdm8xx_write_spr(data ? SPR_MD_CTR : SPR_MI_CTR,
		(ctr & ~MMU_CTR_INDEX_MASK) | MMU_CTR_INDEX(index));
	if (retval != ERROR_OK)
		return retval;
	retval = bdm8xx_exec(PPC_EIEIO);
	if (retval != ERROR_OK)
		return retval;

	/* A write with any value gets the entry, the RAM parts are the next SPRs */
	retval = bdm8xx_write_spr(spr_cam, 0);
	if (retval != ERROR_OK)
		return retval;
	retval = bdm8xx_read_spr(spr_cam, &cam);
	if (retval != ERROR_OK)
		return retval;

	entry->size = 0;
	entry->subpages = (data ? cam >> 8 : cam) & 0xf;
	if (!entry->subpages)
		return ERROR_OK;

	retval = bdm8xx_read_spr(spr_cam + 1, &ram0);
	if (retval != ERROR_OK)
		return retval;
	retval = bdm8xx_read_spr(spr_cam + 2, &ram1);
	if (retval != ERROR_OK)
		return retval;

	if (!(ram1 & (data ? 0x00002000 : 0x00000002)))
		return ERROR_OK;

	switch ((data ? cam >> 5 : cam >> 9) & 7) {
	case 0:
		entry->size = 4 * 1024;
		break;
	case 1:
		entry->size = 16 * 1024;
		break;
	case 3:
		entry->size = 512 * 1024;
		break;
	case 7:
		entry->size = 8 * 1024 * 1024;
		break;
	default:
		return ERROR_OK;
	}

	entry->address = cam & ~(entry->size - 1);
	entry->physical = ram0 & ~(entry->size - 1);
	entry->asid = (data ? cam : cam >> 5) & 0xf;
	entry->shared = cam & 0x00000010;
	entry->cache_inhibited = ram0 & (data ? 0x00000004 : 0x00000100);

	return ERROR_OK;
}

/* Look for an address in one TLB, *length is 0 if it is not there */
static int mpc8xx_search_tlb(struct target *target, bool data, uint32_t address,
	uint32_t *physical, uint32_t *length)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	unsigned int spr_ctr = data ? SPR_MD_CTR : SPR_MI_CTR;
	uint32_t ctr, casid;

	*length = 0;

	int retval = bdm8xx_read_spr(SPR_M_CASID, &casid);
	if (retval != ERROR_OK)
		return retval;
	retval = bdm8xx_read_spr(spr_ctr, &ctr);
	if (retval != ERROR_OK)
		return retval;

	for (unsigned int i = 0; i < MPC8XX_NUM_TLB_ENTRIES; i++) {
		unsigned int index = (mpc8xx->tlb_hint[data] + i) % MPC8XX_NUM_TLB_ENTRIES;
		struct mpc8xx_tlb_entry entry;

		retval = mpc8xx_read_tlb_entry(data, ctr, index, &entry);
		if (retval != ERROR_OK)
			break;

		if (entry.size == 0 || (address & ~(entry.size - 1)) != entry.address)
			continue;
		if (!entry.shared && entry.asid != (casid & 0xf))
			continue;
		/* The parts of bigger pages are always valid together */
		uint32_t part = entry.size == 4096 ? 1024 : entry.size;
		if (entry.size == 4096 && !(entry.subpages & (8 >> (address >> 10 & 3))))
			continue;

		*physical = entry.physical | (address & (entry.size - 1));
		*length = part - (address & (part - 1));
		mpc8xx->tlb_hint[data] = index;
		break;
	}

	int retval2 = bdm8xx_write_spr(spr_ctr, ctr);
	return retval != ERROR_OK ? retval : retval2;
}

/* *length is the number of bytes from the address on with the same translation */
static int mpc8xx_translate(struct target *target, uint32_t address,
	uint32_t *physical, uint32_t *length)
{
	uint32_t msr = mpc8xx_cached_reg(target, MPC8XX_MSR);

	if (!(msr & MSR_DR)) {
		*physical = address;
		*length = UINT32_MAX;
		return ERROR_OK;
	}

	int retval = mpc8xx_search_tlb(target, true, address, physical, length);
	if (retval != ERROR_OK || *length)
		return retval;

	/* It can be code that the program doesn't access as data */
	if (msr & MSR_IR) {
		retval = mpc8xx_search_tlb(target, false, address, physical, length);
		if (retval != ERROR_OK || *length)
			return retval;
	}

	LOG_TARGET_ERROR(target, "address 0x%08" PRIx32 " is not in the TLB", address);
	return ERROR_TARGET_TRANSLATION_FAULT;
}

static int mpc8xx_mmu(struct target *target, bool *enabled)
{
	if (target->state != TARGET_HALTED) {
		LOG_TARGET_ERROR(target, "not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	*enabled = mpc8xx_cached_reg(target, MPC8XX_MSR) & MSR_DR;
	return ERROR_OK;
}

static int mpc8xx_virt2phys(struct target *target, target_addr_t address,
	target_addr_t *physical)
{
	uint32_t result, length;

	if (target->state != TARGET_HALTED) {
		LOG_TARGET_ERROR(target, "not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	int retval = mpc8xx_translate(target, address, &result, &length);
	if (retval == ERROR_OK)
		*physical = result;
	return retval;
}

static int mpc8xx_check_access(struct target *target, target_addr_t address,
	uint32_t size)
{
	if (target->state != TARGET_HALTED) {
		LOG_TARGET_ERROR(target, "not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	if (size != 1 && size != 2 && size != 4)
		return ERROR_COMMAND_ARGUMENT_INVALID;

	if (address & (size - 1))
		return ERROR_TARGET_UNALIGNED_ACCESS;

	return ERROR_OK;
}

static int mpc8xx_read_phys_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, uint8_t *buffer)
{
	int retval = mpc8xx_check_access(target, address, size);
	if (retval != ERROR_OK)
		return retval;

	return bdm8xx_read_mem(address, size, count, buffer);
}

static int mpc8xx_write_phys_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, const uint8_t *buffer)
{
	int retval = mpc8xx_check_access(target, address, size);
	if (retval != ERROR_OK)
		return retval;

	target_to_mpc8xx(target)->memory_written = true;

	return bdm8xx_write_mem(address, size, count, buffer);
}

static int mpc8xx_read_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, uint8_t *buffer)
{
	int retval = mpc8xx_check_access(target, address, size);

	while (retval == ERROR_OK && count > 0) {
		uint32_t physical, length;

		retval = mpc8xx_translate(target, address, &physical, &length);
		if (retval != ERROR_OK)
			break;

		uint32_t num = MIN(count, length / size);
		retval = mpc8xx_read_phys_memory(target, physical, size, num, buffer);
		address += num * size;
		buffer += num * size;
		count -= num;
	}

	return retval;
}

static int mpc8xx_write_memory(struct target *target, target_addr_t address,
	uint32_t size, uint32_t count, const uint8_t *buffer)
{
	int retval = mpc8xx_check_access(target, address, size);

	while (retval == ERROR_OK && count > 0) {
		uint32_t physical, length;

		retval = mpc8xx_translate(target, address, &physical, &length);
		if (retval != ERROR_OK)
			break;

		uint32_t num = MIN(count, length / size);
		retval = mpc8xx_write_phys_memory(target, physical, size, num, buffer);
		address += num * size;
		buffer += num * size;
		count -= num;
	}

	return retval;
}

/*
 * Run until the only breakpoint that is set. The instruction cache makes the
 * algorithms several times faster, use it also if the program doesn't.
 */
static int mpc8xx_run_to_breakpoint(struct target *target, uint32_t address,
	uint32_t msr, unsigned int timeout_ms)
{
	uint32_t der, ic_cst;
	bool frozen;

	int retval = bdm8xx_read_spr(SPR_DER, &der);
	if (retval != ERROR_OK)
		return retval;
	retval = bdm8xx_read_spr(SPR_IC_CST, &ic_cst);
	if (retval != ERROR_OK)
		return retval;

	if (!(ic_cst & IC_CST_ENABLED)) {
		static const uint32_t commands[] = {
			IC_CST_UNLOCK_ALL, IC_CST_INVALIDATE_ALL, IC_CST_ENABLE,
		};

		for (unsigned int i = 0; i < ARRAY_SIZE(commands); i++) {
			retval = bdm8xx_write_spr(SPR_IC_CST, commands[i]);
			if (retval != ERROR_OK)
				return retval;
		}
	}

	retval = bdm8xx_write_spr(SPR_DER, DER_ALL);
	if (retval != ERROR_OK)
		return retval;
	retval = mpc8xx_write_reg(target, MPC8XX_PC, address);
	if (retval != ERROR_OK)
		return retval;
	retval = mpc8xx_write_reg(target, MPC8XX_MSR, msr);
	if (retval != ERROR_OK)
		return retval;
	retval = mpc8xx_write_breakpoints(target, true);
	if (retval != ERROR_OK)
		return retval;

	target->state = TARGET_DEBUG_RUNNING;
	retval = mpc8xx_debug_exit(target);
	if (retval == ERROR_OK)
		retval = mpc8xx_wait_frozen(timeout_ms, &frozen);
	if (retval != ERROR_OK)
		return retval;

	if (!frozen) {
		LOG_TARGET_ERROR(target, "algorithm didn't finish in %u ms", timeout_ms);
		retval = mpc8xx_request_halt(target);
		if (retval != ERROR_OK)
			return retval;
	}

	retval = mpc8xx_debug_entry(target);
	if (retval != ERROR_OK)
		return retval;
	target->state = TARGET_HALTED;

	retval = bdm8xx_write_spr(SPR_DER, der);
	if (retval != ERROR_OK)
		return retval;

	if (!(ic_cst & IC_CST_ENABLED)) {
		retval = bdm8xx_write_spr(SPR_IC_CST, IC_CST_DISABLE);
		if (retval != ERROR_OK)
			return retval;
		retval = bdm8xx_write_spr(SPR_IC_CST, IC_CST_INVALIDATE_ALL);
		if (retval != ERROR_OK)
			return retval;
	}

	return frozen ? ERROR_OK : ERROR_TARGET_TIMEOUT;
}

static int mpc8xx_find_param(struct target *target, const struct reg_param *param,
	unsigned int *num)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	struct reg *reg = register_get_by_name(mpc8xx->core_cache, param->reg_name, false);

	if (!reg || reg->size != param->size) {
		LOG_ERROR("BUG: register '%s' is not found or has another size", param->reg_name);
		return ERROR_FAIL;
	}

	*num = reg->number;
	return ERROR_OK;
}

/* The algorithm runs with interrupts disabled, and has to end at the exit point */
static int mpc8xx_run_algorithm(struct target *target, int num_mem_params,
	struct mem_param *mem_params, int num_reg_params,
	struct reg_param *reg_params, target_addr_t entry_point,
	target_addr_t exit_point, unsigned int timeout_ms, void *arch_info)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	struct breakpoint exit_breakpoint = { .address = exit_point };
	struct breakpoint *breakpoints[MPC8XX_NUM_BREAKPOINTS];
	struct watchpoint *watchpoints[MPC8XX_NUM_WATCHPOINTS];
	uint32_t context[MPC8XX_NUM_CORE_REGS];

	if (target->state != TARGET_HALTED) {
		LOG_TARGET_ERROR(target, "not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	/* Save the state of the program */
	enum target_debug_reason debug_reason = target->debug_reason;
	uint32_t hit_address = mpc8xx->hit_address;
	uint32_t dar = mpc8xx_cached_reg(target, MPC8XX_DAR);
	uint32_t dsisr = mpc8xx_cached_reg(target, MPC8XX_DSISR);
	for (unsigned int i = 0; i < MPC8XX_NUM_CORE_REGS; i++) {
		int retval = mpc8xx_read_reg(target, i);
		if (retval != ERROR_OK)
			return retval;
		context[i] = mpc8xx_cached_reg(target, i);
	}

	int retval = ERROR_OK;
	for (int i = 0; i < num_mem_params && retval == ERROR_OK; i++) {
		if (mem_params[i].direction != PARAM_IN)
			retval = target_write_buffer(target, mem_params[i].address,
				mem_params[i].size, mem_params[i].value);
	}
	for (int i = 0; i < num_reg_params && retval == ERROR_OK; i++) {
		unsigned int num;

		retval = mpc8xx_find_param(target, &reg_params[i], &num);
		if (retval == ERROR_OK && reg_params[i].direction != PARAM_IN)
			retval = mpc8xx_write_reg(target, num,
				buf_get_u32(reg_params[i].value, 0, 32));
	}

	if (retval == ERROR_OK) {
		uint32_t msr = context[MPC8XX_MSR] & (MSR_IP | MSR_IR | MSR_DR);

		memcpy(breakpoints, mpc8xx->breakpoints, sizeof(breakpoints));
		memcpy(watchpoints, mpc8xx->watchpoints, sizeof(watchpoints));
		memset(mpc8xx->breakpoints, 0, sizeof(mpc8xx->breakpoints));
		memset(mpc8xx->watchpoints, 0, sizeof(mpc8xx->watchpoints));
		mpc8xx->breakpoints[0] = &exit_breakpoint;

		retval = mpc8xx_run_to_breakpoint(target, entry_point,
			msr | MSR_ME | MSR_RI, timeout_ms);

		memcpy(mpc8xx->breakpoints, breakpoints, sizeof(breakpoints));
		memcpy(mpc8xx->watchpoints, watchpoints, sizeof(watchpoints));

		/* There is nothing to restore if the core is lost */
		if (target->state != TARGET_HALTED)
			return retval;
	}

	if (retval == ERROR_OK && (target->debug_reason != DBG_REASON_BREAKPOINT ||
			mpc8xx_cached_reg(target, MPC8XX_PC) != exit_point)) {
		LOG_TARGET_ERROR(target, "algorithm stopped at 0x%08" PRIx32 " due to %s",
			mpc8xx_cached_reg(target, MPC8XX_PC), debug_reason_name(target));
		retval = ERROR_TARGET_FAILURE;
	}

	for (int i = 0; i < num_mem_params && retval == ERROR_OK; i++) {
		if (mem_params[i].direction != PARAM_OUT)
			retval = target_read_buffer(target, mem_params[i].address,
				mem_params[i].size, mem_params[i].value);
	}
	for (int i = 0; i < num_reg_params && retval == ERROR_OK; i++) {
		unsigned int num;

		if (reg_params[i].direction == PARAM_OUT)
			continue;
		retval = mpc8xx_find_param(target, &reg_params[i], &num);
		if (retval == ERROR_OK)
			retval = mpc8xx_read_reg(target, num);
		if (retval == ERROR_OK)
			buf_set_u32(reg_params[i].value, 0, 32, mpc8xx_cached_reg(target, num));
	}

	/* Restore the state of the program */
	target->debug_reason = debug_reason;
	mpc8xx->hit_address = hit_address;
	int retval2 = mpc8xx_write_reg(target, MPC8XX_DAR, dar);
	if (retval2 == ERROR_OK)
		retval2 = mpc8xx_write_reg(target, MPC8XX_DSISR, dsisr);
	for (unsigned int i = 0; i < MPC8XX_NUM_CORE_REGS && retval2 == ERROR_OK; i++)
		retval2 = mpc8xx_write_reg(target, i, context[i]);

	return retval != ERROR_OK ? retval : retval2;
}

static int mpc8xx_checksum_memory(struct target *target, target_addr_t address,
	uint32_t count, uint32_t *checksum)
{
	/* See contrib/loaders/checksum/mpc8xx_crc.s */
	static const uint8_t code[] = {
#include "../../contrib/loaders/checksum/mpc8xx_crc.inc"
	};
	/* The code makes a table of 256 words */
	const uint32_t size = sizeof(code) + 256 * 4;
	struct reg_param reg_params[3];
	struct working_area *area;

	if (target_alloc_working_area(target, size, &area) != ERROR_OK)
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;

	int retval;
	if (address < area->address + size && area->address < address + count) {
		LOG_TARGET_DEBUG(target, "the working area is in the memory to check");
		retval = ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
		goto cleanup;
	}

	retval = target_write_buffer(target, area->address, sizeof(code), code);
	if (retval != ERROR_OK)
		goto cleanup;

	init_reg_param(&reg_params[0], "r3", 32, PARAM_IN_OUT);
	init_reg_param(&reg_params[1], "r4", 32, PARAM_OUT);
	init_reg_param(&reg_params[2], "r5", 32, PARAM_OUT);
	buf_set_u32(reg_params[0].value, 0, 32, address);
	buf_set_u32(reg_params[1].value, 0, 32, count);
	buf_set_u32(reg_params[2].value, 0, 32, area->address + sizeof(code));

	/* Also enough for a slow memory, 10 us for each byte */
	retval = target_run_algorithm(target, 0, NULL, ARRAY_SIZE(reg_params), reg_params,
		area->address, area->address + sizeof(code) - 4, 1000 + count / 100, NULL);
	if (retval == ERROR_OK)
		*checksum = buf_get_u32(reg_params[0].value, 0, 32);

	for (unsigned int i = 0; i < ARRAY_SIZE(reg_params); i++)
		destroy_reg_param(&reg_params[i]);

cleanup:
	target_free_working_area(target, area);
	return retval;
}

static int mpc8xx_blank_check_memory(struct target *target,
	struct target_memory_check_block *blocks, unsigned int num_blocks,
	uint8_t erased_value, unsigned int *checked)
{
	/* See contrib/loaders/erase_check/mpc8xx_erase_check.s */
	static const uint8_t code[] = {
#include "../../contrib/loaders/erase_check/mpc8xx_erase_check.inc"
	};
	/* Size and address of each block, then a zero */
	uint8_t list[64 * 8 + 4] = { 0 };
	struct reg_param reg_params[2];
	struct mem_param mem_params[1];
	struct working_area *area;
	uint32_t bytes = 0;

	num_blocks = MIN(num_blocks, sizeof(list) / 8);
	for (unsigned int i = 0; i < num_blocks; i++) {
		if (blocks[i].size == 0 || blocks[i].size % 4 || blocks[i].address % 4)
			return ERROR_TARGET_UNALIGNED_ACCESS;
		h_u32_to_be(list + 8 * i, blocks[i].size);
		h_u32_to_be(list + 8 * i + 4, blocks[i].address);
		bytes += blocks[i].size;
	}
	const uint32_t list_size = 8 * num_blocks + 4;

	if (target_alloc_working_area(target, sizeof(code) + list_size, &area) != ERROR_OK)
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;

	int retval = target_write_buffer(target, area->address, sizeof(code), code);
	if (retval != ERROR_OK)
		goto cleanup;

	init_mem_param(&mem_params[0], area->address + sizeof(code), list_size, PARAM_IN_OUT);
	memcpy(mem_params[0].value, list, list_size);
	init_reg_param(&reg_params[0], "r3", 32, PARAM_OUT);
	init_reg_param(&reg_params[1], "r4", 32, PARAM_OUT);
	buf_set_u32(reg_params[0].value, 0, 32, area->address + sizeof(code));
	buf_set_u32(reg_params[1].value, 0, 32, erased_value * 0x01010101U);

	retval = target_run_algorithm(target, ARRAY_SIZE(mem_params), mem_params,
		ARRAY_SIZE(reg_params), reg_params, area->address,
		area->address + sizeof(code) - 4, 1000 + bytes / 100, NULL);
	if (retval == ERROR_OK) {
		for (unsigned int i = 0; i < num_blocks; i++)
			blocks[i].result = be_to_h_u32(mem_params[0].value + 8 * i);
		*checked = num_blocks;
	}

	destroy_mem_param(&mem_params[0]);
	for (unsigned int i = 0; i < ARRAY_SIZE(reg_params); i++)
		destroy_reg_param(&reg_params[i]);

cleanup:
	target_free_working_area(target, area);
	return retval;
}

static int mpc8xx_add_breakpoint(struct target *target, struct breakpoint *breakpoint)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);

	if (target->state != TARGET_HALTED) {
		LOG_TARGET_ERROR(target, "not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	if (breakpoint->type != BKPT_HARD) {
		LOG_TARGET_ERROR(target, "only hardware breakpoints are supported");
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
	}

	if (breakpoint->address & 3)
		return ERROR_TARGET_UNALIGNED_ACCESS;

	for (unsigned int i = 0; i < MPC8XX_NUM_BREAKPOINTS; i++) {
		if (!mpc8xx->breakpoints[i]) {
			mpc8xx->breakpoints[i] = breakpoint;
			breakpoint_hw_set(breakpoint, i);
			return ERROR_OK;
		}
	}

	LOG_TARGET_ERROR(target, "no free hardware breakpoint");
	return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
}

static int mpc8xx_remove_breakpoint(struct target *target, struct breakpoint *breakpoint)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);

	if (!breakpoint->is_set)
		return ERROR_OK;

	/* If the core is running, it can still stop there until the next halt */
	mpc8xx->breakpoints[breakpoint->number] = NULL;
	breakpoint->is_set = false;

	return ERROR_OK;
}

/*
 * Only accesses by the core are seen, not the DMA of the peripherals, and an
 * unaligned access can be missed. The core stops after the access.
 */
static int mpc8xx_add_watchpoint(struct target *target, struct watchpoint *watchpoint)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);

	if (target->state != TARGET_HALTED) {
		LOG_TARGET_ERROR(target, "not halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	if (watchpoint->mask != WATCHPOINT_IGNORE_DATA_VALUE_MASK) {
		LOG_TARGET_ERROR(target, "watchpoints on data values are not supported");
		return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
	}

	if (watchpoint->length == 1) {
		for (unsigned int i = 0; i < MPC8XX_NUM_WATCHPOINTS; i++) {
			if (!mpc8xx->watchpoints[i]) {
				mpc8xx->watchpoints[i] = watchpoint;
				watchpoint_set(watchpoint, i);
				return ERROR_OK;
			}
		}
	} else {
		unsigned int align = watchpoint->length == 2 ? 2 : 4;

		if (watchpoint->length == 0 || watchpoint->length % align ||
				watchpoint->address % align) {
			LOG_TARGET_ERROR(target, "a watchpoint has to be 1 byte, 2 aligned bytes or aligned words");
			return ERROR_TARGET_UNALIGNED_ACCESS;
		}

		if (!mpc8xx->watchpoints[0] && !mpc8xx->watchpoints[1]) {
			mpc8xx->watchpoints[0] = watchpoint;
			mpc8xx->watchpoints[1] = watchpoint;
			watchpoint_set(watchpoint, 0);
			return ERROR_OK;
		}
	}

	LOG_TARGET_ERROR(target, "there can be two watchpoints of 1 byte or one that is longer");
	return ERROR_TARGET_RESOURCE_NOT_AVAILABLE;
}

static int mpc8xx_remove_watchpoint(struct target *target, struct watchpoint *watchpoint)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);

	/* If the core is running, it can still stop there until the next halt */
	for (unsigned int i = 0; i < MPC8XX_NUM_WATCHPOINTS; i++) {
		if (mpc8xx->watchpoints[i] == watchpoint)
			mpc8xx->watchpoints[i] = NULL;
	}
	watchpoint->is_set = false;

	return ERROR_OK;
}

static int mpc8xx_hit_watchpoint(struct target *target, struct watchpoint **hit_watchpoint)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);

	if (target->debug_reason != DBG_REASON_WATCHPOINT)
		return ERROR_FAIL;

	/* The size of the access is not known, look for the closest watchpoint */
	for (uint32_t size = 1; size <= 4; size *= 2) {
		uint32_t start = mpc8xx->hit_address & ~(size - 1);

		for (unsigned int i = 0; i < MPC8XX_NUM_WATCHPOINTS; i++) {
			struct watchpoint *watchpoint = mpc8xx->watchpoints[i];

			if (watchpoint && start + (size - 1) >= watchpoint->address &&
					start <= watchpoint->address + (watchpoint->length - 1)) {
				*hit_watchpoint = watchpoint;
				return ERROR_OK;
			}
		}
	}

	return ERROR_FAIL;
}

static const char *mpc8xx_get_gdb_arch(const struct target *target)
{
	return "powerpc:MPC8XX";
}

static int mpc8xx_get_gdb_reg_list(struct target *target, struct reg **reg_list[],
	int *reg_list_size, enum target_register_class reg_class)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	int num = reg_class == REG_CLASS_GENERAL ? MPC8XX_NUM_CORE_REGS : MPC8XX_NUM_REGS;

	*reg_list = malloc(num * sizeof(**reg_list));
	if (!*reg_list) {
		LOG_ERROR("Out of memory");
		return ERROR_FAIL;
	}

	for (int i = 0; i < num; i++)
		(*reg_list)[i] = &mpc8xx->core_cache->reg_list[i];
	*reg_list_size = num;

	return ERROR_OK;
}

static int mpc8xx_arch_state(struct target *target)
{
	LOG_TARGET_USER(target, "halted due to %s, pc: 0x%08" PRIx32 " msr: 0x%08" PRIx32,
		debug_reason_name(target),
		mpc8xx_cached_reg(target, MPC8XX_PC),
		mpc8xx_cached_reg(target, MPC8XX_MSR));

	return ERROR_OK;
}

static int mpc8xx_target_create(struct target *target)
{
	if (!transport_is_bdm8xx()) {
		LOG_TARGET_ERROR(target, "requires the transport bdm8xx");
		return ERROR_FAIL;
	}

	struct mpc8xx_common *mpc8xx = calloc(1, sizeof(*mpc8xx));
	if (!mpc8xx) {
		LOG_ERROR("Out of memory");
		return ERROR_FAIL;
	}

	target->arch_info = mpc8xx;
	target->endianness = TARGET_BIG_ENDIAN;

	return ERROR_OK;
}

static int mpc8xx_init_target(struct command_context *cmd_ctx, struct target *target)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);
	struct reg_cache *cache = calloc(1, sizeof(*cache));
	struct reg *reg_list = calloc(MPC8XX_NUM_REGS, sizeof(*reg_list));

	if (!cache || !reg_list) {
		LOG_ERROR("Out of memory");
		free(cache);
		free(reg_list);
		return ERROR_FAIL;
	}

	cache->name = "mpc8xx registers";
	cache->reg_list = reg_list;
	cache->num_regs = MPC8XX_NUM_REGS;

	for (unsigned int i = 0; i < MPC8XX_NUM_REGS; i++) {
		struct mpc8xx_reg *info = &mpc8xx->regs[i];
		struct reg *reg = &reg_list[i];

		info->target = target;
		if (i < 32) {
			info->kind = MPC8XX_REG_GPR;
			info->num = i;
			info->data_type.type = REG_TYPE_UINT32;
			snprintf(info->name, sizeof(info->name), "r%u", i);
			reg->name = info->name;
		} else {
			info->kind = mpc8xx_special_regs[i - 32].kind;
			info->num = mpc8xx_special_regs[i - 32].spr;
			info->data_type.type = mpc8xx_special_regs[i - 32].type;
			reg->name = mpc8xx_special_regs[i - 32].name;
		}

		reg->number = i;
		reg->size = 32;
		reg->value = info->value;
		reg->exist = true;
		reg->caller_save = true;
		reg->arch_info = info;
		reg->type = &mpc8xx_reg_type;
		reg->reg_data_type = &info->data_type;
		if (i < MPC8XX_NUM_CORE_REGS) {
			reg->feature = &mpc8xx_feature_core;
			reg->group = "general";
		} else {
			reg->feature = &mpc8xx_feature_spr;
			reg->group = "system";
		}
	}

	*register_get_last_cache_p(&target->reg_cache) = cache;
	mpc8xx->core_cache = cache;

	return ERROR_OK;
}

static void mpc8xx_deinit_target(struct target *target)
{
	struct mpc8xx_common *mpc8xx = target_to_mpc8xx(target);

	if (mpc8xx->core_cache) {
		register_unlink_cache(&target->reg_cache, mpc8xx->core_cache);
		free(mpc8xx->core_cache->reg_list);
		free(mpc8xx->core_cache);
	}
	free(mpc8xx);
}

static int mpc8xx_examine(struct target *target)
{
	uint32_t pvr, immr;
	bool frozen;

	int retval = bdm8xx_sync(&frozen);
	if (retval != ERROR_OK)
		return retval;

	if (frozen && !target_was_examined(target)) {
		retval = bdm8xx_read_spr(SPR_PVR, &pvr);
		if (retval != ERROR_OK)
			return retval;
		retval = bdm8xx_read_spr(SPR_IMMR, &immr);
		if (retval != ERROR_OK)
			return retval;
		LOG_TARGET_INFO(target, "PVR 0x%08" PRIx32 " IMMR 0x%08" PRIx32, pvr, immr);
	}

	target_set_examined(target);
	return ERROR_OK;
}

COMMAND_HANDLER(handle_mpc8xx_tlb_command)
{
	struct target *target = get_current_target(CMD_CTX);

	if (CMD_ARGC != 0)
		return ERROR_COMMAND_SYNTAX_ERROR;

	if (target->state != TARGET_HALTED) {
		command_print(CMD, "target must be halted");
		return ERROR_TARGET_NOT_HALTED;
	}

	for (unsigned int data = 0; data < 2; data++) {
		unsigned int spr_ctr = data ? SPR_MD_CTR : SPR_MI_CTR;
		uint32_t ctr;

		int retval = bdm8xx_read_spr(spr_ctr, &ctr);
		if (retval != ERROR_OK)
			return retval;

		for (unsigned int i = 0; i < MPC8XX_NUM_TLB_ENTRIES; i++) {
			struct mpc8xx_tlb_entry entry;

			retval = mpc8xx_read_tlb_entry(data, ctr, i, &entry);
			if (retval != ERROR_OK)
				break;
			if (entry.size == 0)
				continue;

			command_print_sameline(CMD, "%s %2u: 0x%08" PRIx32 " -> 0x%08" PRIx32
				" %4" PRIu32 " KiB", data ? "data" : "insn", i, entry.address,
				entry.physical, entry.size / 1024);
			if (!entry.shared)
				command_print_sameline(CMD, ", ASID %u", entry.asid);
			if (entry.subpages != 0xf)
				command_print_sameline(CMD, ", valid parts 0x%x", entry.subpages);
			command_print(CMD, "%s", entry.cache_inhibited ? ", cache inhibited" : "");
		}

		int retval2 = bdm8xx_write_spr(spr_ctr, ctr);
		if (retval == ERROR_OK)
			retval = retval2;
		if (retval != ERROR_OK)
			return retval;
	}

	return ERROR_OK;
}

static const struct command_registration mpc8xx_exec_command_handlers[] = {
	{
		.name = "tlb",
		.handler = handle_mpc8xx_tlb_command,
		.mode = COMMAND_EXEC,
		.help = "List the valid entries of the instruction and data TLB.",
		.usage = "",
	},
	COMMAND_REGISTRATION_DONE
};

static const struct command_registration mpc8xx_command_handlers[] = {
	{
		.name = "mpc8xx",
		.mode = COMMAND_ANY,
		.help = "MPC8xx command group",
		.usage = "",
		.chain = mpc8xx_exec_command_handlers,
	},
	COMMAND_REGISTRATION_DONE
};

struct target_type mpc8xx_target = {
	.name = "mpc8xx",

	.commands = mpc8xx_command_handlers,

	.poll = mpc8xx_poll,
	.arch_state = mpc8xx_arch_state,

	.halt = mpc8xx_halt,
	.resume = mpc8xx_resume,
	.step = mpc8xx_step,

	.assert_reset = mpc8xx_assert_reset,
	.deassert_reset = mpc8xx_deassert_reset,

	.get_gdb_arch = mpc8xx_get_gdb_arch,
	.get_gdb_reg_list = mpc8xx_get_gdb_reg_list,

	.read_memory = mpc8xx_read_memory,
	.write_memory = mpc8xx_write_memory,
	.read_phys_memory = mpc8xx_read_phys_memory,
	.write_phys_memory = mpc8xx_write_phys_memory,
	.mmu = mpc8xx_mmu,
	.virt2phys = mpc8xx_virt2phys,

	.run_algorithm = mpc8xx_run_algorithm,
	.checksum_memory = mpc8xx_checksum_memory,
	.blank_check_memory = mpc8xx_blank_check_memory,

	.add_breakpoint = mpc8xx_add_breakpoint,
	.remove_breakpoint = mpc8xx_remove_breakpoint,
	.add_watchpoint = mpc8xx_add_watchpoint,
	.remove_watchpoint = mpc8xx_remove_watchpoint,
	.hit_watchpoint = mpc8xx_hit_watchpoint,

	.target_create = mpc8xx_target_create,
	.init_target = mpc8xx_init_target,
	.deinit_target = mpc8xx_deinit_target,
	.examine = mpc8xx_examine,
};
