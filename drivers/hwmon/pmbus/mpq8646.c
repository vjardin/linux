// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Driver for MPS MPQ8646 (PMBus-compatible with MPQ8785) step-down
 * converter.
 *
 * Copyright (c) 2026 Free Mobile - Vincent Jardin <vjardin@free.fr>
 */

#include <linux/bitops.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/of_device.h>
#include <linux/pmbus.h>
#include <linux/property.h>
#include <linux/regulator/driver.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>
#include "pmbus.h"

/* Default cadence for the in-driver alarm-poll fallback (ms). */
#define MPQ8646_ALARM_POLL_MS_DEFAULT	1000

/*
 * MPS vendor-extended command codes (NOT in PMBus 1.3 Part II).
 *
 *   CLEAR_LAST_FAULT (08h) - clears the NVM-backed PROTECTION_LAST
 *                            register. Gated by MFR_CFG_EXT (F5h)
 *                            bit[6]; chip silently no-ops if the
 *                            gate is clear.
 *   MFR_CFG_EXT      (F5h) - MPS extended config WORD (16-bit, not a
 *                            byte). Bit[6] (MFR_CLR_FAULT_CFG) gates
 *                            CLEAR_LAST_FAULT. Other bits are fixed
 *                            and MUST be preserved on writeback.
 *   PROTECTION_LAST  (FBh) - single-event NVM-backed log of the last
 *                            protection event. Survives the chip's
 *                            own POR. The post-mortem trail the SoC
 *                            has no other way to obtain.
 *
 * NEVER issue CLEAR_LAST_FAULT (08h) implicitly; it erases the
 * post-mortem trail. Only the explicit
 *   /sys/kernel/debug/mpq8646/<dev>/clear_protection_last       (gate-respecting)
 *   /sys/kernel/debug/mpq8646/<dev>/clear_protection_last_force (destructive)
 * debugfs writes touch it.
 */
#define MPS_CLEAR_LAST_FAULT		0x08
#define MPS_MFR_CFG_EXT			0xF5
#define MPS_MFR_CFG_EXT_CLR_LAST_EN	BIT(6)
#define MPS_PROTECTION_LAST		0xFB

/*
 * PMBus 1.3 NVM commit / revert commands. pmbus.h does not provide
 * named constants for these, so we define them locally. Datasheet
 * calls them "STORE_ALL (15h)" and "RESTORE_ALL (16h)". These are
 * the PMBus-standard STORE_USER_ALL (0x15) and RESTORE_USER_ALL (0x16) 
 * ommands. Used by the store_all / restore_all debugfs files to make limit
 * register and VOUT_COMMAND writes persistent across chip power/reset.
 */
#define PMBUS_STORE_USER_ALL		0x15
#define PMBUS_RESTORE_USER_ALL		0x16

/*
 * PMBus 1.3 timing / UVLO command codes that pmbus.h doesn't expose
 * as named constants. Used by the read-only debugfs introspection
 * table to give operators a chip-config view (vin_on / vin_off /
 * ton_delay / ton_rise / toff_delay / toff_fall). Same numbers in
 * the PMBus 1.3 Part II command table.
 */
#define PMBUS_VIN_ON			0x35
#define PMBUS_VIN_OFF			0x36
#define PMBUS_TON_DELAY			0x60
#define PMBUS_TON_RISE			0x61
#define PMBUS_TOFF_DELAY		0x64
#define PMBUS_TOFF_FALL			0x65

/*
 * MPS vendor-extended observability / identity registers. None are
 * in PMBus 1.3 Part II so pmbus.h has no constants.
 */
#define MPS_MFR_CONFIG_ID		0xC0
#define MPS_MFR_CONFIG_CODE_REV		0xC1
#define MPS_MFR_PRODUCT_REV_USER	0xC2
#define MPS_MFR_SILICON_REV		0xC3
#define MPS_MFR_RETRY_TIMES		0xF4
#define MPS_MFR_VBOOT_CFG		0xFC

/*
 * MPS_MFR_PMBUS_LOCK (EEh): 16-bit WORD whose low two bits gate
 * subsequent PMBus writes
 *   bits[1:0] = 00  -- unlocked (POR default)
 *               01  -- lock all writes EXCEPT VOUT_COMMAND (0x21)
 *                      so the operator can still DVFS the rail
 *               11  -- lock all writes
 * A negative-going PG edge resets these bits to 00 -- i.e. the lock
 * is operationally reversible without a full chip POR.
 */
#define MPS_MFR_PMBUS_LOCK		0xEE

/*
 * Retry parameters for the MFR_CFG_EXT gate-close write after
 * CLEAR_LAST_FAULT. Bench-observed NVM-busy NACK window on this
 * silicon is ~1 ms; the datasheet is silent on it. 5 attempts at
 * 2..4 ms each gives a ~20 ms total ceiling, well above the
 * empirical busy window.
 */
#define MPQ8646_NVM_RETRY_MAX		5
#define MPQ8646_NVM_RETRY_DELAY_US_MIN	2000
#define MPQ8646_NVM_RETRY_DELAY_US_MAX	4000

/*
 * VOUT_MODE invalid-value sentinel. PMBus chips return all-ones on
 * unimplemented-register reads (a 0xFF byte is otherwise a legal
 * encoding for VID mode 0b111, so we treat exactly 0xFF as
 * "register absent" rather than "valid mode 7").
 */
#define PB_VOUT_MODE_INVALID		0xFF

/*
 * VOUT_MODE byte layout per PMBus 1.3 Part II Table 2:
 *   [7:5] mode (0=LINEAR16, 1=VID, 2=DIRECT, ...)
 *   [4:0] mode-specific parameter (e.g. linear-format exponent)
 * pmbus.h gives us PB_VOUT_MODE_MODE_MASK (0xE0) and
 * PB_VOUT_MODE_LINEAR/VID/DIRECT as bit-aligned mask values; we
 * still need an explicit shift to compare them after a right-shift
 * to-the-LSB.
 */
#define PB_VOUT_MODE_MODE_SHIFT		5

/*
 * Single-line tag for the per-hook entry points. Use the kernel
 * i2c tracepoints (events/i2c/{i2c_read,i2c_write,i2c_result}) for
 * the actual wire-frame visibility -- this tag just identifies
 * which chip-driver hook the wire transactions originated from.
 */
#define MPQ8646_TRACE(fmt, ...) \
	pr_info_ratelimited("mpq8646-trace: " fmt, ##__VA_ARGS__)

/*
 * Maximum legal value for VOUT_SCALE_LOOP (0x29) on the MPQ8646 silicon
 * The chip uses an 11-bit VOUT feedback-divider scale register.
 */
#define MPQ8646_VOUT_SCALE_LOOP_MAX	GENMASK(10, 0)

/* Forward decl -- struct defined alongside the debugfs section below. */
struct mpq8646_dbg_reg_ctx;

/*
 * Per-instance state.
 *
 * Storage strategy: pmbus_do_probe() calls i2c_set_clientdata(client,
 * pmbus_data) on entry, so we cannot stash priv there. Instead we
 * embed the pmbus_driver_info struct as the first member here, pass
 * &priv->info to pmbus_do_probe(), and recover priv from any hook
 * via pmbus_get_driver_info(client) + container_of -- see
 * mpq8646_priv_from_client() below.
 */
struct mpq8646_priv {
	struct pmbus_driver_info info;	/* must be first -- container_of target */
	struct i2c_client	*client;

	/* Stats counters (atomic so debugfs reads + hook calls race-free). */
	atomic_t		read_byte_calls;
	atomic_t		read_word_calls;
	atomic_t		write_byte_calls;
	atomic_t		read_byte_err;
	atomic_t		read_word_err;
	atomic_t		clear_faults_swallowed;
	atomic_t		page_writes_swallowed;

	/* Runtime-tunable diagnostics (debugfs-controlled). */
	bool			debug_force_raw_xfer;
	unsigned int		debug_delay_us;

	/* Last-probe scratch (read back via debugfs). */
	int			last_probe_rc;
	u16			last_probe_data;

	/*
	 * Serialises the multi-step CLEAR_LAST_FAULT force sequence
	 * (read WP / read MFR_CFG_EXT / clear WP / open gate / send
	 * CLEAR_LAST_FAULT / restore MFR_CFG_EXT / restore WP) so an
	 * interleaved sysfs read can't catch the chip in the gate-open
	 * intermediate state. Also held during PROTECTION_LAST reads
	 * so the post-mortem isn't observed mid-clear.
	 */
	struct mutex		mps_lock;

	/*
	 * In-driver alarm-poll fallback.
	 * Mimics lm90's alert_work pattern: a delayed_work re-arms every
	 * alarm_poll_interval_ms, reads STATUS_WORD, and calls
	 * hwmon_notify_event on transitions so userspace poll(POLLPRI)
	 * waiters wake and udev "change@..." events fire. Skipped when
	 * client->irq is set (the SMBALERT IRQ path in pmbus_core is
	 * authoritative). Set alarm_poll_interval_ms = 0 to disable.
	 */
	struct delayed_work	alarm_poll_work;
	struct device		*hwmon_dev;
	u16			last_status_word;
	u32			alarm_poll_interval_ms;

#ifdef CONFIG_DEBUG_FS
	struct dentry		*debugfs_root;
	/*
	 * Per-register debugfs contexts -- one per entry in
	 * mpq8646_dbg_regs[]. Sized by ARRAY_SIZE at probe time via
	 * devm_kcalloc so adding a new entry to the table is a
	 * single-line patch (no priv-struct churn).
	 */
	struct mpq8646_dbg_reg_ctx	*dbg_reg_ctx;
#endif
};

/*
 * MPS bit-name decode tables. Used by the debugfs status_decoded /
 * protection_last show handlers to render a 16-bit raw value as
 * "0xb000 [VOUT INPUT NVM_SUMMARY]" instead of leaving the operator
 * to count bits against the datasheet.
 *
 * STATUS_WORD reuses three PMBus 1.3 "RESERVED" / "UNKNOWN" /
 * "NONE_ABOVE" bit positions for MPS-specific signals:
 *   bit12 = NVM_SUMMARY  (PROTECTION_LAST is non-zero)
 *   bit8  = WATCH_DOG    (internal calculation FSM watchdog overflow)
 *   bit0  = DRMOS_FAULT  (DrMOS stage fault)
 */
struct mpq_status_bit {
	u16		mask;
	const char	*name;
};

static const struct mpq_status_bit mpq8646_status_word_bits[] = {
	{ PB_STATUS_VOUT,         "VOUT" },
	{ PB_STATUS_IOUT_POUT,    "IOUT_POUT" },
	{ PB_STATUS_INPUT,        "INPUT" },
	{ PB_STATUS_WORD_MFR,     "NVM_SUMMARY" },	/* MPS overrides bit12 */
	{ PB_STATUS_POWER_GOOD_N, "POWER_GOOD#" },
	{ PB_STATUS_FANS,         "FANS" },
	{ PB_STATUS_OTHER,        "OTHER" },
	{ PB_STATUS_UNKNOWN,      "WATCH_DOG" },	/* MPS overrides bit8 */
	{ PB_STATUS_BUSY,         "BUSY" },
	{ PB_STATUS_OFF,          "OFF" },
	{ PB_STATUS_VOUT_OV,      "VOUT_OV_FAULT" },
	{ PB_STATUS_IOUT_OC,      "IOUT_OC_FAULT" },
	{ PB_STATUS_VIN_UV,       "VIN_UV_FAULT" },
	{ PB_STATUS_TEMPERATURE,  "TEMP" },
	{ PB_STATUS_CML,          "CML" },
	{ PB_STATUS_NONE_ABOVE,   "DRMOS_FAULT" },	/* MPS overrides bit0 */
	{ /* sentinel */ }
};

/*
 * PROTECTION_LAST (0xFB) bit names. NVM-backed; survives chip POR.
 */
static const struct mpq_status_bit mpq8646_protection_last_bits[] = {
	{ BIT(15), "INIT_FAULT" },
	{ BIT(14), "NVM_CRC_ERROR" },
	{ BIT(13), "NVM_FAULT" },
	{ BIT(12), "OC_PHASE_FAULT" },
	{ BIT(11), "OTP_SELF_FAULT" },
	{ BIT(9),  "SWITCH_PRD_FAULT" },
	{ BIT(8),  "VIN_OV_FAULT" },
	{ BIT(7),  "VOUT_OV_FAULT" },
	{ BIT(6),  "VOUT_UV_FAULT" },
	{ BIT(5),  "OC_TOT_FAULT" },
	{ BIT(4),  "VIN_UVLO_FAULT" },
	{ BIT(3),  "DRMOS_OTP" },
	{ /* sentinel */ }
};

/*
 * Recover the per-instance state pointer from an i2c_client. Works
 * inside any pmbus chip-driver hook (read_byte_data, read_word_data,
 * write_byte) and inside debugfs callbacks, because pmbus_do_probe()
 * has already attached pmbus_data (which owns info) to the client
 * before the first hook fires.
 *
 * info is the first member of mpq8646_priv, so container_of() of a
 * known-good info pointer cannot return a stale priv. The const
 * stripping is intentional: priv is ours to mutate (atomic stats,
 * last_probe_* scratch), the const on info is just upstream policy.
 */
static inline struct mpq8646_priv *mpq8646_priv_from_client(struct i2c_client *client)
{
	const struct pmbus_driver_info *info = pmbus_get_driver_info(client);

	return container_of(info, struct mpq8646_priv, info);
}

/*
 * Raw i2c_transfer-based Read-Word helper. Mirrors U-Boot's
 * dm_i2c_read(dev, cmd, buf, 2) call shape: one combined transaction
 * with the controller emitting Repeated-START between the command-
 * byte write and the two-byte data read. Bypasses i2c_smbus_xfer
 * (and therefore i2c_smbus_xfer_emulated()).
 *
 * Returns the 16-bit data on success (LE per SMBus Read-Word spec)
 * or a negative errno on failure.
 */
static int mpq8646_raw_xfer_rword(struct i2c_client *client, u8 reg)
{
	u8 cmd = reg;
	__le16 data = 0;
	struct i2c_msg msg[] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = sizeof(cmd),
			.buf = &cmd,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = sizeof(data),
			.buf = (u8 *)&data,
		},
	};
	int rc;

	rc = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
	if (rc < 0)
		return rc;
	if (rc != ARRAY_SIZE(msg))
		return -EIO;
	return le16_to_cpu(data);
}

/*
 * VID-mode m/b/R coefficients per MPS datasheet:
 *   y_uV = (m * raw + b * 10^-R) -- m=64 / R=1 gives 6.4 mV/LSB,
 *   which matches the chip's VID range.
 */
#define MPQ8646_VID_M			64
#define MPQ8646_VID_B			0
#define MPQ8646_VID_R			1

static int mpq8646_identify(struct i2c_client *client,
			    struct pmbus_driver_info *info)
{
	int vout_mode;

	vout_mode = pmbus_read_byte_data(client, 0, PMBUS_VOUT_MODE);
	if (vout_mode < 0)
		return vout_mode;
	if (vout_mode == PB_VOUT_MODE_INVALID)
		return -ENODEV;

	switch ((vout_mode & PB_VOUT_MODE_MODE_MASK) >> PB_VOUT_MODE_MODE_SHIFT) {
	case PB_VOUT_MODE_LINEAR >> PB_VOUT_MODE_MODE_SHIFT:
		info->format[PSC_VOLTAGE_OUT] = linear;
		break;
	case PB_VOUT_MODE_VID >> PB_VOUT_MODE_MODE_SHIFT:
	case PB_VOUT_MODE_DIRECT >> PB_VOUT_MODE_MODE_SHIFT:
		/*
		 * MPQ8646 reports VID mode but the kernel pmbus_core
		 * decodes VID as the DIRECT-format math with m=64
		 * b=0 R=1. Same path for DIRECT (mode 2) since the
		 * chip uses identical coefficients.
		 */
		info->format[PSC_VOLTAGE_OUT] = direct;
		info->m[PSC_VOLTAGE_OUT] = MPQ8646_VID_M;
		info->b[PSC_VOLTAGE_OUT] = MPQ8646_VID_B;
		info->R[PSC_VOLTAGE_OUT] = MPQ8646_VID_R;
		break;
	default:
		return -ENODEV;
	}

	return 0;
};

static int mpq8646_read_byte_data(struct i2c_client *client, int page, int reg)
{
	struct mpq8646_priv *priv = mpq8646_priv_from_client(client);
	int ret;

	atomic_inc(&priv->read_byte_calls);
	MPQ8646_TRACE("read_byte_data page=%d reg=0x%02x\n", page, reg);

	if (priv->debug_delay_us)
		udelay(priv->debug_delay_us);

	switch (reg) {
	case PMBUS_VOUT_MODE:
		ret = pmbus_read_byte_data(client, page, reg);
		MPQ8646_TRACE("  VOUT_MODE raw=0x%02x ret=%d\n", ret, ret);
		if (ret < 0) {
			atomic_inc(&priv->read_byte_err);
			return ret;
		}

		/*
		 * The MPQ8646 reports VOUT_MODE as VID mode but the
		 * driver treats VID as direct mode. Without this
		 * override, identification would fail due to mode
		 * mismatch.
		 */
		if ((ret >> 5) == 1)
			return PB_VOUT_MODE_DIRECT;

		return ret;
	/*
	 * WRITE_PROTECT (0x10) is read by pmbus_init_wp() through
	 * _pmbus_read_byte_data(), which dispatches through this hook
	 * first. Returning 0 (= no protection bits set) keeps the
	 * framework happy and lets it skip the direct i2c_smbus byte
	 * read against the chip: which, on a silicon at +0V8_VDD,
	 * is a candidate offender for the probe-time SCL stretch.
	 */
	case PMBUS_WRITE_PROTECT:	/* 0x10 */
		MPQ8646_TRACE("  WRITE_PROTECT shimmed to 0 (framework path)\n");
		return 0;
	/*
	 * The remaining STATUS_* registers (CML / OTHER / MFR_SPECIFIC
	 * / FAN_12 / FAN_34) are still -ENXIO'd: this chip has no FAN
	 * sensors, the CML / OTHER bits are non-actionable from
	 * userspace, and STATUS_MFR_SPECIFIC carries MPS-specific bits
	 * that don't map onto standard hwmon alarms (operators read
	 * those via the status_decoded debugfs file instead).
	 *
	 * STATUS_BYTE (0x78) is the SMBus-Read-Byte fallback for
	 * STATUS_WORD; pmbus_init_common only consults it if the
	 * STATUS_WORD probe failed, which on this silicon never
	 * happens. Keep it -ENXIO so a hypothetical fallback path
	 * stays out of the chip.
	 */
	case PMBUS_STATUS_BYTE:		/* 0x78 */
	case PMBUS_STATUS_CML:		/* 0x7E */
	case PMBUS_STATUS_OTHER:	/* 0x7F */
	case PMBUS_STATUS_MFR_SPECIFIC:	/* 0x80 */
	case PMBUS_STATUS_FAN_12:	/* 0x81 */
	case PMBUS_STATUS_FAN_34:	/* 0x82 */
		return -ENXIO;
	/*
	 * MFR_LOCATION / MFR_DATE / MFR_SERIAL are Block-Read registers
	 * not in the MPQ8646/MPQ8646 command table -- Block Read of 0x9c
	 * on this silicon wedges SCL low for the rest of bus life (wire
	 * trace shows ret=-71 EPROTO followed by every subsequent xfer
	 * returning -EAGAIN, even after i2c-imx's "stuck low" recovery).
	 * IC_DEVICE_ID / IC_DEVICE_REV are byte-reads also undocumented;
	 * gate them for the same defensive reason. The
	 * pmbus_check_block_register caller in pmbus_core consults this
	 * hook first and treats -ENXIO as "block register unsupported,
	 * skip the actual read".
	 */
	case PMBUS_MFR_LOCATION:	/* 0x9C */
	case PMBUS_MFR_DATE:		/* 0x9D */
	case PMBUS_MFR_SERIAL:		/* 0x9E */
	case PMBUS_IC_DEVICE_ID:	/* 0xAD */
	case PMBUS_IC_DEVICE_REV:	/* 0xAE */
		MPQ8646_TRACE("  unsupported mfr-info reg 0x%02x -> ENXIO\n", reg);
		return -ENXIO;
	default:
		return -ENODATA;
	}
}

/*
 * Per-chip write_byte hook for the mpq8646 variant.
 *
 *   - CLEAR_FAULTS (0x03) used to be swallowed defensively while
 *     the SCL-stretch root cause was unknown. Bench-verified
 *     2026-05-14 on the post-MFR_LOCATION-gate driver: CLEAR_FAULTS
 *     Send-Byte completes cleanly, no stretch. Stop swallowing so
 *     the standard hwmon alarm-acknowledge path
 *     (echo 1 > /sys/class/hwmon/hwmonN/in1_alarm) actually reaches
 *     the chip. The clear_faults_swallowed stat counter is kept
 *     for historical compatibility but should now stay at 0.
 *
 *     The chip-specific NVM post-mortem clearing (CLEAR_LAST_FAULT
 *     0x08 gated by MFR_CFG_EXT 0xF5 bit[6]) is NOT exposed via
 *     this hook; it lives in debugfs as clear_protection_last /
 *     clear_protection_last_force, which the operator triggers
 *     explicitly. CLEAR_FAULTS never erases PROTECTION_LAST.
 *
 *   - PMBUS_PAGE (0x00) write is redundant on this single-page
 *     chip and has been observed in trace data prior to a
 *     telemetry read. Block it defensively; the core should
 *     already gate it on info->pages > 1 but we don't want a
 *     framework regression to break this driver silently.
 */
static int mpq8646_write_byte(struct i2c_client *client, int page, u8 value)
{
	struct mpq8646_priv *priv = mpq8646_priv_from_client(client);

	atomic_inc(&priv->write_byte_calls);
	MPQ8646_TRACE("write_byte page=%d value=0x%02x\n", page, value);

	if (priv->debug_delay_us)
		udelay(priv->debug_delay_us);

	if (value == PMBUS_PAGE) {
		atomic_inc(&priv->page_writes_swallowed);
		return 0;
	}

	return -ENODATA;	/* let core do the standard direct write */
}

/*
 * Per-chip write_word_data hook for the mpq8646 variant.
 *
 * Used to intercept the four PMBUS_VIRT_RESET_*_HISTORY virtual
 * registers that pmbus_core exposes as
 *   /sys/class/hwmon/hwmonN/in1_reset_history    (VIN)
 *   /sys/class/hwmon/hwmonN/in2_reset_history    (VOUT)
 *   /sys/class/hwmon/hwmonN/curr1_reset_history  (IOUT)
 *   /sys/class/hwmon/hwmonN/temp1_reset_history  (TEMP)
 * for any chip whose info has the matching PMBUS_HAVE_* flag AND a
 * write_word_data hook that doesn't return -ENODATA for the virt reg.
 *
 * The MPQ8646 / MPQ8646 silicon doesn't carry chip-side peak / min /
 * max history registers, so the standard "reset peaks" semantics
 * don't strictly apply. We re-purpose the reset surface as the
 * standard hwmon-class fault-acknowledge: writing 1 to any of the
 * four files sends PMBUS_CLEAR_FAULTS (0x03) Send-Byte and clears
 * the latched status bits the chip is currently exposing via
 * STATUS_WORD / STATUS_VOUT / STATUS_IOUT / STATUS_INPUT /
 * STATUS_TEMPERATURE. The hwmon ABI's `*_alarm` files stay
 * read-only (upstream gap) but operators get the discoverable
 * "echo 1 to acknowledge" path they expect.
 *
 * Reference: ltc2978.c::ltc2978_write_word_data which uses the
 * same virtual-register channel for its real chip-side peak reset.
 *
 * NB: this does NOT clear PROTECTION_LAST (0xFB) -- that NVM trail
 * is preserved per the MPS datasheet. Use the
 * clear_protection_last[_force] debugfs files for that.
 */
static int mpq8646_write_word_data(struct i2c_client *client, int page,
				   int reg, u16 word)
{
	struct mpq8646_priv *priv = mpq8646_priv_from_client(client);
	int rc;

	switch (reg) {
	case PMBUS_VIRT_RESET_VIN_HISTORY:
	case PMBUS_VIRT_RESET_VOUT_HISTORY:
	case PMBUS_VIRT_RESET_IOUT_HISTORY:
	case PMBUS_VIRT_RESET_TEMP_HISTORY:
		MPQ8646_TRACE("reset_history virt reg=0x%04x -> CLEAR_FAULTS\n",
			      reg);
		rc = i2c_smbus_write_byte(priv->client, PMBUS_CLEAR_FAULTS);
		if (rc < 0)
			MPQ8646_TRACE("  CLEAR_FAULTS rc=%d\n", rc);
		return rc < 0 ? rc : 0;
	default:
		return -ENODATA;	/* let pmbus_core do the direct write */
	}
}

static int mpq8646_read_word_data(struct i2c_client *client, int page,
				  int phase, int reg)
{
	struct mpq8646_priv *priv = mpq8646_priv_from_client(client);
	int rc;

	atomic_inc(&priv->read_word_calls);
	MPQ8646_TRACE("read_word_data page=%d phase=%d reg=0x%02x%s\n",
		      page, phase, reg,
		      priv->debug_force_raw_xfer ? " [force-raw]" : "");

	if (priv->debug_delay_us)
		udelay(priv->debug_delay_us);

	switch (reg) {
	case PMBUS_READ_VIN:		/* 0x88 */
	case PMBUS_READ_VOUT:		/* 0x8B */
	case PMBUS_READ_IOUT:		/* 0x8C */
	case PMBUS_READ_TEMPERATURE_1:	/* 0x8D */
	case PMBUS_STATUS_WORD:		/* 0x79 */
	/*
	 * Threshold limit registers -- let pmbus_core's standard
	 * limit-attribute machinery (inX_max / inX_crit / inX_min /
	 * inX_lcrit / currX_max / currX_crit / tempX_max / tempX_crit)
	 * probe + create the sysfs files. pmbus_check_word_register
	 * issues a read of each one to verify chip support; returning
	 * the chip's actual value from i2c_smbus_read_word_data is the
	 * correct semantic.
	 *
	 *   VOUT_OV_FAULT_LIMIT 0x40  -> in2_crit  (VOUT over-volt)
	 *   VOUT_OV_WARN_LIMIT  0x42  -> in2_max
	 *   VOUT_UV_WARN_LIMIT  0x43  -> in2_min
	 *   VOUT_UV_FAULT_LIMIT 0x44  -> in2_lcrit
	 *   IOUT_OC_FAULT_LIMIT 0x46  -> curr1_crit
	 *   IOUT_OC_WARN_LIMIT  0x4A  -> curr1_max
	 *   OT_FAULT_LIMIT      0x4F  -> temp1_crit
	 *   OT_WARN_LIMIT       0x51  -> temp1_max
	 *   VIN_OV_FAULT_LIMIT  0x55  -> in1_crit  (VIN over-volt)
	 *   VIN_OV_WARN_LIMIT   0x57  -> in1_max
	 *   VIN_UV_WARN_LIMIT   0x58  -> in1_min
	 *   VIN_UV_FAULT_LIMIT  0x59  -> in1_lcrit
	 *
	 * IOUT under-current (PMBUS_IOUT_UC_FAULT_LIMIT 0x4B) and
	 * under-temperature (UT_WARN_LIMIT 0x52 / UT_FAULT_LIMIT 0x53)
	 * are intentionally omitted -- not useful for this rail (the
	 * +0V8 core supply can't credibly under-current under load, and
	 * "die too cold" isn't an actionable alarm). Add cases here if
	 * a future operator scenario needs them.
	 */
	case PMBUS_VOUT_OV_FAULT_LIMIT:	/* 0x40 */
	case PMBUS_VOUT_OV_WARN_LIMIT:	/* 0x42 */
	case PMBUS_VOUT_UV_WARN_LIMIT:	/* 0x43 */
	case PMBUS_VOUT_UV_FAULT_LIMIT:	/* 0x44 */
	case PMBUS_IOUT_OC_FAULT_LIMIT:	/* 0x46 */
	case PMBUS_IOUT_OC_WARN_LIMIT:	/* 0x4A */
	case PMBUS_OT_FAULT_LIMIT:	/* 0x4F */
	case PMBUS_OT_WARN_LIMIT:	/* 0x51 */
	case PMBUS_VIN_OV_FAULT_LIMIT:	/* 0x55 */
	case PMBUS_VIN_OV_WARN_LIMIT:	/* 0x57 */
	case PMBUS_VIN_UV_WARN_LIMIT:	/* 0x58 */
	case PMBUS_VIN_UV_FAULT_LIMIT:	/* 0x59 */
		break;
	/*
	 * Virtual write-only RESET_*_HISTORY regs: pmbus_core probes
	 * accessibility via pmbus_check_word_register (which issues a
	 * read) BEFORE creating the writeonly inX_reset_history /
	 * currX_reset_history / tempX_reset_history sysfs files. We
	 * report them as "supported" by returning 0 here so the attrs
	 * are created; the actual reset happens in our write_word_data
	 * hook, which translates the virt write to a CLEAR_FAULTS
	 * Send-Byte.
	 */
	case PMBUS_VIRT_RESET_VIN_HISTORY:
	case PMBUS_VIRT_RESET_VOUT_HISTORY:
	case PMBUS_VIRT_RESET_IOUT_HISTORY:
	case PMBUS_VIRT_RESET_TEMP_HISTORY:
		return 0;
	default:
		return -ENXIO;	/* tell core: register unsupported */
	}

	if (priv->debug_force_raw_xfer)
		rc = mpq8646_raw_xfer_rword(client, reg);
	else
		rc = i2c_smbus_read_word_data(client, reg);

	if (rc < 0)
		atomic_inc(&priv->read_word_err);

	MPQ8646_TRACE("  reg=0x%02x rc=%d\n", reg, rc);
	return rc;
}

static struct pmbus_driver_info mpq8646_info = {
	.pages = 1,
	.format[PSC_VOLTAGE_IN] = direct,
	.format[PSC_CURRENT_OUT] = direct,
	.format[PSC_TEMPERATURE] = direct,
	.m[PSC_VOLTAGE_IN] = 4,
	.b[PSC_VOLTAGE_IN] = 0,
	.R[PSC_VOLTAGE_IN] = 1,
	.m[PSC_CURRENT_OUT] = 16,
	.b[PSC_CURRENT_OUT] = 0,
	.R[PSC_CURRENT_OUT] = 0,
	.m[PSC_TEMPERATURE] = 1,
	.b[PSC_TEMPERATURE] = 0,
	.R[PSC_TEMPERATURE] = 0,
	/*
	 *   - PMBUS_HAVE_STATUS_{INPUT,VOUT,IOUT,TEMP}: per-rail alarm
	 *     drill-down. mpq8646_read_byte_data above lets these regs
	 *     pass through to a direct read, so pmbus_core's standard
	 *     decode populates inX_alarm / currX_alarm / tempX_alarm
	 *     with bit-precise status instead of mirroring STATUS_WORD.
	 *
	 * Threshold sysfs (inX_max / inX_crit / currX_max / currX_crit /
	 * tempX_max / tempX_crit) is gated by pmbus_check_word_register
	 * on each limit reg, NOT by a dedicated PMBUS_HAVE_*_LIMIT flag
	 * (no such flags exist in pmbus.h). The threshold cases listed
	 * in mpq8646_read_word_data are what gates these attrs on; the
	 * chip's own VIN_OV_FAULT_LIMIT / OV_WARN_LIMIT /
	 * IOUT_OC_FAULT_LIMIT / OC_WARN_LIMIT / OT_FAULT_LIMIT /
	 * OT_WARN_LIMIT values populate them. Writes go through
	 * pmbus_core's standard write path (our write_word_data hook
	 * returns -ENODATA for non-VIRT_RESET regs).
	 */
	.func[0] = PMBUS_HAVE_VIN | PMBUS_HAVE_VOUT |
		   PMBUS_HAVE_IOUT | PMBUS_HAVE_TEMP |
		   PMBUS_HAVE_STATUS_INPUT | PMBUS_HAVE_STATUS_VOUT |
		   PMBUS_HAVE_STATUS_IOUT | PMBUS_HAVE_STATUS_TEMP,
};

#if IS_ENABLED(CONFIG_REGULATOR)
/*
 * Expose the single +0V8 rail as a Linux regulator. PMBUS_REGULATOR
 * generates a struct regulator_desc with `.ops = pmbus_regulator_ops`
 * (the pmbus_core implementation that translates
 * regulator_enable/disable into OPERATION (0x01) writes,
 * regulator_set_voltage into VOUT_COMMAND (0x21) writes, and
 * regulator_get_voltage into READ_VOUT (0x8B) reads through our
 * read_word_data hook). `.init_cb = pmbus_regulator_init_cb`
 * cross-checks the chip's VOUT_MODE on probe.
 *
 * Single page (info->pages = 1), so a single descriptor named "vout"
 * with page 0. No voltage-step bounds set -- the framework derives
 * legal range from VOUT_MIN (0x2B) / VOUT_MAX (0x24) at probe.
 *
 * Reference: ltc2978.c lines 581-602 (multi-page variant).
 */
static const struct regulator_desc mpq8646_reg_desc[] = {
	PMBUS_REGULATOR("vout", 0),
};
#endif /* CONFIG_REGULATOR */

#if IS_ENABLED(CONFIG_NVMEM)
/*
 * NVMEM snapshot exposure. Surfaces the chip's NVM-backed
 * observability registers as a single contiguous read at
 *   /sys/bus/nvmem/devices/<i2c-name>/nvmem
 * for fleet-scale post-mortem capture (a single `cat` returns
 * the full persistent state).
 *
 * Unlike adm1266.c (which has a 2 KiB contiguous NVM blackbox
 * with CRC8 framing), the MPQ8646 silicon exposes only individual
 * register accesses. The "snapshot" below is therefore synthetic:
 * each nvmem read fetches the listed registers on-demand and
 * packs them into the requested byte range. Layout is stable so
 * userspace can parse via standard offsets (or via DT
 * nvmem-cells declarations -- not done here, can be added later).
 *
 * Layout (16 bytes):
 *   offset 0..1   PROTECTION_LAST (0xFB)    word, LE     -- NVM
 *   offset 2..3   MFR_RETRY_TIMES (0xF4)    word, LE     -- NVM
 *   offset 4..5   MFR_CONFIG_ID   (0xC0)    word, LE     -- NVM
 *   offset 6..7   MFR_VBOOT_CFG   (0xFC)    word, LE     -- NVM
 *   offset 8      MFR_SILICON_REV (0xC3)    byte         -- NVM
 *   offset 9..15  reserved (zero-fill, leaves room for additions)
 */
#define MPQ8646_NVMEM_SIZE	16

struct mpq8646_nvmem_entry {
	unsigned int	off;
	u8		reg;
	bool		is_word;
};

static const struct mpq8646_nvmem_entry mpq8646_nvmem_map[] = {
	{ 0, MPS_PROTECTION_LAST, true  },
	{ 2, MPS_MFR_RETRY_TIMES, true  },
	{ 4, MPS_MFR_CONFIG_ID,   true  },
	{ 6, MPS_MFR_VBOOT_CFG,   true  },
	{ 8, MPS_MFR_SILICON_REV, false },
};

static int mpq8646_nvmem_read(void *data, unsigned int offset, void *val,
			      size_t bytes)
{
	struct mpq8646_priv *priv = data;
	u8 *out = val;
	size_t i;

	if (offset >= MPQ8646_NVMEM_SIZE)
		return -EINVAL;
	if (offset + bytes > MPQ8646_NVMEM_SIZE)
		bytes = MPQ8646_NVMEM_SIZE - offset;

	/*
	 * Zero-fill first so reserved bytes (offset 9..15) and any
	 * per-entry read errors leave deterministic 0x00 in the
	 * output -- consumers can distinguish "field absent" from
	 * "live value" by checking PROTECTION_LAST!=0 etc.
	 */
	memset(out, 0, bytes);

	for (i = 0; i < ARRAY_SIZE(mpq8646_nvmem_map); i++) {
		const struct mpq8646_nvmem_entry *e = &mpq8646_nvmem_map[i];
		unsigned int e_start = e->off;
		unsigned int e_end = e_start + (e->is_word ? 2 : 1);
		u8 raw[2];
		int rc;
		unsigned int j;

		if (e_end <= offset || e_start >= offset + bytes)
			continue;	/* outside requested slice */

		if (e->is_word)
			rc = i2c_smbus_read_word_data(priv->client, e->reg);
		else
			rc = i2c_smbus_read_byte_data(priv->client, e->reg);
		if (rc < 0)
			continue;	/* leave the zero-fill in place */

		raw[0] = rc & 0xff;
		raw[1] = (rc >> 8) & 0xff;

		for (j = 0; j < e_end - e_start; j++) {
			unsigned int abs = e_start + j;

			if (abs >= offset && abs < offset + bytes)
				out[abs - offset] = raw[j];
		}
	}
	return 0;
}
#endif /* CONFIG_NVMEM */

static const struct i2c_device_id mpq8646_id[] = {
	{ "mpq8646", 0 },
	{ },
};
MODULE_DEVICE_TABLE(i2c, mpq8646_id);

static const struct of_device_id __maybe_unused mpq8646_of_match[] = {
	{ .compatible = "mps,mpq8646" },
	{}
};
MODULE_DEVICE_TABLE(of, mpq8646_of_match);

/*
 * MPQ8646 silicon advertises PEC support in CAPABILITY (19h)
 * bit 7. The kernel pmbus_init_common() reads CAPABILITY and
 * auto-enables I2C_CLIENT_PEC when both the chip and the i2c
 * controller claim PEC capability. Once PEC is on, every
 * subsequent SMBus transaction on this chip stretches SCL
 * forever.
 *
 * Set PMBUS_NO_CAPABILITY in the platform-data flags so
 * pmbus_init_common() skips the CAPABILITY read entirely and
 * leaves I2C_CLIENT_PEC cleared. Matches mpq7932.c / pli1209bc.c
 * precedent for the same class of silicon quirk.
 */
static struct pmbus_platform_data mpq8646_no_pec_pdata = {
	.flags = PMBUS_NO_CAPABILITY,
};

#ifdef CONFIG_DEBUG_FS
/*
 * Debugfs interface for bench diagnostics. The probes call the
 * same lower-level functions as the production hooks, so they
 * exercise the real wire paths. Each probe stashes its result in
 * priv->last_probe_{rc,data} for the operator to read back.
 *
 * Layout:
 *   /sys/kernel/debug/mpq8646/<bus>-<addr>/
 *       probe_smbus_rword   echo <reg> -- call i2c_smbus_read_word_data
 *       probe_smbus_rbyte   echo <reg> -- call i2c_smbus_read_byte_data
 *                                         (use for 0x10 / 0x19 / 0x78 /
 *                                          0x98 -- the regs that bypass
 *                                          our info hooks in probe)
 *       probe_raw_xfer      echo <reg> -- call i2c_transfer manually
 *       probe_page_write    echo <pg>  -- write PMBUS_PAGE = pg
 *       probe_clear_faults  echo 1     -- send CLEAR_FAULTS Send-Byte
 *       force_raw_xfer      0|1        -- production read_word_data path
 *       delay_us            <N>        -- udelay before each hook
 *       last_probe          read-only  -- "rc=<rc> data=0x<hex>"
 *       stats               read-only  -- counters
 *       reset_stats         write-only -- zero counters
 *
 * The probes deliberately call i2c_smbus_* / i2c_transfer
 * directly (NOT pmbus_read_word_data) so the operator can see the
 * raw SMBus emulator path without any pmbus_core layering.
 */

static int mpq8646_dbg_probe_smbus_rword(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;
	int rc;

	rc = i2c_smbus_read_word_data(priv->client, (u8)val);
	priv->last_probe_rc = rc;
	priv->last_probe_data = (rc < 0) ? 0 : (u16)rc;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_probe_smbus_rword_fops,
			 NULL, mpq8646_dbg_probe_smbus_rword, "%llu\n");

/*
 * Byte-granularity A/B knob. The probe-time direct calls in
 * pmbus_init_common() that bypass our info hooks are byte reads of
 * PMBUS_REVISION (0x98), the STATUS_BYTE fallback (0x78), and the
 * CAPABILITY read at 0x19 when PMBUS_NO_CAPABILITY is NOT set.
 * Pointing this knob at those addresses lets us reproduce + isolate
 * the wedge after a power-cycle without touching the rest of the
 * pmbus stack.
 */
static int mpq8646_dbg_probe_smbus_rbyte(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;
	int rc;

	rc = i2c_smbus_read_byte_data(priv->client, (u8)val);
	priv->last_probe_rc = rc;
	priv->last_probe_data = (rc < 0) ? 0 : (u8)rc;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_probe_smbus_rbyte_fops,
			 NULL, mpq8646_dbg_probe_smbus_rbyte, "%llu\n");

static int mpq8646_dbg_probe_raw_xfer(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;
	int rc;

	rc = mpq8646_raw_xfer_rword(priv->client, (u8)val);
	priv->last_probe_rc = rc;
	priv->last_probe_data = (rc < 0) ? 0 : (u16)rc;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_probe_raw_xfer_fops,
			 NULL, mpq8646_dbg_probe_raw_xfer, "%llu\n");

static int mpq8646_dbg_probe_page_write(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;
	int rc;

	rc = i2c_smbus_write_byte_data(priv->client, PMBUS_PAGE, (u8)val);
	priv->last_probe_rc = rc;
	priv->last_probe_data = 0;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_probe_page_write_fops,
			 NULL, mpq8646_dbg_probe_page_write, "%llu\n");

static int mpq8646_dbg_probe_clear_faults(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;
	int rc;

	if (!val)
		return 0;
	rc = i2c_smbus_write_byte(priv->client, PMBUS_CLEAR_FAULTS);
	priv->last_probe_rc = rc;
	priv->last_probe_data = 0;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_probe_clear_faults_fops,
			 NULL, mpq8646_dbg_probe_clear_faults, "%llu\n");

static int mpq8646_dbg_last_probe_show(struct seq_file *s, void *unused)
{
	struct mpq8646_priv *priv = s->private;

	seq_printf(s, "rc=%d data=0x%04x\n",
		   priv->last_probe_rc, priv->last_probe_data);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mpq8646_dbg_last_probe);

static int mpq8646_dbg_stats_show(struct seq_file *s, void *unused)
{
	struct mpq8646_priv *priv = s->private;

	seq_printf(s,
		   "read_byte_calls        : %d\n"
		   "read_word_calls        : %d\n"
		   "write_byte_calls       : %d\n"
		   "read_byte_err          : %d\n"
		   "read_word_err          : %d\n"
		   "clear_faults_swallowed : %d\n"
		   "page_writes_swallowed  : %d\n"
		   "force_raw_xfer         : %d\n"
		   "delay_us               : %u\n",
		   atomic_read(&priv->read_byte_calls),
		   atomic_read(&priv->read_word_calls),
		   atomic_read(&priv->write_byte_calls),
		   atomic_read(&priv->read_byte_err),
		   atomic_read(&priv->read_word_err),
		   atomic_read(&priv->clear_faults_swallowed),
		   atomic_read(&priv->page_writes_swallowed),
		   priv->debug_force_raw_xfer,
		   priv->debug_delay_us);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mpq8646_dbg_stats);

static int mpq8646_dbg_reset_stats(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;

	if (!val)
		return 0;
	atomic_set(&priv->read_byte_calls, 0);
	atomic_set(&priv->read_word_calls, 0);
	atomic_set(&priv->write_byte_calls, 0);
	atomic_set(&priv->read_byte_err, 0);
	atomic_set(&priv->read_word_err, 0);
	atomic_set(&priv->clear_faults_swallowed, 0);
	atomic_set(&priv->page_writes_swallowed, 0);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_reset_stats_fops,
			 NULL, mpq8646_dbg_reset_stats, "%llu\n");

/*
 * Render a 16-bit value with its bit-name decode. Used by the
 * status_decoded and protection_last show handlers.
 */
static void mpq8646_print_bits(struct seq_file *s, u16 v,
			       const struct mpq_status_bit *tab)
{
	const struct mpq_status_bit *t;
	bool first = true;

	seq_printf(s, "0x%04x", v);
	if (!v) {
		seq_puts(s, " [clean]\n");
		return;
	}
	seq_puts(s, " [");
	for (t = tab; t->mask; t++) {
		if (v & t->mask) {
			if (!first)
				seq_putc(s, ' ');
			seq_puts(s, t->name);
			first = false;
		}
	}
	seq_puts(s, "]\n");
}

/*
 * status_decoded: read PMBUS_STATUS_WORD (0x79) and render with MPS
 * bit-name extensions. Mirrors what U-Boot's mps_pmbus.c prints at
 * boot, but accessible at any time post-bind.
 */
static int mpq8646_dbg_status_decoded_show(struct seq_file *s, void *unused)
{
	struct mpq8646_priv *priv = s->private;
	int rc;

	rc = i2c_smbus_read_word_data(priv->client, PMBUS_STATUS_WORD);
	if (rc < 0) {
		seq_printf(s, "ERROR: STATUS_WORD read failed (%d)\n", rc);
		return 0;
	}
	seq_puts(s, "STATUS_WORD: ");
	mpq8646_print_bits(s, (u16)rc, mpq8646_status_word_bits);
	seq_puts(s, "(MPS extensions: bit12=NVM_SUMMARY, bit8=WATCH_DOG, bit0=DRMOS_FAULT)\n");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mpq8646_dbg_status_decoded);

/*
 * protection_last: read MPS_PROTECTION_LAST (0xFB) and render with
 * the chip-specific bit table. NVM-backed; survives chip POR. This
 * is the post-mortem trail the SoC has no other way to obtain --
 * U-Boot exposes it via `pmbus mps last`.
 */
static int mpq8646_dbg_protection_last_show(struct seq_file *s, void *unused)
{
	struct mpq8646_priv *priv = s->private;
	int rc;

	mutex_lock(&priv->mps_lock);
	rc = i2c_smbus_read_word_data(priv->client, MPS_PROTECTION_LAST);
	mutex_unlock(&priv->mps_lock);

	if (rc < 0) {
		seq_printf(s, "ERROR: PROTECTION_LAST read failed (%d)\n", rc);
		return 0;
	}
	seq_puts(s, "PROTECTION_LAST: ");
	mpq8646_print_bits(s, (u16)rc, mpq8646_protection_last_bits);
	seq_puts(s, "(NVM-backed, survives chip POR; clear via clear_protection_last[_force])\n");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mpq8646_dbg_protection_last);

/*
 * Read-only debugfs surface for chip-config introspection. Each
 * entry maps a single PMBus command code to a debugfs file that
 * dumps the raw register value as hex (no decode -- the chip's
 * MPS datasheet is the source of truth for bit-level meaning).
 *
 * Two classes:
 *
 *  - MPS vendor extensions (`mfr_*` family) -- not in PMBus 1.3:
 *      MFR_CONFIG_ID (0xC0)    16-bit  board/SKU NVM ID
 *      MFR_SILICON_REV (0xC3)   8-bit  die rev, distinguishes
 *                                       MPQ8646 vs MPQ8646 silicon
 *      MFR_RETRY_TIMES (0xF4)  16-bit  fault-retry counter,
 *                                       observability of self-recovery
 *      MFR_VBOOT_CFG (0xFC)    16-bit  ADDR_VBOOT level latched
 *                                       at POR (explains the chip's
 *                                       i2c address selection)
 *
 *  - PMBus 1.3 standard timing / UVLO knobs:
 *      VIN_ON (0x35) / VIN_OFF (0x36)             linear11 word
 *      TON_DELAY (0x60) / TON_RISE (0x61)         linear11 word
 *      TOFF_DELAY (0x64) / TOFF_FALL (0x65)       linear11 word
 *
 * Pattern lifted from `max20730.c` (16 vendor regs via seq_file
 * + per-reg context) and `dps920ab.c` (lightweight per-reg
 * debugfs hook into pmbus_get_debugfs_dir).
 *
 * To make this writable (e.g. runtime ramp tuning) one would add
 * a separate writable fop set; currently all entries are 0444.
 */
struct mpq8646_dbg_reg {
	u8		reg;
	bool		is_word;
	bool		writable;	/* true => 0600 r/w file via DEFINE_DEBUGFS_ATTRIBUTE */
	const char	*name;
};

/*
 * Read-only entries use the seq_file show below (width-aware
 * "0x%04x" / "0x%02x" formatting). Writable entries use the
 * DEFINE_DEBUGFS_ATTRIBUTE pair further down, which accepts
 * "0xN" / decimal writes and prints "0xN\n" on read.
 *
 *   on_off_config (0x02) -- PMBus 1.3 byte; selects PMBus vs CTRL-pin
 *                            on/off source + active polarity. Board-
 *                            specific provisioning knob.
 *   vout_margin_high/low (0x25/0x26) -- PMBus 1.3 word setpoints
 *                            selected by OPERATION margin modes
 *                            (used during production VOUT validation).
 *   mfr_pmbus_lock (0xEE) -- MPS 16-bit lock. bits[1:0] = 0b00 / 0b01 /
 *                            0b11 per datasheet line 9113. POR
 *                            default 0; PG-negative edge auto-resets.
 */
static const struct mpq8646_dbg_reg mpq8646_dbg_regs[] = {
	/* MPS vendor extensions (read-only identity / observability) */
	{ MPS_MFR_CONFIG_ID,        true,  false, "mfr_config_id" },
	{ MPS_MFR_CONFIG_CODE_REV,  true,  false, "mfr_config_code_rev" },
	{ MPS_MFR_SILICON_REV,      false, false, "mfr_silicon_rev" },
	{ MPS_MFR_RETRY_TIMES,      true,  false, "mfr_retry_times" },
	{ MPS_MFR_VBOOT_CFG,        true,  false, "mfr_vboot_cfg" },
	/* MPS vendor extension -- user-writable product revision string */
	{ MPS_MFR_PRODUCT_REV_USER, true,  true,  "mfr_product_rev_user" },
	/* PMBus 1.3 standard timing / UVLO (read-only introspection) */
	{ PMBUS_VIN_ON,             true,  false, "vin_on" },
	{ PMBUS_VIN_OFF,            true,  false, "vin_off" },
	{ PMBUS_TON_DELAY,          true,  false, "ton_delay" },
	{ PMBUS_TON_RISE,           true,  false, "ton_rise" },
	{ PMBUS_TOFF_DELAY,         true,  false, "toff_delay" },
	{ PMBUS_TOFF_FALL,          true,  false, "toff_fall" },
	/* PMBus 1.3 control / margin (read+write) */
	{ PMBUS_ON_OFF_CONFIG,      false, true,  "on_off_config" },
	{ PMBUS_VOUT_MARGIN_HIGH,   true,  true,  "vout_margin_high" },
	{ PMBUS_VOUT_MARGIN_LOW,    true,  true,  "vout_margin_low" },
	/* MPS PMBus-level write-protect (read+write) */
	{ MPS_MFR_PMBUS_LOCK,       true,  true,  "mfr_pmbus_lock" },
};

struct mpq8646_dbg_reg_ctx {
	struct mpq8646_priv		*priv;
	const struct mpq8646_dbg_reg	*desc;
};

static int mpq8646_dbg_reg_show(struct seq_file *s, void *unused)
{
	struct mpq8646_dbg_reg_ctx *ctx = s->private;
	int rc;

	if (ctx->desc->is_word)
		rc = i2c_smbus_read_word_data(ctx->priv->client,
					      ctx->desc->reg);
	else
		rc = i2c_smbus_read_byte_data(ctx->priv->client,
					      ctx->desc->reg);

	if (rc < 0) {
		seq_printf(s, "ERROR: reg 0x%02x (%s) read failed (%d)\n",
			   ctx->desc->reg, ctx->desc->name, rc);
		return 0;
	}
	seq_printf(s, "0x%0*x\n", ctx->desc->is_word ? 4 : 2, rc);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mpq8646_dbg_reg);

/*
 * Read/write counterparts for the same ctx descriptor. The format
 * string "0x%llx\n" matches the read-only seq_file output's hex
 * shape (sans width-zero-padding, which DEFINE_DEBUGFS_ATTRIBUTE
 * can't express). Operator writes accept decimal or 0xhex via
 * the framework's standard u64 parsing.
 */
static int mpq8646_dbg_reg_get(void *data, u64 *val)
{
	struct mpq8646_dbg_reg_ctx *ctx = data;
	int rc;

	if (ctx->desc->is_word)
		rc = i2c_smbus_read_word_data(ctx->priv->client,
					      ctx->desc->reg);
	else
		rc = i2c_smbus_read_byte_data(ctx->priv->client,
					      ctx->desc->reg);
	if (rc < 0)
		return rc;
	*val = rc;
	return 0;
}

static int mpq8646_dbg_reg_set(void *data, u64 val)
{
	struct mpq8646_dbg_reg_ctx *ctx = data;
	int rc;

	if (ctx->desc->is_word)
		rc = i2c_smbus_write_word_data(ctx->priv->client,
					       ctx->desc->reg, (u16)val);
	else
		rc = i2c_smbus_write_byte_data(ctx->priv->client,
					       ctx->desc->reg, (u8)val);
	return rc < 0 ? rc : 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_reg_rw_fops,
			 mpq8646_dbg_reg_get, mpq8646_dbg_reg_set, "0x%llx\n");

/*
 * clear_protection_last: bare CLEAR_LAST_FAULT (0x08) Send-Byte.
 * The chip silently no-ops unless MFR_CFG_EXT bit[6] is set;
 * if PROTECTION_LAST doesn't change after this, the gate is closed
 * -- use clear_protection_last_force to open it. Non-destructive
 * by itself.
 */
static int mpq8646_dbg_clear_protection_last(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;
	int rc;

	if (!val)
		return 0;

	mutex_lock(&priv->mps_lock);
	rc = i2c_smbus_write_byte(priv->client, MPS_CLEAR_LAST_FAULT);
	mutex_unlock(&priv->mps_lock);

	priv->last_probe_rc = rc;
	priv->last_probe_data = 0;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_clear_protection_last_fops,
			 NULL, mpq8646_dbg_clear_protection_last, "%llu\n");

/*
 * clear_protection_last_force: the 6-step unlock dance. DESTRUCTIVE
 * -- erases the NVM post-mortem trail. Mirrors U-Boot's
 * `pmbus mps clear force` (drivers/power/regulator/mpq8646.c
 * :mps_do_clear_force).
 *
 *   1. read WRITE_PROTECT (0x10) and MFR_CFG_EXT (0xF5) for restore
 *   2. clear WRITE_PROTECT (if non-zero)
 *   3. set MFR_CFG_EXT bit[6] = 1, preserving all other bits
 *   4. send CLEAR_LAST_FAULT (0x08)
 *   5. restore MFR_CFG_EXT (closes the gate)
 *   6. restore WRITE_PROTECT
 *
 * Reads/writes WRITE_PROTECT and MFR_CFG_EXT directly via
 * i2c_smbus_* to bypass the chip-driver shims (our read_byte_data
 * hook returns 0 for WRITE_PROTECT for the probe path; this
 * operator-driven path needs the real chip value).
 */
static int mpq8646_dbg_clear_protection_last_force(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;
	int rc, last_rc;
	int wp_orig, cfg_orig;

	if (!val)
		return 0;

	mutex_lock(&priv->mps_lock);

	wp_orig = i2c_smbus_read_byte_data(priv->client, PMBUS_WRITE_PROTECT);
	if (wp_orig < 0) {
		priv->last_probe_rc = wp_orig;
		dev_warn(&priv->client->dev,
			 "clear_protection_last_force: WRITE_PROTECT read failed (%d), aborting\n",
			 wp_orig);
		goto out;
	}
	cfg_orig = i2c_smbus_read_word_data(priv->client, MPS_MFR_CFG_EXT);
	if (cfg_orig < 0) {
		priv->last_probe_rc = cfg_orig;
		dev_warn(&priv->client->dev,
			 "clear_protection_last_force: MFR_CFG_EXT read failed (%d), aborting\n",
			 cfg_orig);
		goto out;
	}

	if (wp_orig != 0) {
		rc = i2c_smbus_write_byte_data(priv->client,
					       PMBUS_WRITE_PROTECT, 0);
		if (rc < 0) {
			priv->last_probe_rc = rc;
			dev_warn(&priv->client->dev,
				 "clear_protection_last_force: WP clear failed (%d), aborting\n",
				 rc);
			goto out;
		}
	}

	rc = i2c_smbus_write_word_data(priv->client, MPS_MFR_CFG_EXT,
				       (u16)cfg_orig | MPS_MFR_CFG_EXT_CLR_LAST_EN);
	if (rc < 0) {
		priv->last_probe_rc = rc;
		dev_warn(&priv->client->dev,
			 "clear_protection_last_force: gate open failed (%d)\n",
			 rc);
		goto restore_wp;
	}

	last_rc = i2c_smbus_write_byte(priv->client, MPS_CLEAR_LAST_FAULT);
	priv->last_probe_rc = last_rc;
	if (last_rc < 0)
		dev_warn(&priv->client->dev,
			 "clear_protection_last_force: CLEAR_LAST_FAULT failed (%d) even with gate open\n",
			 last_rc);

	/*
	 * Close the gate. The chip enters an undocumented NVM-busy state
	 * for ~1 ms after CLEAR_LAST_FAULT and NACKs the next write with
	 * -ENXIO (-6). The datasheet Rev. 1.0 documents neither a
	 * tNVM_BUSY parameter nor a polling mechanism (the PMBus 1.3
	 * Timing Characteristics table only lists standard bus-level
	 * numbers, and "CLEAR_LAST_FAULT (08h)" / "MFR_CFG_EXT (F5h)" are
	 * silent on the inter-command quiet period).
	 *
	 * 5 attempts with a 2..4 ms gap each gives a total ~20 ms
	 * window before giving up. It is well above the empirical ~1 ms
	 * NVM-busy quiescence we measured on the bench.
	 */
	for (int attempt = 0; attempt < MPQ8646_NVM_RETRY_MAX; attempt++) {
		rc = i2c_smbus_write_word_data(priv->client, MPS_MFR_CFG_EXT,
					       (u16)cfg_orig);
		if (rc >= 0)
			break;
		usleep_range(MPQ8646_NVM_RETRY_DELAY_US_MIN,
			     MPQ8646_NVM_RETRY_DELAY_US_MAX);
	}
	if (rc < 0)
		dev_warn(&priv->client->dev,
			 "clear_protection_last_force: MFR_CFG_EXT restore failed after retries (%d) -- gate may stay open until POR\n",
			 rc);

restore_wp:
	if (wp_orig != 0) {
		rc = i2c_smbus_write_byte_data(priv->client,
					       PMBUS_WRITE_PROTECT,
					       (u8)wp_orig);
		if (rc < 0)
			dev_warn(&priv->client->dev,
				 "clear_protection_last_force: WP restore failed (%d)\n",
				 rc);
	}
out:
	mutex_unlock(&priv->mps_lock);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_clear_protection_last_force_fops,
			 NULL, mpq8646_dbg_clear_protection_last_force, "%llu\n");

/*
 * STORE_ALL (0x15) Send-Byte. Commits the chip's current RAM
 * config into NVM so writes to limit registers (in1_crit,
 * curr1_max, ...), VOUT_COMMAND etc. survive a chip POR. Per
 * PMBus 1.3 Part II §11, this is a Send-Byte command (no payload).
 *
 * NB: NOT gated by MFR_CFG_EXT bit[6] (that's CLEAR_LAST_FAULT
 * only). May be gated by WRITE_PROTECT (0x10) -- if the chip's
 * actual WP byte is non-zero, the chip silently rejects. Our
 * read_byte_data hook shims WP to 0, so userspace sees "not
 * protected"; operator can use the pmbus standard `write_protect`
 * interface if they want to ratchet WP back up.
 *
 * Take mps_lock so a STORE/RESTORE pair can't interleave with the
 * NVM-clear dance.
 */
static int mpq8646_dbg_store_all(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;
	int rc;

	if (!val)
		return 0;

	mutex_lock(&priv->mps_lock);
	rc = i2c_smbus_write_byte(priv->client, PMBUS_STORE_USER_ALL);
	mutex_unlock(&priv->mps_lock);

	priv->last_probe_rc = rc;
	priv->last_probe_data = 0;
	if (rc < 0)
		dev_warn(&priv->client->dev,
			 "store_all: STORE_DEFAULT_ALL (0x11/0x15) write failed (%d)\n",
			 rc);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_store_all_fops,
			 NULL, mpq8646_dbg_store_all, "%llu\n");

/*
 * RESTORE_ALL (0x16) Send-Byte. Reverts RAM config to the last
 * NVM image -- useful after experimenting with VOUT_COMMAND or
 * limit changes. PMBus 1.3 Part II §12.
 */
static int mpq8646_dbg_restore_all(void *data, u64 val)
{
	struct mpq8646_priv *priv = data;
	int rc;

	if (!val)
		return 0;

	mutex_lock(&priv->mps_lock);
	rc = i2c_smbus_write_byte(priv->client, PMBUS_RESTORE_USER_ALL);
	mutex_unlock(&priv->mps_lock);

	priv->last_probe_rc = rc;
	priv->last_probe_data = 0;
	if (rc < 0)
		dev_warn(&priv->client->dev,
			 "restore_all: RESTORE_DEFAULT_ALL (0x12/0x16) write failed (%d)\n",
			 rc);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(mpq8646_dbg_restore_all_fops,
			 NULL, mpq8646_dbg_restore_all, "%llu\n");

/*
 * debugfs root directory name buffer size. Format is
 * "<bus>-<addr>" where bus is the i2c adapter id (int, up to ~5
 * chars typical, 11 worst-case for INT_MAX) and addr is a 4-char
 * hex word. 16 bytes is plenty for any plausible value.
 */
#define MPQ8646_DEBUGFS_DIRNAME_MAX	16

/* Top-level debugfs directory name shared by all bound instances. */
#define MPQ8646_DEBUGFS_ROOT_NAME	"mpq8646"

static void mpq8646_debugfs_register(struct mpq8646_priv *priv)
{
	struct dentry *root, *parent;
	char name[MPQ8646_DEBUGFS_DIRNAME_MAX];
	size_t i;

	parent = debugfs_lookup(MPQ8646_DEBUGFS_ROOT_NAME, NULL);
	if (!parent)
		parent = debugfs_create_dir(MPQ8646_DEBUGFS_ROOT_NAME, NULL);
	if (IS_ERR_OR_NULL(parent))
		return;

	snprintf(name, sizeof(name), "%d-%04x",
		 i2c_adapter_id(priv->client->adapter), priv->client->addr);
	root = debugfs_create_dir(name, parent);
	if (IS_ERR_OR_NULL(root))
		return;

	priv->debugfs_root = root;

	debugfs_create_file_unsafe("probe_smbus_rword", 0200, root, priv,
				   &mpq8646_dbg_probe_smbus_rword_fops);
	debugfs_create_file_unsafe("probe_smbus_rbyte", 0200, root, priv,
				   &mpq8646_dbg_probe_smbus_rbyte_fops);
	debugfs_create_file_unsafe("probe_raw_xfer", 0200, root, priv,
				   &mpq8646_dbg_probe_raw_xfer_fops);
	debugfs_create_file_unsafe("probe_page_write", 0200, root, priv,
				   &mpq8646_dbg_probe_page_write_fops);
	debugfs_create_file_unsafe("probe_clear_faults", 0200, root, priv,
				   &mpq8646_dbg_probe_clear_faults_fops);
	debugfs_create_bool("force_raw_xfer", 0600, root,
			    &priv->debug_force_raw_xfer);
	debugfs_create_u32("delay_us", 0600, root, &priv->debug_delay_us);
	debugfs_create_file("last_probe", 0400, root, priv,
			    &mpq8646_dbg_last_probe_fops);
	debugfs_create_file("stats", 0400, root, priv,
			    &mpq8646_dbg_stats_fops);
	debugfs_create_file_unsafe("reset_stats", 0200, root, priv,
				   &mpq8646_dbg_reset_stats_fops);
	/* MPS extensions: status decode + NVM-backed PROTECTION_LAST. */
	debugfs_create_file("status_decoded", 0400, root, priv,
			    &mpq8646_dbg_status_decoded_fops);
	debugfs_create_file("protection_last", 0400, root, priv,
			    &mpq8646_dbg_protection_last_fops);
	debugfs_create_file_unsafe("clear_protection_last", 0200, root, priv,
				   &mpq8646_dbg_clear_protection_last_fops);
	debugfs_create_file_unsafe("clear_protection_last_force", 0200, root, priv,
				   &mpq8646_dbg_clear_protection_last_force_fops);
	/*
	 * NVM commit / revert. Write `1` to commit current RAM config
	 * (limit registers, VOUT_COMMAND, ...) to chip NVM, or to
	 * revert RAM back to the last-committed NVM image. See the
	 * function comments for the STORE_USER_ALL / RESTORE_USER_ALL
	 * semantics. write-only (0200) like the clear_* knobs.
	 */
	debugfs_create_file_unsafe("store_all", 0200, root, priv,
				   &mpq8646_dbg_store_all_fops);
	debugfs_create_file_unsafe("restore_all", 0200, root, priv,
				   &mpq8646_dbg_restore_all_fops);
	/*
	 * In-driver alarm-poll cadence. 0 disables polling entirely;
	 * any non-zero value re-arms the delayed_work at that
	 * millisecond cadence on the next tick. Reads return the
	 * current value. No-op when SMBALERT IRQ is wired -- the worker
	 * self-suppresses regardless of this knob.
	 */
	debugfs_create_u32("alarm_poll_interval_ms", 0600, root,
			   &priv->alarm_poll_interval_ms);

	/*
	 * Per-register read-only debugfs files. ctx array lifetime is
	 * tied to the chip device via devm_kcalloc -- debugfs_remove
	 * tears down the files at unbind, the devres frees the ctx
	 * after that.
	 */
	priv->dbg_reg_ctx = devm_kcalloc(&priv->client->dev,
					 ARRAY_SIZE(mpq8646_dbg_regs),
					 sizeof(*priv->dbg_reg_ctx),
					 GFP_KERNEL);
	if (!priv->dbg_reg_ctx)
		return;
	for (i = 0; i < ARRAY_SIZE(mpq8646_dbg_regs); i++) {
		priv->dbg_reg_ctx[i].priv = priv;
		priv->dbg_reg_ctx[i].desc = &mpq8646_dbg_regs[i];
		if (mpq8646_dbg_regs[i].writable)
			debugfs_create_file_unsafe(mpq8646_dbg_regs[i].name,
						   0600, root,
						   &priv->dbg_reg_ctx[i],
						   &mpq8646_dbg_reg_rw_fops);
		else
			debugfs_create_file(mpq8646_dbg_regs[i].name, 0400,
					    root, &priv->dbg_reg_ctx[i],
					    &mpq8646_dbg_reg_fops);
	}
}

static void mpq8646_debugfs_unregister(struct mpq8646_priv *priv)
{
	debugfs_remove_recursive(priv->debugfs_root);
}
#else
static inline void mpq8646_debugfs_register(struct mpq8646_priv *priv) {}
static inline void mpq8646_debugfs_unregister(struct mpq8646_priv *priv) {}
#endif /* CONFIG_DEBUG_FS */

/*
 * STATUS_WORD bit -> hwmon attr mapping for the four telemetry rails
 * this chip variant exposes. Bits not in this table (BUSY, OFF, CML,
 * the MPS extensions NVM_SUMMARY / WATCH_DOG / DRMOS_FAULT, ...) are
 * surfaced via the status_decoded debugfs file instead -- there is
 * no per-bit hwmon attr for them.
 */
static const struct {
	u16 mask;
	enum hwmon_sensor_types type;
	u32 attr;
	int channel;
} mpq8646_alarm_map[] = {
	{ PB_STATUS_INPUT,       hwmon_in,   hwmon_in_alarm,   0 },	/* in1_alarm  (VIN)  */
	{ PB_STATUS_VOUT,        hwmon_in,   hwmon_in_alarm,   1 },	/* in2_alarm  (VOUT) */
	{ PB_STATUS_IOUT_POUT,   hwmon_curr, hwmon_curr_alarm, 0 },	/* curr1_alarm        */
	{ PB_STATUS_TEMPERATURE, hwmon_temp, hwmon_temp_alarm, 0 },	/* temp1_alarm        */
};

/*
 * In-driver alarm-poll worker. Mimics drivers/hwmon/lm90.c's
 * lm90_alert_work delayed_work fallback for chips where SMBALERT
 * is unavailable.
 *
 * Behaviour:
 *   - Skip work if the SMBALERT IRQ is wired (client->irq != 0).
 *     pmbus_core::pmbus_irq_setup is authoritative in that case.
 *   - Skip work if the operator disabled polling
 *     (alarm_poll_interval_ms == 0).
 *   - Otherwise read STATUS_WORD, compute the bits that NEWLY
 *     transitioned 0->1 versus last_status_word, and fire
 *     hwmon_notify_event() for each affected attribute. That triggers
 *     sysfs_notify() (waking poll(POLLPRI) waiters on
 *     /sys/class/hwmon/hwmonN/inX_alarm) AND kobject_uevent_env()
 *     (driving udev "change@..." rules).
 *   - Do NOT call CLEAR_FAULTS at the end. Unlike the SMBALERT IRQ
 *     handler, polling has no level-triggered IRQ to dismiss, so
 *     leaving bits sticky-until-acked is the better default --
 *     operators can ack via inX_reset_history when ready.
 *   - Re-arm via schedule_delayed_work().
 */
static void mpq8646_alarm_poll_work(struct work_struct *work)
{
	struct mpq8646_priv *priv = container_of(to_delayed_work(work),
						 struct mpq8646_priv,
						 alarm_poll_work);
	int rc;
	u16 cur, newly_set;
	size_t i;

	/*
	 * Nothing to do if SMBALERT IRQ is wired -- pmbus_core's IRQ
	 * path will deliver notifications, no need to double-poll.
	 */
	if (priv->client->irq)
		goto rearm;

	if (!priv->alarm_poll_interval_ms)
		return;	/* polling disabled; don't re-arm */

	if (!priv->hwmon_dev)
		goto rearm;	/* hwmon not ready yet; try again next tick */

	rc = i2c_smbus_read_word_data(priv->client, PMBUS_STATUS_WORD);
	if (rc < 0)
		goto rearm;

	cur = (u16)rc;
	newly_set = cur & ~priv->last_status_word;
	priv->last_status_word = cur;

	if (!newly_set)
		goto rearm;

	for (i = 0; i < ARRAY_SIZE(mpq8646_alarm_map); i++) {
		if (newly_set & mpq8646_alarm_map[i].mask)
			hwmon_notify_event(priv->hwmon_dev,
					   mpq8646_alarm_map[i].type,
					   mpq8646_alarm_map[i].attr,
					   mpq8646_alarm_map[i].channel);
	}

rearm:
	if (priv->alarm_poll_interval_ms)
		schedule_delayed_work(&priv->alarm_poll_work,
				      msecs_to_jiffies(priv->alarm_poll_interval_ms));
}

static int mpq8646_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pmbus_driver_info *info;
	struct mpq8646_priv *priv;
	u32 voltage_scale;
	int ret;

	/*
	 * Single-chip driver: every device that binds runs the mpq8646
	 * code path. pmbus_driver_info lives inside mpq8646_priv as its
	 * first member so every hook can recover priv via
	 * container_of(pmbus_get_driver_info(client), ...) without
	 * depending on i2c_set_clientdata() (which pmbus_do_probe
	 * overwrites with its own pmbus_data pointer).
	 */
	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->client = client;
	mutex_init(&priv->mps_lock);
	memcpy(&priv->info, &mpq8646_info, sizeof(priv->info));
	info = &priv->info;

	info->identify = mpq8646_identify;
	info->read_byte_data = mpq8646_read_byte_data;
	info->read_word_data = mpq8646_read_word_data;
	info->write_byte = mpq8646_write_byte;
	info->write_word_data = mpq8646_write_word_data;
	dev->platform_data = &mpq8646_no_pec_pdata;

#if IS_ENABLED(CONFIG_REGULATOR)
	/*
	 * Expose the rail to the regulator framework. With this set,
	 * pmbus_core registers a regulator under
	 * /sys/class/regulator/regulator.N and binds the standard
	 * regulator_ops to OPERATION / VOUT_COMMAND / READ_VOUT.
	 * Cost when CONFIG_REGULATOR=n: zero.
	 */
	info->reg_desc = mpq8646_reg_desc;
	info->num_regulators = ARRAY_SIZE(mpq8646_reg_desc);
#endif

	INIT_DELAYED_WORK(&priv->alarm_poll_work, mpq8646_alarm_poll_work);
	priv->alarm_poll_interval_ms = MPQ8646_ALARM_POLL_MS_DEFAULT;

	mpq8646_debugfs_register(priv);

	if (!device_property_read_u32(dev, "mps,vout-fb-divider-ratio-permille",
				      &voltage_scale)) {
		if (voltage_scale > MPQ8646_VOUT_SCALE_LOOP_MAX)
			return -EINVAL;

		ret = i2c_smbus_write_word_data(client, PMBUS_VOUT_SCALE_LOOP,
						voltage_scale);
		if (ret)
			return ret;
	}

	ret = pmbus_do_probe(client, info);
	if (ret) {
		mpq8646_debugfs_unregister(priv);
		return ret;
	}

	/*
	 * Latch the hwmon class device pmbus_core just registered, then
	 * arm the in-driver alarm-poll fallback. pmbus_irq_setup ran
	 * inside pmbus_do_probe; if client->irq was 0 (no SMBALERT
	 * routing) the worker activates, otherwise the worker
	 * self-suppresses on each tick (see mpq8646_alarm_poll_work).
	 */
	priv->hwmon_dev = pmbus_get_hwmon_device(client);
	schedule_delayed_work(&priv->alarm_poll_work,
			      msecs_to_jiffies(priv->alarm_poll_interval_ms));

#if IS_ENABLED(CONFIG_NVMEM)
	{
		struct nvmem_config cfg = {
			.dev		= &client->dev,
			.name		= dev_name(&client->dev),
			.owner		= THIS_MODULE,
			.read_only	= true,
			.root_only	= true,
			.word_size	= 1,
			.stride		= 1,
			.size		= MPQ8646_NVMEM_SIZE,
			.reg_read	= mpq8646_nvmem_read,
			.priv		= priv,
		};
		struct nvmem_device *nv = devm_nvmem_register(&client->dev, &cfg);

		if (IS_ERR(nv))
			dev_warn(&client->dev,
				 "nvmem snapshot register failed (%pe)\n",
				 nv);
	}
#endif
	return 0;
};

static void mpq8646_remove(struct i2c_client *client)
{
	struct mpq8646_priv *priv = mpq8646_priv_from_client(client);

	cancel_delayed_work_sync(&priv->alarm_poll_work);
	mpq8646_debugfs_unregister(priv);
}

static struct i2c_driver mpq8646_driver = {
	.driver = {
		   .name = "mpq8646",
		   .of_match_table = of_match_ptr(mpq8646_of_match),
	},
	.probe = mpq8646_probe,
	.remove = mpq8646_remove,
	.id_table = mpq8646_id,
};

module_i2c_driver(mpq8646_driver);

MODULE_AUTHOR("Vincent Jardin <vjardin@free.fr>");
MODULE_DESCRIPTION("PMBus driver for MPS MPQ8646 (extended observability)");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("PMBUS");
