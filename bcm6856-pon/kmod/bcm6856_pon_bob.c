// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Semtech GN28L97B 10G PON BoB (I2C0 0x51), NVMEM Factory Calibration Loader,
 * SFF-8472 DDM Telemetry, and Hardware Eye-Safety Laser Interlock.
 *
 * ZERO embedded calibration tables: factory LUTs are read exclusively at
 * runtime from UBI `factory` NVMEM cells (`bosa_calibration` / backup) and
 * verified via IEEE 802.3 CRC32 before programming GN28L97B.
 */

#include <linux/bcm6856_xrdp_offload.h>
#include <linux/crc32.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "bcm6856_pon.h"

/*
 * UX3363 hardware programming is deliberately opt-in.  Parsing and format
 * validation are safe read-only operations, while programming touches the
 * optical laser driver.  This lets us validate the NVMEM table on hardware
 * before enabling the vendor register sequence.
 */
static bool ux3363_hw_init;
module_param_named(ux3363_hw_init, ux3363_hw_init, bool, 0644);
MODULE_PARM_DESC(ux3363_hw_init,
		 "Program a validated UX3363 BOSA table during probe (default: false)");

const char *bcm6856_pon_bob_cal_name(const struct bcm6856_bob_cal *cal)
{
	if (!cal)
		return "none";

	switch (cal->format) {
	case BCM6856_BOB_CAL_UX3363:
		return "UX3363";
	case BCM6856_BOB_CAL_GN28L97B:
		return "GN28L97B";
	default:
		return "none";
	}
}

/*
 * 65-entry lookup table of round(1_000_000 * log10(1 + i / 64.0)) for i=0..64.
 * Combined with binary exponent normalization, yields <= 1 mdBm (0.001 dBm)
 * error across the entire 1..65535 (0.1 uW) SFF-8472 range without FPU.
 */
static const u32 bcm6856_log10_lut[65] = {
	0U,      6733U,   13364U,  19895U,  26329U,  32669U,  38918U,  45078U,
	51153U,  57143U,  63052U,  68881U,  74634U,  80311U,  85915U,  91447U,
	96910U,  102305U, 107634U, 112898U, 118099U, 123239U, 128318U, 133339U,
	138303U, 143210U, 148063U, 152861U, 157608U, 162303U, 166948U, 171544U,
	176091U, 180592U, 185046U, 189455U, 193820U, 198141U, 202420U, 206657U,
	210853U, 215009U, 219126U, 223204U, 227244U, 231247U, 235213U, 239143U,
	243038U, 246898U, 250725U, 254518U, 258278U, 262006U, 265702U, 269367U,
	273001U, 276605U, 280180U, 283725U, 287242U, 290730U, 294191U, 297624U,
	301030U,
};

s32 bcm6856_pon_uw01_to_mdbm(u16 raw_0p1uw)
{
	u32 k, norm, frac, idx, rem, interp, total_udb;

	if (!raw_0p1uw)
		return BCM6856_POWER_MDBM_DARK;

	k = ilog2(raw_0p1uw);
	norm = (u32)raw_0p1uw << (15U - k);
	frac = norm - 32768U;
	idx = frac >> 9;
	rem = frac & 0x1ffU;

	interp = bcm6856_log10_lut[idx] +
		 ((bcm6856_log10_lut[idx + 1U] - bcm6856_log10_lut[idx]) * rem) / 512U;
	total_udb = k * 301030U + interp;
	return (s32)((total_udb + 50U) / 100U) - 40000;
}

/* -------------------------------------------------------------------------
 * Raw I2C0 helpers (uses i2c_transfer directly; CONFIG_I2C_SMBUS not required)
 * ------------------------------------------------------------------------- */

static int bob_i2c_read_chunk(struct bcm6856_pon_dev *pon, u8 reg,
			      u8 *buf, size_t len)
{
	struct i2c_msg msgs[2];
	int ret;

	if (!pon->bob.adap || !len)
		return -ENODEV;

	msgs[0].addr = pon->bob.addr;
	msgs[0].flags = 0;
	msgs[0].len = 1;
	msgs[0].buf = &reg;

	msgs[1].addr = pon->bob.addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = len;
	msgs[1].buf = buf;

	ret = i2c_transfer(pon->bob.adap, msgs, 2);
	if (ret < 0)
		return ret;
	return (ret == 2) ? 0 : -EIO;
}

static int bob_i2c_read(struct bcm6856_pon_dev *pon, u8 reg, u8 *buf, size_t len)
{
	size_t off = 0;
	int ret;

	/* Chunk to <= 8 bytes so every transfer fits one brcmper-i2c BSC cmd */
	while (off < len) {
		size_t chunk = min_t(size_t, len - off, 8);

		ret = bob_i2c_read_chunk(pon, (u8)(reg + off), buf + off, chunk);
		if (ret)
			return ret;
		off += chunk;
	}
	return 0;
}

static int bob_i2c_write(struct bcm6856_pon_dev *pon, u8 reg,
			 const u8 *data, size_t len)
{
	u8 tx[17];
	struct i2c_msg msg;
	int ret;

	if (!pon->bob.adap || !len || len > 16)
		return -EINVAL;

	tx[0] = reg;
	memcpy(&tx[1], data, len);

	msg.addr = pon->bob.addr;
	msg.flags = 0;
	msg.len = len + 1;
	msg.buf = tx;

	ret = i2c_transfer(pon->bob.adap, &msg, 1);
	if (ret < 0)
		return ret;
	return (ret == 1) ? 0 : -EIO;
}

static int bob_i2c_read_u8(struct bcm6856_pon_dev *pon, u8 reg, u8 *val)
{
	return bob_i2c_read_chunk(pon, reg, val, 1);
}

static int bob_i2c_write_u8(struct bcm6856_pon_dev *pon, u8 reg, u8 val)
{
	return bob_i2c_write(pon, reg, &val, 1);
}

static int bob_write_runtime_password(struct bcm6856_pon_dev *pon)
{
	static const u8 pwd[4] = { 0x0b, 0x0f, 0x0f, 0x0d };

	return bob_i2c_write(pon, GN28L97B_REG_PASSWD, pwd, sizeof(pwd));
}

/* -------------------------------------------------------------------------
 * NVMEM Calibration Parser (GN2XL95_datas format: <crc=0xXXXXXXXX>\0\0\0\0
 * + 640 ASCII lines of "A2,PP,RR,VV\n", CRC = crc32_le(~0U, payload, len))
 * ------------------------------------------------------------------------- */

static int parse_hex_byte(const char *s, u8 *out)
{
	int hi = hex_to_bin(s[0]);
	int lo = hex_to_bin(s[1]);

	if (hi < 0 || lo < 0)
		return -EINVAL;
	*out = (u8)((hi << 4) | lo);
	return 0;
}

static u32 bob_get_le32(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) |
	       ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static bool ux3363_page_sane(const u8 *page)
{
	bool non_00 = false, non_ff = false, non_30 = false;
	int i;

	for (i = 0; i < UX3363_PAGE_SIZE; i++) {
		non_00 |= page[i] != 0x00;
		non_ff |= page[i] != 0xff;
		non_30 |= page[i] != 0x30;
	}
	return non_00 && non_ff && non_30;
}

static int parse_ux3363_cal_blob(const u8 *raw, size_t raw_len,
				 struct bcm6856_bob_cal *cal,
				 u32 *crc_out, bool populate_tables);

static int parse_bob_cal_blob(const u8 *raw, size_t raw_len,
			      struct bcm6856_bob_cal *cal,
			      u32 *crc_out, bool populate_tables)
{
	char hdr_hex[9];
	u32 expected_crc, actual_crc;
	size_t end, payload_len, pos;
	u8 seen_00[16] = {}, seen_80[16] = {}, seen_81[16] = {};
	u8 seen_82[16] = {}, seen_83[16] = {};
	bool has_non_00[5] = {}, has_non_ff[5] = {}, has_non_30[5] = {};
	u32 entries = 0;
	int ret;

	if (!raw)
		return -EINVAL;
	if (raw_len >= 14 && !memcmp(raw, "fiberhomebdbob", 14))
		return parse_ux3363_cal_blob(raw, raw_len, cal, crc_out,
					     populate_tables);
	if (raw_len < GN28L97B_CAL_HDR_LEN + 12)
		return -EINVAL;

	/* Header: "<crc=0xXXXXXXXX>" in bytes 0..15, NUL padding in 16..19 */
	if (memcmp(raw, "<crc=0x", 7) != 0 || raw[15] != '>')
		return -EINVAL;

	memcpy(hdr_hex, raw + 7, 8);
	hdr_hex[8] = '\0';
	ret = kstrtou32(hdr_hex, 16, &expected_crc);
	if (ret)
		return ret;

	/* Trim trailing 0xff / 0x00 UBI/flash cell padding */
	end = raw_len;
	while (end > GN28L97B_CAL_HDR_LEN &&
	       (raw[end - 1] == 0xff || raw[end - 1] == 0x00))
		end--;

	if (end <= GN28L97B_CAL_HDR_LEN)
		return -EINVAL;

	payload_len = end - GN28L97B_CAL_HDR_LEN;
	actual_crc = crc32_le(~0U, raw + GN28L97B_CAL_HDR_LEN, payload_len);
	if (crc_out)
		*crc_out = actual_crc;

	if (actual_crc != expected_crc)
		return -EBADMSG;

	/* Parse "A2,PP,RR,VV\n" lines across all 5 tables (0x00, 0x80..0x83) */
	pos = GN28L97B_CAL_HDR_LEN;
	while (pos < end) {
		size_t line_start = pos;
		size_t line_end;
		u8 page, reg, val;

		while (pos < end && raw[pos] != '\n' && raw[pos] != '\r')
			pos++;
		line_end = pos;
		while (pos < end && (raw[pos] == '\n' || raw[pos] == '\r'))
			pos++;

		if (line_end - line_start < 11)
			continue;
		if (raw[line_start] != 'A' || raw[line_start + 1] != '2' ||
		    raw[line_start + 2] != ',' || raw[line_start + 5] != ',' ||
		    raw[line_start + 8] != ',')
			continue;

		if (parse_hex_byte((const char *)&raw[line_start + 3], &page) ||
		    parse_hex_byte((const char *)&raw[line_start + 6], &reg) ||
		    parse_hex_byte((const char *)&raw[line_start + 9], &val))
			return -EINVAL;

		if (page == 0x00 && reg < GN28L97B_PAGE_SIZE) {
			if (val != 0x00)
				has_non_00[0] = true;
			if (val != 0xff)
				has_non_ff[0] = true;
			if (val != 0x30)
				has_non_30[0] = true;
			if (populate_tables && cal)
				cal->table_00[reg] = val;
			seen_00[reg >> 3] |= BIT(reg & 7);
			entries++;
		} else if (page >= 0x80 && page <= 0x83 && reg >= 0x80) {
			u8 idx = reg - 0x80;
			u8 p = (u8)((page - 0x80) + 1U);

			if (val != 0x00)
				has_non_00[p] = true;
			if (val != 0xff)
				has_non_ff[p] = true;
			if (val != 0x30)
				has_non_30[p] = true;

			if (populate_tables && cal) {
				switch (page) {
				case 0x80:
					cal->table_80[idx] = val;
					break;
				case 0x81:
					cal->table_81[idx] = val;
					break;
				case 0x82:
					cal->table_82[idx] = val;
					break;
				case 0x83:
					cal->table_83[idx] = val;
					break;
				}
			}
			switch (page) {
			case 0x80:
				seen_80[idx >> 3] |= BIT(idx & 7);
				break;
			case 0x81:
				seen_81[idx >> 3] |= BIT(idx & 7);
				break;
			case 0x82:
				seen_82[idx >> 3] |= BIT(idx & 7);
				break;
			case 0x83:
				seen_83[idx >> 3] |= BIT(idx & 7);
				break;
			}
			entries++;
		}
	}

	if (entries < GN28L97B_NUM_PAGES * GN28L97B_PAGE_SIZE)
		goto fail_clear;

	/* Verify every single byte of all 5 128-byte tables was present */
	for (pos = 0; pos < 16; pos++) {
		if (seen_00[pos] != 0xff || seen_80[pos] != 0xff ||
		    seen_81[pos] != 0xff || seen_82[pos] != 0xff ||
		    seen_83[pos] != 0xff)
			goto fail_clear;
	}

	/*
	 * Anti-overdrive eye/diode safety guard:
	 * Reject calibration pages (0x00 and 0x80..0x83) that are all 0x00,
	 * all 0xFF, or repetitive ASCII '0' (0x30) — prevents erased or
	 * uninitialized flash blobs from overdriving the 1270 nm laser diode.
	 */
	for (pos = 0; pos < 5; pos++) {
		if (!has_non_00[pos] || !has_non_ff[pos] || !has_non_30[pos])
			goto fail_clear;
	}

	if (populate_tables && cal)
		cal->format = BCM6856_BOB_CAL_GN28L97B;
	return 0;

fail_clear:
	if (populate_tables && cal) {
		memset(cal->table_00, 0, sizeof(cal->table_00));
		memset(cal->table_80, 0, sizeof(cal->table_80));
		memset(cal->table_81, 0, sizeof(cal->table_81));
		memset(cal->table_82, 0, sizeof(cal->table_82));
		memset(cal->table_83, 0, sizeof(cal->table_83));
	}
	return -EINVAL;
}

static int parse_ux3363_cal_blob(const u8 *raw, size_t raw_len,
				 struct bcm6856_bob_cal *cal,
				 u32 *crc_out, bool populate_tables)
{
	const u8 *p_00, *p_80, *p_81, *p_82, *p_83, *p_84;
	u32 payload_len, payload_crc, prefix_len, prefix_crc;
	u32 actual_crc, actual_prefix_crc;

	if (!raw || raw_len < UX3363_CAL_SIZE)
		return -EINVAL;
	if (memcmp(raw, "fiberhomebdbob", 14))
		return -EINVAL;

	payload_len = bob_get_le32(raw + 0x70);
	payload_crc = bob_get_le32(raw + 0x74);
	prefix_len = bob_get_le32(raw + 0x78);
	prefix_crc = bob_get_le32(raw + 0x7c);
	if (payload_len != UX3363_CAL_PAYLOAD_LEN ||
	    prefix_len != 0x80)
		return -EINVAL;

	/*
	 * crc32_le(~0U, ...) returns the raw register state.  FiberHome's
	 * table stores the standard finalized CRC32, i.e. the complement.
	 */
	actual_crc = ~crc32_le(~0U, raw + UX3363_CAL_PAYLOAD_OFF,
			       UX3363_CAL_PAYLOAD_LEN);
	actual_prefix_crc = ~crc32_le(~0U, raw, UX3363_CAL_PREFIX_LEN);
	if (crc_out)
		*crc_out = actual_crc;
	if (actual_crc != payload_crc || actual_prefix_crc != prefix_crc)
		return -EBADMSG;

	/*
	 * Vendor i2c_debug maps six 128-byte logical register pages into the
	 * first 0x500 bytes after its metadata header.  Page 0x84 intentionally
	 * precedes page 0x83 in the blob.
	 */
	p_00 = raw + 0x180;
	p_80 = raw + 0x280;
	p_81 = raw + 0x300;
	p_82 = raw + 0x380;
	p_84 = raw + 0x400;
	p_83 = raw + 0x480;

	if (!ux3363_page_sane(p_00) || !ux3363_page_sane(p_80) ||
	    !ux3363_page_sane(p_81) || !ux3363_page_sane(p_82) ||
	    !ux3363_page_sane(p_83) || !ux3363_page_sane(p_84))
		return -EINVAL;

	if (populate_tables && cal) {
		memcpy(cal->table_00, p_00, UX3363_PAGE_SIZE);
		memcpy(cal->table_80, p_80, UX3363_PAGE_SIZE);
		memcpy(cal->table_81, p_81, UX3363_PAGE_SIZE);
		memcpy(cal->table_82, p_82, UX3363_PAGE_SIZE);
		memcpy(cal->table_84, p_84, UX3363_PAGE_SIZE);
		memcpy(cal->table_83, p_83, UX3363_PAGE_SIZE);
		cal->format = BCM6856_BOB_CAL_UX3363;
	}

	return 0;
}

int bcm6856_pon_bob_validate_cal_blob(const u8 *raw, size_t raw_len)
{
	return parse_bob_cal_blob(raw, raw_len, NULL, NULL, false);
}

static int read_nvmem_blob(struct device *dev, const char *name,
			   u8 **buf_out, size_t *len_out)
{
	struct nvmem_cell *cell;
	void *buf;
	size_t len = 0;

	cell = nvmem_cell_get(dev, name);
	if (IS_ERR(cell))
		return PTR_ERR(cell);

	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	*buf_out = buf;
	*len_out = len;
	return 0;
}

int bcm6856_pon_bob_load_nvmem_cal(struct bcm6856_pon_dev *pon)
{
	struct bcm6856_bob_cal *cal = &pon->bob.cal;
	u8 *pri_buf = NULL, *bak_buf = NULL;
	size_t pri_len = 0, bak_len = 0;
	int ret_pri, ret_bak;

	memset(cal, 0, sizeof(*cal));
	strscpy(cal->source, "none", sizeof(cal->source));

	ret_pri = read_nvmem_blob(pon->dev, "bosa_calibration",
				  &pri_buf, &pri_len);
	if (ret_pri == -EPROBE_DEFER)
		return -EPROBE_DEFER;

	ret_bak = read_nvmem_blob(pon->dev, "bosa_calibration_backup",
				  &bak_buf, &bak_len);
	if (ret_bak == -EPROBE_DEFER) {
		kfree(pri_buf);
		return -EPROBE_DEFER;
	}

	if (!ret_pri && pri_buf) {
		if (!parse_bob_cal_blob(pri_buf, pri_len, cal,
					&cal->primary_crc, true)) {
			cal->primary_valid = true;
			cal->valid = true;
			cal->active_crc = cal->primary_crc;
			strscpy(cal->source, "primary", sizeof(cal->source));
		} else {
			dev_warn(pon->dev,
				 "primary bosa_calibration CRC/parse failed (got 0x%08x)\n",
				 cal->primary_crc);
		}
	}

	if (!ret_bak && bak_buf) {
		bool use_backup = !cal->valid;

		if (!parse_bob_cal_blob(bak_buf, bak_len, cal,
					&cal->backup_crc, use_backup)) {
			cal->backup_valid = true;
			if (use_backup) {
				cal->valid = true;
				cal->active_crc = cal->backup_crc;
				strscpy(cal->source, "backup", sizeof(cal->source));
				dev_info(pon->dev,
					 "using backup bosa_calibration (crc=0x%08x)\n",
					 cal->backup_crc);
			}
		} else {
			dev_warn(pon->dev,
				 "backup bosa_calibration CRC/parse failed (got 0x%08x)\n",
				 cal->backup_crc);
		}
	}

	kfree(pri_buf);
	kfree(bak_buf);

	if (!cal->valid)
		dev_err(pon->dev,
			"NO valid bosa_calibration found in NVMEM; laser TX permanently blocked\n");
	else
		dev_info(pon->dev,
			 "verified %s NVMEM calibration (%s, crc=0x%08x, backup=%s)\n",
			 bcm6856_pon_bob_cal_name(cal),
			 cal->source, cal->active_crc,
			 cal->backup_valid ? "ok" : "invalid");

	return 0;
}

/* -------------------------------------------------------------------------
 * Strict Hardware Eye-Safety Laser Control & Interlocks
 *
 * Safe Shutdown Order (ponmac_spec_serdes.md §6.3):
 *   1. GPIO12 = 0 (tx_power_gpio LOW)
 *   2. GN28L97B Soft TX Disable = 1 (A2h[0x6E] |= 0x40) + Rogue Inhibit
 *   3. MISC_3.laser_oe = 0 + FORCE_LBE_CONTROL = 0x1 (active-high) / 0x3 (active-low)
 * ------------------------------------------------------------------------- */

void bcm6856_pon_bob_force_laser_off(struct bcm6856_pon_dev *pon)
{
	u8 v = 0;

	if (!pon)
		return;

	/* Latch user-disable & active fault inhibit bits immediately */
	pon->mac.laser_inhibit_mask |= PON_LASER_INH_USER_DIS;
	if (pon->stopping)
		pon->mac.laser_inhibit_mask |= PON_LASER_INH_SHUTDOWN;
	if (pon->o7_emergency_stop || pon->state == PON_STATE_O7)
		pon->mac.laser_inhibit_mask |= PON_LASER_INH_O7_STOP;
	if (pon->serdes.dig_lpbk || pon->mac.loopback_active)
		pon->mac.laser_inhibit_mask |= PON_LASER_INH_LOOPBACK;

	/* 1. Hardware TX power rail GPIO 12 = LOW immediately */
	if (pon->tx_power_gpio)
		gpiod_set_value_cansleep(pon->tx_power_gpio, 0);
	pon->bob.tx_power_gpio_val = false;

	/*
	 * 2. Driver-specific I2C soft TX disable.  Before the table format is
	 * known, do not send any guessed command to the optical part; GPIO12
	 * and WAN_TOP laser_oe above already provide physical shutdown.
	 */
	if (pon->bob.adap && pon->bob.cal.format == BCM6856_BOB_CAL_UX3363) {
		/* UX3363: A2h[0x6E] |= 0x40, master switch is the vendor page 0. */
		if (!bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00) &&
		    !bob_i2c_read_u8(pon, GN28L97B_REG_STATUS, &v)) {
			if (!(v & GN28L97B_STATUS_SOFT_TX_DIS)) {
				u8 nv = v | GN28L97B_STATUS_SOFT_TX_DIS;

				if (!bob_i2c_write_u8(pon, GN28L97B_REG_STATUS, nv))
					v = nv;
			}
			pon->bob.status_reg = v;
			pon->bob.soft_tx_disable =
				!!(v & GN28L97B_STATUS_SOFT_TX_DIS);
		}
	} else if (pon->bob.adap &&
		   pon->bob.cal.format == BCM6856_BOB_CAL_GN28L97B) {
		(void)bob_write_runtime_password(pon);

		if (!bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00) &&
		    !bob_i2c_read_u8(pon, GN28L97B_REG_STATUS, &v)) {
			if (!(v & GN28L97B_STATUS_SOFT_TX_DIS)) {
				u8 nv = v | GN28L97B_STATUS_SOFT_TX_DIS;

				if (!bob_i2c_write_u8(pon, GN28L97B_REG_STATUS, nv))
					v = nv;
			}
			pon->bob.status_reg = v;
			pon->bob.soft_tx_disable = !!(v & GN28L97B_STATUS_SOFT_TX_DIS);
		}

		if (!bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x80) &&
		    !bob_i2c_read_u8(pon, GN28L97B_P80_REG_CTRL, &v)) {
			if (!(v & GN28L97B_P80_ROGUE_INHIBIT)) {
				u8 nv = v | GN28L97B_P80_ROGUE_INHIBIT;

				if (!bob_i2c_write_u8(pon, GN28L97B_P80_REG_CTRL, nv))
					v = nv;
			}
			pon->bob.p80_ctrl_reg = v;
			pon->bob.rogue_latch_inhibit = !!(v & GN28L97B_P80_ROGUE_INHIBIT);
		}

		(void)bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);
	}

	/* 3. WAN_TOP_MISC_3 BIT(7) laser_oe = 0 & FORCE_LBE_CONTROL = INACTIVE */
	bcm6856_pon_serdes_set_laser_oe(pon, false);
	pon->bob.laser_oe = false;

	pon->laser_tx_allow = false;
	pon->bob.laser_tx_enabled = false;
}

static bool bob_ddm_sane(const struct bcm6856_bob_state *bob)
{
	return (bob->temp_mc >= -20000 && bob->temp_mc <= 95000 &&
		bob->vcc_uv >= 2900000U && bob->vcc_uv <= 3700000U);
}

int bcm6856_pon_bob_poll_ddm(struct bcm6856_pon_dev *pon)
{
	struct bcm6856_bob_state *bob = &pon->bob;
	u8 buf[32] = {};
	u8 p80[16] = {};
	s16 temp_raw;
	u16 vcc_raw, bias_raw, txp_raw, rxp_raw;
	int ret;

	/* Always sample hardware GPIOs & WAN_TOP laser_oe even if I2C fails */
	if (pon->los_gpio)
		bob->los_gpio = !!gpiod_get_value_cansleep(pon->los_gpio);
	else
		bob->los_gpio = true;

	if (pon->tx_power_gpio)
		bob->tx_power_gpio_val = !!gpiod_get_value_cansleep(pon->tx_power_gpio);
	else
		bob->tx_power_gpio_val = false;

	bob->laser_oe = bcm6856_pon_serdes_get_laser_oe(pon);

	if (!bob->adap) {
		bob->present = false;
		bob->ddm_valid = false;
		bob->los = true;
		pon->mac.laser_inhibit_mask |= PON_LASER_INH_BAD_CAL |
					       PON_LASER_INH_NO_RX_TDMA;
		bob->laser_tx_enabled = false;
		return -ENODEV;
	}

	/* Select page 0x00 and read A2h[0x60..0x7F] (preserve cached raw on err) */
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);
	if (ret) {
		bob->present = false;
		bob->ddm_valid = false;
		bob->los = true;
		pon->mac.laser_inhibit_mask |= PON_LASER_INH_BAD_CAL |
					       PON_LASER_INH_NO_RX_TDMA;
		bob->laser_tx_enabled = false;
		return ret;
	}

	ret = bob_i2c_read(pon, GN28L97B_REG_DDM_START, buf, sizeof(buf));
	if (ret) {
		bob->present = false;
		bob->ddm_valid = false;
		bob->los = true;
		pon->mac.laser_inhibit_mask |= PON_LASER_INH_BAD_CAL |
					       PON_LASER_INH_NO_RX_TDMA;
		bob->laser_tx_enabled = false;
		return ret;
	}

	memcpy(bob->ddm_raw, buf, sizeof(buf));
	bob->present = true;

	temp_raw = (s16)(((u16)buf[0] << 8) | buf[1]);
	vcc_raw = ((u16)buf[2] << 8) | buf[3];
	bias_raw = ((u16)buf[4] << 8) | buf[5];
	txp_raw = ((u16)buf[6] << 8) | buf[7];
	rxp_raw = ((u16)buf[8] << 8) | buf[9];

	bob->temp_mc = ((s32)temp_raw * 1000) / 256;
	bob->vcc_uv = (u32)vcc_raw * 100U;
	bob->tx_bias_ua = (u32)bias_raw * 2U;
	bob->tx_power_0p1uw = txp_raw;
	bob->tx_power_mdbm = bcm6856_pon_uw01_to_mdbm(txp_raw);
	bob->rx_power_0p1uw = rxp_raw;
	bob->rx_power_mdbm = bcm6856_pon_uw01_to_mdbm(rxp_raw);

	bob->status_reg = buf[GN28L97B_REG_STATUS - GN28L97B_REG_DDM_START];
	bob->alarm_flags = ((u16)buf[GN28L97B_REG_ALARM_0 - GN28L97B_REG_DDM_START] << 8) |
			   buf[GN28L97B_REG_ALARM_1 - GN28L97B_REG_DDM_START];
	bob->warning_flags = ((u16)buf[GN28L97B_REG_WARN_0 - GN28L97B_REG_DDM_START] << 8) |
			     buf[GN28L97B_REG_WARN_1 - GN28L97B_REG_DDM_START];

	bob->soft_tx_disable = !!(bob->status_reg & GN28L97B_STATUS_SOFT_TX_DIS);
	bob->tx_fault = !!(bob->status_reg & GN28L97B_STATUS_TX_FAULT);
	bob->rx_los_i2c = !!(bob->status_reg & GN28L97B_STATUS_RX_LOS);

	/* Read page 0x80[0x80..0x8F] for rogue latch status/inhibit */
	bob->p80_valid = false;
	if (!bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x80) &&
	    !bob_i2c_read(pon, 0x80, p80, sizeof(p80))) {
		memcpy(bob->p80_raw, p80, sizeof(p80));
		bob->p80_ctrl_reg = p80[GN28L97B_P80_REG_CTRL - 0x80];
		bob->p80_status_reg = p80[GN28L97B_P80_REG_STATUS - 0x80];
		bob->rogue_latch_inhibit = !!(bob->p80_ctrl_reg & GN28L97B_P80_ROGUE_INHIBIT);
		bob->p80_valid = true;
	}
	(void)bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);

	/*
	 * Combined LOS: dark fiber if GPIO 8 == 1 OR rx_power == 0 OR I2C RX_LOS == 1.
	 * Rogue ONU: detect unexpected continuous laser burst / TX while unarmed,
	 * OR hardware GN28L97B Page 0x80 fault/rogue latch when armed.
	 */
	bob->los = bob->los_gpio || (bob->rx_power_0p1uw == 0) || bob->rx_los_i2c;

	bob->rogue_onu = false;
	if (!pon->laser_tx_allow &&
	    (bob->tx_power_0p1uw > 100 || bob->tx_bias_ua > 5000U)) {
		bob->rogue_onu = true;
		bob->rogue_latched = true;
	}

	if (bob->p80_valid && !bob->rogue_latch_inhibit) {
		u8 cal_p80_sts = bob->cal.valid ?
			bob->cal.table_80[GN28L97B_P80_REG_STATUS - 0x80] : 0;
		u8 new_p80_fault = (u8)(bob->p80_status_reg & ~cal_p80_sts) &
				   (GN28L97B_P80_ROGUE_LATCH_BIT |
				    GN28L97B_P80_TX_FAULT_BIT);

		if (bob->tx_fault || (pon->laser_tx_allow && new_p80_fault)) {
			bob->rogue_onu = true;
			bob->rogue_latched = true;
		}
	}

	bob->critical_alarm =
		!!((bob->alarm_flags >> 8) & GN28L97B_CRIT_ALARM0_MASK) ||
		!!((bob->alarm_flags & 0xffU) & GN28L97B_CRIT_ALARM1_MASK) ||
		!bob_ddm_sane(bob);

	if (bob->tx_fault || bob->rogue_onu || bob->rogue_latched ||
	    bob->critical_alarm)
		pon->mac.laser_inhibit_mask |= PON_LASER_INH_FAULT_ROGUE;
	if (bob->los)
		pon->mac.laser_inhibit_mask |= PON_LASER_INH_NO_RX_TDMA;

	bob->laser_tx_enabled = bob->tx_power_gpio_val &&
				!bob->soft_tx_disable &&
				bob->laser_oe &&
				(pon->mac.laser_inhibit_mask == 0U);
	bob->ddm_valid = true;
	bob->last_ddm_jiffies = jiffies;

	return 0;
}

/*
 * Check ALL mandatory eye-safety, O7 Emergency Stop & anti-rogue-ONU interlocks
 * and update pon->mac.laser_inhibit_mask bit-for-bit across all 8 PON_LASER_INH_*
 * flags. Returns 0 ONLY when all hardware/protocol interlocks permit enabling TX;
 * otherwise -EPERM. Any single inhibit bit guarantees laser_tx_enabled = false.
 */
int bcm6856_pon_bob_check_interlocks(struct bcm6856_pon_dev *pon,
				     const char **reason_out)
{
	const char *reason = NULL;
	u32 hw_mask = 0;

	if (!pon) {
		if (reason_out)
			*reason_out = "no_device";
		return -EPERM;
	}

	if (pon->stopping) {
		hw_mask |= PON_LASER_INH_SHUTDOWN;
		if (!reason)
			reason = "shutdown";
	}
	if (pon->o7_emergency_stop || pon->state == PON_STATE_O7) {
		hw_mask |= PON_LASER_INH_O7_STOP;
		if (!reason)
			reason = "o7_emergency_stop";
	}
	if (pon->mode == BCM6856_PON_MODE_XGSPON ||
	    pon->active_mode == BCM6856_PON_MODE_XGSPON ||
	    pon->mode == BCM6856_PON_MODE_OFF ||
	    !bcm6856_pon_mode_supported_by_bob(pon, pon->mode) ||
	    (pon->active_mode != BCM6856_PON_MODE_OFF &&
	     !bcm6856_pon_mode_supported_by_bob(pon, pon->active_mode))) {
		hw_mask |= PON_LASER_INH_HW_MODE_BLOCK;
		if (!reason)
			reason = (pon->mode == BCM6856_PON_MODE_OFF) ?
				 "pon_mode_off" :
				 (pon->mode == BCM6856_PON_MODE_XGSPON ||
				  pon->active_mode == BCM6856_PON_MODE_XGSPON) ?
				 "xgspon_2p5g_hw_limit" : "bob_mode_unsupported";
	}
	if (pon->serdes.dig_lpbk || pon->mac.loopback_active) {
		hw_mask |= PON_LASER_INH_LOOPBACK;
		if (!reason)
			reason = "loopback_active";
	}
	if (!pon->bob.calibrated || !pon->bob.cal.valid) {
		hw_mask |= PON_LASER_INH_BAD_CAL;
		if (!reason)
			reason = "bob_not_calibrated";
	} else if (!pon->bob.present) {
		hw_mask |= PON_LASER_INH_BAD_CAL;
		if (!reason)
			reason = "bob_not_present";
	}
	if (pon->bob.tx_fault) {
		hw_mask |= PON_LASER_INH_FAULT_ROGUE;
		if (!reason)
			reason = "tx_fault";
	}
	if (pon->bob.rogue_onu || pon->bob.rogue_latched) {
		hw_mask |= PON_LASER_INH_FAULT_ROGUE;
		if (!reason)
			reason = "rogue_onu";
	}
	if (pon->bob.critical_alarm) {
		hw_mask |= PON_LASER_INH_FAULT_ROGUE;
		if (!reason)
			reason = "critical_alarm";
	}
	if (pon->bob.los || pon->bob.los_gpio || pon->bob.rx_power_0p1uw == 0) {
		hw_mask |= PON_LASER_INH_NO_RX_TDMA;
		if (!reason)
			reason = "los_dark_fiber";
	} else if (!pon->tdma_ready) {
		hw_mask |= PON_LASER_INH_NO_RX_TDMA;
		if (!reason)
			reason = "tdma_not_ready";
	}
	if (!pon->enabled) {
		hw_mask |= PON_LASER_INH_USER_DIS;
		if (!reason)
			reason = "pon_disabled";
	}

	pon->mac.laser_inhibit_mask =
		hw_mask | (!pon->laser_tx_allow ? PON_LASER_INH_USER_DIS : 0U);

	if (pon->mac.laser_inhibit_mask != 0U)
		pon->bob.laser_tx_enabled = false;

	if (hw_mask != 0U) {
		if (reason_out)
			*reason_out = reason ? reason : "interlock_blocked";
		return -EPERM;
	}

	if (reason_out)
		*reason_out = "ok";
	return 0;
}

int bcm6856_pon_bob_set_tx_allow(struct bcm6856_pon_dev *pon, bool allow)
{
	const char *reason = NULL;
	u8 v = 0;
	int ret;

	if (!pon)
		return -ENODEV;

	if (!allow) {
		bcm6856_pon_bob_force_laser_off(pon);
		strscpy(pon->laser_interlock_reason, "disabled_by_user",
			sizeof(pon->laser_interlock_reason));
		bcm6856_pon_log_event(pon, "safety", pon->state, pon->state,
				      "laser TX disabled by user");
		return 0;
	}

	/* Refresh live hardware & optical DDM state before evaluating interlocks */
	(void)bcm6856_pon_bob_poll_ddm(pon);

	ret = bcm6856_pon_bob_check_interlocks(pon, &reason);
	if (ret) {
		bcm6856_pon_bob_force_laser_off(pon);
		strscpy(pon->laser_interlock_reason, reason,
			sizeof(pon->laser_interlock_reason));
		dev_warn(pon->dev,
			 "laser_tx_allow=1 REJECTED (-EPERM): interlock=%s (inh=0x%02x cal=%d los=%d tx_fault=%d rogue=%d crit=%d tdma=%d)\n",
			 reason, pon->mac.laser_inhibit_mask,
			 pon->bob.calibrated, pon->bob.los,
			 pon->bob.tx_fault, pon->bob.rogue_onu,
			 pon->bob.critical_alarm, pon->tdma_ready);
		bcm6856_pon_log_event(pon, "interlock", pon->state, pon->state,
				      "TX enable blocked: %s", reason);
		return -EPERM;
	}

	/* Clear USER_DIS bit now that all hardware/protocol interlocks passed */
	reason = NULL;
	pon->mac.laser_inhibit_mask &= ~PON_LASER_INH_USER_DIS;
	if (pon->mac.laser_inhibit_mask != 0U) {
		reason = "inhibit_mask_nonzero";
		ret = -EPERM;
		goto fail_off;
	}

	/*
	 * Safe Release Order (ponmac_spec_serdes.md §6.3):
	 *   1. Hand LBE to MAC (FORCE_LBE = 0x0) -> enable MISC_3.laser_oe = 1
	 *   2. Unlock the optical driver and clear Soft TX Disable
	 *   3. Assert the board TX power rail (GPIO 9 on HG5382A3)
	 */
	bcm6856_pon_serdes_set_laser_oe(pon, true);
	if (!bcm6856_pon_serdes_get_laser_oe(pon)) {
		reason = "serdes_oe_blocked";
		ret = -EPERM;
		goto fail_off;
	}

	/*
	 * FiberHome UX3363 needs no GN28L97B runtime password and its page
	 * 0x80 rogue-latch field is not compatible with the GN register map.
	 * Stock rcS2/i2c_debug already completed the page 0x84 table upload
	 * and the page 0x80/0xA4 0x12 -> 0x02 commit during calibration
	 * initialization.  TX release is therefore the board power rail plus
	 * clearing soft TX disable in page 0x00/0x6E.  Hardware reports bit 7
	 * as 0xC2 while bit 6 is asserted and clears it automatically when
	 * bit 6 is released (verified against a powered-off BOSA).
	 */
	if (pon->bob.cal.format == BCM6856_BOB_CAL_UX3363) {
		ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);
		if (ret)
			goto fail_off;
		ret = bob_i2c_read_u8(pon, GN28L97B_REG_STATUS, &v);
		if (ret)
			goto fail_off;
		ret = bob_i2c_write_u8(pon, GN28L97B_REG_STATUS,
				       v & ~GN28L97B_STATUS_SOFT_TX_DIS);
		if (ret)
			goto fail_off;
		goto enable_tx_power;
	}

	ret = bob_write_runtime_password(pon);
	if (ret)
		goto fail_off;

	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x80);
	if (ret)
		goto fail_off;
	ret = bob_i2c_read_u8(pon, GN28L97B_P80_REG_CTRL, &v);
	if (ret)
		goto fail_off;
	ret = bob_i2c_write_u8(pon, GN28L97B_P80_REG_CTRL,
			       v & ~GN28L97B_P80_ROGUE_INHIBIT);
	if (ret)
		goto fail_off;

	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);
	if (ret)
		goto fail_off;
	ret = bob_i2c_read_u8(pon, GN28L97B_REG_STATUS, &v);
	if (ret)
		goto fail_off;
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_STATUS,
			       v & ~GN28L97B_STATUS_SOFT_TX_DIS);
	if (ret)
		goto fail_off;

enable_tx_power:
	if (pon->tx_power_gpio)
		gpiod_set_value_cansleep(pon->tx_power_gpio, 1);

	pon->laser_tx_allow = true;
	(void)bcm6856_pon_bob_poll_ddm(pon);
	if (bcm6856_pon_bob_check_interlocks(pon, &reason)) {
		ret = -EPERM;
		goto fail_off;
	}

	strscpy(pon->laser_interlock_reason, "armed_ok",
		sizeof(pon->laser_interlock_reason));
	bcm6856_pon_log_event(pon, "safety", pon->state, pon->state,
			      "laser TX enabled (all interlocks passed, inh=0x00)");
	return 0;

fail_off:
	bcm6856_pon_bob_force_laser_off(pon);
	strscpy(pon->laser_interlock_reason,
		reason ? reason : "i2c_enable_err",
		sizeof(pon->laser_interlock_reason));
	return ret;
}

/* -------------------------------------------------------------------------
 * GN28L97B 5-Table Initialization Sequence (Cold Boot Only)
 * ------------------------------------------------------------------------- */

static bool bob_verify_page_sig(struct bcm6856_pon_dev *pon, u8 page,
				u8 reg_base, const u8 *expected, u8 off_base)
{
	u8 probe[16] = {};

	if (bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, page))
		return false;
	if (bob_i2c_read(pon, reg_base, probe, sizeof(probe)))
		return false;

	return (probe[0x00] == expected[off_base + 0x00] &&
		probe[0x04] == expected[off_base + 0x04] &&
		probe[0x08] == expected[off_base + 0x08]);
}

static bool bob_is_already_calibrated(struct bcm6856_pon_dev *pon)
{
	u8 probe[16] = {};
	bool ok = false;

	if (!pon->bob.cal.valid)
		return false;

	if (bcm6856_pon_bob_poll_ddm(pon))
		return false;
	if (!bob_ddm_sane(&pon->bob))
		return false;

	(void)bob_write_runtime_password(pon);

	/* Verify Page 0x00 factory alarm threshold signature bytes */
	if (bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00) ||
	    bob_i2c_read(pon, 0x00, probe, sizeof(probe)))
		goto out_restore;

	if (probe[0x04] != pon->bob.cal.table_00[0x04] ||
	    probe[0x08] != pon->bob.cal.table_00[0x08] ||
	    probe[0x0c] != pon->bob.cal.table_00[0x0c])
		goto out_restore;

	/*
	 * Verify static LUT/calibration signature bytes across Pages 0x80..0x83
	 * at 0xA0/0xA4/0xA8 (offset 0x20..0x28), avoiding dynamic control/commit
	 * registers (0x80:0x82, 0x81:0x88, 0x81:0x8D).
	 */
	if (!bob_verify_page_sig(pon, 0x80, 0xa0, pon->bob.cal.table_80, 0x20) ||
	    !bob_verify_page_sig(pon, 0x81, 0xa0, pon->bob.cal.table_81, 0x20) ||
	    !bob_verify_page_sig(pon, 0x82, 0xa0, pon->bob.cal.table_82, 0x20) ||
	    !bob_verify_page_sig(pon, 0x83, 0xa0, pon->bob.cal.table_83, 0x20))
		goto out_restore;

	ok = true;

out_restore:
	(void)bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);
	return ok;
}

static int bob_write_page_8b_chunks(struct bcm6856_pon_dev *pon, u8 page,
				    u8 start_reg, const u8 *table,
				    bool skip_reg_88)
{
	u8 off;
	int ret;

	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, page);
	if (ret)
		return ret;
	msleep(10);

	for (off = 0; off < GN28L97B_PAGE_SIZE; off += 8) {
		u8 reg = start_reg + off;

		/* Page 0x81 MUST skip byte 0x88 (written last as commit trigger!) */
		if (skip_reg_88 && reg == GN28L97B_P81_REG_COMMIT) {
			ret = bob_i2c_write(pon, (u8)(reg + 1),
					    &table[off + 1], 7);
		} else {
			ret = bob_i2c_write(pon, reg, &table[off], 8);
		}
		if (ret)
			return ret;
		msleep(10);
	}
	return 0;
}

static int ux3363_write_page_bytes(struct bcm6856_pon_dev *pon, u8 page,
				   const u8 *table, u8 first_reg, u8 last_reg,
				   bool skip_84_holes)
{
	u8 reg;
	int ret;

	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, page);
	if (ret)
		return ret;

	for (reg = first_reg; ; reg++) {
		bool low_page = reg < 0x80;
		u8 value = table[low_page ? reg : reg - 0x80];

		if (skip_84_holes &&
		    (reg == 0xd4 || reg == 0xd5 ||
		     reg == 0xde || reg == 0xdf))
			goto next;

		ret = bob_i2c_write_u8(pon, reg, value);
		if (ret) {
			dev_err(pon->dev,
				"UX3363 page 0x%02x reg 0x%02x write failed: %d\n",
				page, reg, ret);
			return ret;
		}
next:
		if (reg == last_reg)
			break;
	}
	return 0;
}

/*
 * FiberHome UX3363 table programming sequence, reconstructed from the stock
 * HG5382A3 i2c_debug initopt + rcS2 startup sequence and verified against
 * the captured 665-operation reference trace.
 */
static int ux3363_program_calibration_tables(struct bcm6856_pon_dev *pon)
{
	static const u8 reset_seq[5] = { 0x4a, 0x36, 0x58, 0x6e, 0x7b };
	u8 v, post;
	int i, ret;

	/*
	 * Stock rcS2 sends five separate one-byte I2C writes to 0x7B..0x7F.
	 * Preserve transaction boundaries; do not merge these into a burst.
	 */
	for (i = 0; i < ARRAY_SIZE(reset_seq); i++) {
		ret = bob_i2c_write_u8(pon,
				       (u8)(GN28L97B_REG_PASSWD + i),
				       reset_seq[i]);
		if (ret)
			return ret;
		msleep(10);
	}
	msleep(1000);

	/* i2c_debug initopt first selects page 0x80 and reads 0xB7. */
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x80);
	if (ret) {
		dev_err(pon->dev,
			"UX3363 post-reset page 0x80 select failed: %d\n", ret);
		return ret;
	}
	ret = bob_i2c_read_u8(pon, 0xb7, &v);
	if (ret) {
		dev_err(pon->dev,
			"UX3363 post-reset page 0x80 reg 0xb7 read failed: %d\n",
			ret);
		return ret;
	}
	/*
	 * Vendor initopt does not proceed directly to the EPROM-style table
	 * upload.  It first requires bit 0 of page 0x80/0xB7 to be set and
	 * waits 10 ms after changing that bit.  A stock device reads 0x00
	 * here; skipping this step leaves the table interface unavailable
	 * and the second byte of the page 0x81 upload is NAKed.
	 */
	if (!(v & 0x01)) {
		ret = bob_i2c_write_u8(pon, 0xb7, v | 0x01);
		if (ret) {
			dev_err(pon->dev,
				"UX3363 page 0x80 reg 0xb7 enable failed: %d\n",
				ret);
			return ret;
		}
		msleep(10);
	}

	/* Pages 0x81..0x84, then page 0x00 and finally page 0x80. */
	ret = ux3363_write_page_bytes(pon, 0x81, pon->bob.cal.table_81,
				      0x80, 0xe8, false);
	if (ret)
		return ret;
	ret = ux3363_write_page_bytes(pon, 0x82, pon->bob.cal.table_82,
				      0x80, 0xe8, false);
	if (ret)
		return ret;
	ret = ux3363_write_page_bytes(pon, 0x83, pon->bob.cal.table_83,
				      0x80, 0xe8, false);
	if (ret)
		return ret;
	ret = ux3363_write_page_bytes(pon, 0x84, pon->bob.cal.table_84,
				      0x80, 0xea, true);
	if (ret)
		return ret;
	ret = ux3363_write_page_bytes(pon, 0x00, pon->bob.cal.table_00,
				      0x00, 0x7a, false);
	if (ret)
		return ret;
	ret = ux3363_write_page_bytes(pon, 0x80, pon->bob.cal.table_80,
				      0x80, 0xee, false);
	if (ret)
		return ret;

	/*
	 * Vendor initopt read-modify-write: preserve the value read back and
	 * force Soft TX Disable.  Never hard-code the simulator's 0xff/0x42.
	 */
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);
	if (ret)
		return ret;
	ret = bob_i2c_read_u8(pon, GN28L97B_REG_STATUS, &v);
	if (ret)
		return ret;
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_STATUS,
			       v | GN28L97B_STATUS_SOFT_TX_DIS);
	if (ret)
		return ret;

	/*
	 * Stock rcS2 post-init tune: page 0x80, read A4, write 0x12 then 0x02.
	 * Keep the read as part of the sequence even though its value is ignored.
	 */
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x80);
	if (ret)
		return ret;
	ret = bob_i2c_read_u8(pon, 0xa4, &post);
	if (ret)
		return ret;
	ret = bob_i2c_write_u8(pon, 0xa4, 0x12);
	if (ret)
		return ret;
	ret = bob_i2c_write_u8(pon, 0xa4, 0x02);
	if (ret)
		return ret;

	/* Leave the device on the global page with TX disabled. */
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);
	if (ret)
		return ret;
	ret = bob_i2c_read_u8(pon, GN28L97B_REG_STATUS, &v);
	if (ret)
		return ret;
	return bob_i2c_write_u8(pon, GN28L97B_REG_STATUS,
				v | GN28L97B_STATUS_SOFT_TX_DIS);
}

static int bob_program_calibration_tables(struct bcm6856_pon_dev *pon)
{
	static const u8 soft_reset_seq[5] = { 0x5d, 0x2c, 0x6a, 0xc9, 0x8b };
	u8 page0[GN28L97B_PAGE_SIZE];
	u8 page80[GN28L97B_PAGE_SIZE];
	u8 off, commit_val;
	int ret;

	if (!pon->bob.cal.valid)
		return -EINVAL;
	if (pon->bob.cal.format == BCM6856_BOB_CAL_UX3363)
		return ux3363_program_calibration_tables(pon);

	/* Prepare eye-safe modified copies of page 0x00 and page 0x80 */
	memcpy(page0, pon->bob.cal.table_00, sizeof(page0));
	page0[GN28L97B_REG_STATUS] |= GN28L97B_STATUS_SOFT_TX_DIS;

	memcpy(page80, pon->bob.cal.table_80, sizeof(page80));
	page80[GN28L97B_P80_REG_CTRL - 0x80] |= GN28L97B_P80_ROGUE_INHIBIT;

	/* 1. Soft-reset GN28L97B: [0x7B..0x7F] = {0x5D, 0x2C, 0x6A, 0xC9, 0x8B} */
	ret = bob_i2c_write(pon, GN28L97B_REG_PASSWD,
			    soft_reset_seq, sizeof(soft_reset_seq));
	if (ret)
		return ret;
	msleep(1000);

	/* 2. Prep: [0x7F] = 0x81, [0x8D] = 0x00 */
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x81);
	if (ret)
		return ret;
	ret = bob_i2c_write_u8(pon, GN28L97B_P81_REG_PREP, 0x00);
	if (ret)
		return ret;
	msleep(10);

	/*
	 * 3. Write Page 0x00 in 8-byte chunks:
	 *    - 0x00..0x5F: alarm/warning thresholds & calibration constants
	 *    - Skip live RO DDM ADC regs 0x60..0x6D
	 *    - 0x6E..0x6F with 0x6E |= 0x40 (Soft TX Disable)
	 *    - Skip RO alarm/warning flags 0x70..0x75, write 0x76..0x7A
	 *    - Skip password/page-select regs 0x7B..0x7F
	 */
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);
	if (ret)
		return ret;
	msleep(10);

	for (off = 0x00; off < 0x60; off += 8) {
		ret = bob_i2c_write(pon, off, &page0[off], 8);
		if (ret)
			return ret;
		msleep(10);
	}
	ret = bob_i2c_write(pon, GN28L97B_REG_STATUS,
			    &page0[GN28L97B_REG_STATUS], 2);
	if (ret)
		return ret;
	msleep(10);
	ret = bob_i2c_write(pon, 0x76, &page0[0x76], 5);
	if (ret)
		return ret;
	msleep(10);

	/* 4. Write Page 0x80 (with 0x82 |= 0x04) */
	ret = bob_write_page_8b_chunks(pon, 0x80, 0x80, page80, false);
	if (ret)
		return ret;

	/* 5. Write Page 0x81 (SKIPPING byte 0x88; writes 7 bytes 0x89..0x8F) */
	ret = bob_write_page_8b_chunks(pon, 0x81, 0x80,
				       pon->bob.cal.table_81, true);
	if (ret)
		return ret;

	/* 6. Write Page 0x82 */
	ret = bob_write_page_8b_chunks(pon, 0x82, 0x80,
				       pon->bob.cal.table_82, false);
	if (ret)
		return ret;

	/* 7. Write Page 0x83 */
	ret = bob_write_page_8b_chunks(pon, 0x83, 0x80,
				       pon->bob.cal.table_83, false);
	if (ret)
		return ret;

	/* 8. Commit: [0x7F] = 0x81, [0x8D] = 0x02, [0x88] = 0x6A */
	ret = bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x81);
	if (ret)
		return ret;
	ret = bob_i2c_write_u8(pon, GN28L97B_P81_REG_PREP, 0x02);
	if (ret)
		return ret;
	msleep(10);

	commit_val = pon->bob.cal.table_81[GN28L97B_P81_REG_COMMIT - 0x80];
	if (!commit_val)
		commit_val = GN28L97B_P81_COMMIT_VAL;
	ret = bob_i2c_write_u8(pon, GN28L97B_P81_REG_COMMIT, commit_val);
	if (ret)
		return ret;
	msleep(50);

	pon->bob.init_loaded = true;
	return 0;
}

static int bob_set_pinmux(struct bcm6856_pon_dev *pon, u32 pin, u32 func)
{
	int ret = bcm6856_xrdp_set_pinmux(pin, func);

	if (ret == -ENODEV)
		return dev_err_probe(pon->dev, -EPROBE_DEFER,
				     "waiting for xrdp pinmux (pin %u)\n", pin);
	if (ret)
		dev_err(pon->dev, "failed to mux pin %u -> func %u: %d\n",
			pin, func, ret);
	return ret;
}

int bcm6856_pon_bob_init(struct bcm6856_pon_dev *pon)
{
	struct device_node *i2c_np;
	u32 addr = GN28L97B_DEFAULT_I2C_ADDR;
	int ret;

	/*
	 * Eye-safety init order (P0-PON-5):
	 *   1. Force WAN_TOP laser_oe=0 & FORCE_LBE=INACTIVE BEFORE touching pinmux.
	 *   2. Mux GPIO 8 (LOS) & GPIO 12 (TX power) to GPIO (defer if xrdp not ready).
	 *   3. Acquire tx-power GPIO as GPIOD_OUT_LOW BEFORE muxing LBE pin!
	 *   4. Mux Pin 22 (pon_lbe_p) & Pin 10 (rogue_onu_in).
	 */
	bcm6856_pon_serdes_set_laser_oe(pon, false);

	ret = bob_set_pinmux(pon, BCM6856_PIN_LOS_GPIO,
			     BCM6856_PINMUX_FUNC_GPIO);
	if (ret)
		return ret;

	ret = bob_set_pinmux(pon, BCM6856_PIN_TX_PWR_GPIO,
			     BCM6856_PINMUX_FUNC_GPIO);
	if (ret)
		return ret;

	/* Acquire hardware GPIOs: tx-power ALWAYS starts GPIOD_OUT_LOW! */
	pon->tx_power_gpio = devm_gpiod_get_optional(pon->dev, "tx-power",
						     GPIOD_OUT_LOW);
	if (IS_ERR(pon->tx_power_gpio))
		return dev_err_probe(pon->dev, PTR_ERR(pon->tx_power_gpio),
				     "failed to acquire tx-power-gpios\n");

	pon->los_gpio = devm_gpiod_get_optional(pon->dev, "los", GPIOD_IN);
	if (IS_ERR(pon->los_gpio))
		return dev_err_probe(pon->dev, PTR_ERR(pon->los_gpio),
				     "failed to acquire los-gpios\n");

	ret = bob_set_pinmux(pon, pon->lbe_pin, pon->lbe_func);
	if (ret)
		return ret;

	ret = bob_set_pinmux(pon, pon->rogue_pin, pon->rogue_func);
	if (ret)
		return ret;

	/* Locate I2C0 adapter via DT phandle (defers cleanly until i2c0 probes) */
	of_property_read_u32(pon->dev->of_node, "brcm,bob-addr", &addr);
	pon->bob.addr = (u16)addr;

	i2c_np = of_parse_phandle(pon->dev->of_node, "i2c-bus", 0);
	if (!i2c_np) {
		dev_err(pon->dev, "missing DT property 'i2c-bus'\n");
		return -ENODEV;
	}
	pon->bob.adap = of_find_i2c_adapter_by_node(i2c_np);
	of_node_put(i2c_np);
	if (!pon->bob.adap)
		return dev_err_probe(pon->dev, -EPROBE_DEFER,
				     "waiting for i2c0 adapter\n");

	/* IMMEDIATELY force laser strictly OFF before any calibration check */
	bcm6856_pon_bob_force_laser_off(pon);

	/* Load & CRC32-verify factory calibration from UBI NVMEM */
	ret = bcm6856_pon_bob_load_nvmem_cal(pon);
	if (ret) {
		i2c_put_adapter(pon->bob.adap);
		pon->bob.adap = NULL;
		return ret;
	}

	/* Program the validated BoB format unless the UX3363 hardware gate is off. */
	if (pon->bob.cal.valid) {
		const char *cal_name = bcm6856_pon_bob_cal_name(&pon->bob.cal);

		if (pon->bob.cal.format == BCM6856_BOB_CAL_UX3363 &&
		    !ux3363_hw_init) {
			dev_info(pon->dev,
				 "UX3363 calibration parsed and CRC-verified; hardware programming disabled (ux3363_hw_init=0, laser OFF)\n");
		} else if (pon->bob.cal.format != BCM6856_BOB_CAL_UX3363 &&
			   bob_is_already_calibrated(pon)) {
			pon->bob.calibrated = true;
			dev_info(pon->dev,
				 "%s already calibrated (temp=%d mC vcc=%u uV); skipping reset\n",
				 cal_name,
				 pon->bob.temp_mc, pon->bob.vcc_uv);
		} else {
			dev_info(pon->dev,
				 "initializing %s from NVMEM '%s' calibration (crc=0x%08x)\n",
				 cal_name,
				 pon->bob.cal.source, pon->bob.cal.active_crc);
			ret = bob_program_calibration_tables(pon);
			if (ret) {
				dev_err(pon->dev,
					"%s calibration upload failed: %d\n",
					cal_name, ret);
			} else {
				/* Enforce laser OFF again immediately after commit */
				bcm6856_pon_bob_force_laser_off(pon);
				if (!bcm6856_pon_bob_poll_ddm(pon) &&
				    bob_ddm_sane(&pon->bob)) {
					pon->bob.calibrated = true;
					dev_info(pon->dev,
						 "%s calibrated & DDM verified (temp=%d mC vcc=%u uV, laser OFF)\n",
						 cal_name,
						 pon->bob.temp_mc,
						 pon->bob.vcc_uv);
				} else {
					dev_warn(pon->dev,
						 "%s post-cal DDM check out of range (temp=%d mC vcc=%u uV)\n",
						 cal_name,
						 pon->bob.temp_mc,
						 pon->bob.vcc_uv);
				}
			}
		}
	}

	/* Final guarantee: laser strictly OFF at end of probe, inhibit mask live */
	bcm6856_pon_bob_force_laser_off(pon);
	(void)bcm6856_pon_bob_poll_ddm(pon);
	(void)bcm6856_pon_bob_check_interlocks(pon, NULL);
	return 0;
}

void bcm6856_pon_bob_remove(struct bcm6856_pon_dev *pon)
{
	pon->mac.laser_inhibit_mask |= PON_LASER_INH_SHUTDOWN |
				       PON_LASER_INH_USER_DIS;
	bcm6856_pon_bob_force_laser_off(pon);
	if (pon->bob.adap) {
		i2c_put_adapter(pon->bob.adap);
		pon->bob.adap = NULL;
	}
}
