// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom BCM68560_B1 (Tianyi TEWA-1108V) pure-source 10G PON Platform Driver.
 *
 * Features:
 *   - Factory identity & BoB calibration exclusively from UBI `factory` NVMEM.
 *   - Strict eye-safety default OFF + multi-way interlock (incl. O7) + 1s watchdog +
 *     reboot notifier + platform .shutdown() cutoff.
 *   - Safe devm_ioremap() of WAN_TOP (0x82db2000 size 0x200 ONLY) & BBH_WAN;
 *     unclocked PON MAC MMIO (gpon_rx/ngpon/epon_top) strictly guarded behind
 *     (mac_clocked && serdes_pll_lock) to prevent UBUS stalls.
 *   - GPON O1..O7 (incl. O6 POPUP & Disable_SN) / EPON E1..E3 state machine,
 *     PLOAM event ring, and OMCC-protected T-CONT/GEM/VLAN datapath table.
 *   - /dev/bcm6856_omci (Baseline 0x0A + Extended 0x0B 14..1980B) &
 *     /dev/bcm6856_oam (EPON IEEE 802.3ah / CTC OAM 14..1518B) misc chardevs.
 *   - /sys/kernel/bcm6856_pon/ sysfs API & /sys/kernel/debug/bcm6856_pon/ debugfs.
 */

#include <linux/bcm6856_xrdp_offload.h>
#include <linux/crc32.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/etherdevice.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/reboot.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "bcm6856_pon.h"

static struct bcm6856_pon_dev *g_pon_dev;

/*
 * Lockless/spinlock-protected MPCP RX ring (XRDP NAPI softirq -> mac_irq_work).
 * Protected by pon->oam_lock; drained exclusively in process context under pon->lock.
 */
#define BCM6856_MPCP_RX_RING_SIZE	8U
#define BCM6856_MPCP_RX_FRAME_MAX	BCM6856_OAM_FRAME_MAX

struct bcm6856_mpcp_rx_slot {
	u16 len;
	u16 ethertype;
	u8 llid_idx;
	u8 data[BCM6856_MPCP_RX_FRAME_MAX];
};

static struct bcm6856_mpcp_rx_slot g_mpcp_rx_fifo[BCM6856_MPCP_RX_RING_SIZE];
static u8 g_mpcp_rx_head;
static u8 g_mpcp_rx_tail;
static u8 g_mpcp_rx_count;

static void pon_stop_hw_mac_locked(struct bcm6856_pon_dev *pon);
static int pon_activate_hw_mac_locked(struct bcm6856_pon_dev *pon,
				      enum bcm6856_pon_mode target_mode);

static void bcm6856_pon_dev_release(struct kref *kref)
{
	struct bcm6856_pon_dev *pon =
		container_of(kref, struct bcm6856_pon_dev, refcount);

	kvfree(pon->omci_rx);
	kvfree(pon->oam_rx_ring);
	kfree(pon);
}

static void pon_sync_all_irqs(struct bcm6856_pon_dev *pon)
{
	if (pon->irq_gpon_tx > 0)
		synchronize_irq(pon->irq_gpon_tx);
	if (pon->irq_gpon_rx > 0)
		synchronize_irq(pon->irq_gpon_rx);
	if (pon->irq_ngpon_tx0 > 0)
		synchronize_irq(pon->irq_ngpon_tx0);
	if (pon->irq_ngpon_tx1 > 0)
		synchronize_irq(pon->irq_ngpon_tx1);
	if (pon->irq_ngpon_rx > 0)
		synchronize_irq(pon->irq_ngpon_rx);
}

static void pon_free_all_irqs(struct bcm6856_pon_dev *pon)
{
	if (!pon || !pon->dev)
		return;
	if (pon->irq_gpon_tx > 0) {
		devm_free_irq(pon->dev, pon->irq_gpon_tx, pon);
		pon->irq_gpon_tx = -1;
	}
	if (pon->irq_gpon_rx > 0) {
		devm_free_irq(pon->dev, pon->irq_gpon_rx, pon);
		pon->irq_gpon_rx = -1;
	}
	if (pon->irq_ngpon_tx0 > 0) {
		devm_free_irq(pon->dev, pon->irq_ngpon_tx0, pon);
		pon->irq_ngpon_tx0 = -1;
	}
	if (pon->irq_ngpon_tx1 > 0) {
		devm_free_irq(pon->dev, pon->irq_ngpon_tx1, pon);
		pon->irq_ngpon_tx1 = -1;
	}
	if (pon->irq_ngpon_rx > 0) {
		devm_free_irq(pon->dev, pon->irq_ngpon_rx, pon);
		pon->irq_ngpon_rx = -1;
	}
}

/* -------------------------------------------------------------------------
 * Mode & State Helpers + PLOAM / Safety Event Ring Buffer
 * ------------------------------------------------------------------------- */

const char *bcm6856_pon_mode_str(enum bcm6856_pon_mode mode)
{
	switch (mode) {
	case BCM6856_PON_MODE_AUTO:
		return "auto";
	case BCM6856_PON_MODE_XGPON:
		return "xgpon";
	case BCM6856_PON_MODE_XGSPON:
		return "xgspon";
	case BCM6856_PON_MODE_GPON:
		return "gpon";
	case BCM6856_PON_MODE_EPON_D10G:
		return "epon-d10g";
	case BCM6856_PON_MODE_EPON:
		return "epon";
	case BCM6856_PON_MODE_OFF:
		return "off";
	default:
		return "none";
	}
}

int bcm6856_pon_parse_mode(const char *s, enum bcm6856_pon_mode *out)
{
	if (!s || !out)
		return -EINVAL;

	if (!strcmp(s, "auto"))
		*out = BCM6856_PON_MODE_AUTO;
	else if (!strcmp(s, "xgpon") || !strcmp(s, "xg-pon"))
		*out = BCM6856_PON_MODE_XGPON;
	else if (!strcmp(s, "xgspon") || !strcmp(s, "xgs-pon"))
		*out = BCM6856_PON_MODE_XGSPON;
	else if (!strcmp(s, "gpon"))
		*out = BCM6856_PON_MODE_GPON;
	else if (!strcmp(s, "epon-d10g") || !strcmp(s, "10g-epon") ||
		 !strcmp(s, "epon10g"))
		*out = BCM6856_PON_MODE_EPON_D10G;
	else if (!strcmp(s, "epon") || !strcmp(s, "epon-1g"))
		*out = BCM6856_PON_MODE_EPON;
	else if (!strcmp(s, "off") || !strcmp(s, "none"))
		*out = BCM6856_PON_MODE_OFF;
	else
		return -EINVAL;

	return 0;
}

static bool pon_mode_is_epon(enum bcm6856_pon_mode mode)
{
	return mode == BCM6856_PON_MODE_EPON ||
	       mode == BCM6856_PON_MODE_EPON_D10G;
}

static bool pon_contains_ci(const char *hay, const char *needle)
{
	size_t nlen;

	if (!hay || !needle || !*needle)
		return false;
	nlen = strlen(needle);
	for (; *hay; hay++) {
		size_t i;

		for (i = 0; i < nlen && hay[i]; i++) {
			if (tolower((unsigned char)hay[i]) !=
			    tolower((unsigned char)needle[i]))
				break;
		}
		if (i == nlen)
			return true;
	}
	return false;
}

/*
 * Classify optical laser head (BoB / BOSA) wavelength & TX capability from
 * factory NVMEM `bob_chiptype` (e.g. "GPON_28L97B" on TEWA-1108V).
 *
 * IMPORTANT: Check COMBO/DUAL first, then 10G 1577/1270 nm chips ("28L97",
 * "28L96", "28L95", "28L", "XXPON", "XGPON", "10G", "NGPON") BEFORE generic
 * "GPON"/"EPON" strings, because Tianyi NVMEM labels the Semtech GN28L97B
 * 10G asymmetric BoB as "GPON_28L97B".
 */
enum bcm6856_bob_optical_class
bcm6856_pon_bob_optical_class(const struct bcm6856_pon_dev *pon)
{
	const char *chip;

	if (!pon)
		return BCM6856_BOB_OPT_10G_ASYM_1577_1270;

	chip = pon->factory.bob_chiptype;
	if (!chip || !chip[0])
		return pon->bob.present ? BCM6856_BOB_OPT_10G_ASYM_1577_1270 :
					  BCM6856_BOB_OPT_COMBO_DUAL_WDM;

	if (pon_contains_ci(chip, "COMBO") || pon_contains_ci(chip, "DUAL") ||
	    pon_contains_ci(chip, "WDM") || pon_contains_ci(chip, "MULTI"))
		return BCM6856_BOB_OPT_COMBO_DUAL_WDM;

	if (pon_contains_ci(chip, "28L97") || pon_contains_ci(chip, "28L96") ||
	    pon_contains_ci(chip, "28L95") || pon_contains_ci(chip, "28L") ||
	    pon_contains_ci(chip, "XXPON") || pon_contains_ci(chip, "XGPON") ||
	    pon_contains_ci(chip, "NGPON") || pon_contains_ci(chip, "10G"))
		return BCM6856_BOB_OPT_10G_ASYM_1577_1270;

	if (pon_contains_ci(chip, "25L") || pon_contains_ci(chip, "3320") ||
	    pon_contains_ci(chip, "7570") || pon_contains_ci(chip, "5177") ||
	    pon_contains_ci(chip, "GPON") || pon_contains_ci(chip, "EPON") ||
	    pon_contains_ci(chip, "2G5") || pon_contains_ci(chip, "2.5G") ||
	    pon_contains_ci(chip, "1G"))
		return BCM6856_BOB_OPT_2P5G_1490_1310;

	return BCM6856_BOB_OPT_COMBO_DUAL_WDM;
}

bool bcm6856_pon_mode_supported_by_bob(const struct bcm6856_pon_dev *pon,
				       enum bcm6856_pon_mode mode)
{
	switch (mode) {
	case BCM6856_PON_MODE_AUTO:
	case BCM6856_PON_MODE_OFF:
		return true;
	case BCM6856_PON_MODE_XGSPON:
		return false;
	case BCM6856_PON_MODE_XGPON:
	case BCM6856_PON_MODE_EPON_D10G:
		return bcm6856_pon_bob_optical_class(pon) !=
		       BCM6856_BOB_OPT_2P5G_1490_1310;
	case BCM6856_PON_MODE_GPON:
	case BCM6856_PON_MODE_EPON:
		return bcm6856_pon_bob_optical_class(pon) !=
		       BCM6856_BOB_OPT_10G_ASYM_1577_1270;
	default:
		return false;
	}
}

enum bcm6856_pon_mode
bcm6856_pon_bob_default_mode(const struct bcm6856_pon_dev *pon)
{
	if (bcm6856_pon_bob_optical_class(pon) == BCM6856_BOB_OPT_2P5G_1490_1310)
		return BCM6856_PON_MODE_GPON;
	return BCM6856_PON_MODE_XGPON;
}

const char *bcm6856_pon_bob_supported_modes_str(const struct bcm6856_pon_dev *pon)
{
	switch (bcm6856_pon_bob_optical_class(pon)) {
	case BCM6856_BOB_OPT_10G_ASYM_1577_1270:
		return "auto,xgpon,epon-d10g";
	case BCM6856_BOB_OPT_2P5G_1490_1310:
		return "auto,gpon,epon";
	case BCM6856_BOB_OPT_COMBO_DUAL_WDM:
	default:
		return "auto,xgpon,epon-d10g,gpon,epon";
	}
}

const char *bcm6856_pon_bob_wavelength_str(const struct bcm6856_pon_dev *pon)
{
	switch (bcm6856_pon_bob_optical_class(pon)) {
	case BCM6856_BOB_OPT_10G_ASYM_1577_1270:
		return "1577/1270nm";
	case BCM6856_BOB_OPT_2P5G_1490_1310:
		return "1490/1310nm";
	case BCM6856_BOB_OPT_COMBO_DUAL_WDM:
	default:
		return "1577/1270+1490/1310nm";
	}
}

const char *bcm6856_pon_bob_tx_cap_str(const struct bcm6856_pon_dev *pon)
{
	switch (bcm6856_pon_bob_optical_class(pon)) {
	case BCM6856_BOB_OPT_10G_ASYM_1577_1270:
		return "2.5g_asym_1577_1270nm";
	case BCM6856_BOB_OPT_2P5G_1490_1310:
		return "1.25g_1490_1310nm";
	case BCM6856_BOB_OPT_COMBO_DUAL_WDM:
	default:
		return "2.5g_asym_combo";
	}
}

const char *bcm6856_pon_state_code(enum bcm6856_pon_state st)
{
	switch (st) {
	case PON_STATE_O1: return "O1";
	case PON_STATE_O2: return "O2";
	case PON_STATE_O3: return "O3";
	case PON_STATE_O4: return "O4";
	case PON_STATE_O5: return "O5";
	case PON_STATE_O6: return "O6";
	case PON_STATE_O7: return "O7";
	case PON_STATE_E1: return "E1";
	case PON_STATE_E2: return "E2";
	case PON_STATE_E3: return "E3";
	default:           return "O1";
	}
}

const char *bcm6856_pon_state_name(enum bcm6856_pon_state st)
{
	switch (st) {
	case PON_STATE_O1: return "Initial";
	case PON_STATE_O2: return "Standby";
	case PON_STATE_O3: return "Serial_Number";
	case PON_STATE_O4: return "Ranging";
	case PON_STATE_O5: return "Operation";
	case PON_STATE_O6: return "POPUP";
	case PON_STATE_O7: return "Emergency_Stop";
	case PON_STATE_E1: return "Wait_Discovery";
	case PON_STATE_E2: return "Registering";
	case PON_STATE_E3: return "Registered";
	default:           return "Unknown";
	}
}

void bcm6856_pon_log_event(struct bcm6856_pon_dev *pon, const char *type,
			   enum bcm6856_pon_state old_st,
			   enum bcm6856_pon_state new_st,
			   const char *fmt, ...)
{
	struct bcm6856_ploam_event *ev;
	va_list ap;

	ev = &pon->ploam_log[pon->ploam_log_head];
	ev->ts_ns = local_clock();
	ev->old_state = old_st;
	ev->new_state = new_st;
	strscpy(ev->type, type ? type : "info", sizeof(ev->type));

	va_start(ap, fmt);
	vsnprintf(ev->detail, sizeof(ev->detail), fmt, ap);
	va_end(ap);

	pon->ploam_log_head = (pon->ploam_log_head + 1U) % BCM6856_PLOAM_LOG_SIZE;
	if (pon->ploam_log_count < BCM6856_PLOAM_LOG_SIZE)
		pon->ploam_log_count++;
}

void bcm6856_pon_set_state_locked(struct bcm6856_pon_dev *pon,
				  enum bcm6856_pon_state next,
				  const char *reason)
{
	enum bcm6856_pon_state prev = pon->state;

	if (prev == next)
		return;

	pon->state = next;
	pon->state_transitions++;
	bcm6856_pon_log_event(pon, "state", prev, next, "%s",
			      reason ? reason : "transition");
}

void bcm6856_pon_apply_carrier_locked(struct bcm6856_pon_dev *pon,
				      bool up, u32 speed_mbps)
{
	bool effective_up;

	if (!pon)
		return;

	effective_up = up && !pon->stopping && !pon->o7_emergency_stop &&
		       !pon->mac.loopback_active;

	if (effective_up && !speed_mbps) {
		switch (pon->active_mode) {
		case BCM6856_PON_MODE_XGPON:
		case BCM6856_PON_MODE_EPON_D10G:
			speed_mbps = 10000U;
			break;
		case BCM6856_PON_MODE_GPON:
			speed_mbps = 2500U;
			break;
		case BCM6856_PON_MODE_EPON:
			speed_mbps = 1000U;
			break;
		default:
			speed_mbps = 2500U;
			break;
		}
	}

	pon->link_up = effective_up;
	(void)bcm6856_xrdp_pon_set_link(effective_up,
					effective_up ? speed_mbps : 0U);
}

void bcm6856_pon_sync_laser_gate_locked(struct bcm6856_pon_dev *pon)
{
	u32 mask = 0;

	if (!pon)
		return;

	if (!pon->laser_tx_allow || !pon->enabled)
		mask |= PON_LASER_INH_USER_DIS;
	if (!pon->bob.calibrated || !pon->bob.cal.valid)
		mask |= PON_LASER_INH_BAD_CAL;
	if (pon->o7_emergency_stop || pon->state == PON_STATE_O7)
		mask |= PON_LASER_INH_O7_STOP;
	if (pon->mode == BCM6856_PON_MODE_XGSPON ||
	    pon->active_mode == BCM6856_PON_MODE_XGSPON ||
	    pon->mode == BCM6856_PON_MODE_OFF ||
	    !bcm6856_pon_mode_supported_by_bob(pon, pon->mode) ||
	    (pon->active_mode != BCM6856_PON_MODE_OFF &&
	     !bcm6856_pon_mode_supported_by_bob(pon, pon->active_mode)))
		mask |= PON_LASER_INH_HW_MODE_BLOCK;
	if (pon->bob.los || !pon->tdma_ready || !pon->bob.present)
		mask |= PON_LASER_INH_NO_RX_TDMA;
	if (pon->stopping)
		mask |= PON_LASER_INH_SHUTDOWN;
	if (pon->mac.loopback_active || pon->serdes.dig_lpbk)
		mask |= PON_LASER_INH_LOOPBACK;
	if (pon->bob.tx_fault || pon->bob.rogue_onu ||
	    pon->bob.rogue_latched || pon->bob.critical_alarm)
		mask |= PON_LASER_INH_FAULT_ROGUE;

	pon->mac.laser_inhibit_mask = mask;

	if (mask != 0) {
		if (pon->bob.laser_tx_enabled || pon->bob.tx_power_gpio_val ||
		    pon->bob.laser_oe || !pon->bob.soft_tx_disable)
			bcm6856_pon_bob_force_laser_off(pon);
		else
			bcm6856_pon_serdes_set_laser_oe(pon, false);
	} else {
		bcm6856_pon_serdes_set_laser_oe(pon, true);
	}
}

static bool pon_is_all_hex(const char *s, size_t len)
{
	size_t i;

	for (i = 0; i < len; i++) {
		if (!isxdigit(s[i]))
			return false;
	}
	return true;
}

static int pon_decode_hex_bytes(const char *s, size_t hex_len, u8 *out)
{
	size_t i;

	if (hex_len & 1U)
		return -EINVAL;
	for (i = 0; i < hex_len / 2U; i++) {
		int hi = hex_to_bin(s[i * 2U]);
		int lo = hex_to_bin(s[i * 2U + 1U]);

		if (hi < 0 || lo < 0)
			return -EINVAL;
		out[i] = (u8)((hi << 4) | lo);
	}
	return 0;
}

int bcm6856_pon_serial_to_8b(const char *serial, u8 out[8])
{
	size_t len;

	if (!serial || !out)
		return -EINVAL;

	len = strlen(serial);
	if (len == 12) {
		memcpy(out, serial, 4);
		return pon_decode_hex_bytes(serial + 4, 8, out + 4);
	}
	if (len == 16)
		return pon_decode_hex_bytes(serial, 16, out);
	return -EINVAL;
}

/*
 * ITU-T G.984.3 / G.987.3 Disable_Serial_Number (0x06) PLOAM handler.
 * Caller holds pon->lock (or passes an isolated scratch struct in selftest).
 */
int bcm6856_pon_handle_disable_sn(struct bcm6856_pon_dev *pon,
				  u8 ctrl, const u8 *sn_8b)
{
	u8 own_sn[8];
	bool sn_matches = true;
	enum bcm6856_pon_state release_st;

	if (!pon)
		return -EINVAL;

	if (sn_8b) {
		if (bcm6856_pon_serial_to_8b(pon->serial_number, own_sn))
			sn_matches = false;
		else
			sn_matches = (memcmp(own_sn, sn_8b, sizeof(own_sn)) == 0);
	}

	switch (ctrl) {
	case BCM6856_PLOAM_DIS_SN_DENY_MATCH:
		if (!sn_matches)
			return 0;
		pon->rx_ploam++;
		pon->o7_emergency_stop = true;
		pon->ploam_deactivate_reason = (u16)(0x0600U | ctrl);
		bcm6856_pon_bob_force_laser_off(pon);
		pon->tdma_ready = false;
		pon->service_ready = false;
		pon->omcc_encrypted = false;
		pon->onu_id = 0xffffU;
		pon->o6_popup_deadline = 0;
		strscpy(pon->laser_interlock_reason, "o7_emergency_stop",
			sizeof(pon->laser_interlock_reason));
		bcm6856_pon_set_state_locked(pon, PON_STATE_O7, "disable_sn_deny_match");
		bcm6856_pon_sync_laser_gate_locked(pon);
		if (pon->dev)
			bcm6856_pon_apply_carrier_locked(pon, false, 0);
		else
			pon->link_up = false;
		return 0;

	case BCM6856_PLOAM_DIS_SN_DENY_ALL:
		pon->rx_ploam++;
		pon->o7_emergency_stop = true;
		pon->ploam_deactivate_reason = (u16)(0x0600U | ctrl);
		bcm6856_pon_bob_force_laser_off(pon);
		pon->tdma_ready = false;
		pon->service_ready = false;
		pon->omcc_encrypted = false;
		pon->onu_id = 0xffffU;
		pon->o6_popup_deadline = 0;
		strscpy(pon->laser_interlock_reason, "o7_emergency_stop",
			sizeof(pon->laser_interlock_reason));
		bcm6856_pon_set_state_locked(pon, PON_STATE_O7, "disable_sn_deny_all");
		bcm6856_pon_sync_laser_gate_locked(pon);
		if (pon->dev)
			bcm6856_pon_apply_carrier_locked(pon, false, 0);
		else
			pon->link_up = false;
		return 0;

	case BCM6856_PLOAM_DIS_SN_ALLOW_MATCH:
		if (!sn_matches)
			return 0;
		pon->rx_ploam++;
		if (pon->o7_emergency_stop || pon->state == PON_STATE_O7) {
			pon->o7_emergency_stop = false;
			pon->ploam_deactivate_reason = 0;
			release_st = (!pon->bob.los && pon->serdes.serdes_pll_lock) ?
				     PON_STATE_O2 : PON_STATE_O1;
			bcm6856_pon_set_state_locked(pon, release_st,
						     "disable_sn_allow_match");
			bcm6856_pon_sync_laser_gate_locked(pon);
		}
		return 0;

	case BCM6856_PLOAM_DIS_SN_ALLOW_ALL:
		pon->rx_ploam++;
		if (pon->o7_emergency_stop || pon->state == PON_STATE_O7) {
			pon->o7_emergency_stop = false;
			pon->ploam_deactivate_reason = 0;
			release_st = (!pon->bob.los && pon->serdes.serdes_pll_lock) ?
				     PON_STATE_O2 : PON_STATE_O1;
			bcm6856_pon_set_state_locked(pon, release_st,
						     "disable_sn_allow_all");
			bcm6856_pon_sync_laser_gate_locked(pon);
		}
		return 0;

	case BCM6856_PLOAM_DIS_SN_QUIET_O23:
		/* G.987.3 O2-3 discovery quiet: suppress SN response without O7 */
		pon->rx_ploam++;
		pon->tdma_ready = false;
		if (pon->state == PON_STATE_O3)
			bcm6856_pon_set_state_locked(pon, PON_STATE_O2,
						     "disable_sn_quiet_o23");
		else
			bcm6856_pon_log_event(pon, "ploam", pon->state,
					      pon->state,
					      "disable_sn_quiet_o23 (no O7)");
		bcm6856_pon_sync_laser_gate_locked(pon);
		return 0;

	default:
		return -EINVAL;
	}
}

static int pon_decode_ploam_password(const char *s, u8 out[10], u8 *len_out)
{
	size_t len = strlen(s);

	memset(out, 0, 10);
	*len_out = 0;

	if (!len)
		return 0;

	/* Optional explicit 0x hex prefix (up to 20 hex chars = 10 bytes) */
	if (len >= 4 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
		size_t hlen = len - 2;

		if (hlen > 20 || (hlen & 1U) || !pon_is_all_hex(s + 2, hlen))
			return -EINVAL;
		if (pon_decode_hex_bytes(s + 2, hlen, out))
			return -EINVAL;
		*len_out = (u8)(hlen / 2U);
		return 0;
	}

	/* 20-char (or 12..20 even-length) hex string -> raw bytes, zero-padded */
	if (len > 10) {
		if (len > 20 || (len & 1U) || !pon_is_all_hex(s, len))
			return -EINVAL;
		if (pon_decode_hex_bytes(s, len, out))
			return -EINVAL;
		*len_out = (u8)(len / 2U);
		return 0;
	}

	/* <= 10B ASCII -> zero-padded */
	memcpy(out, s, len);
	*len_out = (u8)len;
	return 0;
}

static int pon_decode_registration_id(const char *s, u8 out[36], u8 *len_out)
{
	size_t len = strlen(s);

	memset(out, 0, 36);
	*len_out = 0;

	if (!len)
		return 0;

	/* Optional explicit 0x hex prefix (up to 72 hex chars = 36 bytes) */
	if (len >= 4 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
		size_t hlen = len - 2;

		if (hlen > 72 || (hlen & 1U) || !pon_is_all_hex(s + 2, hlen))
			return -EINVAL;
		if (pon_decode_hex_bytes(s + 2, hlen, out))
			return -EINVAL;
		*len_out = (u8)(hlen / 2U);
		return 0;
	}

	/* 38..72 even-length hex string -> raw bytes, zero-padded to 36B */
	if (len > 36) {
		if (len > 72 || (len & 1U) || !pon_is_all_hex(s, len))
			return -EINVAL;
		if (pon_decode_hex_bytes(s, len, out))
			return -EINVAL;
		*len_out = (u8)(len / 2U);
		return 0;
	}

	/* <= 36B ASCII -> zero-padded */
	memcpy(out, s, len);
	*len_out = (u8)len;
	return 0;
}

/* -------------------------------------------------------------------------
 * OMCI Ring Buffer & /dev/bcm6856_omci Misc Character Device
 * Supports Baseline 0x0A (48B) and Extended 0x0B (14..1980B) frames.
 * ------------------------------------------------------------------------- */

static int omci_ring_push(struct bcm6856_omci_ring *ring,
			  const u8 *data, u16 len)
{
	struct bcm6856_omci_slot *slot;

	if (!ring || !data || len < BCM6856_OMCI_FRAME_MIN ||
	    len > BCM6856_OMCI_FRAME_MAX)
		return -EINVAL;

	if (ring->count >= BCM6856_OMCI_RING_SIZE)
		return -ENOSPC;

	slot = &ring->slots[ring->head];
	slot->len = len;
	memcpy(slot->data, data, len);
	ring->head = (ring->head + 1U) % BCM6856_OMCI_RING_SIZE;
	ring->count++;
	return 0;
}

static int omci_ring_pop(struct bcm6856_omci_ring *ring,
			 u8 *out, size_t max_len, u16 *len_out)
{
	struct bcm6856_omci_slot *slot;

	if (!ring || !out || !len_out)
		return -EINVAL;
	if (!ring->count)
		return -EAGAIN;

	slot = &ring->slots[ring->tail];
	if (slot->len > max_len)
		return -EMSGSIZE;

	memcpy(out, slot->data, slot->len);
	*len_out = slot->len;
	ring->tail = (ring->tail + 1U) % BCM6856_OMCI_RING_SIZE;
	ring->count--;
	return 0;
}

struct bcm6856_omci_client {
	struct bcm6856_pon_dev *pon;
	bool has_lb;
	u16 lb_len;
	u8 lb_data[BCM6856_OMCI_FRAME_MAX];
};

static int bcm6856_omci_open(struct inode *inode, struct file *file)
{
	struct bcm6856_pon_dev *pon =
		container_of(file->private_data, struct bcm6856_pon_dev, omci_misc);
	struct bcm6856_omci_client *cli;
	unsigned long flags;

	cli = kzalloc(sizeof(*cli), GFP_KERNEL);
	if (!cli)
		return -ENOMEM;

	cli->pon = pon;
	file->private_data = cli;
	spin_lock_irqsave(&pon->omci_lock, flags);
	if (pon->stopping) {
		spin_unlock_irqrestore(&pon->omci_lock, flags);
		kfree(cli);
		return -ENODEV;
	}
	kref_get(&pon->refcount);
	pon->omci_open_count++;
	spin_unlock_irqrestore(&pon->omci_lock, flags);
	return 0;
}

static int bcm6856_omci_release(struct inode *inode, struct file *file)
{
	struct bcm6856_omci_client *cli = file->private_data;
	struct bcm6856_pon_dev *pon = cli ? cli->pon : NULL;
	unsigned long flags;

	if (pon) {
		spin_lock_irqsave(&pon->omci_lock, flags);
		if (pon->omci_open_count)
			pon->omci_open_count--;
		spin_unlock_irqrestore(&pon->omci_lock, flags);
		kref_put(&pon->refcount, bcm6856_pon_dev_release);
	}
	kfree(cli);
	return 0;
}

static ssize_t bcm6856_omci_read(struct file *file, char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct bcm6856_omci_client *cli = file->private_data;
	struct bcm6856_pon_dev *pon = cli ? cli->pon : NULL;
	u8 *kbuf;
	u16 frame_len = 0;
	unsigned long flags;
	int ret;

	if (!pon || !pon->omci_rx)
		return -ENODEV;
	if (count < BCM6856_OMCI_FRAME_MIN)
		return -EINVAL;

	kbuf = kmalloc(min_t(size_t, count, BCM6856_OMCI_FRAME_MAX), GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	for (;;) {
		spin_lock_irqsave(&pon->omci_lock, flags);
		if (pon->stopping) {
			spin_unlock_irqrestore(&pon->omci_lock, flags);
			kfree(kbuf);
			return -ENODEV;
		}
		if (cli->has_lb) {
			if (cli->lb_len > min_t(size_t, count, BCM6856_OMCI_FRAME_MAX)) {
				ret = -EMSGSIZE;
			} else {
				memcpy(kbuf, cli->lb_data, cli->lb_len);
				frame_len = cli->lb_len;
				cli->has_lb = false;
				ret = 0;
			}
		} else {
			ret = omci_ring_pop(pon->omci_rx, kbuf,
					    min_t(size_t, count, BCM6856_OMCI_FRAME_MAX),
					    &frame_len);
		}
		spin_unlock_irqrestore(&pon->omci_lock, flags);

		if (ret != -EAGAIN)
			break;
		if (file->f_flags & O_NONBLOCK) {
			kfree(kbuf);
			return -EAGAIN;
		}
		ret = wait_event_interruptible(pon->omci_rx_wait,
					       READ_ONCE(pon->stopping) ||
					       READ_ONCE(cli->has_lb) ||
					       pon->omci_rx->count > 0);
		if (ret) {
			kfree(kbuf);
			return ret;
		}
	}

	if (ret) {
		kfree(kbuf);
		return ret;
	}

	if (copy_to_user(ubuf, kbuf, frame_len)) {
		kfree(kbuf);
		return -EFAULT;
	}

	kfree(kbuf);
	return frame_len;
}

void bcm6856_pon_push_omci_rx(struct bcm6856_pon_dev *pon,
			      const u8 *data, u32 len, u16 gem_flow)
{
	unsigned long flags;
	bool is_ext;
	int ret;

	if (!pon || !pon->omci_rx || !data ||
	    len < BCM6856_OMCI_FRAME_MIN || len > BCM6856_OMCI_FRAME_MAX)
		return;

	is_ext = (data[3] == BCM6856_OMCI_DEV_EXTENDED);

	spin_lock_irqsave(&pon->omci_lock, flags);
	if (pon->stopping) {
		spin_unlock_irqrestore(&pon->omci_lock, flags);
		return;
	}
	ret = omci_ring_push(pon->omci_rx, data, (u16)len);
	if (!ret) {
		pon->rx_omci++;
		if (is_ext)
			pon->omci_ext_rx++;
	} else {
		pon->omci_rx_drops++;
	}
	spin_unlock_irqrestore(&pon->omci_lock, flags);

	if (!ret)
		wake_up_interruptible(&pon->omci_rx_wait);
}

static ssize_t bcm6856_omci_write(struct file *file, const char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct bcm6856_omci_client *cli = file->private_data;
	struct bcm6856_pon_dev *pon = cli ? cli->pon : NULL;
	u8 *kbuf;
	unsigned long flags;
	bool loopback, is_ext, tx_ok;
	u8 omci_flow, omci_tcont;
	int ret;

	if (!pon || !pon->omci_rx)
		return -ENODEV;
	if (count < BCM6856_OMCI_FRAME_MIN ||
	    count > BCM6856_OMCI_FRAME_MAX)
		return -EINVAL;

	kbuf = kmalloc(count, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	if (copy_from_user(kbuf, ubuf, count)) {
		kfree(kbuf);
		return -EFAULT;
	}

	loopback = READ_ONCE(pon->omci_loopback);
	is_ext = (kbuf[3] == BCM6856_OMCI_DEV_EXTENDED);

	spin_lock_irqsave(&pon->omci_lock, flags);
	if (pon->stopping) {
		spin_unlock_irqrestore(&pon->omci_lock, flags);
		kfree(kbuf);
		return -ENODEV;
	}

	if (loopback) {
		if (cli->has_lb) {
			pon->omci_rx_drops++;
			spin_unlock_irqrestore(&pon->omci_lock, flags);
			kfree(kbuf);
			return -ENOSPC;
		}
		memcpy(cli->lb_data, kbuf, count);
		cli->lb_len = (u16)count;
		cli->has_lb = true;
		pon->tx_omci++;
		pon->rx_omci++;
		if (is_ext) {
			pon->omci_ext_tx++;
			pon->omci_ext_rx++;
		}
		spin_unlock_irqrestore(&pon->omci_lock, flags);
		wake_up_interruptible(&pon->omci_rx_wait);
		kfree(kbuf);
		return count;
	}

	tx_ok = READ_ONCE(pon->link_up) ||
		READ_ONCE(pon->state) == PON_STATE_O5 ||
		(READ_ONCE(pon->mac.hw_active) &&
		 READ_ONCE(pon->mac.loopback_active));
	if (!tx_ok) {
		pon->omci_tx_errors++;
		spin_unlock_irqrestore(&pon->omci_lock, flags);
		kfree(kbuf);
		return -ENETDOWN;
	}
	spin_unlock_irqrestore(&pon->omci_lock, flags);

	omci_flow = READ_ONCE(pon->mac.omci_wan_flow);
	omci_tcont = READ_ONCE(pon->mac.omci_tcont_q);
	ret = bcm6856_xrdp_pon_xmit_raw(kbuf, (u32)count, omci_flow, omci_tcont);

	spin_lock_irqsave(&pon->omci_lock, flags);
	if (ret < 0) {
		pon->omci_tx_errors++;
	} else {
		pon->tx_omci++;
		if (is_ext)
			pon->omci_ext_tx++;
	}
	spin_unlock_irqrestore(&pon->omci_lock, flags);

	kfree(kbuf);
	return ret < 0 ? ret : (ssize_t)count;
}

static __poll_t bcm6856_omci_poll(struct file *file, poll_table *wait)
{
	struct bcm6856_omci_client *cli = file->private_data;
	struct bcm6856_pon_dev *pon = cli ? cli->pon : NULL;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;
	unsigned long flags;

	if (!pon || !pon->omci_rx || READ_ONCE(pon->stopping))
		return EPOLLERR | EPOLLHUP;

	poll_wait(file, &pon->omci_rx_wait, wait);

	spin_lock_irqsave(&pon->omci_lock, flags);
	if (pon->stopping)
		mask = EPOLLERR | EPOLLHUP;
	else if (cli->has_lb || pon->omci_rx->count > 0)
		mask |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&pon->omci_lock, flags);

	return mask;
}

static const struct file_operations bcm6856_omci_fops = {
	.owner		= THIS_MODULE,
	.open		= bcm6856_omci_open,
	.release	= bcm6856_omci_release,
	.read		= bcm6856_omci_read,
	.write		= bcm6856_omci_write,
	.poll		= bcm6856_omci_poll,
};

static bool bcm6856_omci_run_selftest(struct bcm6856_pon_dev *pon)
{
	struct bcm6856_omci_ring *test_ring = NULL;
	u8 tx[BCM6856_OMCI_FRAME_BASELINE];
	u8 rx[BCM6856_OMCI_FRAME_BASELINE];
	u16 rx_len = 0;
	unsigned long flags;
	bool use_live_ring = false;
	bool ok = false;
	int i;

	if (!pon->omci_registered || !pon->omci_rx)
		return false;

	/* Build a valid 48B baseline OMCI test frame (Get ONU-G ME 256) */
	memset(tx, 0, sizeof(tx));
	tx[0] = 0x5a; tx[1] = 0x5a;	/* TCID */
	tx[2] = 0x49;			/* AR=1, MT=GET(9) */
	tx[3] = BCM6856_OMCI_DEV_BASELINE;
	tx[4] = 0x01; tx[5] = 0x00;	/* ME Class 256 (ONU-G) */
	tx[42] = 0x00; tx[43] = 0x28;	/* Baseline SDU trailer 0x0028 */
	for (i = 8; i < 40; i++)
		tx[i] = (u8)(0xa0 + (i & 0x1f));

	spin_lock_irqsave(&pon->omci_lock, flags);
	if (pon->omci_open_count == 0 && pon->omci_rx->count == 0) {
		use_live_ring = true;
		if (!omci_ring_push(pon->omci_rx, tx, sizeof(tx)) &&
		    !omci_ring_pop(pon->omci_rx, rx, sizeof(rx), &rx_len) &&
		    rx_len == sizeof(tx) &&
		    memcmp(tx, rx, sizeof(tx)) == 0)
			ok = true;
	}
	spin_unlock_irqrestore(&pon->omci_lock, flags);

	if (use_live_ring)
		return ok;

	/* Active userspace client open: test identical ring ops on isolated ring */
	test_ring = kvzalloc(sizeof(*test_ring), GFP_KERNEL);
	if (!test_ring)
		return false;

	if (!omci_ring_push(test_ring, tx, sizeof(tx)) &&
	    !omci_ring_pop(test_ring, rx, sizeof(rx), &rx_len) &&
	    rx_len == sizeof(tx) &&
	    memcmp(tx, rx, sizeof(tx)) == 0)
		ok = true;

	kvfree(test_ring);
	return ok;
}

static bool bcm6856_omci_ext_run_selftest(struct bcm6856_pon_dev *pon)
{
	struct bcm6856_omci_ring *test_ring = NULL;
	u8 tx_min[BCM6856_OMCI_FRAME_MIN];
	u8 tx_var[BCM6856_OMCI_FRAME_MIN + 64U];
	u8 rx[BCM6856_OMCI_FRAME_MIN + 64U];
	u16 rx_len1 = 0, rx_len2 = 0;
	unsigned long flags;
	bool use_live_ring = false;
	bool ok = false;
	size_t i;

	if (!pon->omci_registered || !pon->omci_rx)
		return false;

	/* 14B minimum Extended OMCI 0x0B frame (10B header + 0B content + 4B MIC) */
	memset(tx_min, 0, sizeof(tx_min));
	tx_min[0] = 0x12; tx_min[1] = 0x34;
	tx_min[2] = 0x4f;			/* AR=1, MT=MIB_RESET(15) */
	tx_min[3] = BCM6856_OMCI_DEV_EXTENDED;	/* Device ID = 0x0B */
	tx_min[4] = 0x00; tx_min[5] = 0x02;	/* ME Class 2 (ONU Data) */
	tx_min[8] = 0x00; tx_min[9] = 0x00;	/* Content length = 0 */

	/* 78B Extended OMCI 0x0B frame (14B framing + 64B variable payload) */
	memset(tx_var, 0, sizeof(tx_var));
	tx_var[0] = 0xab; tx_var[1] = 0xcd;
	tx_var[2] = 0x49;			/* AR=1, MT=GET(9) */
	tx_var[3] = BCM6856_OMCI_DEV_EXTENDED;	/* Device ID = 0x0B */
	tx_var[4] = 0x01; tx_var[5] = 0x4c;	/* ME Class 332 (Enhanced Sec) */
	tx_var[8] = 0x00; tx_var[9] = 0x40;	/* Content length = 64 */
	for (i = 0; i < 64U; i++)
		tx_var[10U + i] = (u8)(0x30U + (i & 0x3fU));

	spin_lock_irqsave(&pon->omci_lock, flags);
	if (pon->omci_open_count == 0 && pon->omci_rx->count == 0) {
		use_live_ring = true;
		if (omci_ring_push(pon->omci_rx, tx_min,
				   BCM6856_OMCI_FRAME_MIN - 1U) == -EINVAL &&
		    !omci_ring_push(pon->omci_rx, tx_min, sizeof(tx_min)) &&
		    !omci_ring_push(pon->omci_rx, tx_var, sizeof(tx_var)) &&
		    !omci_ring_pop(pon->omci_rx, rx, sizeof(rx), &rx_len1) &&
		    rx_len1 == sizeof(tx_min) &&
		    memcmp(tx_min, rx, sizeof(tx_min)) == 0 &&
		    !omci_ring_pop(pon->omci_rx, rx, sizeof(rx), &rx_len2) &&
		    rx_len2 == sizeof(tx_var) &&
		    memcmp(tx_var, rx, sizeof(tx_var)) == 0)
			ok = true;
	}
	spin_unlock_irqrestore(&pon->omci_lock, flags);

	if (use_live_ring)
		return ok;

	test_ring = kvzalloc(sizeof(*test_ring), GFP_KERNEL);
	if (!test_ring)
		return false;

	if (omci_ring_push(test_ring, tx_min,
			   BCM6856_OMCI_FRAME_MIN - 1U) == -EINVAL &&
	    !omci_ring_push(test_ring, tx_min, sizeof(tx_min)) &&
	    !omci_ring_push(test_ring, tx_var, sizeof(tx_var)) &&
	    !omci_ring_pop(test_ring, rx, sizeof(rx), &rx_len1) &&
	    rx_len1 == sizeof(tx_min) &&
	    memcmp(tx_min, rx, sizeof(tx_min)) == 0 &&
	    !omci_ring_pop(test_ring, rx, sizeof(rx), &rx_len2) &&
	    rx_len2 == sizeof(tx_var) &&
	    memcmp(tx_var, rx, sizeof(tx_var)) == 0)
		ok = true;

	kvfree(test_ring);
	return ok;
}

/* -------------------------------------------------------------------------
 * EPON OAM Ring Buffer & /dev/bcm6856_oam Misc Character Device
 * Supports IEEE 802.3ah / CTC 2.1/3.0 / Huawei OAM frames (14..1518B).
 * ------------------------------------------------------------------------- */

static int oam_ring_push(struct bcm6856_oam_ring *ring,
			 const u8 *data, u16 len, u8 llid_idx)
{
	struct bcm6856_oam_slot *slot;

	if (!ring || !data || len < BCM6856_OAM_FRAME_MIN ||
	    len > BCM6856_OAM_FRAME_MAX)
		return -EINVAL;

	if (ring->count >= BCM6856_OAM_RING_SIZE)
		return -ENOSPC;

	slot = &ring->slots[ring->head];
	slot->len = len;
	memcpy(slot->data, data, len);
	/* Preserve 5-bit LLID index in OAM flags [15:11] (byte 15 bits [7:3]) */
	if (len >= 17U && slot->data[12] == 0x88U &&
	    slot->data[13] == 0x09U && slot->data[14] == 0x03U)
		slot->data[15] = (u8)((slot->data[15] & 0x07U) |
				      ((llid_idx & 0x1fU) << 3));
	ring->head = (ring->head + 1U) % BCM6856_OAM_RING_SIZE;
	ring->count++;
	return 0;
}

static int oam_ring_pop(struct bcm6856_oam_ring *ring,
			u8 *out, size_t max_len, u16 *len_out)
{
	struct bcm6856_oam_slot *slot;

	if (!ring || !out || !len_out)
		return -EINVAL;
	if (!ring->count)
		return -EAGAIN;

	slot = &ring->slots[ring->tail];
	if (slot->len > max_len)
		return -EMSGSIZE;

	memcpy(out, slot->data, slot->len);
	*len_out = slot->len;
	ring->tail = (ring->tail + 1U) % BCM6856_OAM_RING_SIZE;
	ring->count--;
	return 0;
}

struct bcm6856_oam_client {
	struct bcm6856_pon_dev *pon;
	bool has_lb;
	u16 lb_len;
	u8 lb_data[BCM6856_OAM_FRAME_MAX];
};

static int bcm6856_oam_open(struct inode *inode, struct file *file)
{
	struct bcm6856_pon_dev *pon =
		container_of(file->private_data, struct bcm6856_pon_dev, oam_misc);
	struct bcm6856_oam_client *cli;
	unsigned long flags;

	cli = kzalloc(sizeof(*cli), GFP_KERNEL);
	if (!cli)
		return -ENOMEM;

	cli->pon = pon;
	file->private_data = cli;
	spin_lock_irqsave(&pon->oam_lock, flags);
	if (pon->stopping) {
		spin_unlock_irqrestore(&pon->oam_lock, flags);
		kfree(cli);
		return -ENODEV;
	}
	kref_get(&pon->refcount);
	pon->oam_open_count++;
	spin_unlock_irqrestore(&pon->oam_lock, flags);
	return 0;
}

static int bcm6856_oam_release(struct inode *inode, struct file *file)
{
	struct bcm6856_oam_client *cli = file->private_data;
	struct bcm6856_pon_dev *pon = cli ? cli->pon : NULL;
	unsigned long flags;

	if (pon) {
		spin_lock_irqsave(&pon->oam_lock, flags);
		if (pon->oam_open_count)
			pon->oam_open_count--;
		spin_unlock_irqrestore(&pon->oam_lock, flags);
		kref_put(&pon->refcount, bcm6856_pon_dev_release);
	}
	kfree(cli);
	return 0;
}

static ssize_t bcm6856_oam_read(struct file *file, char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct bcm6856_oam_client *cli = file->private_data;
	struct bcm6856_pon_dev *pon = cli ? cli->pon : NULL;
	u8 *kbuf;
	u16 frame_len = 0;
	unsigned long flags;
	int ret;

	if (!pon || !pon->oam_rx_ring)
		return -ENODEV;
	if (count < BCM6856_OAM_FRAME_MIN)
		return -EINVAL;

	kbuf = kmalloc(min_t(size_t, count, BCM6856_OAM_FRAME_MAX), GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	for (;;) {
		spin_lock_irqsave(&pon->oam_lock, flags);
		if (pon->stopping) {
			spin_unlock_irqrestore(&pon->oam_lock, flags);
			kfree(kbuf);
			return -ENODEV;
		}
		if (cli->has_lb) {
			if (cli->lb_len > min_t(size_t, count, BCM6856_OAM_FRAME_MAX)) {
				ret = -EMSGSIZE;
			} else {
				memcpy(kbuf, cli->lb_data, cli->lb_len);
				frame_len = cli->lb_len;
				cli->has_lb = false;
				ret = 0;
			}
		} else {
			ret = oam_ring_pop(pon->oam_rx_ring, kbuf,
					   min_t(size_t, count, BCM6856_OAM_FRAME_MAX),
					   &frame_len);
		}
		spin_unlock_irqrestore(&pon->oam_lock, flags);

		if (ret != -EAGAIN)
			break;
		if (file->f_flags & O_NONBLOCK) {
			kfree(kbuf);
			return -EAGAIN;
		}
		ret = wait_event_interruptible(pon->oam_rx_wait,
					       READ_ONCE(pon->stopping) ||
					       READ_ONCE(cli->has_lb) ||
					       pon->oam_rx_ring->count > 0);
		if (ret) {
			kfree(kbuf);
			return ret;
		}
	}

	if (ret) {
		kfree(kbuf);
		return ret;
	}

	if (copy_to_user(ubuf, kbuf, frame_len)) {
		kfree(kbuf);
		return -EFAULT;
	}

	kfree(kbuf);
	return frame_len;
}

void bcm6856_pon_push_oam_rx(struct bcm6856_pon_dev *pon,
			     const u8 *data, u32 len, u8 llid_idx)
{
	unsigned long flags;
	int ret;

	if (!pon || !pon->oam_rx_ring || !data ||
	    len < BCM6856_OAM_FRAME_MIN || len > BCM6856_OAM_FRAME_MAX)
		return;

	spin_lock_irqsave(&pon->oam_lock, flags);
	if (pon->stopping) {
		spin_unlock_irqrestore(&pon->oam_lock, flags);
		return;
	}
	ret = oam_ring_push(pon->oam_rx_ring, data, (u16)len, llid_idx);
	if (!ret)
		pon->oam_rx++;
	else
		pon->oam_rx_drops++;
	spin_unlock_irqrestore(&pon->oam_lock, flags);

	if (!ret)
		wake_up_interruptible(&pon->oam_rx_wait);
}

static ssize_t bcm6856_oam_write(struct file *file, const char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct bcm6856_oam_client *cli = file->private_data;
	struct bcm6856_pon_dev *pon = cli ? cli->pon : NULL;
	u8 *kbuf;
	size_t txlen;
	unsigned long flags;
	bool loopback, tx_ok;
	u8 llid_idx = 0;
	int ret;

	if (!pon || !pon->oam_rx_ring)
		return -ENODEV;
	if (count < BCM6856_OAM_FRAME_MIN ||
	    count > BCM6856_OAM_FRAME_MAX)
		return -EINVAL;

	txlen = max_t(size_t, count, 60U);
	kbuf = kzalloc(txlen, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	if (copy_from_user(kbuf, ubuf, count)) {
		kfree(kbuf);
		return -EFAULT;
	}

	loopback = READ_ONCE(pon->oam_loopback);

	spin_lock_irqsave(&pon->oam_lock, flags);
	if (pon->stopping) {
		spin_unlock_irqrestore(&pon->oam_lock, flags);
		kfree(kbuf);
		return -ENODEV;
	}

	if (loopback) {
		if (cli->has_lb) {
			pon->oam_rx_drops++;
			spin_unlock_irqrestore(&pon->oam_lock, flags);
			kfree(kbuf);
			return -ENOSPC;
		}
		memcpy(cli->lb_data, kbuf, count);
		cli->lb_len = (u16)count;
		cli->has_lb = true;
		pon->oam_tx++;
		pon->oam_rx++;
		spin_unlock_irqrestore(&pon->oam_lock, flags);
		wake_up_interruptible(&pon->oam_rx_wait);
		kfree(kbuf);
		return count;
	}

	tx_ok = READ_ONCE(pon->link_up) ||
		READ_ONCE(pon->state) == PON_STATE_E3 ||
		(READ_ONCE(pon->mac.hw_active) &&
		 READ_ONCE(pon->mac.loopback_active));
	if (!tx_ok) {
		pon->oam_tx_errors++;
		spin_unlock_irqrestore(&pon->oam_lock, flags);
		kfree(kbuf);
		return -ENETDOWN;
	}
	spin_unlock_irqrestore(&pon->oam_lock, flags);

	/*
	 * Support optional Broadcom-style 5-bit LLID selector in OAM flags [15:11]
	 * (byte 15 bits [7:3]), clearing those bits before wire transmission.
	 */
	if (txlen >= 17U && kbuf[12] == 0x88U && kbuf[13] == 0x09U &&
	    kbuf[14] == 0x03U) {
		llid_idx = (kbuf[15] >> 3) & 0x1fU;
		kbuf[15] &= 0x07U;
	}

	ret = bcm6856_xrdp_pon_xmit_raw(kbuf, (u32)txlen, llid_idx, llid_idx);

	spin_lock_irqsave(&pon->oam_lock, flags);
	if (ret < 0)
		pon->oam_tx_errors++;
	else
		pon->oam_tx++;
	spin_unlock_irqrestore(&pon->oam_lock, flags);

	kfree(kbuf);
	return ret < 0 ? ret : (ssize_t)count;
}

static __poll_t bcm6856_oam_poll(struct file *file, poll_table *wait)
{
	struct bcm6856_oam_client *cli = file->private_data;
	struct bcm6856_pon_dev *pon = cli ? cli->pon : NULL;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;
	unsigned long flags;

	if (!pon || !pon->oam_rx_ring || READ_ONCE(pon->stopping))
		return EPOLLERR | EPOLLHUP;

	poll_wait(file, &pon->oam_rx_wait, wait);

	spin_lock_irqsave(&pon->oam_lock, flags);
	if (pon->stopping)
		mask = EPOLLERR | EPOLLHUP;
	else if (cli->has_lb || pon->oam_rx_ring->count > 0)
		mask |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&pon->oam_lock, flags);

	return mask;
}

static const struct file_operations bcm6856_oam_fops = {
	.owner		= THIS_MODULE,
	.open		= bcm6856_oam_open,
	.release	= bcm6856_oam_release,
	.read		= bcm6856_oam_read,
	.write		= bcm6856_oam_write,
	.poll		= bcm6856_oam_poll,
};

static bool bcm6856_oam_run_selftest(struct bcm6856_pon_dev *pon)
{
	struct bcm6856_oam_ring *test_ring = NULL;
	u8 tx60[60], tx88[88], rx[88];
	u16 rx_len1 = 0, rx_len2 = 0;
	unsigned long flags;
	bool use_live_ring = false;
	bool ok = false;
	size_t i;

	if (!pon->oam_registered || !pon->oam_rx_ring)
		return false;

	/* 60B IEEE 802.3ah / CTC OAM test frame (EtherType 0x8809, subtype 0x03) */
	memset(tx60, 0, sizeof(tx60));
	tx60[0] = 0x01; tx60[1] = 0x80; tx60[2] = 0xc2;
	tx60[3] = 0x00; tx60[4] = 0x00; tx60[5] = 0x02;
	tx60[12] = 0x88; tx60[13] = 0x09;	/* Slow Protocols */
	tx60[14] = 0x03;			/* OAM Subtype */
	tx60[15] = 0x00; tx60[16] = 0x50;	/* Flags: local/remote stable */
	tx60[17] = 0xfe;			/* Org-Specific OAM */
	tx60[18] = 0x11; tx60[19] = 0x11; tx60[20] = 0x11; /* CTC OUI */
	tx60[21] = 0x01;			/* Ext Var Request */
	for (i = 22; i < sizeof(tx60); i++)
		tx60[i] = (u8)(i & 0xffU);

	/* 88B Huawei/CTC padded LOID OAM response test frame */
	memset(tx88, 0, sizeof(tx88));
	memcpy(tx88, tx60, 22);
	tx88[21] = 0x04;			/* CTC Auth */
	for (i = 22; i < sizeof(tx88); i++)
		tx88[i] = (u8)(0x50U + (i & 0x1fU));

	spin_lock_irqsave(&pon->oam_lock, flags);
	if (pon->oam_open_count == 0 && pon->oam_rx_ring->count == 0) {
		use_live_ring = true;
		if (oam_ring_push(pon->oam_rx_ring, tx60,
				  BCM6856_OAM_FRAME_MIN - 1U, 0) == -EINVAL &&
		    !oam_ring_push(pon->oam_rx_ring, tx60, sizeof(tx60), 0) &&
		    !oam_ring_push(pon->oam_rx_ring, tx88, sizeof(tx88), 0) &&
		    !oam_ring_pop(pon->oam_rx_ring, rx, sizeof(rx), &rx_len1) &&
		    rx_len1 == sizeof(tx60) &&
		    memcmp(tx60, rx, sizeof(tx60)) == 0 &&
		    !oam_ring_pop(pon->oam_rx_ring, rx, sizeof(rx), &rx_len2) &&
		    rx_len2 == sizeof(tx88) &&
		    memcmp(tx88, rx, sizeof(tx88)) == 0)
			ok = true;
	}
	spin_unlock_irqrestore(&pon->oam_lock, flags);

	if (use_live_ring)
		return ok;

	test_ring = kvzalloc(sizeof(*test_ring), GFP_KERNEL);
	if (!test_ring)
		return false;

	if (oam_ring_push(test_ring, tx60,
			  BCM6856_OAM_FRAME_MIN - 1U, 0) == -EINVAL &&
	    !oam_ring_push(test_ring, tx60, sizeof(tx60), 0) &&
	    !oam_ring_push(test_ring, tx88, sizeof(tx88), 0) &&
	    !oam_ring_pop(test_ring, rx, sizeof(rx), &rx_len1) &&
	    rx_len1 == sizeof(tx60) &&
	    memcmp(tx60, rx, sizeof(tx60)) == 0 &&
	    !oam_ring_pop(test_ring, rx, sizeof(rx), &rx_len2) &&
	    rx_len2 == sizeof(tx88) &&
	    memcmp(tx88, rx, sizeof(tx88)) == 0)
		ok = true;

	kvfree(test_ring);
	return ok;
}

static bool bcm6856_ploam_o7_and_cal_selftest(void)
{
	struct bcm6856_pon_dev *scratch;
	u8 *synth_blob = NULL;
	u8 erased_blob[64];
	u8 sn_8b[8];
	const char *reason = NULL;
	size_t pos = GN28L97B_CAL_HDR_LEN;
	u32 p, r, crc;
	bool ok = false;

	scratch = kvzalloc(sizeof(*scratch), GFP_KERNEL);
	if (!scratch)
		return false;

	/* Isolated scratch state with NULL HW pointers — NEVER touches laser! */
	scratch->enabled = true;
	scratch->state = PON_STATE_O5;
	scratch->bob.calibrated = true;
	scratch->bob.cal.valid = true;
	scratch->bob.present = true;
	scratch->bob.rx_power_0p1uw = 1000;
	scratch->tdma_ready = true;
	strscpy(scratch->serial_number, "TYGC11223344",
		sizeof(scratch->serial_number));

	if (bcm6856_pon_serial_to_8b(scratch->serial_number, sn_8b))
		goto out;

	/* 1. Disable_SN (0xFF) latches O7 and blocks interlocks with o7_emergency_stop */
	if (bcm6856_pon_handle_disable_sn(scratch, BCM6856_PLOAM_DIS_SN_DENY_MATCH,
					  sn_8b) != 0)
		goto out;
	if (!scratch->o7_emergency_stop || scratch->state != PON_STATE_O7)
		goto out;
	if (bcm6856_pon_bob_check_interlocks(scratch, &reason) != -EPERM ||
	    !reason || strcmp(reason, "o7_emergency_stop") != 0)
		goto out;

	/* 2. Disable_SN (0x00) releases O7 back to O1/O2 (tdma_ready remains false until ranged) */
	if (bcm6856_pon_handle_disable_sn(scratch, BCM6856_PLOAM_DIS_SN_ALLOW_MATCH,
					  sn_8b) != 0)
		goto out;
	if (scratch->o7_emergency_stop ||
	    (scratch->state != PON_STATE_O1 && scratch->state != PON_STATE_O2))
		goto out;
	scratch->tdma_ready = true;
	reason = NULL;
	if (bcm6856_pon_bob_check_interlocks(scratch, &reason) != 0)
		goto out;

	/* 3. Disable_SN (0x3F) discovery quiet must NOT latch O7 */
	scratch->state = PON_STATE_O3;
	if (bcm6856_pon_handle_disable_sn(scratch, BCM6856_PLOAM_DIS_SN_QUIET_O23,
					  sn_8b) != 0)
		goto out;
	if (scratch->o7_emergency_stop || scratch->state != PON_STATE_O2)
		goto out;

	/* 4. Erased 0xFF raw flash blob must be rejected */
	memset(erased_blob, 0xff, sizeof(erased_blob));
	if (bcm6856_pon_bob_validate_cal_blob(erased_blob, sizeof(erased_blob)) >= 0)
		goto out;

	/* 5. Valid-CRC blob with all-0xFF DAC pages 0x80..0x83 must be rejected */
	synth_blob = kvzalloc(GN28L97B_CAL_MAX_RAW, GFP_KERNEL);
	if (!synth_blob)
		goto out;

	for (r = 0; r < GN28L97B_PAGE_SIZE; r++)
		pos += scnprintf((char *)synth_blob + pos,
				 GN28L97B_CAL_MAX_RAW - pos,
				 "A2,00,%02X,%02X\n", r, (u8)(0x10U + (r & 0x0fU)));
	for (p = 0x80; p <= 0x83; p++) {
		for (r = 0x80; r <= 0xff; r++)
			pos += scnprintf((char *)synth_blob + pos,
					 GN28L97B_CAL_MAX_RAW - pos,
					 "A2,%02X,%02X,FF\n", p, r);
	}
	crc = crc32_le(~0U, synth_blob + GN28L97B_CAL_HDR_LEN,
		       pos - GN28L97B_CAL_HDR_LEN);
	scnprintf((char *)synth_blob, GN28L97B_CAL_HDR_LEN, "<crc=0x%08X>", crc);

	if (bcm6856_pon_bob_validate_cal_blob(synth_blob, pos) >= 0)
		goto out;

	ok = true;

out:
	kvfree(synth_blob);
	kvfree(scratch);
	return ok;
}

/* -------------------------------------------------------------------------
 * XRDP NAPI Callbacks, Hardware MAC Lifecycle & Workqueues
 * ------------------------------------------------------------------------- */

static void pon_xrdp_rx_omci(const u8 *data, u32 len, u16 gem_flow, void *ctx)
{
	struct bcm6856_pon_dev *pon = ctx;

	bcm6856_pon_push_omci_rx(pon, data, len, gem_flow);
}

static void pon_xrdp_rx_ploam(const u8 *data, u32 len, void *ctx)
{
	struct bcm6856_pon_dev *pon = ctx;
	unsigned long flags;
	u16 copy_len;

	if (!pon || !data || !len || READ_ONCE(pon->stopping))
		return;

	copy_len = min_t(u32, len, sizeof(pon->ploam_rx_fifo[0]));

	spin_lock_irqsave(&pon->ploam_rx_lock, flags);
	if (!pon->stopping && pon->ploam_rx_count < ARRAY_SIZE(pon->ploam_rx_fifo)) {
		memcpy(pon->ploam_rx_fifo[pon->ploam_rx_head], data, copy_len);
		pon->ploam_rx_lens[pon->ploam_rx_head] = copy_len;
		pon->ploam_rx_head =
			(u8)((pon->ploam_rx_head + 1U) % ARRAY_SIZE(pon->ploam_rx_fifo));
		pon->ploam_rx_count++;
	}
	spin_unlock_irqrestore(&pon->ploam_rx_lock, flags);

	if (!READ_ONCE(pon->stopping))
		schedule_work(&pon->mac_irq_work);
}

static void pon_xrdp_rx_oam(const u8 *data, u32 len, u8 llid_idx,
			    u16 ethertype, void *ctx)
{
	struct bcm6856_pon_dev *pon = ctx;
	unsigned long flags;

	if (!pon || !data || len < BCM6856_OAM_FRAME_MIN ||
	    READ_ONCE(pon->stopping))
		return;

	/*
	 * IEEE 802.3ah / CTC OAM (0x8809): fast-path to OAM chardev ring ONLY
	 * when LLID is already registered. Otherwise dispatch via mac_irq_work
	 * so bcm6856_pon_epon_rx_frame() can run the R-OAM-01 first-frame sync!
	 */
	if (ethertype == 0x8809U && llid_idx < BCM6856_MAX_LLIDS &&
	    READ_ONCE(pon->mac.llid_registered[llid_idx])) {
		bcm6856_pon_push_oam_rx(pon, data, len, llid_idx);
		return;
	}

	/*
	 * EPON MPCP (0x8808) and control frames: NEVER sleep in XRDP NAPI softirq.
	 * Queue into spinlock-protected MPCP ring and process in mac_irq_work
	 * under pon->lock!
	 */
	spin_lock_irqsave(&pon->oam_lock, flags);
	if (!pon->stopping && g_mpcp_rx_count < BCM6856_MPCP_RX_RING_SIZE) {
		struct bcm6856_mpcp_rx_slot *slot = &g_mpcp_rx_fifo[g_mpcp_rx_head];
		u16 copy_len = min_t(u32, len, BCM6856_MPCP_RX_FRAME_MAX);

		slot->len = copy_len;
		slot->ethertype = ethertype;
		slot->llid_idx = llid_idx;
		memcpy(slot->data, data, copy_len);
		g_mpcp_rx_head = (u8)((g_mpcp_rx_head + 1U) % BCM6856_MPCP_RX_RING_SIZE);
		g_mpcp_rx_count++;
	}
	spin_unlock_irqrestore(&pon->oam_lock, flags);

	if (!READ_ONCE(pon->stopping))
		schedule_work(&pon->mac_irq_work);
}

static void bcm6856_pon_mac_irq_work_fn(struct work_struct *work)
{
	struct bcm6856_pon_dev *pon =
		container_of(work, struct bcm6856_pon_dev, mac_irq_work);
	u8 ploam_buf[48];
	u16 ploam_len;
	struct bcm6856_mpcp_rx_slot mpcp_slot;
	unsigned long flags;
	bool got;

	mutex_lock(&pon->lock);
	if (pon->stopping) {
		mutex_unlock(&pon->lock);
		return;
	}

	/* 1. Drain downstream PLOAM frames from XRDP NAPI softirq FIFO */
	for (;;) {
		got = false;
		ploam_len = 0;
		spin_lock_irqsave(&pon->ploam_rx_lock, flags);
		if (pon->ploam_rx_count > 0) {
			ploam_len = pon->ploam_rx_lens[pon->ploam_rx_tail];
			memcpy(ploam_buf, pon->ploam_rx_fifo[pon->ploam_rx_tail],
			       ploam_len);
			pon->ploam_rx_tail =
				(u8)((pon->ploam_rx_tail + 1U) %
				     ARRAY_SIZE(pon->ploam_rx_fifo));
			pon->ploam_rx_count--;
			got = true;
		}
		spin_unlock_irqrestore(&pon->ploam_rx_lock, flags);

		if (!got)
			break;
		if (pon->mac.hw_active && !pon_mode_is_epon(pon->mac.hw_mode) &&
		    pon->mac.mac_regs_safe)
			bcm6856_pon_ngpon_rx_ploam(pon, ploam_buf, ploam_len);
	}

	/* 2. Drain EPON MPCP (0x8808) control frames under pon->lock */
	for (;;) {
		got = false;
		spin_lock_irqsave(&pon->oam_lock, flags);
		if (g_mpcp_rx_count > 0) {
			mpcp_slot = g_mpcp_rx_fifo[g_mpcp_rx_tail];
			g_mpcp_rx_tail =
				(u8)((g_mpcp_rx_tail + 1U) % BCM6856_MPCP_RX_RING_SIZE);
			g_mpcp_rx_count--;
			got = true;
		}
		spin_unlock_irqrestore(&pon->oam_lock, flags);

		if (!got)
			break;
		if (pon->mac.hw_active && pon_mode_is_epon(pon->mac.hw_mode) &&
		    pon->mac.mac_regs_safe)
			bcm6856_pon_epon_rx_frame(pon, mpcp_slot.data,
						  mpcp_slot.len,
						  mpcp_slot.llid_idx,
						  mpcp_slot.ethertype);
	}

	/* 3. Process deferred GPON/NGPON hardware IRQ work */
	if (pon->mac.hw_active && !pon_mode_is_epon(pon->mac.hw_mode) &&
	    pon->mac.mac_regs_safe)
		bcm6856_pon_ngpon_irq_work(pon);

	mutex_unlock(&pon->lock);
}

static void bcm6856_pon_epon_poll_work_fn(struct work_struct *work)
{
	struct bcm6856_pon_dev *pon =
		container_of(work, struct bcm6856_pon_dev, epon_poll_work.work);
	bool reschedule = false;

	mutex_lock(&pon->lock);
	if (!pon->stopping && pon->mac.hw_active &&
	    pon_mode_is_epon(pon->mac.hw_mode) && pon->mac.mac_regs_safe) {
		bcm6856_pon_epon_poll(pon);
		reschedule = true;
	}
	mutex_unlock(&pon->lock);

	if (reschedule && !READ_ONCE(pon->stopping))
		schedule_delayed_work(&pon->epon_poll_work, msecs_to_jiffies(20));
}

static void pon_stop_hw_mac_locked(struct bcm6856_pon_dev *pon)
{
	if (!pon)
		return;

	cancel_delayed_work(&pon->epon_poll_work);

	if (pon->mac.hw_active) {
		if (pon_mode_is_epon(pon->mac.hw_mode))
			bcm6856_pon_epon_stop(pon);
		else
			bcm6856_pon_ngpon_stop(pon);
	}

	pon->mac.hw_active = false;
	WRITE_ONCE(pon->mac.hw_mode, BCM6856_PON_MODE_OFF);
	pon->mac.rx_frame_sync = false;
	WRITE_ONCE(pon->mac.mac_regs_safe, false);
	pon->mac.loopback_active = false;
	pon->mac.def_wan_flow = 0;
	pon->mac.def_tcont_q = 0;

	(void)bcm6856_xrdp_pon_configure(BCM6856_XRDP_PON_NONE, false);
	bcm6856_pon_apply_carrier_locked(pon, false, 0);
}

static int pon_activate_hw_mac_locked(struct bcm6856_pon_dev *pon,
				      enum bcm6856_pon_mode target_mode)
{
	int ret;

	if (!pon)
		return -ENODEV;
	if (target_mode == BCM6856_PON_MODE_XGSPON)
		return -EOPNOTSUPP;

	pon_stop_hw_mac_locked(pon);

	if (target_mode == BCM6856_PON_MODE_OFF) {
		(void)bcm6856_pon_serdes_configure_mode(pon, BCM6856_PON_MODE_OFF);
		bcm6856_pon_sync_laser_gate_locked(pon);
		return 0;
	}

	ret = bcm6856_pon_serdes_configure_mode(pon, target_mode);
	if (ret)
		return ret;

	/* AUTO stays in passive RX sensing until downstream framing/PLL locks */
	if (target_mode == BCM6856_PON_MODE_AUTO) {
		bcm6856_pon_sync_laser_gate_locked(pon);
		return 0;
	}

	bcm6856_pon_serdes_refresh(pon);
	if (!pon->serdes.mac_clocked || !pon->serdes.serdes_pll_lock) {
		bcm6856_pon_sync_laser_gate_locked(pon);
		return -EAGAIN;
	}

	if (pon_mode_is_epon(target_mode)) {
		ret = bcm6856_pon_epon_init(pon, target_mode);
		if (!ret) {
			pon->mac.hw_active = true;
			pon->mac.hw_mode = target_mode;
			pon->mac.mac_regs_safe = true;
			if (!READ_ONCE(pon->stopping))
				schedule_delayed_work(&pon->epon_poll_work,
						      msecs_to_jiffies(20));
		}
	} else {
		ret = bcm6856_pon_ngpon_init(pon, target_mode);
		if (!ret) {
			pon->mac.hw_active = true;
			pon->mac.hw_mode = target_mode;
			pon->mac.mac_regs_safe = true;
		}
	}

	bcm6856_pon_sync_laser_gate_locked(pon);
	return ret;
}

/* -------------------------------------------------------------------------
 * 1-Second Eye-Safety Watchdog & O1-O7 / E1-E3 State Machine
 * ------------------------------------------------------------------------- */

static void bcm6856_pon_update_state_locked(struct bcm6856_pon_dev *pon)
{
	bool epon = pon_mode_is_epon(pon->active_mode != BCM6856_PON_MODE_OFF ?
				     pon->active_mode : pon->mode);
	enum bcm6856_pon_state init_st = epon ? PON_STATE_E1 : PON_STATE_O1;
	const char *reason = NULL;

	/* Refresh WAN_TOP SerDes status, GN28L97B optical DDM + GPIOs & BBH stats */
	bcm6856_pon_serdes_refresh(pon);
	(void)bcm6856_pon_bob_poll_ddm(pon);
	(void)bcm6856_xrdp_pon_get_stats(&pon->mac.bbh_rx_in,
					 &pon->mac.bbh_rx_err,
					 &pon->mac.bbh_tx_pkt,
					 &pon->mac.bbh_tx_drop);

	/*
	 * Watchdog eye-safety enforcement:
	 * If laser is armed OR any hardware TX enable bit is unexpectedly HIGH,
	 * verify ALL interlocks; on ANY fault, immediately cut TX!
	 */
	if (pon->laser_tx_allow || pon->bob.laser_tx_enabled ||
	    pon->bob.tx_power_gpio_val || pon->bob.laser_oe ||
	    !pon->bob.soft_tx_disable) {
		int chk = bcm6856_pon_bob_check_interlocks(pon, &reason);

		if (!pon->laser_tx_allow || chk) {
			enum bcm6856_pon_state cutoff_st =
				pon->o7_emergency_stop ? PON_STATE_O7 : init_st;

			if (!pon->laser_tx_allow)
				reason = "unarmed_hw_tx_detected";
			bcm6856_pon_bob_force_laser_off(pon);
			pon->safety_trips++;
			strscpy(pon->laser_interlock_reason, reason,
				sizeof(pon->laser_interlock_reason));
			dev_err(pon->dev,
				"SAFETY WATCHDOG TRIP #%llu: forced laser OFF (reason=%s)\n",
				pon->safety_trips, reason);
			bcm6856_pon_log_event(pon, "watchdog",
					      pon->state, cutoff_st,
					      "safety cutoff: %s", reason);
			bcm6856_pon_set_state_locked(pon, cutoff_st, reason);
		}
	} else {
		/* Keep live block reason up to date for telemetry */
		if (bcm6856_pon_bob_check_interlocks(pon, &reason))
			strscpy(pon->laser_interlock_reason, reason,
				sizeof(pon->laser_interlock_reason));
		else
			strscpy(pon->laser_interlock_reason, "user_disabled",
				sizeof(pon->laser_interlock_reason));
	}

	bcm6856_pon_sync_laser_gate_locked(pon);

	/*
	 * O7 Emergency Stop persists strictly until explicit Disable_SN Allow.
	 * Keep passive RX + broadcast PLOAM RX active so Disable_SN(0x00/0xF0)
	 * can still be received while TX, Alloc-IDs, GEMs, and laser stay OFF!
	 */
	if (pon->o7_emergency_stop) {
		bcm6856_pon_bob_force_laser_off(pon);
		if (pon->mac.hw_active && !pon_mode_is_epon(pon->mac.hw_mode) &&
		    pon->mac.mac_regs_safe)
			bcm6856_pon_ngpon_enter_o7_locked(pon);
		else if (pon->mac.hw_active && pon_mode_is_epon(pon->mac.hw_mode))
			pon_stop_hw_mac_locked(pon);
		bcm6856_pon_apply_carrier_locked(pon, false, 0);
		pon->tdma_ready = false;
		pon->service_ready = false;
		pon->omcc_encrypted = false;
		pon->onu_id = 0xffffU;
		pon->o6_popup_deadline = 0;
		bcm6856_pon_sync_laser_gate_locked(pon);
		bcm6856_pon_set_state_locked(pon, PON_STATE_O7, "o7_emergency_stop");
		return;
	}

	/* State machine progression */
	if (!pon->enabled || pon->mode == BCM6856_PON_MODE_OFF) {
		pon_stop_hw_mac_locked(pon);
		pon->lof = true;
		pon->tdma_ready = false;
		pon->service_ready = false;
		pon->omcc_encrypted = false;
		pon->onu_id = 0xffffU;
		pon->o6_popup_deadline = 0;
		bcm6856_pon_set_state_locked(pon, init_st, "disabled");
		return;
	}

	if (pon->bob.los || pon->bob.tx_fault || pon->bob.rogue_onu ||
	    pon->bob.rogue_latched || pon->bob.critical_alarm) {
		bool hard_fault = pon->bob.tx_fault || pon->bob.rogue_onu ||
				  pon->bob.rogue_latched || pon->bob.critical_alarm;

		/* Always force laser OFF immediately on LOS or optical fault */
		if (pon->laser_tx_allow || pon->bob.laser_tx_enabled ||
		    pon->bob.tx_power_gpio_val || pon->bob.laser_oe ||
		    !pon->bob.soft_tx_disable)
			bcm6856_pon_bob_force_laser_off(pon);

		bcm6856_pon_apply_carrier_locked(pon, false, 0);
		pon->lof = true;
		pon->tdma_ready = false;
		pon->service_ready = false;
		pon->mac.sync_retries = 0;

		/*
		 * G.987.3 / G.984.3 O6 POPUP transition:
		 * On optical LOS from O4/O5 (without hard TX/rogue fault),
		 * hold O6 POPUP for 100 ms TO2 deadline before dropping to O1.
		 */
		if (!epon && !hard_fault &&
		    (pon->state == PON_STATE_O4 || pon->state == PON_STATE_O5)) {
			pon->o6_popup_deadline =
				jiffies + msecs_to_jiffies(BCM6856_O6_POPUP_TO2_MS);
			bcm6856_pon_set_state_locked(pon, PON_STATE_O6, "los_o6_popup_to2");
			return;
		}
		if (!epon && pon->state == PON_STATE_O6) {
			if (!hard_fault &&
			    pon->o6_popup_deadline &&
			    time_before(jiffies, pon->o6_popup_deadline))
				return;
			pon_stop_hw_mac_locked(pon);
			pon->onu_id = 0xffffU;
			pon->o6_popup_deadline = 0;
			pon->omcc_encrypted = false;
			if (pon->mode == BCM6856_PON_MODE_AUTO)
				pon->active_mode = BCM6856_PON_MODE_OFF;
			bcm6856_pon_set_state_locked(pon, PON_STATE_O1,
						     hard_fault ? "o6_optical_fault" :
								  "o6_to2_expired");
			return;
		}

		if (epon && (pon->state == PON_STATE_E2 || pon->state == PON_STATE_E3)) {
			pon->mpcp_dereg_cnt++;
			pon->mpcp_timeout_streak++;
		}

		/*
		 * Keep passive RX hardware MAC armed on plain optical LOS for
		 * fixed PON modes so the MAC captures the first downstream OLT
		 * frame immediately on fiber plug-in (laser stays 4-way OFF and
		 * pon0 carrier stays DOWN). Hard faults or AUTO reset stop MAC.
		 */
		if (hard_fault || pon->mode == BCM6856_PON_MODE_AUTO ||
		    pon->mode == BCM6856_PON_MODE_OFF) {
			pon_stop_hw_mac_locked(pon);
		} else if (!pon->mac.hw_active || pon->mac.hw_mode != pon->mode) {
			(void)pon_activate_hw_mac_locked(pon, pon->mode);
		} else if (pon->mac.mac_regs_safe) {
			if (pon_mode_is_epon(pon->mac.hw_mode))
				bcm6856_pon_epon_read_counters(pon);
			else
				bcm6856_pon_ngpon_read_counters(pon);
		}
		pon->onu_id = 0xffffU;
		pon->o6_popup_deadline = 0;
		pon->omcc_encrypted = false;
		if (pon->mode == BCM6856_PON_MODE_AUTO) {
			pon->active_mode = BCM6856_PON_MODE_OFF;
			pon->serdes.auto_probe_next_jiffies = 0;
		}
		bcm6856_pon_set_state_locked(pon, init_st,
					     pon->bob.los ? "optical_los" : "optical_fault");
		return;
	}

	/*
	 * Optical carrier present: run passive wantypedet whenever AUTO mode
	 * has not yet detected a live PON standard, regardless of PLL lock!
	 */
	if (pon->mode == BCM6856_PON_MODE_AUTO &&
	    pon->active_mode == BCM6856_PON_MODE_OFF) {
		bcm6856_pon_serdes_auto_probe_step(pon);
		if (pon->active_mode == BCM6856_PON_MODE_OFF)
			return;
		epon = pon_mode_is_epon(pon->active_mode);
		init_st = epon ? PON_STATE_E1 : PON_STATE_O1;
	}

	/* Handle O6 POPUP recovery or TO2 expiry once carrier returns */
	if (!epon && pon->state == PON_STATE_O6) {
		if (!pon->o6_popup_deadline ||
		    time_after_eq(jiffies, pon->o6_popup_deadline)) {
			pon_stop_hw_mac_locked(pon);
			pon->onu_id = 0xffffU;
			pon->o6_popup_deadline = 0;
			pon->omcc_encrypted = false;
			bcm6856_pon_set_state_locked(pon, PON_STATE_O1, "o6_to2_expired");
		} else if (pon->serdes.serdes_pll_lock) {
			pon->lof = false;
			pon->o6_popup_deadline = 0;
			bcm6856_pon_set_state_locked(pon, PON_STATE_O4,
						     "o6_carrier_recovered");
		}
		return;
	}

	/* Optical carrier detected and SerDes PLL locked! */
	if (pon->serdes.serdes_pll_lock) {
		if (epon)
			pon->mpcp_timeout_streak = 0;

		/* Bring up real hardware PON MAC once Eagle SerDes clocks are valid */
		if (pon->serdes.mac_clocked &&
		    pon->active_mode != BCM6856_PON_MODE_OFF &&
		    (!pon->mac.hw_active || pon->mac.hw_mode != pon->active_mode))
			(void)pon_activate_hw_mac_locked(pon, pon->active_mode);
	}

	/* Poll active hardware PON MAC state & PM counters (drives O1->O2 / E1->E2) */
	if (pon->mac.hw_active && pon->mac.mac_regs_safe) {
		if (pon_mode_is_epon(pon->mac.hw_mode))
			bcm6856_pon_epon_read_counters(pon);
		else
			bcm6856_pon_ngpon_poll(pon);
	}
}

static void bcm6856_pon_watchdog_work(struct work_struct *work)
{
	struct bcm6856_pon_dev *pon =
		container_of(work, struct bcm6856_pon_dev, watchdog_work.work);

	mutex_lock(&pon->lock);
	if (!pon->stopping) {
		pon->watchdog_ticks++;
		bcm6856_pon_update_state_locked(pon);
	}
	mutex_unlock(&pon->lock);

	if (!READ_ONCE(pon->stopping))
		schedule_delayed_work(&pon->watchdog_work, HZ);
}

static int bcm6856_pon_reboot_cb(struct notifier_block *nb,
				 unsigned long action, void *data)
{
	struct bcm6856_pon_dev *pon =
		container_of(nb, struct bcm6856_pon_dev, reboot_nb);

	WRITE_ONCE(pon->stopping, true);
	smp_wmb();
	wake_up_all(&pon->omci_rx_wait);
	wake_up_all(&pon->oam_rx_wait);
	if (pon->xrdp_registered) {
		bcm6856_xrdp_unregister_pon_ops();
		pon->xrdp_registered = false;
	}
	cancel_delayed_work_sync(&pon->watchdog_work);
	cancel_delayed_work_sync(&pon->epon_poll_work);
	pon_sync_all_irqs(pon);
	cancel_work_sync(&pon->mac_irq_work);
	mutex_lock(&pon->lock);
	if (pon->mac.hw_active && pon_mode_is_epon(pon->mac.hw_mode) &&
	    pon->mac.mac_regs_safe)
		(void)bcm6856_pon_epon_deregister(pon, 0, 0, false);
	pon_stop_hw_mac_locked(pon);
	pon->mac.laser_inhibit_mask |= PON_LASER_INH_SHUTDOWN;
	bcm6856_pon_bob_force_laser_off(pon);
	mutex_unlock(&pon->lock);
	dev_info(pon->dev, "reboot notifier (%lu): MAC stopped & laser forced OFF\n", action);
	return NOTIFY_DONE;
}

/* -------------------------------------------------------------------------
 * Factory Identity NVMEM Loader (100% Runtime from UBI `factory` Volume)
 * ------------------------------------------------------------------------- */

static int read_nvmem_string(struct device *dev, const char *name,
			     char *dst, size_t dst_sz)
{
	struct nvmem_cell *cell;
	u8 *buf;
	size_t len = 0, i, out = 0;

	dst[0] = '\0';
	cell = nvmem_cell_get(dev, name);
	if (IS_ERR(cell))
		return PTR_ERR(cell);

	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	for (i = 0; i < len && out + 1 < dst_sz; i++) {
		if (buf[i] == 0x00 || buf[i] == 0xff)
			break;
		if (isprint(buf[i]))
			dst[out++] = (char)buf[i];
	}
	dst[out] = '\0';
	{
		char *trimmed = strim(dst);

		if (trimmed != dst)
			memmove(dst, trimmed, strlen(trimmed) + 1);
	}
	kfree(buf);
	return 0;
}

static int bcm6856_pon_load_factory_nvmem(struct bcm6856_pon_dev *pon)
{
	struct nvmem_cell *cell;
	u8 *mac_buf;
	size_t mac_len = 0;
	int ret;

	/* Check & read epon_mac first (defers cleanly if ubi_factory not ready) */
	cell = nvmem_cell_get(pon->dev, "epon_mac");
	if (IS_ERR(cell)) {
		ret = PTR_ERR(cell);
		if (ret == -EPROBE_DEFER)
			return dev_err_probe(pon->dev, ret,
					     "waiting for ubi_factory nvmem\n");
	} else {
		mac_buf = nvmem_cell_read(cell, &mac_len);
		nvmem_cell_put(cell);
		if (IS_ERR(mac_buf)) {
			ret = PTR_ERR(mac_buf);
			if (ret == -EPROBE_DEFER)
				return ret;
		} else {
			if (mac_len >= ETH_ALEN && is_valid_ether_addr(mac_buf)) {
				memcpy(pon->factory.epon_mac, mac_buf, ETH_ALEN);
				pon->factory.has_epon_mac = true;
			}
			kfree(mac_buf);
		}
	}

	ret = read_nvmem_string(pon->dev, "gpon_sn",
				pon->factory.gpon_sn,
				sizeof(pon->factory.gpon_sn));
	if (ret == -EPROBE_DEFER)
		return ret;

	ret = read_nvmem_string(pon->dev, "device_sn",
				pon->factory.device_sn,
				sizeof(pon->factory.device_sn));
	if (ret == -EPROBE_DEFER)
		return ret;

	ret = read_nvmem_string(pon->dev, "board_id",
				pon->factory.board_id,
				sizeof(pon->factory.board_id));
	if (ret == -EPROBE_DEFER)
		return ret;

	ret = read_nvmem_string(pon->dev, "bob_chiptype",
				pon->factory.bob_chiptype,
				sizeof(pon->factory.bob_chiptype));
	if (ret == -EPROBE_DEFER)
		return ret;

	ret = read_nvmem_string(pon->dev, "bob_fcsn",
				pon->factory.bob_fcsn,
				sizeof(pon->factory.bob_fcsn));
	if (ret == -EPROBE_DEFER)
		return ret;

	pon->factory.nvmem_ready = pon->factory.has_epon_mac &&
				   pon->factory.gpon_sn[0] != '\0' &&
				   pon->factory.board_id[0] != '\0';

	/* Initialize active identity from factory NVMEM */
	if (pon->factory.gpon_sn[0]) {
		strscpy(pon->serial_number, pon->factory.gpon_sn,
			sizeof(pon->serial_number));
		if (strlen(pon->factory.gpon_sn) >= 4 &&
		    isprint(pon->factory.gpon_sn[0]) && !isspace(pon->factory.gpon_sn[0]) &&
		    isprint(pon->factory.gpon_sn[1]) && !isspace(pon->factory.gpon_sn[1]) &&
		    isprint(pon->factory.gpon_sn[2]) && !isspace(pon->factory.gpon_sn[2]) &&
		    isprint(pon->factory.gpon_sn[3]) && !isspace(pon->factory.gpon_sn[3])) {
			memcpy(pon->vendor_id, pon->factory.gpon_sn, 4);
			pon->vendor_id[4] = '\0';
		}
	}
	if (pon->factory.board_id[0])
		strscpy(pon->equipment_id, pon->factory.board_id,
			sizeof(pon->equipment_id));
	if (pon->factory.has_epon_mac)
		memcpy(pon->epon_mac, pon->factory.epon_mac, ETH_ALEN);

	return 0;
}

/* -------------------------------------------------------------------------
 * Sysfs Interface: /sys/kernel/bcm6856_pon/
 * ------------------------------------------------------------------------- */

static ssize_t enabled_show(struct kobject *kobj,
			    struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%u\n", pon->enabled ? 1U : 0U);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t enabled_store(struct kobject *kobj, struct kobj_attribute *attr,
			     const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	bool en;
	int ret;

	if (!pon)
		return -ENODEV;
	ret = kstrtobool(buf, &en);
	if (ret)
		return ret;

	mutex_lock(&pon->lock);
	pon->enabled = en;
	if (!en) {
		/* Disabling PON immediately stops MAC & cuts laser TX */
		bcm6856_pon_bob_force_laser_off(pon);
		pon_stop_hw_mac_locked(pon);
		pon->tdma_ready = false;
		pon->service_ready = false;
		pon->omcc_encrypted = false;
		pon->o6_popup_deadline = 0;
		pon->onu_id = 0xffffU;
		strscpy(pon->laser_interlock_reason, "pon_disabled",
			sizeof(pon->laser_interlock_reason));
	}
	bcm6856_pon_update_state_locked(pon);
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_enabled = __ATTR_RW(enabled);

static ssize_t mode_show(struct kobject *kobj,
			 struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%s\n", bcm6856_pon_mode_str(pon->mode));
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t mode_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[32];
	enum bcm6856_pon_mode new_mode;
	int ret;

	if (!pon)
		return -ENODEV;
	if (!count || count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	ret = bcm6856_pon_parse_mode(strim(tmp), &new_mode);
	if (ret)
		return ret;

	if (new_mode == BCM6856_PON_MODE_XGSPON) {
		dev_warn(pon->dev,
			 "mode 'xgspon' rejected (-EOPNOTSUPP): optical TX burst driver is physically limited to 2.5G upstream\n");
		return -EOPNOTSUPP;
	}

	mutex_lock(&pon->lock);
	if (!bcm6856_pon_mode_supported_by_bob(pon, new_mode)) {
		dev_warn(pon->dev,
			 "mode '%s' rejected (-EOPNOTSUPP): optical transceiver '%s' (%s) supports only [%s]\n",
			 bcm6856_pon_mode_str(new_mode),
			 pon->factory.bob_chiptype[0] ? pon->factory.bob_chiptype : "unknown",
			 bcm6856_pon_bob_wavelength_str(pon),
			 bcm6856_pon_bob_supported_modes_str(pon));
		mutex_unlock(&pon->lock);
		return -EOPNOTSUPP;
	}
	/* Mode change ALWAYS disarms laser TX first for eye safety */
	bcm6856_pon_bob_force_laser_off(pon);
	pon_stop_hw_mac_locked(pon);
	pon->tdma_ready = false;
	pon->service_ready = false;
	pon->omcc_encrypted = false;
	pon->o6_popup_deadline = 0;
	pon->onu_id = 0xffffU;
	pon->mode = new_mode;
	if (new_mode == BCM6856_PON_MODE_AUTO)
		pon->active_mode = BCM6856_PON_MODE_OFF;
	else
		pon->active_mode = new_mode;

	(void)pon_activate_hw_mac_locked(pon, new_mode);
	if (!pon->o7_emergency_stop)
		bcm6856_pon_set_state_locked(pon,
					     pon_mode_is_epon(new_mode) ? PON_STATE_E1 : PON_STATE_O1,
					     "mode_changed");
	bcm6856_pon_update_state_locked(pon);
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_mode = __ATTR_RW(mode);

static ssize_t active_mode_show(struct kobject *kobj,
				struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	if (pon->active_mode == BCM6856_PON_MODE_OFF)
		n = sysfs_emit(buf, "none\n");
	else
		n = sysfs_emit(buf, "%s\n", bcm6856_pon_mode_str(pon->active_mode));
	mutex_unlock(&pon->lock);
	return n;
}
static struct kobj_attribute attr_active_mode = __ATTR_RO(active_mode);

static ssize_t laser_tx_allow_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%u\n",
		       (pon->laser_tx_allow && pon->bob.laser_tx_enabled) ? 1U : 0U);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t laser_tx_allow_store(struct kobject *kobj,
				    struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	bool allow;
	int ret;

	if (!pon)
		return -ENODEV;
	ret = kstrtobool(buf, &allow);
	if (ret)
		return ret;

	mutex_lock(&pon->lock);
	ret = bcm6856_pon_bob_set_tx_allow(pon, allow);
	mutex_unlock(&pon->lock);
	return ret ? ret : count;
}
static struct kobj_attribute attr_laser_tx_allow = __ATTR_RW(laser_tx_allow);

static ssize_t serial_number_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%s\n", pon->serial_number);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t serial_number_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[24], norm[20];
	char *s;
	size_t len, i;

	if (!pon)
		return -ENODEV;
	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);
	len = strlen(s);

	if (len == 0) {
		mutex_lock(&pon->lock);
		if (!pon->factory.gpon_sn[0]) {
			mutex_unlock(&pon->lock);
			return -EINVAL;
		}
		strscpy(norm, pon->factory.gpon_sn, sizeof(norm));
		goto apply_sn_locked;
	}

	if (len == 12) {
		for (i = 0; i < 4; i++) {
			if (!isprint(s[i]) || isspace(s[i]))
				return -EINVAL;
			norm[i] = s[i];
		}
		for (i = 4; i < 12; i++) {
			if (!isxdigit(s[i]))
				return -EINVAL;
			norm[i] = toupper(s[i]);
		}
		norm[12] = '\0';
	} else if (len == 16) {
		bool ascii_vendor = true;
		u8 v[4];

		for (i = 0; i < 16; i++) {
			if (!isxdigit(s[i]))
				return -EINVAL;
		}
		for (i = 0; i < 4; i++) {
			int hi = hex_to_bin(s[i * 2]);
			int lo = hex_to_bin(s[i * 2 + 1]);

			v[i] = (u8)((hi << 4) | lo);
			if (v[i] < 0x21 || v[i] > 0x7e)
				ascii_vendor = false;
		}
		if (ascii_vendor) {
			memcpy(norm, v, 4);
			for (i = 0; i < 8; i++)
				norm[4 + i] = toupper(s[8 + i]);
			norm[12] = '\0';
		} else {
			for (i = 0; i < 16; i++)
				norm[i] = toupper(s[i]);
			norm[16] = '\0';
		}
	} else {
		return -EINVAL;
	}

	mutex_lock(&pon->lock);
apply_sn_locked:
	if (strcmp(pon->serial_number, norm) != 0) {
		strscpy(pon->serial_number, norm, sizeof(pon->serial_number));
		if (pon->mac.hw_active && !pon_mode_is_epon(pon->mac.hw_mode) &&
		    !pon->o7_emergency_stop) {
			bcm6856_pon_bob_force_laser_off(pon);
			pon->tdma_ready = false;
			pon->service_ready = false;
			pon->omcc_encrypted = false;
			pon->onu_id = 0xffffU;
			bcm6856_pon_apply_carrier_locked(pon, false, 0);
			bcm6856_pon_set_state_locked(pon,
						     pon->bob.los ? PON_STATE_O1 : PON_STATE_O2,
						     "serial_changed_reactivate");
			(void)pon_activate_hw_mac_locked(pon, pon->mac.hw_mode);
		}
	}
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_serial_number = __ATTR_RW(serial_number);

static ssize_t ploam_password_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%s\n", pon->ploam_password);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t ploam_password_store(struct kobject *kobj,
				    struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[40];
	u8 raw[10];
	u8 raw_len = 0;
	char *s;
	size_t i, len;
	int ret;

	if (!pon)
		return -ENODEV;
	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);
	len = strlen(s);
	for (i = 0; i < len; i++) {
		if (!isprint(s[i]))
			return -EINVAL;
	}

	ret = pon_decode_ploam_password(s, raw, &raw_len);
	if (ret)
		return ret;

	mutex_lock(&pon->lock);
	strscpy(pon->ploam_password, s, sizeof(pon->ploam_password));
	memcpy(pon->ploam_password_raw, raw, sizeof(pon->ploam_password_raw));
	pon->ploam_password_len = raw_len;
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_ploam_password = __ATTR_RW(ploam_password);

static ssize_t registration_id_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%s\n", pon->registration_id);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t registration_id_store(struct kobject *kobj,
				     struct kobj_attribute *attr,
				     const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[80];
	u8 raw[36];
	u8 raw_len = 0;
	char *s;
	size_t i, len;
	int ret;

	if (!pon)
		return -ENODEV;
	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);
	len = strlen(s);
	for (i = 0; i < len; i++) {
		if (!isprint(s[i]))
			return -EINVAL;
	}

	ret = pon_decode_registration_id(s, raw, &raw_len);
	if (ret)
		return ret;

	mutex_lock(&pon->lock);
	if (strcmp(pon->registration_id, s) != 0 ||
	    pon->registration_id_len != raw_len) {
		strscpy(pon->registration_id, s, sizeof(pon->registration_id));
		memcpy(pon->registration_id_raw, raw, sizeof(pon->registration_id_raw));
		pon->registration_id_len = raw_len;
		if (pon->mac.hw_active && !pon_mode_is_epon(pon->mac.hw_mode) &&
		    !pon->o7_emergency_stop) {
			bcm6856_pon_bob_force_laser_off(pon);
			pon->tdma_ready = false;
			pon->service_ready = false;
			pon->omcc_encrypted = false;
			pon->onu_id = 0xffffU;
			bcm6856_pon_apply_carrier_locked(pon, false, 0);
			bcm6856_pon_set_state_locked(pon,
						     pon->bob.los ? PON_STATE_O1 : PON_STATE_O2,
						     "reg_id_changed_reactivate");
			(void)pon_activate_hw_mac_locked(pon, pon->mac.hw_mode);
		}
	}
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_registration_id = __ATTR_RW(registration_id);

static ssize_t epon_mac_show(struct kobject *kobj,
			     struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%pM\n", pon->epon_mac);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t epon_mac_store(struct kobject *kobj,
			      struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[32], *s;
	u8 mac[ETH_ALEN];

	if (!pon)
		return -ENODEV;
	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);

	if (!s[0]) {
		mutex_lock(&pon->lock);
		if (!pon->factory.has_epon_mac) {
			mutex_unlock(&pon->lock);
			return -EINVAL;
		}
		memcpy(pon->epon_mac, pon->factory.epon_mac, ETH_ALEN);
		mutex_unlock(&pon->lock);
		return count;
	}

	if (!mac_pton(s, mac) || !is_valid_ether_addr(mac))
		return -EINVAL;

	mutex_lock(&pon->lock);
	memcpy(pon->epon_mac, mac, ETH_ALEN);
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_epon_mac = __ATTR_RW(epon_mac);

static ssize_t loid_show(struct kobject *kobj,
			 struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%s\n", pon->loid);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t loid_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[28];
	char *s;
	size_t i, len;

	if (!pon)
		return -ENODEV;
	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);
	len = strlen(s);
	if (len > 24)
		return -EINVAL;
	for (i = 0; i < len; i++) {
		if (!isprint(s[i]))
			return -EINVAL;
	}

	mutex_lock(&pon->lock);
	strscpy(pon->loid, s, sizeof(pon->loid));
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_loid = __ATTR_RW(loid);

static ssize_t loid_password_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%s\n", pon->loid_password);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t loid_password_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[16];
	char *s;
	size_t i, len;

	if (!pon)
		return -ENODEV;
	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);
	len = strlen(s);
	if (len > 12)
		return -EINVAL;
	for (i = 0; i < len; i++) {
		if (!isprint(s[i]))
			return -EINVAL;
	}

	mutex_lock(&pon->lock);
	strscpy(pon->loid_password, s, sizeof(pon->loid_password));
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_loid_password = __ATTR_RW(loid_password);

static ssize_t omcc_version_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "0x%02x\n", pon->omcc_version);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t omcc_version_store(struct kobject *kobj,
				  struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	u8 ver;
	int ret;

	if (!pon)
		return -ENODEV;
	ret = kstrtou8(buf, 0, &ver);
	if (ret || ver < 0x80)
		return -EINVAL;

	mutex_lock(&pon->lock);
	pon->omcc_version = ver;
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_omcc_version = __ATTR_RW(omcc_version);

static ssize_t omci_loopback_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;

	if (!pon)
		return -ENODEV;
	return sysfs_emit(buf, "%u\n", READ_ONCE(pon->omci_loopback) ? 1U : 0U);
}

static ssize_t omci_loopback_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	bool lb;
	int ret;

	if (!pon)
		return -ENODEV;
	ret = kstrtobool(buf, &lb);
	if (ret)
		return ret;

	WRITE_ONCE(pon->omci_loopback, lb);
	return count;
}
static struct kobj_attribute attr_omci_loopback = __ATTR_RW(omci_loopback);

static ssize_t oam_loopback_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;

	if (!pon)
		return -ENODEV;
	return sysfs_emit(buf, "%u\n", READ_ONCE(pon->oam_loopback) ? 1U : 0U);
}

static ssize_t oam_loopback_store(struct kobject *kobj,
				  struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	bool lb;
	int ret;

	if (!pon)
		return -ENODEV;
	ret = kstrtobool(buf, &lb);
	if (ret)
		return ret;

	WRITE_ONCE(pon->oam_loopback, lb);
	return count;
}
static struct kobj_attribute attr_oam_loopback = __ATTR_RW(oam_loopback);

static ssize_t vendor_id_show(struct kobject *kobj,
			      struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%s\n", pon->vendor_id);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t vendor_id_store(struct kobject *kobj,
			       struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[16];
	char *s;
	size_t i, len;

	if (!pon)
		return -ENODEV;
	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);
	len = strlen(s);
	if (len >= sizeof(pon->vendor_id))
		return -EINVAL;
	for (i = 0; i < len; i++) {
		if (!isprint(s[i]) || isspace(s[i]))
			return -EINVAL;
	}

	mutex_lock(&pon->lock);
	if (!len) {
		if (strlen(pon->factory.gpon_sn) >= 4) {
			memcpy(pon->vendor_id, pon->factory.gpon_sn, 4);
			pon->vendor_id[4] = '\0';
		} else {
			strscpy(pon->vendor_id, "TYGC", sizeof(pon->vendor_id));
		}
	} else {
		strscpy(pon->vendor_id, s, sizeof(pon->vendor_id));
	}
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_vendor_id = __ATTR_RW(vendor_id);

static ssize_t equipment_id_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%s\n", pon->equipment_id);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t equipment_id_store(struct kobject *kobj,
				  struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[32];
	char *s;
	size_t i, len;

	if (!pon)
		return -ENODEV;
	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);
	len = strlen(s);
	if (len >= sizeof(pon->equipment_id))
		return -EINVAL;
	for (i = 0; i < len; i++) {
		if (!isprint(s[i]))
			return -EINVAL;
	}

	mutex_lock(&pon->lock);
	if (!len)
		strscpy(pon->equipment_id,
			pon->factory.board_id[0] ? pon->factory.board_id : "TEWA-1108V",
			sizeof(pon->equipment_id));
	else
		strscpy(pon->equipment_id, s, sizeof(pon->equipment_id));
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_equipment_id = __ATTR_RW(equipment_id);

static ssize_t oam_model_show(struct kobject *kobj,
			      struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%s\n", pon->oam_model);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t oam_model_store(struct kobject *kobj,
			       struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[28];
	char *s;
	size_t i, len;

	if (!pon)
		return -ENODEV;
	if (count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);
	len = strlen(s);
	if (len >= sizeof(pon->oam_model))
		return -EINVAL;
	for (i = 0; i < len; i++) {
		if (!isprint(s[i]))
			return -EINVAL;
	}

	mutex_lock(&pon->lock);
	strscpy(pon->oam_model, len ? s : "TEWA-1108V", sizeof(pon->oam_model));
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_oam_model = __ATTR_RW(oam_model);

static ssize_t llid_count_show(struct kobject *kobj,
			       struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%u\n", pon->llid_count);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t llid_count_store(struct kobject *kobj,
				struct kobj_attribute *attr,
				const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	u8 val;
	int ret;

	if (!pon)
		return -ENODEV;
	ret = kstrtou8(buf, 0, &val);
	if (ret || val < 1 || val > BCM6856_MAX_LLIDS)
		return -EINVAL;

	mutex_lock(&pon->lock);
	pon->llid_count = val;
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_llid_count = __ATTR_RW(llid_count);

static ssize_t service_ready_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;
	mutex_lock(&pon->lock);
	n = sysfs_emit(buf, "%u\n", pon->service_ready ? 1U : 0U);
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t service_ready_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	bool ready;
	int ret;

	if (!pon)
		return -ENODEV;
	ret = kstrtobool(buf, &ready);
	if (ret)
		return ret;

	mutex_lock(&pon->lock);
	if (ready && pon->o7_emergency_stop) {
		mutex_unlock(&pon->lock);
		return -EPERM;
	}
	pon->service_ready = ready;
	if (pon->state == PON_STATE_O5 || pon->state == PON_STATE_E3)
		bcm6856_pon_apply_carrier_locked(pon, ready, 0);
	else if (!ready)
		bcm6856_pon_apply_carrier_locked(pon, false, 0);
	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_service_ready = __ATTR_RW(service_ready);

/* -------------------------------------------------------------------------
 * Kernel T-CONT / GEM / VLAN Data-Path Table Control (with OMCC protection)
 * ------------------------------------------------------------------------- */

static bool pon_alloc_id_active_locked(const struct bcm6856_pon_dev *pon,
				       u16 alloc_id)
{
	u32 i;

	if (pon->onu_id != 0xffffU && alloc_id == (pon->onu_id & 0x3fffU))
		return true;
	for (i = 0; i < BCM6856_MAX_TCONTS; i++) {
		if (i == pon->mac.omci_tcont_q)
			continue;
		if (pon->tconts[i].active && pon->tconts[i].alloc_id == alloc_id)
			return true;
	}
	return false;
}

static u8 pon_find_tcont_q_locked(const struct bcm6856_pon_dev *pon,
				  u16 alloc_id)
{
	u32 i;

	if (pon->onu_id != 0xffffU && alloc_id == (pon->onu_id & 0x3fffU))
		return pon->mac.omci_tcont_q;
	for (i = 0; i < BCM6856_MAX_TCONTS; i++) {
		if (i == pon->mac.omci_tcont_q)
			continue;
		if (pon->tconts[i].active && pon->tconts[i].alloc_id == alloc_id)
			return pon->tconts[i].queue_id;
	}
	return pon->mac.def_tcont_q;
}

void bcm6856_pon_resolve_pending_gems_locked(struct bcm6856_pon_dev *pon,
					     u16 alloc_id)
{
	u32 i;
	bool hw_ngpon = pon->mac.hw_active && !pon_mode_is_epon(pon->mac.hw_mode) &&
			pon->mac.mac_regs_safe;
	u8 tcont_q = pon_find_tcont_q_locked(pon, alloc_id);

	for (i = 1; i < BCM6856_MAX_GEMS; i++) {
		if (pon->gems[i].active && pon->gems[i].pending_alloc &&
		    pon->gems[i].alloc_id == alloc_id) {
			pon->gems[i].pending_alloc = false;
			if (hw_ngpon) {
				(void)bcm6856_pon_ngpon_set_gem(pon, (u8)i,
								pon->gems[i].gem_id,
								tcont_q, false,
								pon->gems[i].encrypted,
								pon->gems[i].multicast,
								true);
				if (!pon->gems[i].multicast &&
				    pon->mac.def_wan_flow == 0) {
					pon->mac.def_wan_flow = (u8)i;
					pon->mac.def_tcont_q = tcont_q;
					(void)bcm6856_xrdp_pon_set_default_tx((u8)i,
									      tcont_q);
				}
			}
		}
	}
}

static ssize_t datapath_ctl_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf,
			  "commands: clear | tcont <idx> <alloc_id> <queue_id> | gem <gem_id> <alloc_id> <dir> <enc> <mcast> | vlan <gem_id> <outer_vid> <inner_vid> <op> | ploam_ik <32-hex> | kek <32-hex> | aes_key <ds|us> <idx> <32-hex> | epon_key <llid_idx> <key_idx> <mode> <hex>\n");
}

static ssize_t datapath_ctl_store(struct kobject *kobj,
				  struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[128];
	char *s;
	int ret = 0;

	if (!pon)
		return -ENODEV;
	if (!count || count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);
	if (!s[0])
		return -EINVAL;

	mutex_lock(&pon->lock);

	if (!strcmp(s, "clear")) {
		bool hw_ngpon = pon->mac.hw_active &&
				!pon_mode_is_epon(pon->mac.hw_mode) &&
				pon->mac.mac_regs_safe;
		u32 i;

		/* NEVER clear OMCC T-CONT (39 in NGPON, 0 in GPON) or OMCC GEM 0! */
		if (hw_ngpon) {
			for (i = 1; i < BCM6856_MAX_GEMS; i++) {
				if (!pon->gems[i].active || i == pon->mac.omci_wan_flow)
					continue;
				(void)bcm6856_pon_ngpon_set_gem(pon, (u8)i, 0xffffU,
								0, false, false,
								false, false);
			}
			pon->mac.def_wan_flow = 0;
			pon->mac.def_tcont_q = 0;
		}
		for (i = 0; i < BCM6856_MAX_TCONTS; i++) {
			if (i == pon->mac.omci_tcont_q)
				continue;
			if (hw_ngpon && pon->tconts[i].active) {
				(void)bcm6856_pon_ngpon_set_tcont(pon, i, 0xffffU, false);
				(void)bcm6856_xrdp_pon_flush_tcont(pon->tconts[i].queue_id);
			}
			memset(&pon->tconts[i], 0, sizeof(pon->tconts[i]));
		}
		memset(&pon->gems[1], 0,
		       sizeof(pon->gems[1]) * (BCM6856_MAX_GEMS - 1U));
		memset(pon->vlan_rules, 0, sizeof(pon->vlan_rules));
		pon->deferred_alloc_count = 0;
	} else if (!strncmp(s, "tcont ", 6)) {
		unsigned int idx, alloc_raw, qid;
		bool hw_ngpon = pon->mac.hw_active &&
				!pon_mode_is_epon(pon->mac.hw_mode) &&
				pon->mac.mac_regs_safe;
		u16 alloc_id;

		if (sscanf(s + 6, "%u %u %u", &idx, &alloc_raw, &qid) != 3) {
			ret = -EINVAL;
			goto out_unlock;
		}
		if (idx >= BCM6856_MAX_TCONTS || qid >= BCM6856_MAX_TCONTS ||
		    idx == pon->mac.omci_tcont_q) {
			ret = -EINVAL;
			goto out_unlock;
		}

		/* Deallocate on 0xFFFF / 0x3FFF sentinel */
		if (alloc_raw == 0xffffU || alloc_raw == 0x3fffU) {
			u8 flush_q = pon->tconts[idx].active ?
				     pon->tconts[idx].queue_id : (u8)qid;

			if (hw_ngpon) {
				(void)bcm6856_pon_ngpon_set_tcont(pon, idx, 0xffffU, false);
				(void)bcm6856_xrdp_pon_flush_tcont(flush_q);
			}
			memset(&pon->tconts[idx], 0, sizeof(pon->tconts[idx]));
			goto out_unlock;
		}

		/* Reject out-of-range or reserved Alloc-ID 0 (valid 14-bit range: 1..0x3FFE) */
		if (alloc_raw == 0 || alloc_raw > 0x3ffeU) {
			ret = -EINVAL;
			goto out_unlock;
		}

		alloc_id = (u16)alloc_raw;

		/* Accept default alloc_id == onu_id idempotently without duplicating OMCC */
		if (pon->onu_id != 0xffffU &&
		    alloc_id == (pon->onu_id & 0x3fffU)) {
			bcm6856_pon_resolve_pending_gems_locked(pon, alloc_id);
			goto out_unlock;
		}

		pon->tconts[idx].active = true;
		pon->tconts[idx].alloc_id = alloc_id;
		pon->tconts[idx].queue_id = (u8)qid;
		if (hw_ngpon)
			(void)bcm6856_pon_ngpon_set_tcont(pon, idx, alloc_id, true);
		bcm6856_pon_resolve_pending_gems_locked(pon, alloc_id);
	} else if (!strncmp(s, "gem ", 4)) {
		unsigned int gem_raw, alloc_raw, dir, enc, mcast;
		bool hw_ngpon = pon->mac.hw_active &&
				!pon_mode_is_epon(pon->mac.hw_mode) &&
				pon->mac.mac_regs_safe;
		u16 gem_id, alloc_id;
		int slot = -1;
		bool pending, was_pending = false;
		u8 tcont_q;
		u32 i;

		if (sscanf(s + 4, "%u %u %u %u %u",
			   &gem_raw, &alloc_raw, &dir, &enc, &mcast) != 5) {
			ret = -EINVAL;
			goto out_unlock;
		}

		/*
		 * OMCC protection & range check:
		 * GEM 1..0xFFFF; unicast Alloc-ID 1..0x3FFE (multicast allows alloc_id=0).
		 */
		if (gem_raw == 0 || gem_raw > 0xffffU ||
		    (!mcast && (alloc_raw == 0 || alloc_raw > 0x3ffeU)) ||
		    (mcast && alloc_raw > 0x3ffeU) ||
		    dir < 1 || dir > 3 || enc > 1 || mcast > 1) {
			ret = -EINVAL;
			goto out_unlock;
		}
		alloc_id = (u16)alloc_raw;
		gem_id = (u16)gem_raw;

		/* Search dynamic GEM slots 1..127 (NEVER slot 0!) */
		for (i = 1; i < BCM6856_MAX_GEMS; i++) {
			if (pon->gems[i].active && pon->gems[i].gem_id == gem_id) {
				slot = (int)i;
				was_pending = pon->gems[i].pending_alloc;
				break;
			}
			if (slot < 0 && !pon->gems[i].active)
				slot = (int)i;
		}
		if (slot < 0) {
			ret = -ENOSPC;
			goto out_unlock;
		}

		pending = !mcast && !pon_alloc_id_active_locked(pon, alloc_id);
		if (pending && !was_pending)
			pon->deferred_alloc_count++;

		pon->gems[slot].active = true;
		pon->gems[slot].gem_id = gem_id;
		pon->gems[slot].alloc_id = alloc_id;
		pon->gems[slot].dir = (u8)dir;
		pon->gems[slot].encrypted = !!enc;
		pon->gems[slot].multicast = !!mcast;
		pon->gems[slot].pending_alloc = pending;

		tcont_q = mcast ? 0U : pon_find_tcont_q_locked(pon, alloc_id);
		if (hw_ngpon && !pending) {
			(void)bcm6856_pon_ngpon_set_gem(pon, (u8)slot, gem_id,
							tcont_q, false,
							!!enc, !!mcast, true);
			if (!mcast && pon->mac.def_wan_flow == 0) {
				pon->mac.def_wan_flow = (u8)slot;
				pon->mac.def_tcont_q = tcont_q;
				(void)bcm6856_xrdp_pon_set_default_tx((u8)slot,
								      tcont_q);
			}
		}
	} else if (!strncmp(s, "vlan ", 5)) {
		unsigned int gem_raw, outer_vid, inner_vid, op;
		int slot = -1;
		u32 i;

		if (sscanf(s + 5, "%u %u %u %u",
			   &gem_raw, &outer_vid, &inner_vid, &op) != 4) {
			ret = -EINVAL;
			goto out_unlock;
		}
		if (gem_raw > 0xffffU || outer_vid > 0xffffU ||
		    inner_vid > 0xffffU || op > 0xffU) {
			ret = -EINVAL;
			goto out_unlock;
		}

		for (i = 0; i < BCM6856_MAX_VLAN_RULES; i++) {
			if (pon->vlan_rules[i].active &&
			    pon->vlan_rules[i].gem_id == (u16)gem_raw &&
			    pon->vlan_rules[i].outer_vid == (u16)outer_vid &&
			    pon->vlan_rules[i].inner_vid == (u16)inner_vid) {
				slot = (int)i;
				break;
			}
			if (slot < 0 && !pon->vlan_rules[i].active)
				slot = (int)i;
		}
		if (slot < 0) {
			ret = -ENOSPC;
			goto out_unlock;
		}

		pon->vlan_rules[slot].active = true;
		pon->vlan_rules[slot].gem_id = (u16)gem_raw;
		pon->vlan_rules[slot].outer_vid = (u16)outer_vid;
		pon->vlan_rules[slot].inner_vid = (u16)inner_vid;
		pon->vlan_rules[slot].op = (u8)op;
	} else if (!strncmp(s, "ploam_ik ", 9)) {
		const char *hex_str = s + 9;
		u8 ik[16];

		if (strlen(hex_str) != 32 || !pon_is_all_hex(hex_str, 32) ||
		    pon_decode_hex_bytes(hex_str, 32, ik)) {
			ret = -EINVAL;
			goto out_unlock;
		}
		ret = bcm6856_pon_ngpon_set_ploam_ik(pon, ik);
		memzero_explicit(ik, sizeof(ik));
		if (!ret)
			bcm6856_pon_log_event(pon, "crypto", pon->state, pon->state,
					      "ME 332 PLOAM_IK installed to HW");
	} else if (!strncmp(s, "kek ", 4)) {
		const char *hex_str = s + 4;
		u8 kek[16];

		if (strlen(hex_str) != 32 || !pon_is_all_hex(hex_str, 32) ||
		    pon_decode_hex_bytes(hex_str, 32, kek)) {
			ret = -EINVAL;
			goto out_unlock;
		}
		memcpy(pon->mac.kek, kek, sizeof(kek));
		pon->mac.kek_valid = true;
		memzero_explicit(kek, sizeof(kek));
		bcm6856_pon_log_event(pon, "crypto", pon->state, pon->state,
				      "ME 332 KEK installed to kernel");
	} else if (!strncmp(s, "aes_key ", 8)) {
		char dir_str[8], hex_str[40];
		unsigned int kidx;
		bool upstream;
		u8 key[16];

		if (sscanf(s + 8, "%7s %u %39s", dir_str, &kidx, hex_str) != 3) {
			ret = -EINVAL;
			goto out_unlock;
		}
		if (!strcmp(dir_str, "us"))
			upstream = true;
		else if (!strcmp(dir_str, "ds"))
			upstream = false;
		else {
			ret = -EINVAL;
			goto out_unlock;
		}
		if (kidx < 1 || kidx > (upstream ? 2U : 4U) ||
		    strlen(hex_str) != 32 ||
		    !pon_is_all_hex(hex_str, 32) ||
		    pon_decode_hex_bytes(hex_str, 32, key)) {
			ret = -EINVAL;
			goto out_unlock;
		}
		if (pon->mac.hw_active && !pon_mode_is_epon(pon->mac.hw_mode) &&
		    pon->mac.mac_regs_safe)
			ret = bcm6856_pon_ngpon_set_aes_key(pon, upstream,
							    (u8)kidx, key);
		memzero_explicit(key, sizeof(key));
		if (!ret)
			bcm6856_pon_log_event(pon, "crypto", pon->state, pon->state,
					      "AES key installed (%s idx=%u)",
					      dir_str, kidx);
	} else if (!strncmp(s, "epon_key ", 9)) {
		unsigned int llid_idx, kidx, mode;
		char hex_str[40] = { 0 };
		u8 key[16] = { 0 };
		int nfields;

		nfields = sscanf(s + 9, "%u %u %u %39s",
				 &llid_idx, &kidx, &mode, hex_str);
		if (nfields < 3 || llid_idx >= BCM6856_MAX_LLIDS ||
		    kidx > 1U || mode > 4U) {
			ret = -EINVAL;
			goto out_unlock;
		}
		if (mode == 3U) {
			size_t hlen = strlen(hex_str);

			if (nfields < 4 || (hlen != 6 && hlen != 32) ||
			    !pon_is_all_hex(hex_str, hlen) ||
			    pon_decode_hex_bytes(hex_str, hlen, key)) {
				ret = -EINVAL;
				goto out_unlock;
			}
		} else if (mode != 0U) {
			if (nfields < 4 || strlen(hex_str) != 32 ||
			    !pon_is_all_hex(hex_str, 32) ||
			    pon_decode_hex_bytes(hex_str, 32, key)) {
				ret = -EINVAL;
				goto out_unlock;
			}
		}
		if (pon->mac.hw_active && pon_mode_is_epon(pon->mac.hw_mode) &&
		    pon->mac.mac_regs_safe)
			ret = bcm6856_pon_epon_set_key(pon, (u8)llid_idx,
						       (u8)kidx, (u8)mode, key);
		memzero_explicit(key, sizeof(key));
		if (!ret)
			bcm6856_pon_log_event(pon, "crypto", pon->state, pon->state,
					      "EPON key installed (llid=%u idx=%u mode=%u)",
					      llid_idx, kidx, mode);
	} else {
		ret = -EINVAL;
	}

out_unlock:
	memzero_explicit(tmp, sizeof(tmp));
	mutex_unlock(&pon->lock);
	return ret ? ret : count;
}
static struct kobj_attribute attr_datapath_ctl = __ATTR_RW(datapath_ctl);

static ssize_t datapath_show(struct kobject *kobj,
			     struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	u32 tcont_cnt = 0, gem_cnt = 0, vlan_cnt = 0, i;
	int off = 0;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	for (i = 0; i < BCM6856_MAX_TCONTS; i++)
		if (pon->tconts[i].active)
			tcont_cnt++;
	for (i = 0; i < BCM6856_MAX_GEMS; i++)
		if (pon->gems[i].active)
			gem_cnt++;
	for (i = 0; i < BCM6856_MAX_VLAN_RULES; i++)
		if (pon->vlan_rules[i].active)
			vlan_cnt++;

	off += sysfs_emit_at(buf, off,
			     "tcont_count=%u gem_count=%u vlan_rule_count=%u deferred_alloc_count=%u\n",
			     tcont_cnt, gem_cnt, vlan_cnt,
			     pon->deferred_alloc_count);

	for (i = 0; i < BCM6856_MAX_TCONTS && off < PAGE_SIZE - 96; i++) {
		if (!pon->tconts[i].active)
			continue;
		off += sysfs_emit_at(buf, off,
				     "tcont idx=%u alloc_id=%u queue_id=%u\n",
				     i, pon->tconts[i].alloc_id,
				     pon->tconts[i].queue_id);
	}

	for (i = 0; i < BCM6856_MAX_GEMS && off < PAGE_SIZE - 96; i++) {
		if (!pon->gems[i].active)
			continue;
		off += sysfs_emit_at(buf, off,
				     "gem idx=%u gem_id=%u alloc_id=%u dir=%u enc=%u mcast=%u pending_alloc=%u\n",
				     i, pon->gems[i].gem_id,
				     pon->gems[i].alloc_id,
				     pon->gems[i].dir,
				     pon->gems[i].encrypted ? 1U : 0U,
				     pon->gems[i].multicast ? 1U : 0U,
				     pon->gems[i].pending_alloc ? 1U : 0U);
	}

	for (i = 0; i < BCM6856_MAX_VLAN_RULES && off < PAGE_SIZE - 96; i++) {
		if (!pon->vlan_rules[i].active)
			continue;
		off += sysfs_emit_at(buf, off,
				     "vlan idx=%u gem_id=%u outer_vid=%u inner_vid=%u op=%u\n",
				     i, pon->vlan_rules[i].gem_id,
				     pon->vlan_rules[i].outer_vid,
				     pon->vlan_rules[i].inner_vid,
				     pon->vlan_rules[i].op);
	}
	mutex_unlock(&pon->lock);
	return off;
}
static struct kobj_attribute attr_datapath = __ATTR_RO(datapath);

static ssize_t status_show(struct kobject *kobj,
			   struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	u32 vlan_cnt = 0, i;
	ssize_t n;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	bcm6856_pon_serdes_refresh(pon);
	if (!pon->bob.ddm_valid ||
	    time_after_eq(jiffies,
			  pon->bob.last_ddm_jiffies + msecs_to_jiffies(1000)))
		(void)bcm6856_pon_bob_poll_ddm(pon);
	for (i = 0; i < BCM6856_MAX_VLAN_RULES; i++)
		if (pon->vlan_rules[i].active)
			vlan_cnt++;

	n = sysfs_emit(buf,
		       "enabled=%u\n"
		       "mode=%s\n"
		       "active_mode=%s\n"
		       "onu_state=%s\n"
		       "state=%s\n"
		       "state_name=%s\n"
		       "onu_id=%u\n"
		       "link_up=%u\n"
		       "registered=%u\n"
		       "service_ready=%u\n"
		       "los=%u\n"
		       "lof=%u\n"
		       "lcdg=%u\n"
		       "tx_fault=%u\n"
		       "rogue_alarm=%u\n"
		       "o7_emergency_stop=%u\n"
		       "omcc_encrypted=%u\n"
		       "active_pik_index=%u\n"
		       "ploam_deactivate_reason=0x%04x\n"
		       "pon_tag=%8phN\n"
		       "llid_count=%u\n"
		       "deferred_alloc_count=%u\n"
		       "vlan_rule_count=%u\n"
		       "ploam_password_len=%u\n"
		       "registration_id_len=%u\n"
		       "vendor_id=%s\n"
		       "equipment_id=%s\n"
		       "oam_model=%s\n"
		       "tx_hw_cap=%s\n"
		       "optical_wavelength=%s\n"
		       "supported_modes=%s\n"
		       "tdma_ready=%u\n"
		       "mac_clocked=%u\n"
		       "serdes_pll_lock=%u\n"
		       "laser_tx_allow=%u\n"
		       "laser_tx_enabled=%u\n"
		       "gpio12=%u\n"
		       "laser_oe=%u\n"
		       "tx_block_reason=%s\n"
		       "bob_calibrated=%u\n"
		       "bob_cal_source=%s\n"
		       "bob_cal_crc=0x%08x\n"
		       "watchdog_ticks=%llu\n"
		       "safety_trips=%llu\n",
		       pon->enabled ? 1U : 0U,
		       bcm6856_pon_mode_str(pon->mode),
		       pon->active_mode == BCM6856_PON_MODE_OFF ? "none" :
				bcm6856_pon_mode_str(pon->active_mode),
		       bcm6856_pon_state_code(pon->state),
		       bcm6856_pon_state_code(pon->state),
		       bcm6856_pon_state_name(pon->state),
		       pon->onu_id,
		       pon->link_up ? 1U : 0U,
		       (pon->state == PON_STATE_O5 || pon->state == PON_STATE_E3) ? 1U : 0U,
		       pon->service_ready ? 1U : 0U,
		       pon->bob.los ? 1U : 0U,
		       pon->lof ? 1U : 0U,
		       pon->lcdg ? 1U : 0U,
		       pon->bob.tx_fault ? 1U : 0U,
		       (pon->bob.rogue_onu || pon->bob.rogue_latched) ? 1U : 0U,
		       pon->o7_emergency_stop ? 1U : 0U,
		       pon->omcc_encrypted ? 1U : 0U,
		       pon->active_pik_index,
		       pon->ploam_deactivate_reason,
		       pon->pon_tag,
		       pon->llid_count,
		       pon->deferred_alloc_count,
		       vlan_cnt,
		       pon->ploam_password_len,
		       pon->registration_id_len,
		       pon->vendor_id,
		       pon->equipment_id,
		       pon->oam_model,
		       bcm6856_pon_bob_tx_cap_str(pon),
		       bcm6856_pon_bob_wavelength_str(pon),
		       bcm6856_pon_bob_supported_modes_str(pon),
		       pon->tdma_ready ? 1U : 0U,
		       pon->serdes.mac_clocked ? 1U : 0U,
		       pon->serdes.serdes_pll_lock ? 1U : 0U,
		       pon->laser_tx_allow ? 1U : 0U,
		       pon->bob.laser_tx_enabled ? 1U : 0U,
		       pon->bob.tx_power_gpio_val ? 1U : 0U,
		       pon->bob.laser_oe ? 1U : 0U,
		       pon->laser_interlock_reason[0] ? pon->laser_interlock_reason : "none",
		       pon->bob.calibrated ? 1U : 0U,
		       pon->bob.cal.source,
		       pon->bob.cal.active_crc,
		       pon->watchdog_ticks,
		       pon->safety_trips);
	mutex_unlock(&pon->lock);
	return n;
}
static struct kobj_attribute attr_status = __ATTR_RO(status);

static ssize_t optical_show(struct kobject *kobj,
			    struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	struct bcm6856_bob_state *b;
	ssize_t n;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	if (!pon->bob.ddm_valid ||
	    time_after_eq(jiffies,
			  pon->bob.last_ddm_jiffies + msecs_to_jiffies(1000)))
		(void)bcm6856_pon_bob_poll_ddm(pon);
	b = &pon->bob;
	/*
	 * Keep core SFF-8472 DDM keys first (< 320 bytes) and place `los=`
	 * before `i2c_rx_los=` so both pon.uc parse_kv() and bcm6856_omcid
	 * strstr(buf, "los=") match the authoritative combined LOS flag.
	 */
	n = sysfs_emit(buf,
		       "present=%u\n"
		       "part=%s\n"
		       "i2c_addr=0x%02x\n"
		       "calibrated=%u\n"
		       "temperature_mc=%d\n"
		       "voltage_uv=%u\n"
		       "tx_bias_ua=%u\n"
		       "tx_power_0p1uw=%u\n"
		       "tx_power_mdbm=%d\n"
		       "rx_power_0p1uw=%u\n"
		       "rx_power_mdbm=%d\n"
		       "los=%u\n"
		       "tx_fault=%u\n"
		       "tx_disable=%u\n"
		       "soft_tx_disable=%u\n"
		       "alarm_flags=0x%04x\n"
		       "warning_flags=0x%04x\n"
		       "status_reg=0x%02x\n"
		       "los_gpio=%u\n"
		       "i2c_rx_los=%u\n"
		       "tx_power_gpio=%u\n"
		       "laser_oe=%u\n"
		       "laser_tx_enabled=%u\n"
		       "rogue_onu=%u\n"
		       "rogue_latched=%u\n"
		       "rogue_latch_inhibit=%u\n"
		       "p80_ctrl_reg=0x%02x\n"
		       "p80_status_reg=0x%02x\n"
		       "critical_alarm=%u\n",
		       b->present ? 1U : 0U,
		       bcm6856_pon_bob_cal_name(&b->cal),
		       b->addr,
		       b->calibrated ? 1U : 0U,
		       b->temp_mc,
		       b->vcc_uv,
		       b->tx_bias_ua,
		       b->tx_power_0p1uw,
		       b->tx_power_mdbm,
		       b->rx_power_0p1uw,
		       b->rx_power_mdbm,
		       b->los ? 1U : 0U,
		       b->tx_fault ? 1U : 0U,
		       (!b->laser_tx_enabled) ? 1U : 0U,
		       b->soft_tx_disable ? 1U : 0U,
		       b->alarm_flags,
		       b->warning_flags,
		       b->status_reg,
		       b->los_gpio ? 1U : 0U,
		       b->rx_los_i2c ? 1U : 0U,
		       b->tx_power_gpio_val ? 1U : 0U,
		       b->laser_oe ? 1U : 0U,
		       b->laser_tx_enabled ? 1U : 0U,
		       (b->rogue_onu || b->rogue_latched) ? 1U : 0U,
		       b->rogue_latched ? 1U : 0U,
		       b->rogue_latch_inhibit ? 1U : 0U,
		       b->p80_ctrl_reg,
		       b->p80_status_reg,
		       b->critical_alarm ? 1U : 0U);
	mutex_unlock(&pon->lock);
	return n;
}
static struct kobj_attribute attr_optical = __ATTR_RO(optical);

static ssize_t factory_identity_show(struct kobject *kobj,
				     struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	n = sysfs_emit(buf,
		       "nvmem_ready=%u\n"
		       "board_id=%s\n"
		       "device_sn=%s\n"
		       "gpon_sn=%s\n"
		       "epon_mac=%pM\n"
		       "bob_chiptype=%s\n"
		       "bob_fcsn=%s\n"
		       "tx_hw_cap=%s\n"
		       "optical_wavelength=%s\n"
		       "supported_modes=%s\n"
		       "bosa_cal_valid=%u\n"
		       "cal_source=ubi_factory:%s\n"
		       "bosa_cal_crc=0x%08x\n"
		       "cal_primary_crc32=0x%08x\n"
		       "cal_backup_valid=%u\n"
		       "cal_backup_crc32=0x%08x\n",
		       pon->factory.nvmem_ready ? 1U : 0U,
		       pon->factory.board_id,
		       pon->factory.device_sn,
		       pon->factory.gpon_sn,
		       pon->factory.epon_mac,
		       pon->factory.bob_chiptype,
		       pon->factory.bob_fcsn,
		       bcm6856_pon_bob_tx_cap_str(pon),
		       bcm6856_pon_bob_wavelength_str(pon),
		       bcm6856_pon_bob_supported_modes_str(pon),
		       pon->bob.cal.valid ? 1U : 0U,
		       pon->bob.cal.source,
		       pon->bob.cal.active_crc,
		       pon->bob.cal.primary_crc,
		       pon->bob.cal.backup_valid ? 1U : 0U,
		       pon->bob.cal.backup_crc);
	mutex_unlock(&pon->lock);
	return n;
}
static struct kobj_attribute attr_factory_identity = __ATTR_RO(factory_identity);

static ssize_t serdes_status_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	struct bcm6856_serdes_state *s;
	ssize_t n;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	bcm6856_pon_serdes_refresh(pon);
	s = &pon->serdes;
	n = sysfs_emit(buf,
		       "rescal_done=%u\n"
		       "rescal_status=0x%08x\n"
		       "pll_ctl=0x%08x\n"
		       "misc_0=0x%08x\n"
		       "misc_1=0x%08x\n"
		       "misc_2=0x%08x\n"
		       "misc_3=0x%08x\n"
		       "laser_oe=%u\n"
		       "gpon_gearbox_0=0x%08x\n"
		       "gpon_gearbox_status=0x%08x\n"
		       "ngpon_rx_ctl_0=0x%08x\n"
		       "ngpon_tx_ctl=0x%08x\n"
		       "ngpon_status=0x%08x\n"
		       "ten_g_gearbox=0x%08x\n"
		       "serdes_status_0=0x%08x\n"
		       "serdes_status_1=0x%08x\n"
		       "pll0_locked=%u\n"
		       "pll1_locked=%u\n"
		       "dual_pll_mode=%u\n"
		       "serdes_pll_lock=%u\n"
		       "rx_clk_valid=%u\n"
		       "tx_clk_valid=%u\n"
		       "cdr_locked=%u\n"
		       "mac_clocked=%u\n"
		       "dig_lpbk=%u\n"
		       "pmi_ok=%u\n"
		       "pmi_id_d0b9=0x%04x\n"
		       "pmi_id_d0b1=0x%04x\n"
		       "pmi_id_d100=0x%04x\n"
		       "pmi_pll0_sts=0x%04x\n"
		       "pmi_pll1_sts=0x%04x\n"
		       "pmi_cdr_sts=0x%04x\n"
		       "bbh_wan_ok=%u\n"
		       "bbh_tx_wan_0=0x%08x\n"
		       "bbh_rx_wan_0=0x%08x\n"
		       "bpcm_wan_cfg=0x%08x\n"
		       "auto_probe_mode=%s\n",
		       s->rescal_done ? 1U : 0U,
		       s->rescal_status,
		       s->pll_ctl,
		       s->misc_0,
		       s->misc_1,
		       s->misc_2,
		       s->misc_3,
		       !!(s->misc_3 & WAN_MISC_3_LASER_OE),
		       s->gpon_gearbox_0,
		       s->gpon_gearbox_status,
		       s->ngpon_rx_ctl_0,
		       s->ngpon_tx_ctl,
		       s->ngpon_status,
		       s->ten_g_gearbox,
		       s->serdes_status_0,
		       s->serdes_status_1,
		       s->pll0_locked ? 1U : 0U,
		       s->pll1_locked ? 1U : 0U,
		       s->dual_pll_mode ? 1U : 0U,
		       s->serdes_pll_lock ? 1U : 0U,
		       s->rx_clk_valid ? 1U : 0U,
		       s->tx_clk_valid ? 1U : 0U,
		       s->cdr_locked ? 1U : 0U,
		       s->mac_clocked ? 1U : 0U,
		       s->dig_lpbk ? 1U : 0U,
		       s->pmi_ok ? 1U : 0U,
		       s->pmi_id_d0b9,
		       s->pmi_id_d0b1,
		       s->pmi_id_d100,
		       s->pmi_pll0_sts,
		       s->pmi_pll1_sts,
		       s->pmi_cdr_sts,
		       s->bbh_wan_ok ? 1U : 0U,
		       s->bbh_tx_wan_0,
		       s->bbh_rx_wan_0,
		       s->bpcm_wan_cfg,
		       bcm6856_pon_mode_str(s->auto_probe_mode));
	mutex_unlock(&pon->lock);
	return n;
}
static struct kobj_attribute attr_serdes_status = __ATTR_RO(serdes_status);

static ssize_t ploam_stats_show(struct kobject *kobj,
				struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	u32 gem_cnt = 0, tcont_cnt = 0, vlan_cnt = 0, i;
	u64 rx_omci, tx_omci, omci_ext_rx, omci_ext_tx, omci_drops, omci_errs;
	u64 oam_rx, oam_tx, oam_drops, oam_errs;
	unsigned long flags;
	ssize_t n;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	for (i = 0; i < BCM6856_MAX_TCONTS; i++)
		if (pon->tconts[i].active)
			tcont_cnt++;
	for (i = 0; i < BCM6856_MAX_GEMS; i++)
		if (pon->gems[i].active)
			gem_cnt++;
	for (i = 0; i < BCM6856_MAX_VLAN_RULES; i++)
		if (pon->vlan_rules[i].active)
			vlan_cnt++;

	spin_lock_irqsave(&pon->omci_lock, flags);
	rx_omci = pon->rx_omci;
	tx_omci = pon->tx_omci;
	omci_ext_rx = pon->omci_ext_rx;
	omci_ext_tx = pon->omci_ext_tx;
	omci_drops = pon->omci_rx_drops;
	omci_errs = pon->omci_tx_errors;
	spin_unlock_irqrestore(&pon->omci_lock, flags);

	spin_lock_irqsave(&pon->oam_lock, flags);
	oam_rx = pon->oam_rx;
	oam_tx = pon->oam_tx;
	oam_drops = pon->oam_rx_drops;
	oam_errs = pon->oam_tx_errors;
	spin_unlock_irqrestore(&pon->oam_lock, flags);

	n = sysfs_emit(buf,
		       "state=%s\n"
		       "onu_id=%u\n"
		       "service_ready=%u\n"
		       "o7_emergency_stop=%u\n"
		       "omcc_encrypted=%u\n"
		       "active_pik_index=%u\n"
		       "ploam_deactivate_reason=0x%04x\n"
		       "pon_tag=%8phN\n"
		       "llid_count=%u\n"
		       "ploam_password_len=%u\n"
		       "registration_id_len=%u\n"
		       "tx_hw_cap=%s\n"
		       "optical_wavelength=%s\n"
		       "supported_modes=%s\n"
		       "rx_ploam=%llu\n"
		       "tx_ploam=%llu\n"
		       "rx_omci=%llu\n"
		       "tx_omci=%llu\n"
		       "omci_ext_rx=%llu\n"
		       "omci_ext_tx=%llu\n"
		       "omci_rx_drops=%llu\n"
		       "omci_tx_errors=%llu\n"
		       "omci_loopback=%u\n"
		       "oam_rx=%llu\n"
		       "oam_tx=%llu\n"
		       "oam_rx_drops=%llu\n"
		       "oam_tx_errors=%llu\n"
		       "oam_loopback=%u\n"
		       "rx_mpcp=%llu\n"
		       "tx_mpcp=%llu\n"
		       "mpcp_dereg_cnt=%llu\n"
		       "mpcp_timeout_streak=%u\n"
		       "gem_count=%u\n"
		       "tcont_count=%u\n"
		       "vlan_rule_count=%u\n"
		       "deferred_alloc_count=%u\n"
		       "state_transitions=%llu\n",
		       bcm6856_pon_state_code(pon->state),
		       pon->onu_id,
		       pon->service_ready ? 1U : 0U,
		       pon->o7_emergency_stop ? 1U : 0U,
		       pon->omcc_encrypted ? 1U : 0U,
		       pon->active_pik_index,
		       pon->ploam_deactivate_reason,
		       pon->pon_tag,
		       pon->llid_count,
		       pon->ploam_password_len,
		       pon->registration_id_len,
		       bcm6856_pon_bob_tx_cap_str(pon),
		       bcm6856_pon_bob_wavelength_str(pon),
		       bcm6856_pon_bob_supported_modes_str(pon),
		       pon->rx_ploam,
		       pon->tx_ploam,
		       rx_omci,
		       tx_omci,
		       omci_ext_rx,
		       omci_ext_tx,
		       omci_drops,
		       omci_errs,
		       READ_ONCE(pon->omci_loopback) ? 1U : 0U,
		       oam_rx,
		       oam_tx,
		       oam_drops,
		       oam_errs,
		       READ_ONCE(pon->oam_loopback) ? 1U : 0U,
		       pon->rx_mpcp,
		       pon->tx_mpcp,
		       pon->mpcp_dereg_cnt,
		       pon->mpcp_timeout_streak,
		       gem_cnt,
		       tcont_cnt,
		       vlan_cnt,
		       pon->deferred_alloc_count,
		       pon->state_transitions);
	mutex_unlock(&pon->lock);
	return n;
}
static struct kobj_attribute attr_ploam_stats = __ATTR_RO(ploam_stats);

/*
 * Safe 12-point hardware, protocol & eye-safety self-test.
 * NEVER enables the optical laser under any circumstances!
 */
static ssize_t selftest_show(struct kobject *kobj,
			     struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	bool c1, c2, c3, c4, c5, c6, c7, c8, c9, c10, c11, c12;
	const char *interlock_reason = "none";
	u16 d0b9 = 0, d0b1 = 0, d100 = 0;
	int pmi_r1, pmi_r2, pmi_r3, interlock_rc;
	u32 passed = 0, failed = 0;
	ssize_t n;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	bcm6856_pon_serdes_refresh(pon);
	(void)bcm6856_pon_bob_poll_ddm(pon);

	/* 1. nvmem_factory */
	c1 = pon->factory.nvmem_ready;

	/* 2. bob_calibration_crc */
	c2 = pon->bob.cal.valid;

	/* 3. gn28l97b_i2c_ddm */
	c3 = pon->bob.present &&
	     pon->bob.temp_mc >= -20000 && pon->bob.temp_mc <= 95000 &&
	     pon->bob.vcc_uv >= 2900000U && pon->bob.vcc_uv <= 3700000U;

	/* 4. laser_eye_safety_default */
	c4 = !pon->bob.tx_power_gpio_val &&
	     pon->bob.soft_tx_disable &&
	     !pon->bob.laser_oe &&
	     !pon->bob.laser_tx_enabled;

	/* 5. laser_interlock_reject (verifies interlock rejects dark/unarmed TX) */
	interlock_rc = bcm6856_pon_bob_check_interlocks(pon, &interlock_reason);
	c5 = (interlock_rc == -EPERM);

	/* 6. wan_top_rescal */
	c6 = pon->serdes.rescal_done;

	/* 7. wan_serdes_pmi (live read of 0x0800d0b9 / 0x0800d0b1 / 0x0800d100) */
	pmi_r1 = bcm6856_pon_pmi_read(pon, WAN_PMI_ADDR_D0B9, &d0b9);
	pmi_r2 = bcm6856_pon_pmi_read(pon, WAN_PMI_ADDR_D0B1, &d0b1);
	pmi_r3 = bcm6856_pon_pmi_read(pon, WAN_PMI_ADDR_D100, &d100);
	c7 = (pmi_r1 == 0 && pmi_r2 == 0 && pmi_r3 == 0);
	if (c7) {
		pon->serdes.pmi_ok = true;
		pon->serdes.pmi_id_d0b9 = d0b9;
		pon->serdes.pmi_id_d0b1 = d0b1;
		pon->serdes.pmi_id_d100 = d100;
	}

	/* 8. xrdp_wan_bbh */
	c8 = pon->serdes.bbh_wan_ok;

	/* 9. omci_chardev_loopback (48B baseline 0x0A) */
	c9 = bcm6856_omci_run_selftest(pon);

	/* 10. omci_extended_chardev (14B min + 78B var 0x0B) */
	c10 = bcm6856_omci_ext_run_selftest(pon);

	/* 11. oam_chardev_loopback (60B + 88B EPON CTC OAM) */
	c11 = bcm6856_oam_run_selftest(pon);

	/* 12. ploam_o7_and_cal_guard (isolated scratch state, zero HW touch) */
	c12 = bcm6856_ploam_o7_and_cal_selftest();

	passed = (u32)c1 + c2 + c3 + c4 + c5 + c6 + c7 + c8 + c9 +
		 c10 + c11 + c12;
	failed = 12U - passed;

	n = sysfs_emit(buf,
		       "1. nvmem_factory: %s (board_id=%s gpon_sn=%s)\n"
		       "2. bob_calibration_crc: %s (source=%s crc=0x%08x)\n"
		       "3. gn28l97b_i2c_ddm: %s (temp_mc=%d vcc_uv=%u)\n"
		       "4. laser_eye_safety_default: %s (gpio12=%u soft_tx_dis=%u laser_oe=%u tx_en=%u)\n"
		       "5. laser_interlock_reject: %s (rc=%d reason=%s)\n"
		       "6. wan_top_rescal: %s (rescal_status=0x%08x)\n"
		       "7. wan_serdes_pmi: %s (d0b9=0x%04x d0b1=0x%04x d100=0x%04x)\n"
		       "8. xrdp_wan_bbh: %s (bbh_tx_wan=0x%08x bbh_rx_wan=0x%08x)\n"
		       "9. omci_chardev_loopback: %s (frame_bytes=%u)\n"
		       "10. omci_extended_chardev: %s (dev_id=0x0b min=%u var=%u)\n"
		       "11. oam_chardev_loopback: %s (frames=60B,88B)\n"
		       "12. ploam_o7_and_cal_guard: %s (disable_sn=0xff/0x00/0x3f cal_ff_reject=1)\n"
		       "summary: passed=%u failed=%u total=12 result=%s\n",
		       c1 ? "PASS" : "FAIL", pon->factory.board_id, pon->factory.gpon_sn,
		       c2 ? "PASS" : "FAIL", pon->bob.cal.source, pon->bob.cal.active_crc,
		       c3 ? "PASS" : "FAIL", pon->bob.temp_mc, pon->bob.vcc_uv,
		       c4 ? "PASS" : "FAIL",
		       pon->bob.tx_power_gpio_val ? 1U : 0U,
		       pon->bob.soft_tx_disable ? 1U : 0U,
		       pon->bob.laser_oe ? 1U : 0U,
		       pon->bob.laser_tx_enabled ? 1U : 0U,
		       c5 ? "PASS" : "FAIL", interlock_rc, interlock_reason,
		       c6 ? "PASS" : "FAIL", pon->serdes.rescal_status,
		       c7 ? "PASS" : "FAIL", d0b9, d0b1, d100,
		       c8 ? "PASS" : "FAIL",
		       pon->serdes.bbh_tx_wan_0, pon->serdes.bbh_rx_wan_0,
		       c9 ? "PASS" : "FAIL", BCM6856_OMCI_FRAME_BASELINE,
		       c10 ? "PASS" : "FAIL", BCM6856_OMCI_FRAME_MIN,
		       BCM6856_OMCI_FRAME_MIN + 64U,
		       c11 ? "PASS" : "FAIL",
		       c12 ? "PASS" : "FAIL",
		       passed, failed, failed == 0 ? "PASS" : "FAIL");
	mutex_unlock(&pon->lock);
	return n;
}
static struct kobj_attribute attr_selftest = __ATTR_RO(selftest);

static ssize_t mac_status_show(struct kobject *kobj,
			       struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	struct bcm6856_mac_state *m;
	u32 llid_mask = 0, i;
	ssize_t n;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	m = &pon->mac;
	for (i = 0; i < BCM6856_MAX_LLIDS; i++) {
		if (m->llid_registered[i])
			llid_mask |= BIT(i);
	}

	n = sysfs_emit(buf,
		       "hw_active=%u\n"
		       "hw_mode=%s\n"
		       "mac_regs_safe=%u\n"
		       "rx_frame_sync=%u\n"
		       "ds_fec=%u\n"
		       "us_fec=%u\n"
		       "eqd_tq=%u\n"
		       "superframe_cnt=%u\n"
		       "local_mpcp_tq=%u\n"
		       "omci_flow=%u\n"
		       "omci_tcont=%u\n"
		       "def_flow=%u\n"
		       "def_tcont=%u\n"
		       "us_aes_enabled=%u\n"
		       "laser_inhibit_mask=0x%08x\n"
		       "loopback_active=%u\n"
		       "last_hw_lpbk_pass=%u\n"
		       "last_hw_lpbk_detail=%s\n"
		       "llid_registered_mask=0x%08x\n",
		       m->hw_active ? 1U : 0U,
		       m->hw_mode == BCM6856_PON_MODE_OFF ? "none" :
				bcm6856_pon_mode_str(m->hw_mode),
		       m->mac_regs_safe ? 1U : 0U,
		       m->rx_frame_sync ? 1U : 0U,
		       m->ds_fec_active ? 1U : 0U,
		       m->us_fec_active ? 1U : 0U,
		       m->eqd_tq,
		       m->superframe_cnt,
		       m->local_mpcp_tq,
		       m->omci_wan_flow,
		       m->omci_tcont_q,
		       m->def_wan_flow,
		       m->def_tcont_q,
		       m->us_aes_enabled ? 1U : 0U,
		       m->laser_inhibit_mask,
		       m->loopback_active ? 1U : 0U,
		       m->last_hw_lpbk_pass ? 1U : 0U,
		       m->last_hw_lpbk_detail[0] ? m->last_hw_lpbk_detail : "not_run",
		       llid_mask);
	mutex_unlock(&pon->lock);
	return n;
}
static struct kobj_attribute attr_mac_status = __ATTR_RO(mac_status);

static ssize_t mac_counters_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	struct bcm6856_mac_state *m;
	ssize_t n;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	m = &pon->mac;
	if (m->hw_active && m->mac_regs_safe) {
		if (pon_mode_is_epon(m->hw_mode))
			bcm6856_pon_epon_read_counters(pon);
		else
			bcm6856_pon_ngpon_read_counters(pon);
	}
	(void)bcm6856_xrdp_pon_get_stats(&m->bbh_rx_in, &m->bbh_rx_err,
					 &m->bbh_tx_pkt, &m->bbh_tx_drop);

	n = sysfs_emit(buf,
		       "bip_errors=%llu\n"
		       "fec_corr_bytes=%llu\n"
		       "fec_corr_cw=%llu\n"
		       "fec_uncorr_cw=%llu\n"
		       "hec_errors=%llu\n"
		       "xgem_rx_frames=%llu\n"
		       "xgem_rx_bytes=%llu\n"
		       "xgem_tx_frames=%llu\n"
		       "xgem_tx_bytes=%llu\n"
		       "epon_rx_frames=%llu\n"
		       "epon_tx_frames=%llu\n"
		       "epon_rx_crc_err=%llu\n"
		       "epon_mpcp_gates=%llu\n"
		       "epon_mpcp_reports=%llu\n"
		       "bbh_rx_in=%u\n"
		       "bbh_rx_err=%u\n"
		       "bbh_tx_pkt=%u\n"
		       "bbh_tx_drop=%u\n"
		       "irq_gpon_rx=%llu\n"
		       "irq_gpon_tx=%llu\n"
		       "irq_ngpon_rx=%llu\n"
		       "irq_ngpon_tx=%llu\n",
		       m->bip_errors,
		       m->fec_corr_bytes,
		       m->fec_corr_cw,
		       m->fec_uncorr_cw,
		       m->hec_errors,
		       m->xgem_rx_frames,
		       m->xgem_rx_bytes,
		       m->xgem_tx_frames,
		       m->xgem_tx_bytes,
		       m->epon_rx_frames,
		       m->epon_tx_frames,
		       m->epon_rx_crc_err,
		       m->epon_mpcp_gates,
		       m->epon_mpcp_reports,
		       m->bbh_rx_in,
		       m->bbh_rx_err,
		       m->bbh_tx_pkt,
		       m->bbh_tx_drop,
		       m->irq_gpon_rx_cnt,
		       m->irq_gpon_tx_cnt,
		       m->irq_ngpon_rx_cnt,
		       m->irq_ngpon_tx_cnt);
	mutex_unlock(&pon->lock);
	return n;
}
static struct kobj_attribute attr_mac_counters = __ATTR_RO(mac_counters);

static ssize_t epon_deregister_store(struct kobject *kobj,
				     struct kobj_attribute *attr,
				     const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	u8 llid_idx = 0;
	u64 epoch = 0;
	bool check_epoch = false;
	int ret;

	if (!pon)
		return -ENODEV;
	if (!count)
		return -EINVAL;

	/*
	 * Accept EITHER 9-byte binary (ch:1 + be64(epoch):8, rtl9617c compat)
	 * when byte 0 is raw binary 0..31, OR ASCII "<llid_idx> [epoch]".
	 */
	if (count == 9 && (u8)buf[0] < BCM6856_MAX_LLIDS) {
		const u8 *b = (const u8 *)buf;

		llid_idx = b[0];
		epoch = ((u64)b[1] << 56) | ((u64)b[2] << 48) |
			((u64)b[3] << 40) | ((u64)b[4] << 32) |
			((u64)b[5] << 24) | ((u64)b[6] << 16) |
			((u64)b[7] << 8)  | (u64)b[8];
		check_epoch = true;
	} else {
		char tmp[48];
		unsigned int idx_val = 0;
		unsigned long long ep_val = 0;
		int n;

		if (count >= sizeof(tmp))
			return -EINVAL;
		memcpy(tmp, buf, count);
		tmp[count] = '\0';
		n = sscanf(strim(tmp), "%u %llu", &idx_val, &ep_val);
		if (n < 1 || idx_val >= BCM6856_MAX_LLIDS)
			return -EINVAL;
		llid_idx = (u8)idx_val;
		if (n >= 2) {
			epoch = (u64)ep_val;
			check_epoch = true;
		}
	}

	mutex_lock(&pon->lock);
	ret = bcm6856_pon_epon_deregister(pon, llid_idx, epoch, check_epoch);
	mutex_unlock(&pon->lock);
	return ret ? ret : (ssize_t)count;
}
static struct kobj_attribute attr_epon_deregister = __ATTR_WO(epon_deregister);

/*
 * Dark-fiber 100% laser-OFF silicon hardware verification:
 *   1. Forces laser strictly OFF & sets PON_LASER_INH_LOOPBACK
 *   2. Configures Eagle ONU10G SerDes for target mode & verifies PMI 0xd128 PLL lock
 *   3. Initializes target MAC & verifies safe MMIO readback (zero UBUS hang)
 *   4. Enables internal MAC/SerDes loopback & proves XRDP BBH_TX_WAN DDRPD +
 *      WAN_FLUSH FPM zero-leak drain
 *   5. Verifies laser remained strictly OFF throughout & restores previous mode
 */
static ssize_t hw_selftest_show(struct kobject *kobj,
				struct kobj_attribute *attr, char *buf)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	ssize_t n;

	if (!pon)
		return -ENODEV;

	mutex_lock(&pon->lock);
	n = sysfs_emit(buf,
		       "result=%s\n"
		       "passed=%u\n"
		       "hw_mode=%s\n"
		       "mac_regs_safe=%u\n"
		       "laser_tx_enabled=%u\n"
		       "detail=%s\n",
		       pon->mac.last_hw_lpbk_pass ? "PASS" :
		       (!strcmp(pon->mac.last_hw_lpbk_detail, "not_run") ? "NOT_RUN" : "FAIL"),
		       pon->mac.last_hw_lpbk_pass ? 1U : 0U,
		       pon->mac.hw_mode == BCM6856_PON_MODE_OFF ? "none" :
				bcm6856_pon_mode_str(pon->mac.hw_mode),
		       pon->mac.mac_regs_safe ? 1U : 0U,
		       pon->bob.laser_tx_enabled ? 1U : 0U,
		       pon->mac.last_hw_lpbk_detail[0] ? pon->mac.last_hw_lpbk_detail : "not_run");
	mutex_unlock(&pon->lock);
	return n;
}

static ssize_t hw_selftest_store(struct kobject *kobj,
				 struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	struct bcm6856_pon_dev *pon = g_pon_dev;
	char tmp[32], *s;
	enum bcm6856_pon_mode test_mode = BCM6856_PON_MODE_XGPON;
	enum bcm6856_pon_mode orig_mode, orig_active;
	bool orig_hw_active, pll_ok = false, mac_ok = false, bbh_ok = false;
	bool lpbk_ok = false, laser_safe = false, pass = false;
	u16 pll0_sts = 0, pll1_sts = 0;
	u32 tx_ddr0 = 0, tx_sram0 = 0, tx_flush0 = 0, rx_cong0 = 0, rx_nosbpm0 = 0;
	u32 tx_ddr1 = 0, tx_sram1 = 0, tx_flush1 = 0, rx_cong1 = 0, rx_nosbpm1 = 0;
	u32 rx_in0 = 0, rx_err0 = 0, tx_pkt0 = 0, tx_drop0 = 0;
	u32 rx_in1 = 0, rx_err1 = 0, tx_pkt1 = 0, tx_drop1 = 0;
	u8 frame[64];
	int ret, xmit_rc = -ENODEV;

	if (!pon)
		return -ENODEV;
	if (!count || count >= sizeof(tmp))
		return -EINVAL;

	memcpy(tmp, buf, count);
	tmp[count] = '\0';
	s = strim(tmp);

	if (!strcmp(s, "1") || !strcmp(s, "run")) {
		test_mode = BCM6856_PON_MODE_AUTO; /* resolved under lock to current or xgpon */
	} else if (!strcmp(s, "xgpon")) {
		test_mode = BCM6856_PON_MODE_XGPON;
	} else if (!strcmp(s, "gpon")) {
		test_mode = BCM6856_PON_MODE_GPON;
	} else if (!strcmp(s, "epon")) {
		test_mode = BCM6856_PON_MODE_EPON;
	} else if (!strcmp(s, "epon-d10g") || !strcmp(s, "10g-epon") ||
		   !strcmp(s, "epon10g")) {
		test_mode = BCM6856_PON_MODE_EPON_D10G;
	} else if (!strcmp(s, "xgspon")) {
		return -EOPNOTSUPP;
	} else {
		return -EINVAL;
	}

	mutex_lock(&pon->lock);

	orig_mode = pon->mode;
	orig_active = pon->active_mode;
	orig_hw_active = pon->mac.hw_active;
	if (test_mode == BCM6856_PON_MODE_AUTO) {
		if (orig_active != BCM6856_PON_MODE_OFF &&
		    orig_active != BCM6856_PON_MODE_AUTO &&
		    orig_active != BCM6856_PON_MODE_XGSPON)
			test_mode = orig_active;
		else if (orig_mode != BCM6856_PON_MODE_OFF &&
			 orig_mode != BCM6856_PON_MODE_AUTO &&
			 orig_mode != BCM6856_PON_MODE_XGSPON)
			test_mode = orig_mode;
		else
			test_mode = bcm6856_pon_bob_default_mode(pon);
	}

	/* Stage 1: Strictly force laser OFF & engage PON_LASER_INH_LOOPBACK */
	pon->mac.loopback_active = true;
	bcm6856_pon_bob_force_laser_off(pon);
	bcm6856_pon_sync_laser_gate_locked(pon);
	pon_stop_hw_mac_locked(pon);
	pon->mac.loopback_active = true;
	bcm6856_pon_sync_laser_gate_locked(pon);

	/* Stage 2: Configure Eagle ONU10G SerDes & verify PMI 0xd128 PLL lock */
	ret = bcm6856_pon_serdes_configure_mode(pon, test_mode);
	bcm6856_pon_serdes_refresh(pon);
	(void)bcm6856_pon_pmi_read(pon,
				   WAN_PMI_MKADDR(WAN_PMI_LANE_PLL0,
						  WAN_PMI_REG_PLL_LOCK),
				   &pll0_sts);
	if (pon->serdes.dual_pll_mode) {
		(void)bcm6856_pon_pmi_read(pon,
					   WAN_PMI_MKADDR(WAN_PMI_LANE_PLL1,
							  WAN_PMI_REG_PLL_LOCK),
					   &pll1_sts);
		pll_ok = !ret &&
			 ((pll0_sts & WAN_PMI_PLL_LOCK_MASK) == WAN_PMI_PLL_LOCK_GOOD) &&
			 ((pll1_sts & WAN_PMI_PLL_LOCK_MASK) == WAN_PMI_PLL_LOCK_GOOD) &&
			 pon->serdes.serdes_pll_lock && pon->serdes.mac_clocked;
	} else {
		pll_ok = !ret &&
			 ((pll0_sts & WAN_PMI_PLL_LOCK_MASK) == WAN_PMI_PLL_LOCK_GOOD) &&
			 pon->serdes.serdes_pll_lock && pon->serdes.mac_clocked;
	}

	/* Stage 3: Safe MAC init + register readback + internal loopback */
	if (pll_ok) {
		if (pon_mode_is_epon(test_mode)) {
			ret = bcm6856_pon_epon_init(pon, test_mode);
			if (!ret) {
				pon->mac.hw_active = true;
				pon->mac.hw_mode = test_mode;
				pon->mac.mac_regs_safe = true;
				bcm6856_pon_epon_read_counters(pon);
				mac_ok = true;
			}
		} else {
			ret = bcm6856_pon_ngpon_init(pon, test_mode);
			if (!ret) {
				pon->mac.hw_active = true;
				pon->mac.hw_mode = test_mode;
				pon->mac.mac_regs_safe = true;
				bcm6856_pon_ngpon_read_counters(pon);
				mac_ok = true;
			}
		}
	}

	/* Stage 4: Digital loopback + XRDP BBH_TX_WAN DDRPD & WAN_FLUSH FPM zero-leak */
	if (mac_ok) {
		int lb1 = bcm6856_pon_serdes_set_dig_lpbk(pon, true);
		int lb2 = pon_mode_is_epon(test_mode) ?
			  bcm6856_pon_epon_set_loopback(pon, true) :
			  bcm6856_pon_ngpon_set_loopback(pon, true, 0);

		lpbk_ok = (lb1 == 0 && lb2 == 0);

		(void)bcm6856_xrdp_pon_get_bbh_diag(&tx_ddr0, &tx_sram0,
						    &tx_flush0, &rx_cong0,
						    &rx_nosbpm0);
		(void)bcm6856_xrdp_pon_get_stats(&rx_in0, &rx_err0,
						 &tx_pkt0, &tx_drop0);

		(void)bcm6856_xrdp_pon_cfg_flow(0, 100, 0, false, false, true);

		memset(frame, 0x5a, sizeof(frame));
		memset(&frame[0], 0xff, 6);
		memcpy(&frame[6], pon->epon_mac, ETH_ALEN);
		frame[12] = 0x88;
		frame[13] = 0xb5;	/* IEEE 802 Local Experimental EtherType */

		xmit_rc = bcm6856_xrdp_pon_xmit_raw(frame, sizeof(frame), 0, 0);
		usleep_range(1000, 2000);

		(void)bcm6856_xrdp_pon_get_bbh_diag(&tx_ddr1, &tx_sram1,
						    &tx_flush1, &rx_cong1,
						    &rx_nosbpm1);
		(void)bcm6856_xrdp_pon_get_stats(&rx_in1, &rx_err1,
						 &tx_pkt1, &tx_drop1);

		/* Drain/flush T-CONT 0 so FPM buffers return with zero leak on dark fiber */
		(void)bcm6856_xrdp_pon_flush_tcont(0);
		usleep_range(500, 1000);
		(void)bcm6856_xrdp_pon_get_bbh_diag(&tx_ddr1, &tx_sram1,
						    &tx_flush1, &rx_cong1,
						    &rx_nosbpm1);
		(void)bcm6856_xrdp_pon_get_stats(&rx_in1, &rx_err1,
						 &tx_pkt1, &tx_drop1);

		bbh_ok = (xmit_rc == 0) &&
			 ((tx_ddr1 > tx_ddr0) || (tx_pkt1 > tx_pkt0)) &&
			 (tx_drop1 == tx_drop0);

		if (pon_mode_is_epon(test_mode))
			(void)bcm6856_pon_epon_set_loopback(pon, false);
		else
			(void)bcm6856_pon_ngpon_set_loopback(pon, false, 0);
		(void)bcm6856_pon_serdes_set_dig_lpbk(pon, false);
	}

	/* Stage 5: Verify laser stayed strictly OFF and restore original mode safely */
	(void)bcm6856_pon_bob_poll_ddm(pon);
	laser_safe = !pon->bob.tx_power_gpio_val &&
		     !pon->bob.laser_oe &&
		     pon->bob.soft_tx_disable &&
		     !pon->bob.laser_tx_enabled;

	pon_stop_hw_mac_locked(pon);
	pon->mac.loopback_active = false;
	pon->mode = orig_mode;
	pon->active_mode = orig_active;
	bcm6856_pon_bob_force_laser_off(pon);
	if (pon->enabled && !pon->o7_emergency_stop &&
	    orig_mode != BCM6856_PON_MODE_OFF &&
	    orig_mode != BCM6856_PON_MODE_AUTO)
		(void)pon_activate_hw_mac_locked(pon, orig_mode);
	else if (orig_hw_active && orig_active != BCM6856_PON_MODE_OFF)
		(void)pon_activate_hw_mac_locked(pon, orig_active);
	else
		(void)bcm6856_pon_serdes_configure_mode(pon, orig_mode);
	bcm6856_pon_sync_laser_gate_locked(pon);

	pass = pll_ok && mac_ok && lpbk_ok && bbh_ok && laser_safe;
	pon->mac.last_hw_lpbk_pass = pass;
	scnprintf(pon->mac.last_hw_lpbk_detail,
		  sizeof(pon->mac.last_hw_lpbk_detail),
		  "mode=%s pll0=0x%04x pll1=0x%04x mac=%u lpbk=%u ddr_pd=+%u tx_pkt=+%u flush=+%u rx_in=+%u laser_off=%u",
		  bcm6856_pon_mode_str(test_mode), pll0_sts, pll1_sts,
		  mac_ok ? 1U : 0U, lpbk_ok ? 1U : 0U,
		  tx_ddr1 - tx_ddr0, tx_pkt1 - tx_pkt0,
		  tx_flush1 - tx_flush0, rx_in1 - rx_in0,
		  laser_safe ? 1U : 0U);

	bcm6856_pon_log_event(pon, "hw_selftest", pon->state, pon->state,
			      "%s (%s)", pass ? "PASS" : "FAIL",
			      pon->mac.last_hw_lpbk_detail);

	mutex_unlock(&pon->lock);
	return count;
}
static struct kobj_attribute attr_hw_selftest = __ATTR_RW(hw_selftest);

static struct attribute *bcm6856_pon_attrs[] = {
	&attr_enabled.attr,
	&attr_mode.attr,
	&attr_active_mode.attr,
	&attr_laser_tx_allow.attr,
	&attr_serial_number.attr,
	&attr_ploam_password.attr,
	&attr_registration_id.attr,
	&attr_epon_mac.attr,
	&attr_loid.attr,
	&attr_loid_password.attr,
	&attr_vendor_id.attr,
	&attr_equipment_id.attr,
	&attr_oam_model.attr,
	&attr_llid_count.attr,
	&attr_service_ready.attr,
	&attr_omcc_version.attr,
	&attr_omci_loopback.attr,
	&attr_oam_loopback.attr,
	&attr_datapath_ctl.attr,
	&attr_datapath.attr,
	&attr_status.attr,
	&attr_optical.attr,
	&attr_factory_identity.attr,
	&attr_serdes_status.attr,
	&attr_ploam_stats.attr,
	&attr_mac_status.attr,
	&attr_mac_counters.attr,
	&attr_epon_deregister.attr,
	&attr_hw_selftest.attr,
	&attr_selftest.attr,
	NULL,
};

static const struct attribute_group bcm6856_pon_attr_group = {
	.attrs = bcm6856_pon_attrs,
};

/* -------------------------------------------------------------------------
 * Debugfs Interface: /sys/kernel/debug/bcm6856_pon/ (6 files)
 * ------------------------------------------------------------------------- */

static int dbg_regs_show(struct seq_file *s, void *unused)
{
	struct bcm6856_pon_dev *pon = s->private;
	u32 off;

	mutex_lock(&pon->lock);
	bcm6856_pon_serdes_refresh(pon);

	seq_puts(s, "=== WAN_TOP (0x82db2000..0x82db20fc; +0x200+ QEGPHY/SGMII untouched) ===\n");
	if (pon->wan_top) {
		for (off = 0x00; off < 0x100; off += 0x10) {
			seq_printf(s, "  +0x%03x: %08x %08x %08x %08x\n",
				   off,
				   readl(pon->wan_top + off + 0x0),
				   readl(pon->wan_top + off + 0x4),
				   readl(pon->wan_top + off + 0x8),
				   readl(pon->wan_top + off + 0xc));
		}
	}

	seq_puts(s, "\n=== Clock-Guarded PON MAC Windows (UBUS Stall Protection) ===\n");
	if (pon->serdes.mac_clocked && pon->serdes.serdes_pll_lock &&
	    pon->mac.hw_active && pon->mac.mac_regs_safe) {
		if (pon->mac.hw_mode == BCM6856_PON_MODE_GPON &&
		    pon->gpon_tx && pon->gpon_rx) {
			seq_printf(s, "  GPON_TX  (0x82db0000): %08x %08x %08x %08x\n",
				   readl(pon->gpon_tx + 0x0), readl(pon->gpon_tx + 0x4),
				   readl(pon->gpon_tx + 0x8), readl(pon->gpon_tx + 0xc));
			seq_printf(s, "  GPON_RX  (0x82db1000): %08x %08x %08x %08x\n",
				   readl(pon->gpon_rx + 0x0), readl(pon->gpon_rx + 0x4),
				   readl(pon->gpon_rx + 0x8), readl(pon->gpon_rx + 0xc));
		} else if (pon->mac.hw_mode == BCM6856_PON_MODE_XGPON && pon->ngpon) {
			seq_printf(s, "  NGPON    (0x82db4000): %08x %08x %08x %08x\n",
				   readl(pon->ngpon + 0x0), readl(pon->ngpon + 0x4),
				   readl(pon->ngpon + 0x8), readl(pon->ngpon + 0xc));
		} else if (pon_mode_is_epon(pon->mac.hw_mode) && pon->epon_top) {
			seq_printf(s, "  EPON_TOP (0x82dac000): %08x %08x %08x %08x\n",
				   readl(pon->epon_top + 0x0), readl(pon->epon_top + 0x4),
				   readl(pon->epon_top + 0x8), readl(pon->epon_top + 0xc));
		}
	} else {
		seq_printf(s, "  GATED (hw_active=%u mac_regs_safe=%u mac_clocked=%u serdes_pll_lock=%u; skipping 0x82db0000/1000/4000/0x82dac000)\n",
			   pon->mac.hw_active ? 1U : 0U,
			   pon->mac.mac_regs_safe ? 1U : 0U,
			   pon->serdes.mac_clocked ? 1U : 0U,
			   pon->serdes.serdes_pll_lock ? 1U : 0U);
	}
	mutex_unlock(&pon->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dbg_regs);

static int dbg_serdes_show(struct seq_file *s, void *unused)
{
	struct bcm6856_pon_dev *pon = s->private;
	static const u32 pmi_addrs[] = {
		WAN_PMI_ADDR_D0B9, WAN_PMI_ADDR_D0B1, WAN_PMI_ADDR_D100,
		0x0800d0b0U, 0x0800d0b8U, 0x0800d104U,
	};
	int i;

	mutex_lock(&pon->lock);
	bcm6856_pon_serdes_refresh(pon);

	seq_printf(s, "RESCAL_CFG      (+0x034): 0x%08x\n",
		   pon->wan_top ? readl(pon->wan_top + WAN_TOP_RESCAL_CFG) : 0);
	seq_printf(s, "RESCAL_STATUS_0 (+0x038): 0x%08x (done=%u valid=%u)\n",
		   pon->serdes.rescal_status,
		   pon->serdes.rescal_done ? 1U : 0U,
		   !!(pon->serdes.rescal_status & WAN_RESCAL_STATUS_0_VALID));
	seq_printf(s, "MISC_0          (+0x040): 0x%08x\n", pon->serdes.misc_0);
	seq_printf(s, "MISC_1          (+0x044): 0x%08x\n", pon->serdes.misc_1);
	seq_printf(s, "MISC_2          (+0x048): 0x%08x\n", pon->serdes.misc_2);
	seq_printf(s, "MISC_3          (+0x04c): 0x%08x (laser_oe=%u)\n",
		   pon->serdes.misc_3, !!(pon->serdes.misc_3 & WAN_MISC_3_LASER_OE));
	seq_printf(s, "PLL_CTL         (+0x050): 0x%08x\n", pon->serdes.pll_ctl);
	seq_printf(s, "SERDES_STATUS   (+0x094): 0x%08x (pll0=%u pll1=%u rx_clk=%u tx_clk=%u rx_lock=%u sig_det=%u)\n",
		   pon->serdes.serdes_status_0,
		   !!(pon->serdes.serdes_status_0 & WAN_SERDES_STS_PLL0_LOCK),
		   !!(pon->serdes.serdes_status_0 & WAN_SERDES_STS_PLL1_LOCK),
		   pon->serdes.rx_clk_valid ? 1U : 0U,
		   pon->serdes.tx_clk_valid ? 1U : 0U,
		   !!(pon->serdes.serdes_status_0 & WAN_SERDES_STS_RX_LOCK),
		   !!(pon->serdes.serdes_status_0 & WAN_SERDES_STS_SIG_DET));
	seq_printf(s, "GPON_GEARBOX_0  (+0x004): 0x%08x  STATUS (+0x098): 0x%08x\n",
		   pon->serdes.gpon_gearbox_0, pon->serdes.gpon_gearbox_status);
	seq_printf(s, "NGPON_RX_CTL_0  (+0x0bc): 0x%08x  TX_CTL (+0x0cc): 0x%08x  STS (+0x0d0): 0x%08x\n",
		   pon->serdes.ngpon_rx_ctl_0, pon->serdes.ngpon_tx_ctl,
		   pon->serdes.ngpon_status);
	seq_printf(s, "TEN_G_GEARBOX   (+0x0d4): 0x%08x\n", pon->serdes.ten_g_gearbox);

	seq_puts(s, "\nPMI Bus Reads (WAN_TOP +0x5c..+0x68):\n");
	for (i = 0; i < ARRAY_SIZE(pmi_addrs); i++) {
		u16 val = 0;
		int ret = bcm6856_pon_pmi_read(pon, pmi_addrs[i], &val);

		if (!ret)
			seq_printf(s, "  0x%08x -> 0x%04x (ack=1)\n",
				   pmi_addrs[i], val);
		else
			seq_printf(s, "  0x%08x -> ERR (%d)\n",
				   pmi_addrs[i], ret);
	}
	mutex_unlock(&pon->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dbg_serdes);

static int dbg_ddm_raw_show(struct seq_file *s, void *unused)
{
	struct bcm6856_pon_dev *pon = s->private;
	int i;

	mutex_lock(&pon->lock);
	(void)bcm6856_pon_bob_poll_ddm(pon);

	seq_printf(s, "%s I2C0 addr=0x%02x present=%u calibrated=%u cal_src=%s crc=0x%08x\n",
		   bcm6856_pon_bob_cal_name(&pon->bob.cal),
		   pon->bob.addr, pon->bob.present ? 1U : 0U,
		   pon->bob.calibrated ? 1U : 0U,
		   pon->bob.cal.source, pon->bob.cal.active_crc);
	seq_printf(s, "temp=%d mC  vcc=%u uV  bias=%u uA  tx=%u (0.1uW) / %d mdBm  rx=%u (0.1uW) / %d mdBm\n",
		   pon->bob.temp_mc, pon->bob.vcc_uv, pon->bob.tx_bias_ua,
		   pon->bob.tx_power_0p1uw, pon->bob.tx_power_mdbm,
		   pon->bob.rx_power_0p1uw, pon->bob.rx_power_mdbm);

	seq_puts(s, "\nA2h Page 0x00 [0x60..0x7F]:");
	for (i = 0; i < 32; i++) {
		if ((i & 0xf) == 0)
			seq_printf(s, "\n  0x%02x:", 0x60 + i);
		seq_printf(s, " %02x", pon->bob.ddm_raw[i]);
	}
	seq_puts(s, "\n\nA2h Page 0x80 [0x80..0x8F]:\n  0x80:");
	for (i = 0; i < 16; i++)
		seq_printf(s, " %02x", pon->bob.p80_raw[i]);
	seq_puts(s, "\n");

	mutex_unlock(&pon->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dbg_ddm_raw);

static int dbg_ploam_log_show(struct seq_file *s, void *unused)
{
	struct bcm6856_pon_dev *pon = s->private;
	u32 start, i;

	mutex_lock(&pon->lock);
	seq_printf(s, "events=%u state=%s transitions=%llu safety_trips=%llu\n",
		   pon->ploam_log_count,
		   bcm6856_pon_state_code(pon->state),
		   pon->state_transitions, pon->safety_trips);

	if (pon->ploam_log_count < BCM6856_PLOAM_LOG_SIZE)
		start = 0;
	else
		start = pon->ploam_log_head;

	for (i = 0; i < pon->ploam_log_count; i++) {
		u32 idx = (start + i) % BCM6856_PLOAM_LOG_SIZE;
		struct bcm6856_ploam_event *ev = &pon->ploam_log[idx];

		seq_printf(s, "[%llu.%06llu] %-10s %s->%s %s\n",
			   ev->ts_ns / 1000000000ULL,
			   (ev->ts_ns % 1000000000ULL) / 1000ULL,
			   ev->type,
			   bcm6856_pon_state_code(ev->old_state),
			   bcm6856_pon_state_code(ev->new_state),
			   ev->detail);
	}
	mutex_unlock(&pon->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dbg_ploam_log);

static int dbg_gem_tcont_show(struct seq_file *s, void *unused)
{
	struct bcm6856_pon_dev *pon = s->private;
	u32 i, n_tcont = 0, n_gem = 0, n_vlan = 0;

	mutex_lock(&pon->lock);
	seq_printf(s, "deferred_alloc_count=%u\n\n=== T-CONT Table ===\n",
		   pon->deferred_alloc_count);
	for (i = 0; i < BCM6856_MAX_TCONTS; i++) {
		if (!pon->tconts[i].active)
			continue;
		seq_printf(s, "  tcont[%u]: alloc_id=%u queue=%u\n",
			   i, pon->tconts[i].alloc_id, pon->tconts[i].queue_id);
		n_tcont++;
	}
	if (!n_tcont)
		seq_puts(s, "  (none active)\n");

	seq_puts(s, "\n=== GEM Port Table ===\n");
	for (i = 0; i < BCM6856_MAX_GEMS; i++) {
		if (!pon->gems[i].active)
			continue;
		seq_printf(s, "  gem[%u]: gem_id=%u alloc_id=%u dir=%u enc=%u mcast=%u pending=%u rx=%llu tx=%llu\n",
			   i, pon->gems[i].gem_id, pon->gems[i].alloc_id,
			   pon->gems[i].dir,
			   pon->gems[i].encrypted ? 1U : 0U,
			   pon->gems[i].multicast ? 1U : 0U,
			   pon->gems[i].pending_alloc ? 1U : 0U,
			   pon->gems[i].rx_packets, pon->gems[i].tx_packets);
		n_gem++;
	}
	if (!n_gem)
		seq_puts(s, "  (none active)\n");

	seq_puts(s, "\n=== VLAN Rule Table ===\n");
	for (i = 0; i < BCM6856_MAX_VLAN_RULES; i++) {
		if (!pon->vlan_rules[i].active)
			continue;
		seq_printf(s, "  vlan[%u]: gem_id=%u outer_vid=%u inner_vid=%u op=%u\n",
			   i, pon->vlan_rules[i].gem_id,
			   pon->vlan_rules[i].outer_vid,
			   pon->vlan_rules[i].inner_vid,
			   pon->vlan_rules[i].op);
		n_vlan++;
	}
	if (!n_vlan)
		seq_puts(s, "  (none active)\n");
	mutex_unlock(&pon->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dbg_gem_tcont);

static int dbg_xrdp_wan_show(struct seq_file *s, void *unused)
{
	struct bcm6856_pon_dev *pon = s->private;
	u32 off, bpcm_caps = 0, bpcm_cfg = 0;

	mutex_lock(&pon->lock);
	seq_puts(s, "=== BPCM PMB_ADDR_WAN (0x1013, read-only) ===\n");
	if (!bcm6856_xrdp_bpcm_read(BCM6856_BPCM_DEV_WAN, 1, &bpcm_caps) &&
	    !bcm6856_xrdp_bpcm_read(BCM6856_BPCM_DEV_WAN,
				    BCM6856_BPCM_WAN_CFG_REG, &bpcm_cfg)) {
		seq_printf(s, "  caps=0x%08x reg0x10=0x%08x (sgmiiplus2_bit5=%u)\n",
			   bpcm_caps, bpcm_cfg,
			   !!(bpcm_cfg & BCM6856_BPCM_WAN_SGMII_BIT));
	} else {
		seq_puts(s, "  BPCM unavailable\n");
	}

	seq_puts(s, "\n=== BBH_TX_WAN (0x82d92000, first 0x80 bytes) ===\n");
	if (pon->bbh_tx_wan) {
		for (off = 0; off < 0x80; off += 0x10)
			seq_printf(s, "  +0x%03x: %08x %08x %08x %08x\n", off,
				   readl(pon->bbh_tx_wan + off + 0x0),
				   readl(pon->bbh_tx_wan + off + 0x4),
				   readl(pon->bbh_tx_wan + off + 0x8),
				   readl(pon->bbh_tx_wan + off + 0xc));
	}

	seq_puts(s, "\n=== BBH_RX_WAN (0x82d95800, first 0x80 bytes) ===\n");
	if (pon->bbh_rx_wan) {
		for (off = 0; off < 0x80; off += 0x10)
			seq_printf(s, "  +0x%03x: %08x %08x %08x %08x\n", off,
				   readl(pon->bbh_rx_wan + off + 0x0),
				   readl(pon->bbh_rx_wan + off + 0x4),
				   readl(pon->bbh_rx_wan + off + 0x8),
				   readl(pon->bbh_rx_wan + off + 0xc));
	}
	mutex_unlock(&pon->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dbg_xrdp_wan);

/* -------------------------------------------------------------------------
 * Platform Driver Probe / Remove
 * ------------------------------------------------------------------------- */

static void __iomem *pon_map_named(struct platform_device *pdev,
				   const char *name, size_t max_size)
{
	struct resource *res;
	resource_size_t sz;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return NULL;

	sz = resource_size(res);
	if (max_size && sz > max_size)
		sz = max_size;

	/*
	 * MUST use devm_ioremap() rather than devm_platform_ioremap_resource()
	 * because bcm6856_xrdp already maps 0x82d00000..0x82dfffff via devm_ioremap().
	 */
	return devm_ioremap(&pdev->dev, res->start, sz);
}

static void pon_request_optional_irq(struct platform_device *pdev,
				     struct bcm6856_pon_dev *pon,
				     const char *name, int *irq_out)
{
	int irq, ret;

	irq = platform_get_irq_byname_optional(pdev, name);
	*irq_out = irq;
	if (irq <= 0)
		return;

	ret = devm_request_irq(&pdev->dev, irq, bcm6856_pon_ngpon_irq_handler,
			       IRQF_SHARED, name, pon);
	if (ret) {
		dev_warn(&pdev->dev, "failed to request optional IRQ %s (%d): %d\n",
			 name, irq, ret);
		*irq_out = -1;
	}
}

static int bcm6856_pon_probe(struct platform_device *pdev)
{
	struct bcm6856_pon_dev *pon;
	struct device_node *np = pdev->dev.of_node;
	int ret;

	pon = kzalloc(sizeof(*pon), GFP_KERNEL);
	if (!pon)
		return -ENOMEM;

	kref_init(&pon->refcount);
	pon->dev = &pdev->dev;
	pon->pdev = pdev;
	mutex_init(&pon->lock);
	mutex_init(&pon->serdes_lock);
	spin_lock_init(&pon->omci_lock);
	spin_lock_init(&pon->oam_lock);
	spin_lock_init(&pon->ploam_rx_lock);
	atomic_set(&pon->mac_irq_pending, 0);
	init_waitqueue_head(&pon->omci_rx_wait);
	init_waitqueue_head(&pon->oam_rx_wait);
	INIT_WORK(&pon->mac_irq_work, bcm6856_pon_mac_irq_work_fn);
	INIT_DELAYED_WORK(&pon->watchdog_work, bcm6856_pon_watchdog_work);
	INIT_DELAYED_WORK(&pon->epon_poll_work, bcm6856_pon_epon_poll_work_fn);

	/* Reset module-level MPCP softirq queue cleanly */
	g_mpcp_rx_head = 0;
	g_mpcp_rx_tail = 0;
	g_mpcp_rx_count = 0;

	/* Strict safe boot defaults */
	pon->enabled = true;
	pon->mode = BCM6856_PON_MODE_AUTO;
	pon->active_mode = BCM6856_PON_MODE_OFF;
	pon->state = PON_STATE_O1;
	pon->onu_id = 0xffffU;
	pon->lof = true;
	pon->tdma_ready = false;
	pon->laser_tx_allow = false;
	pon->service_ready = false;
	pon->o7_emergency_stop = false;
	pon->omcc_version = 0xa0;
	pon->llid_count = 1;
	pon->mac.hw_mode = BCM6856_PON_MODE_OFF;
	pon->mac.omci_wan_flow = BCM6856_OMCI_DEFAULT_FLOW;
	pon->mac.omci_tcont_q = BCM6856_OMCI_NGPON_TCONT;
	pon->mac.laser_inhibit_mask = PON_LASER_INH_USER_DIS;
	strscpy(pon->mac.last_hw_lpbk_detail, "not_run",
		sizeof(pon->mac.last_hw_lpbk_detail));
	strscpy(pon->vendor_id, "TYGC", sizeof(pon->vendor_id));
	strscpy(pon->equipment_id, "TEWA-1108V", sizeof(pon->equipment_id));
	strscpy(pon->oam_model, "TEWA-1108V", sizeof(pon->oam_model));
	strscpy(pon->laser_interlock_reason, "boot_safe_off",
		sizeof(pon->laser_interlock_reason));

	pon->lbe_pin = BCM6856_PIN_LBE_DEFAULT;
	pon->lbe_func = BCM6856_PIN_LBE_FUNC_DEF;
	pon->rogue_pin = BCM6856_PIN_ROGUE_DEFAULT;
	pon->rogue_func = BCM6856_PIN_ROGUE_FUNC_DEF;
	of_property_read_u32(np, "brcm,lbe-pin", &pon->lbe_pin);
	of_property_read_u32(np, "brcm,lbe-func", &pon->lbe_func);
	pon->lbe_active_low = of_property_read_bool(np, "brcm,lbe-active-low");
	of_property_read_u32(np, "brcm,rogue-pin", &pon->rogue_pin);
	of_property_read_u32(np, "brcm,rogue-func", &pon->rogue_func);

	/* 1. Load factory NVMEM identity FIRST (cleanly defers if ubi_factory pending) */
	ret = bcm6856_pon_load_factory_nvmem(pon);
	if (ret)
		goto err_put;

	/* 2. Map MMIO sub-windows via devm_ioremap(); cap WAN_TOP strictly to 0x200! */
	pon->wan_top = pon_map_named(pdev, "wan_top", WAN_TOP_WINDOW_SIZE);
	if (!pon->wan_top) {
		dev_err(&pdev->dev, "failed to map required wan_top (0x82db2000)\n");
		ret = -ENOMEM;
		goto err_put;
	}
	pon->bbh_tx_wan = pon_map_named(pdev, "bbh_tx_wan", 0);
	pon->bbh_rx_wan = pon_map_named(pdev, "bbh_rx_wan", 0);
	pon->gpon_tx = pon_map_named(pdev, "gpon_tx", 0);
	pon->gpon_rx = pon_map_named(pdev, "gpon_rx", 0);
	pon->ngpon = pon_map_named(pdev, "ngpon", 0);
	pon->epon_top = pon_map_named(pdev, "epon_top", 0);

	/* 3. Initialize GN28L97B optical BoB (defers cleanly if i2c0 pending; forces laser OFF!) */
	ret = bcm6856_pon_bob_init(pon);
	if (ret)
		goto err_put;

	/* 4. Initialize WAN_TOP RESCAL, 50MHz PLL, staged MISC_2, and Eagle ONU10G PMI */
	ret = bcm6856_pon_serdes_init(pon);
	if (ret)
		goto err_bob;

	/* 5. Allocate kref-managed OMCI & OAM RX rings (vmalloc-backed on fragmentation) */
	pon->omci_rx = kvzalloc(sizeof(*pon->omci_rx), GFP_KERNEL);
	if (!pon->omci_rx) {
		ret = -ENOMEM;
		goto err_bob;
	}

	pon->oam_rx_ring = kvzalloc(sizeof(*pon->oam_rx_ring), GFP_KERNEL);
	if (!pon->oam_rx_ring) {
		ret = -ENOMEM;
		goto err_bob;
	}

	platform_set_drvdata(pdev, pon);
	g_pon_dev = pon;

	/* 6. Request optional GIC SPI IRQs (GPON 98/99, NGPON 105/106/107) */
	pon_request_optional_irq(pdev, pon, "gpon_tx", &pon->irq_gpon_tx);
	pon_request_optional_irq(pdev, pon, "gpon_rx", &pon->irq_gpon_rx);
	pon_request_optional_irq(pdev, pon, "ngpon_tx_0", &pon->irq_ngpon_tx0);
	pon_request_optional_irq(pdev, pon, "ngpon_tx_1", &pon->irq_ngpon_tx1);
	pon_request_optional_irq(pdev, pon, "ngpon_rx", &pon->irq_ngpon_rx);

	/* 7. Register XRDP PON WAN callbacks (OMCI / PLOAM / EPON OAM & MPCP) */
	pon->xrdp_ops.owner = THIS_MODULE;
	pon->xrdp_ops.rx_omci = pon_xrdp_rx_omci;
	pon->xrdp_ops.rx_ploam = pon_xrdp_rx_ploam;
	pon->xrdp_ops.rx_oam = pon_xrdp_rx_oam;
	pon->xrdp_ops.ctx = pon;
	ret = bcm6856_xrdp_register_pon_ops(&pon->xrdp_ops);
	if (!ret)
		pon->xrdp_registered = true;
	else
		dev_warn(&pdev->dev, "XRDP PON ops registration returned %d\n", ret);

	/* 8. Register reboot notifier for guaranteed laser cutoff on shutdown/reboot */
	pon->reboot_nb.notifier_call = bcm6856_pon_reboot_cb;
	register_reboot_notifier(&pon->reboot_nb);

	/* 9. Create /sys/kernel/bcm6856_pon/ */
	pon->sysfs_kobj = kobject_create_and_add("bcm6856_pon", kernel_kobj);
	if (pon->sysfs_kobj) {
		ret = sysfs_create_group(pon->sysfs_kobj, &bcm6856_pon_attr_group);
		if (ret) {
			dev_warn(&pdev->dev, "sysfs group creation failed: %d\n", ret);
			kobject_put(pon->sysfs_kobj);
			pon->sysfs_kobj = NULL;
		}
	}

	/* 10. Create /sys/kernel/debug/bcm6856_pon/ */
	pon->debugfs_dir = debugfs_create_dir("bcm6856_pon", NULL);
	if (!IS_ERR_OR_NULL(pon->debugfs_dir)) {
		debugfs_create_file("regs", 0444, pon->debugfs_dir, pon, &dbg_regs_fops);
		debugfs_create_file("serdes", 0444, pon->debugfs_dir, pon, &dbg_serdes_fops);
		debugfs_create_file("ddm_raw", 0444, pon->debugfs_dir, pon, &dbg_ddm_raw_fops);
		debugfs_create_file("ploam_log", 0444, pon->debugfs_dir, pon, &dbg_ploam_log_fops);
		debugfs_create_file("gem_tcont", 0444, pon->debugfs_dir, pon, &dbg_gem_tcont_fops);
		debugfs_create_file("xrdp_wan", 0444, pon->debugfs_dir, pon, &dbg_xrdp_wan_fops);
	}

	/* Initial state evaluation */
	mutex_lock(&pon->lock);
	bcm6856_pon_log_event(pon, "init", PON_STATE_O1, PON_STATE_O1,
			      "probe ok (cal=%s crc=0x%08x xrdp=%u laser=OFF)",
			      pon->bob.cal.source, pon->bob.cal.active_crc,
			      pon->xrdp_registered ? 1U : 0U);
	bcm6856_pon_update_state_locked(pon);
	mutex_unlock(&pon->lock);

	/* 11. Register /dev/bcm6856_{omci,oam} chardevs at very end after all fallible steps */
	pon->omci_misc.minor = MISC_DYNAMIC_MINOR;
	pon->omci_misc.name = "bcm6856_omci";
	pon->omci_misc.fops = &bcm6856_omci_fops;
	pon->omci_misc.mode = 0660;
	ret = misc_register(&pon->omci_misc);
	if (ret) {
		dev_err(&pdev->dev, "failed to register /dev/bcm6856_omci: %d\n", ret);
		goto err_full;
	}
	pon->omci_registered = true;

	pon->oam_misc.minor = MISC_DYNAMIC_MINOR;
	pon->oam_misc.name = "bcm6856_oam";
	pon->oam_misc.fops = &bcm6856_oam_fops;
	pon->oam_misc.mode = 0660;
	ret = misc_register(&pon->oam_misc);
	if (ret) {
		dev_err(&pdev->dev, "failed to register /dev/bcm6856_oam: %d\n", ret);
		misc_deregister(&pon->omci_misc);
		pon->omci_registered = false;
		goto err_full;
	}
	pon->oam_registered = true;

	schedule_delayed_work(&pon->watchdog_work, HZ);

	dev_info(&pdev->dev,
		 "BCM6856 pure-source PON MAC driver ready (board=%s sn=%s cal=%s/%d xrdp=%u laser=OFF)\n",
		 pon->factory.board_id, pon->serial_number,
		 pon->bob.cal.source, pon->bob.calibrated ? 1 : 0,
		 pon->xrdp_registered ? 1U : 0U);
	return 0;

err_full:
	WRITE_ONCE(pon->stopping, true);
	smp_wmb();
	debugfs_remove_recursive(pon->debugfs_dir);
	pon->debugfs_dir = NULL;
	if (pon->sysfs_kobj) {
		sysfs_remove_group(pon->sysfs_kobj, &bcm6856_pon_attr_group);
		kobject_put(pon->sysfs_kobj);
		pon->sysfs_kobj = NULL;
	}
	unregister_reboot_notifier(&pon->reboot_nb);
	if (pon->xrdp_registered) {
		bcm6856_xrdp_unregister_pon_ops();
		pon->xrdp_registered = false;
	}
	mutex_lock(&pon->lock);
	pon_stop_hw_mac_locked(pon);
	bcm6856_pon_bob_force_laser_off(pon);
	mutex_unlock(&pon->lock);
	pon_free_all_irqs(pon);
	cancel_delayed_work_sync(&pon->epon_poll_work);
	cancel_work_sync(&pon->mac_irq_work);
	if (g_pon_dev == pon)
		g_pon_dev = NULL;
	platform_set_drvdata(pdev, NULL);
err_bob:
	bcm6856_pon_bob_remove(pon);
err_put:
	kref_put(&pon->refcount, bcm6856_pon_dev_release);
	return ret;
}

static void bcm6856_pon_remove(struct platform_device *pdev)
{
	struct bcm6856_pon_dev *pon = platform_get_drvdata(pdev);

	if (!pon)
		return;

	/*
	 * 5-Stage Safe Teardown (prevents IRQ/workqueue/chardev UAF & guarantees laser OFF):
	 *   Stage 1: Set stopping + PON_LASER_INH_SHUTDOWN + force laser OFF
	 *   Stage 2: Remove sysfs/debugfs so userspace cannot re-arm laser
	 *   Stage 3: Unregister XRDP ops + reboot notifier, stop MACs, free IRQs, cancel works
	 *   Stage 4: Deregister /dev/bcm6856_{omci,oam} chardevs
	 *   Stage 5: Release BoB I2C adapter & drop driver kref
	 */
	WRITE_ONCE(pon->stopping, true);
	smp_wmb();
	wake_up_all(&pon->omci_rx_wait);
	wake_up_all(&pon->oam_rx_wait);

	mutex_lock(&pon->lock);
	pon->mac.laser_inhibit_mask |= PON_LASER_INH_SHUTDOWN;
	bcm6856_pon_bob_force_laser_off(pon);
	mutex_unlock(&pon->lock);

	debugfs_remove_recursive(pon->debugfs_dir);
	pon->debugfs_dir = NULL;
	if (pon->sysfs_kobj) {
		sysfs_remove_group(pon->sysfs_kobj, &bcm6856_pon_attr_group);
		kobject_put(pon->sysfs_kobj);
		pon->sysfs_kobj = NULL;
	}
	if (g_pon_dev == pon)
		g_pon_dev = NULL;

	unregister_reboot_notifier(&pon->reboot_nb);
	if (pon->xrdp_registered) {
		bcm6856_xrdp_unregister_pon_ops();
		pon->xrdp_registered = false;
	}

	mutex_lock(&pon->lock);
	pon_stop_hw_mac_locked(pon);
	bcm6856_pon_bob_force_laser_off(pon);
	mutex_unlock(&pon->lock);

	pon_free_all_irqs(pon);
	cancel_delayed_work_sync(&pon->watchdog_work);
	cancel_delayed_work_sync(&pon->epon_poll_work);
	cancel_work_sync(&pon->mac_irq_work);

	if (pon->oam_registered) {
		misc_deregister(&pon->oam_misc);
		pon->oam_registered = false;
	}

	if (pon->omci_registered) {
		misc_deregister(&pon->omci_misc);
		pon->omci_registered = false;
	}

	bcm6856_pon_bob_remove(pon);
	platform_set_drvdata(pdev, NULL);
	kref_put(&pon->refcount, bcm6856_pon_dev_release);
}

static void bcm6856_pon_shutdown(struct platform_device *pdev)
{
	struct bcm6856_pon_dev *pon = platform_get_drvdata(pdev);

	if (!pon)
		return;

	WRITE_ONCE(pon->stopping, true);
	smp_wmb();
	wake_up_all(&pon->omci_rx_wait);
	wake_up_all(&pon->oam_rx_wait);

	if (pon->xrdp_registered) {
		bcm6856_xrdp_unregister_pon_ops();
		pon->xrdp_registered = false;
	}

	cancel_delayed_work_sync(&pon->watchdog_work);
	cancel_delayed_work_sync(&pon->epon_poll_work);
	pon_sync_all_irqs(pon);
	cancel_work_sync(&pon->mac_irq_work);

	mutex_lock(&pon->lock);
	if (pon->mac.hw_active && pon_mode_is_epon(pon->mac.hw_mode) &&
	    pon->mac.mac_regs_safe)
		(void)bcm6856_pon_epon_deregister(pon, 0, 0, false);
	pon_stop_hw_mac_locked(pon);
	pon->mac.laser_inhibit_mask |= PON_LASER_INH_SHUTDOWN;
	bcm6856_pon_bob_force_laser_off(pon);
	mutex_unlock(&pon->lock);

	dev_info(&pdev->dev, "platform shutdown: MAC stopped & laser forced OFF\n");
}

static const struct of_device_id bcm6856_pon_of_match[] = {
	{ .compatible = "brcm,bcm6856-pon" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, bcm6856_pon_of_match);

static struct platform_driver bcm6856_pon_driver = {
	.probe		= bcm6856_pon_probe,
	.remove		= bcm6856_pon_remove,
	.shutdown	= bcm6856_pon_shutdown,
	.driver	= {
		.name			= BCM6856_PON_DRV_NAME,
		.of_match_table		= bcm6856_pon_of_match,
		.suppress_bind_attrs	= true,
	},
};

module_platform_driver(bcm6856_pon_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Broadcom BCM685xx OpenWrt Contributors");
MODULE_DESCRIPTION("Broadcom BCM685xx Pure-Source 10G PON, WAN SerDes, GN28L97B BoB & OMCI Driver");
MODULE_VERSION(BCM6856_PON_DRV_VERSION);
