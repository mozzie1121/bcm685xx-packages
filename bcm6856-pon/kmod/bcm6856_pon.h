/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Broadcom BCM68560_B1 (Tianyi TEWA-1108V) pure-source 10G PON MAC,
 * Eagle ONU10G SerDes, Semtech GN28L97B BoB transceiver, XRDP WAN datapath,
 * and OMCI/OAM chardev kernel driver.
 *
 * ZERO proprietary binary blobs and ZERO embedded calibration tables.
 * All 4 physically supported PON modes (XG-PON1 10G/2.5G, 10G-EPON Asym 10G/1G,
 * GPON 2.5G/1.25G, 1G-EPON) initialize Eagle ONU10G 100% via pure PMI Clause-45
 * register writes (zero uCode, zero PRAM).
 */

#ifndef __BCM6856_PON_H__
#define __BCM6856_PON_H__

#include <linux/atomic.h>
#include <linux/bcm6856_xrdp_offload.h>
#include <linux/debugfs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kobject.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define BCM6856_PON_DRV_NAME		"bcm6856_pon"
#define BCM6856_PON_DRV_VERSION		"2.0.0"

/* -------------------------------------------------------------------------
 * WAN_TOP MMIO window (0x82db2000, size 0x200 — strictly +0x000..+0x1ff!)
 * NEVER access >= +0x200 (QEGPHY 0x82db2200 / SGMIIPLUS2 0x82db2280).
 * ------------------------------------------------------------------------- */
#define WAN_TOP_WINDOW_SIZE		0x200U

#define WAN_TOP_SCRATCH			0x000U
#define WAN_TOP_GPON_GEARBOX_0		0x004U
#define WAN_TOP_GPON_GEARBOX_PAT1	0x008U
#define WAN_TOP_GPON_GEARBOX_PAT2	0x00cU
#define WAN_TOP_GPON_GEARBOX_2		0x010U
#define WAN_TOP_EARLY_TXEN_CFG		0x030U
#define WAN_TOP_RESCAL_CFG		0x034U
#define WAN_TOP_RESCAL_STATUS_0		0x038U
#define WAN_TOP_RESCAL_STATUS_1		0x03cU
#define WAN_TOP_MISC_0			0x040U
#define WAN_TOP_MISC_1			0x044U
#define WAN_TOP_MISC_2			0x048U
#define WAN_TOP_MISC_3			0x04cU
#define WAN_TOP_SERDES_PLL_CTL		0x050U
#define WAN_TOP_SERDES_TEMP_CTL		0x054U
#define WAN_TOP_SERDES_PRAM_CTL		0x058U
#define WAN_TOP_PMI_LP_0		0x05cU
#define WAN_TOP_PMI_LP_1		0x060U
#define WAN_TOP_PMI_LP_2		0x064U
#define WAN_TOP_PMI_LP_3		0x068U
#define WAN_TOP_TOD_CONFIG_0		0x06cU
#define WAN_TOP_SERDES_STATUS		0x094U
#define WAN_TOP_GPON_GEARBOX_STATUS	0x098U
#define WAN_TOP_FORCE_LBE_CTRL		0x09cU
#define WAN_TOP_SERDES_OVERSAMPLE_CTRL	0x0b8U
#define WAN_TOP_NGPON_GBOX_RX_CTL_0	0x0bcU
#define WAN_TOP_NGPON_GBOX_RX_CTL_1	0x0c0U
#define WAN_TOP_NGPON_GBOX_RX_CTL_2	0x0c4U
#define WAN_TOP_NGPON_GBOX_RX_CTL_3	0x0c8U
#define WAN_TOP_NGPON_GBOX_TX_CTL	0x0ccU
#define WAN_TOP_NGPON_GBOX_STATUS	0x0d0U
#define WAN_TOP_TEN_G_GEARBOX		0x0d4U

/* RESCAL bits */
#define WAN_RESCAL_CFG_PWRDN		BIT(13)
#define WAN_RESCAL_CFG_DIAG_ON		BIT(14)
#define WAN_RESCAL_CFG_RSTB		BIT(15)
#define WAN_RESCAL_STATUS_0_VALID	BIT(0)
#define WAN_RESCAL_STATUS_0_DONE	BIT(26)

/* MISC_0 bits */
#define WAN_MISC_0_REFIN_EN		BIT(1)
#define WAN_MISC_0_REFOUT_EN		BIT(2)
#define WAN_MISC_0_EPON_RX_WIDTH_2G	BIT(11)

/* MISC_2 bits (Eagle ONU10G SerDes reset, OSR & clock divider controls) */
#define WAN_MISC_2_PMD_RX_MODE		BIT(0)
#define WAN_MISC_2_LN_DP_H_RSTB		BIT(1)
#define WAN_MISC_2_LN_H_RSTB		BIT(2)
#define WAN_MISC_2_CORE_0_DP_H_RSTB	BIT(3)
#define WAN_MISC_2_CORE_1_DP_H_RSTB	BIT(4)
#define WAN_MISC_2_POR_H_RSTB		BIT(5)
#define WAN_MISC_2_EXT_LOS		BIT(6)
#define WAN_MISC_2_LN_TX_PWRDN		BIT(7)
#define WAN_MISC_2_LN_RX_PWRDN		BIT(8)
#define WAN_MISC_2_PMD_TX_DISABLE	BIT(9)
#define WAN_MISC_2_TX_OSR_SHIFT		12
#define WAN_MISC_2_TX_OSR_MASK		GENMASK(15, 12)
#define WAN_MISC_2_TX_MODE_MASK		GENMASK(17, 16)
#define WAN_MISC_2_RX_OSR_SHIFT		20
#define WAN_MISC_2_RX_OSR_MASK		GENMASK(23, 20)
#define WAN_MISC_2_AE_2P5_CLK		BIT(24)
#define WAN_MISC_2_NGPON_TX_CLK_SHIFT	25
#define WAN_MISC_2_NGPON_TX_CLK_MASK	GENMASK(26, 25)
#define WAN_MISC_2_NGPON_RX_CLK_SHIFT	27
#define WAN_MISC_2_NGPON_RX_CLK_MASK	GENMASK(28, 27)
#define WAN_MISC_2_ALL_RSTB_MASK	0x0000003eU

/* MISC_3 bits (WAN interface select & laser OE — verified BCM68560_B1 silicon) */
#define WAN_MISC_3_MEM_REB		BIT(0)
#define WAN_MISC_3_LASER_INVERT		BIT(1)
#define WAN_MISC_3_LASER_MODE_SHIFT	2
#define WAN_MISC_3_LASER_MODE_MASK	GENMASK(4, 2)
#define WAN_MISC_3_LASER_MODE_EPON1G	0U
#define WAN_MISC_3_LASER_MODE_EPON10G	1U
#define WAN_MISC_3_LASER_MODE_GPON	2U
#define WAN_MISC_3_LASER_MODE_NGPON	3U
#define WAN_MISC_3_WAN_IF_SEL_HS	BIT(5)
#define WAN_MISC_3_WAN_IF_SEL		BIT(6)
#define WAN_MISC_3_LASER_OE		BIT(7)

/* FORCE_LBE_CONTROL (+0x9c) bits */
#define WAN_FORCE_LBE_EN		BIT(0)
#define WAN_FORCE_LBE_VAL		BIT(1)

/* SERDES PLL_CTL (50 MHz internal LC refclk, verified live on TEWA-1108V) */
#define WAN_SERDES_PLL_CTL_50MHZ	0x00000105U

/* PMI_LP_0..3 bits (0x82db205c..0x82db2068) */
#define WAN_PMI_LP_0_WRITE		BIT(0)
#define WAN_PMI_LP_0_EN			BIT(1)
#define WAN_PMI_CMD_IDLE		0x00000000U
#define WAN_PMI_CMD_READ		WAN_PMI_LP_0_EN
#define WAN_PMI_CMD_WRITE		(WAN_PMI_LP_0_EN | WAN_PMI_LP_0_WRITE)
#define WAN_PMI_LP_3_RDDATA_MASK	0x0000ffffU
#define WAN_PMI_LP_3_ACK		BIT(16)
#define WAN_PMI_LP_3_ERR		BIT(17)

/* Eagle ONU10G PMI lane prefixes & diagnostic addresses */
#define WAN_PMI_LANE_PLL0		0x0800U
#define WAN_PMI_LANE_PLL1		0x0900U
#define WAN_PMI_LANE_BCAST		0x08ffU
#define WAN_PMI_MKADDR(lane, reg)	((((u32)(lane) & 0xffffU) << 16) | ((u32)(reg) & 0xffffU))
#define WAN_PMI_ADDR_D0B9		WAN_PMI_MKADDR(WAN_PMI_LANE_PLL0, 0xd0b9U)
#define WAN_PMI_ADDR_D0B1		WAN_PMI_MKADDR(WAN_PMI_LANE_PLL0, 0xd0b1U)
#define WAN_PMI_ADDR_D100		WAN_PMI_MKADDR(WAN_PMI_LANE_PLL0, 0xd100U)
#define WAN_PMI_REG_PLL_LOCK		0xd128U
#define WAN_PMI_PLL_LOCK_MASK		0x0300U
#define WAN_PMI_PLL_LOCK_GOOD		0x0100U

/* SERDES_STATUS (+0x94) bits */
#define WAN_SERDES_STS_PLL0_LOCK	BIT(0)
#define WAN_SERDES_STS_RX_CLK_VLD	BIT(2)
#define WAN_SERDES_STS_TX_CLK_VLD	BIT(3)
#define WAN_SERDES_STS_RX_LOCK		BIT(4)
#define WAN_SERDES_STS_ENERGY_DET	BIT(5)
#define WAN_SERDES_STS_SIG_DET		BIT(6)
#define WAN_SERDES_STS_PMI_ACK		BIT(7)
#define WAN_SERDES_STS_PMI_ERR		BIT(8)
#define WAN_SERDES_STS_LASER_BURST_EN	BIT(9)
#define WAN_SERDES_STS_PLL1_LOCK	BIT(10)

/* GPON_GEARBOX_0 (+0x004) verified BCM68560_B1 bits */
#define WAN_GPON_GBOX_SW_RST_TXPG	BIT(0)
#define WAN_GPON_GBOX_SW_RST_TXFIFO	BIT(1)
#define WAN_GPON_GBOX_CLR_TX_DRIFT	BIT(2)
#define WAN_GPON_GBOX_LOOPBACK_RX	BIT(3)
#define WAN_GPON_GBOX_CLR_TX_COLL	BIT(4)
#define WAN_GPON_GBOX_TX_20BIT_ORDER	BIT(24)
#define WAN_GPON_GBOX_TX_8BIT_ORDER	BIT(25)
#define WAN_GPON_GBOX_RX_16BIT_ORDER	BIT(26)
#define WAN_GPON_GBOX_TXLBE_BIT_ORDER	BIT(27)

/* NGPON / 10G gearbox bits */
#define WAN_NGPON_RX_CTL_0_RSTN		BIT(0)
#define WAN_NGPON_RX_CTL_0_RXEN		BIT(1)
#define WAN_NGPON_RX_CTL_0_RXMODE	BIT(2)
#define WAN_NGPON_RX_CTL_0_PTR_LD	BIT(4)
#define WAN_NGPON_RX_CTL_0_SER_FLIP	BIT(6)
#define WAN_NGPON_RX_CTL_0_OUT_FLIP	BIT(14)
#define WAN_NGPON_RX_CTL_0_FRC_HUNT	BIT(15)
#define WAN_NGPON_TX_CTL_TXEN		BIT(0)
#define WAN_NGPON_TX_CTL_PTR_LD		BIT(1)
#define WAN_NGPON_TX_CTL_VLD_PTR_LD	BIT(2)
#define WAN_NGPON_TX_CTL_SER_FLIP	BIT(5)
#define WAN_NGPON_TX_CTL_VLD_FLIP	BIT(6)
#define WAN_TEN_G_GBOX_RX_CGEN_RSTN	BIT(0)
#define WAN_TEN_G_GBOX_TX_CGEN_RSTN	BIT(1)
#define WAN_TEN_G_GBOX_RX_GBOX_RSTN	BIT(2)
#define WAN_TEN_G_GBOX_TX_GBOX_RSTN	BIT(3)
#define WAN_TEN_G_GBOX_CLK_EN		BIT(4)
#define WAN_TEN_G_GBOX_TX2RX_LPBK	BIT(6)

/* BPCM PMB_ADDR_WAN (NEVER power off; ALWAYS preserve BIT(5) SGMIIPLUS2!) */
#define BCM6856_BPCM_DEV_WAN		0x1013U
#define BCM6856_BPCM_WAN_CFG_REG	0x10U
#define BCM6856_BPCM_WAN_SGMII_BIT	BIT(5)

/* Pinmux defaults for TEWA-1108V */
#define BCM6856_PIN_LOS_GPIO		8U
#define BCM6856_PIN_ROGUE_DEFAULT	10U
#define BCM6856_PIN_ROGUE_FUNC_DEF	2U
#define BCM6856_PIN_TX_PWR_GPIO		12U
#define BCM6856_PIN_LBE_DEFAULT		22U
#define BCM6856_PIN_LBE_FUNC_DEF	1U
#define BCM6856_PINMUX_FUNC_GPIO	4U

/* Centralized laser inhibit mask bits (ANY bit set => laser forced OFF!) */
#define PON_LASER_INH_USER_DIS		BIT(0)
#define PON_LASER_INH_BAD_CAL		BIT(1)
#define PON_LASER_INH_O7_STOP		BIT(2)
#define PON_LASER_INH_HW_MODE_BLOCK	BIT(3)
#define PON_LASER_INH_NO_RX_TDMA	BIT(4)
#define PON_LASER_INH_SHUTDOWN		BIT(5)
#define PON_LASER_INH_LOOPBACK		BIT(6)
#define PON_LASER_INH_FAULT_ROGUE	BIT(7)

/* -------------------------------------------------------------------------
 * Semtech GN28L97B Optical Transceiver (I2C0 0x51 / SFF-8472 A2h)
 * ------------------------------------------------------------------------- */
#define GN28L97B_DEFAULT_I2C_ADDR	0x51U
#define GN28L97B_PAGE_SIZE		128U
#define GN28L97B_NUM_PAGES		5U
#define GN28L97B_CAL_HDR_LEN		20U
#define GN28L97B_CAL_MAX_RAW		8192U

/*
 * FiberHome HG5382A3 / UX3361 BOSA (UX3363 laser driver) binary table.
 * The NVMEM cell is 8 KiB, but only the first 2 KiB carries the vendor
 * table and its two CRC32-protected regions.
 */
#define UX3363_CAL_SIZE			0x800U
#define UX3363_CAL_PAYLOAD_OFF		0x80U
#define UX3363_CAL_PAYLOAD_LEN		0x780U
#define UX3363_CAL_PREFIX_LEN		0x7cU
#define UX3363_PAGE_SIZE		128U
#define UX3363_NUM_PAGES		6U

#define GN28L97B_REG_DDM_START		0x60U
#define GN28L97B_REG_DDM_LEN		22U	/* 0x60..0x75 */
#define GN28L97B_REG_STATUS		0x6eU
#define GN28L97B_REG_ALARM_0		0x70U
#define GN28L97B_REG_ALARM_1		0x71U
#define GN28L97B_REG_WARN_0		0x74U
#define GN28L97B_REG_WARN_1		0x75U
#define GN28L97B_REG_PASSWD		0x7bU
#define GN28L97B_REG_PAGE_SEL		0x7fU

#define GN28L97B_STATUS_SOFT_TX_DIS	BIT(6)
#define GN28L97B_STATUS_TX_FAULT	BIT(2)
#define GN28L97B_STATUS_RX_LOS		BIT(1)

#define GN28L97B_P80_REG_CTRL		0x82U
#define GN28L97B_P80_REG_STATUS		0x83U
#define GN28L97B_P80_ROGUE_INHIBIT	BIT(2)
#define GN28L97B_P80_ROGUE_LATCH_BIT	BIT(0)
#define GN28L97B_P80_TX_FAULT_BIT	BIT(1)
#define GN28L97B_P81_REG_COMMIT		0x88U
#define GN28L97B_P81_COMMIT_VAL		0x6aU
#define GN28L97B_P81_REG_PREP		0x8dU

#define GN28L97B_CRIT_ALARM0_MASK	(BIT(7) | BIT(6) | BIT(5) | BIT(4) | \
					 BIT(3) | BIT(1))
#define GN28L97B_CRIT_ALARM1_MASK	BIT(7)	/* RX Power High Alarm */

#define BCM6856_POWER_MDBM_DARK		(-99999)

/* -------------------------------------------------------------------------
 * OMCI / OAM chardevs, PLOAM log, GEM / T-CONT / VLAN / LLID sizing
 * ------------------------------------------------------------------------- */
#define BCM6856_OMCI_FRAME_MIN		14U
#define BCM6856_OMCI_FRAME_BASELINE	48U
#define BCM6856_OMCI_FRAME_MAX		1980U
#define BCM6856_OMCI_RING_SIZE		64U
#define BCM6856_OMCI_DEV_BASELINE	0x0aU
#define BCM6856_OMCI_DEV_EXTENDED	0x0bU

#define BCM6856_OAM_FRAME_MIN		14U
#define BCM6856_OAM_FRAME_MAX		1518U
#define BCM6856_OAM_RING_SIZE		64U

#define BCM6856_PLOAM_LOG_SIZE		64U
#define BCM6856_MAX_TCONTS		40U
#define BCM6856_MAX_GEMS		128U
#define BCM6856_MAX_VLAN_RULES		64U
#define BCM6856_MAX_LLIDS		32U
#define BCM6856_OMCI_DEFAULT_FLOW	0U
#define BCM6856_OMCI_NGPON_TCONT	39U
#define BCM6856_OMCI_GPON_TCONT		0U

/* ITU-T G.984.3 / G.987.3 Disable_Serial_Number (0x06) control bytes */
#define BCM6856_PLOAM_DIS_SN_ALLOW_MATCH	0x00U
#define BCM6856_PLOAM_DIS_SN_DENY_ALL		0x0fU
#define BCM6856_PLOAM_DIS_SN_QUIET_O23		0x3fU
#define BCM6856_PLOAM_DIS_SN_ALLOW_ALL		0xf0U
#define BCM6856_PLOAM_DIS_SN_DENY_MATCH		0xffU

#define BCM6856_O6_POPUP_TO2_MS		100U

enum bcm6856_pon_mode {
	BCM6856_PON_MODE_AUTO = 0,
	BCM6856_PON_MODE_XGPON,
	BCM6856_PON_MODE_XGSPON,
	BCM6856_PON_MODE_GPON,
	BCM6856_PON_MODE_EPON_D10G,
	BCM6856_PON_MODE_EPON,
	BCM6856_PON_MODE_OFF,
};

enum bcm6856_bob_optical_class {
	BCM6856_BOB_OPT_10G_ASYM_1577_1270 = 0,
	BCM6856_BOB_OPT_2P5G_1490_1310,
	BCM6856_BOB_OPT_COMBO_DUAL_WDM,
};

enum bcm6856_pon_state {
	PON_STATE_O1 = 0,	/* Initial */
	PON_STATE_O2,		/* Standby */
	PON_STATE_O3,		/* Serial_Number */
	PON_STATE_O4,		/* Ranging */
	PON_STATE_O5,		/* Operation */
	PON_STATE_O6,		/* POPUP */
	PON_STATE_O7,		/* Emergency_Stop */
	PON_STATE_E1,		/* EPON Wait_Discovery */
	PON_STATE_E2,		/* EPON Registering */
	PON_STATE_E3,		/* EPON Registered */
};

enum bcm6856_bob_cal_format {
	BCM6856_BOB_CAL_NONE = 0,
	BCM6856_BOB_CAL_GN28L97B,
	BCM6856_BOB_CAL_UX3363,
};

struct bcm6856_bob_cal {
	bool valid;
	bool primary_valid;
	bool backup_valid;
	enum bcm6856_bob_cal_format format;
	u32 primary_crc;
	u32 backup_crc;
	u32 active_crc;
	char source[16];
	u8 table_00[GN28L97B_PAGE_SIZE];
	u8 table_80[GN28L97B_PAGE_SIZE];
	u8 table_81[GN28L97B_PAGE_SIZE];
	u8 table_82[GN28L97B_PAGE_SIZE];
	u8 table_83[GN28L97B_PAGE_SIZE];
	u8 table_84[GN28L97B_PAGE_SIZE];
};

struct bcm6856_bob_state {
	struct i2c_adapter *adap;
	u16 addr;
	bool present;
	bool calibrated;
	bool init_loaded;
	struct bcm6856_bob_cal cal;

	s32 temp_mc;
	u32 vcc_uv;
	u32 tx_bias_ua;
	u16 tx_power_0p1uw;
	s32 tx_power_mdbm;
	u16 rx_power_0p1uw;
	s32 rx_power_mdbm;
	u8 status_reg;
	u16 alarm_flags;
	u16 warning_flags;
	u8 p80_ctrl_reg;
	u8 p80_status_reg;
	bool p80_valid;
	u8 ddm_raw[32];
	u8 p80_raw[16];

	bool soft_tx_disable;
	bool tx_fault;
	bool rx_los_i2c;
	bool los_gpio;
	bool los;
	bool tx_power_gpio_val;
	bool laser_oe;
	bool laser_tx_enabled;
	bool rogue_onu;
	bool rogue_latched;
	bool rogue_latch_inhibit;
	bool critical_alarm;
	bool ddm_valid;
	unsigned long last_ddm_jiffies;
};

struct bcm6856_serdes_state {
	bool rescal_done;
	u32 rescal_status;
	u32 pll_ctl;
	u32 misc_0;
	u32 misc_1;
	u32 misc_2;
	u32 misc_3;
	u32 gpon_gearbox_0;
	u32 gpon_gearbox_status;
	u32 ngpon_rx_ctl_0;
	u32 ngpon_tx_ctl;
	u32 ngpon_status;
	u32 ten_g_gearbox;
	u32 serdes_status_0;
	u32 serdes_status_1;
	bool pll0_locked;
	bool pll1_locked;
	bool dual_pll_mode;
	bool serdes_pll_lock;
	bool rx_clk_valid;
	bool tx_clk_valid;
	bool cdr_locked;
	bool mac_clocked;
	bool dig_lpbk;

	bool pmi_ok;
	u16 pmi_id_d0b9;
	u16 pmi_id_d0b1;
	u16 pmi_id_d100;
	u16 pmi_pll0_sts;
	u16 pmi_pll1_sts;
	u16 pmi_cdr_sts;

	bool bbh_wan_ok;
	u32 bbh_tx_wan_0;
	u32 bbh_rx_wan_0;
	u32 bpcm_wan_cfg;

	enum bcm6856_pon_mode auto_probe_mode;
	u8 auto_probe_idx;
	unsigned long auto_probe_next_jiffies;
};

struct bcm6856_mac_state {
	bool hw_active;
	enum bcm6856_pon_mode hw_mode;
	bool rx_frame_sync;
	bool ds_fec_active;
	bool us_fec_active;
	bool loopback_active;
	bool mac_regs_safe;	/* verified clock+reset release for active sub-block */

	/* XG-PON1 / GPON protocol & crypto state */
	u32 eqd_tq;
	u32 pre_assigned_delay;
	u32 superframe_cnt;
	u16 last_burst_overhead;
	u8 omci_wan_flow;
	u8 omci_tcont_q;
	u8 def_wan_flow;
	u8 def_tcont_q;
	bool us_aes_enabled;
	u8 ds_key_idx;
	u8 us_key_idx;
	u8 ploam_ik[16];
	u8 ploam_k2[16];
	bool ploam_ik_valid;
	u8 kek[16];
	bool kek_valid;
	u8 burst_profile_valid_mask;
	u8 ploam_tx_seq;

	/* EPON / 10G-EPON hardware state */
	u32 local_mpcp_tq;
	u32 epon_fec_poll_ticks;
	u32 mpcp_contention_streak;
	unsigned long mpcp_last_gate_jiffies;
	u16 llid_val[BCM6856_MAX_LLIDS];
	bool llid_registered[BCM6856_MAX_LLIDS];
	u64 llid_epoch[BCM6856_MAX_LLIDS];

	/* Hardware PM & MAC counters */
	u64 bip_errors;
	u64 fec_corr_bytes;
	u64 fec_corr_cw;
	u64 fec_uncorr_cw;
	u64 hec_errors;
	u64 xgem_rx_frames;
	u64 xgem_rx_bytes;
	u64 xgem_tx_frames;
	u64 xgem_tx_bytes;
	u64 epon_rx_frames;
	u64 epon_tx_frames;
	u64 epon_rx_crc_err;
	u64 epon_mpcp_gates;
	u64 epon_mpcp_reports;

	/* XRDP BBH_WAN telemetry snapshot */
	u32 bbh_rx_in;
	u32 bbh_rx_err;
	u32 bbh_tx_pkt;
	u32 bbh_tx_drop;

	/* Recovery & safety tracking */
	u32 sync_retries;
	u32 rx_stall_ticks;
	u32 laser_inhibit_mask;
	u64 irq_gpon_rx_cnt;
	u64 irq_gpon_tx_cnt;
	u64 irq_ngpon_rx_cnt;
	u64 irq_ngpon_tx_cnt;
	bool last_hw_lpbk_pass;
	char last_hw_lpbk_detail[128];
};

struct bcm6856_factory_id {
	bool nvmem_ready;
	u8 epon_mac[6];
	bool has_epon_mac;
	char gpon_sn[20];
	char device_sn[36];
	char board_id[36];
	char bob_chiptype[20];
	char bob_fcsn[36];
};

struct bcm6856_omci_slot {
	u16 len;
	u8 data[BCM6856_OMCI_FRAME_MAX];
};

struct bcm6856_omci_ring {
	struct bcm6856_omci_slot slots[BCM6856_OMCI_RING_SIZE];
	u32 head;
	u32 tail;
	u32 count;
};

struct bcm6856_oam_slot {
	u16 len;
	u8 data[BCM6856_OAM_FRAME_MAX];
};

struct bcm6856_oam_ring {
	struct bcm6856_oam_slot slots[BCM6856_OAM_RING_SIZE];
	u32 head;
	u32 tail;
	u32 count;
};

struct bcm6856_ploam_event {
	u64 ts_ns;
	enum bcm6856_pon_state old_state;
	enum bcm6856_pon_state new_state;
	char type[16];
	char detail[64];
};

struct bcm6856_tcont_entry {
	bool active;
	u16 alloc_id;
	u8 queue_id;
};

struct bcm6856_gem_entry {
	bool active;
	u16 gem_id;
	u16 alloc_id;
	u8 dir;
	bool encrypted;
	bool multicast;
	bool pending_alloc;
	u64 rx_packets;
	u64 tx_packets;
};

struct bcm6856_vlan_rule {
	bool active;
	u16 gem_id;
	u16 outer_vid;
	u16 inner_vid;
	u8 op;
};

struct bcm6856_pon_dev {
	struct kref refcount;
	struct device *dev;
	struct platform_device *pdev;

	/* Mapped hardware windows (all via devm_ioremap!) */
	void __iomem *wan_top;		/* 0x82db2000 size 0x200 ONLY */
	void __iomem *bbh_tx_wan;	/* 0x82d92000 size 0x2000 */
	void __iomem *bbh_rx_wan;	/* 0x82d95800 size 0x400 */
	void __iomem *gpon_tx;		/* 0x82db0000 size 0x1000 (GUARDED!) */
	void __iomem *gpon_rx;		/* 0x82db1000 size 0x1000 (GUARDED!) */
	void __iomem *ngpon;		/* 0x82db4000 size 0xe000 (GUARDED!) */
	void __iomem *epon_top;		/* 0x82dac000 size 0x4000 (GUARDED!) */

	/* GIC SPI IRQs (GPON 98/99, NGPON 105/106/107; EPON is polled) */
	int irq_gpon_tx;
	int irq_gpon_rx;
	int irq_ngpon_tx0;
	int irq_ngpon_tx1;
	int irq_ngpon_rx;
	atomic_t mac_irq_pending;
	struct work_struct mac_irq_work;

	/* GPIOs & pinmux config from DT */
	struct gpio_desc *los_gpio;
	struct gpio_desc *tx_power_gpio;
	u32 lbe_pin;
	u32 lbe_func;
	bool lbe_active_low;
	u32 rogue_pin;
	u32 rogue_func;

	/* Synchronization: strict order lock -> serdes_lock -> omci_lock/oam_lock */
	struct mutex lock;
	struct mutex serdes_lock;
	spinlock_t omci_lock;
	spinlock_t oam_lock;
	spinlock_t ploam_rx_lock;

	/* Asynchronous PLOAM RX queue from XRDP NAPI softirq -> mac_irq_work */
	u8 ploam_rx_fifo[16][48];
	u16 ploam_rx_lens[16];
	u8 ploam_rx_head;
	u8 ploam_rx_tail;
	u8 ploam_rx_count;

	/* Core state */
	bool enabled;
	bool stopping;
	enum bcm6856_pon_mode mode;
	enum bcm6856_pon_mode active_mode;
	enum bcm6856_pon_state state;
	u16 onu_id;
	bool link_up;
	bool lof;
	bool lcdg;
	bool tdma_ready;
	bool laser_tx_allow;
	char laser_interlock_reason[32];

	/* PLOAM O1..O7 / MPCP E1..E3 hygiene & OLT compat state */
	bool service_ready;
	u8 pon_tag[8];
	u16 ploam_deactivate_reason;
	bool o7_emergency_stop;
	bool omcc_encrypted;
	u8 active_pik_index;
	u64 mpcp_dereg_cnt;
	u32 mpcp_timeout_streak;
	u32 deferred_alloc_count;
	unsigned long o6_popup_deadline;

	/* Active identity */
	struct bcm6856_factory_id factory;
	char serial_number[20];
	char ploam_password[40];
	u8 ploam_password_raw[10];
	u8 ploam_password_len;
	char registration_id[80];
	u8 registration_id_raw[36];
	u8 registration_id_len;
	char vendor_id[8];
	char equipment_id[24];
	char oam_model[20];
	u8 llid_count;
	u8 epon_mac[6];
	char loid[28];
	char loid_password[16];
	u8 omcc_version;

	/* Subsystems */
	struct bcm6856_bob_state bob;
	struct bcm6856_serdes_state serdes;
	struct bcm6856_mac_state mac;
	struct bcm6856_xrdp_pon_ops xrdp_ops;
	bool xrdp_registered;

	/* OMCI character device (/dev/bcm6856_omci) */
	struct miscdevice omci_misc;
	bool omci_registered;
	bool omci_loopback;
	u32 omci_open_count;
	wait_queue_head_t omci_rx_wait;
	struct bcm6856_omci_ring *omci_rx;

	/* EPON OAM character device (/dev/bcm6856_oam) */
	struct miscdevice oam_misc;
	bool oam_registered;
	bool oam_loopback;
	u32 oam_open_count;
	wait_queue_head_t oam_rx_wait;
	struct bcm6856_oam_ring *oam_rx_ring;

	/* Counters & logs */
	u64 rx_ploam;
	u64 tx_ploam;
	u64 rx_omci;
	u64 tx_omci;
	u64 omci_ext_rx;
	u64 omci_ext_tx;
	u64 omci_rx_drops;
	u64 omci_tx_errors;
	u64 oam_rx;
	u64 oam_tx;
	u64 oam_rx_drops;
	u64 oam_tx_errors;
	u64 rx_mpcp;
	u64 tx_mpcp;
	u64 state_transitions;
	u64 watchdog_ticks;
	u64 safety_trips;

	struct bcm6856_ploam_event ploam_log[BCM6856_PLOAM_LOG_SIZE];
	u32 ploam_log_head;
	u32 ploam_log_count;

	struct bcm6856_tcont_entry tconts[BCM6856_MAX_TCONTS];
	struct bcm6856_gem_entry gems[BCM6856_MAX_GEMS];
	struct bcm6856_vlan_rule vlan_rules[BCM6856_MAX_VLAN_RULES];

	/* Safety watchdog & fast EPON/MAC poll + reboot notifier */
	struct delayed_work watchdog_work;
	struct delayed_work epon_poll_work;
	struct notifier_block reboot_nb;

	/* Sysfs / Debugfs */
	struct kobject *sysfs_kobj;
	struct dentry *debugfs_dir;
};

/* Helpers in bcm6856_pon_main.c */
const char *bcm6856_pon_mode_str(enum bcm6856_pon_mode mode);
int bcm6856_pon_parse_mode(const char *s, enum bcm6856_pon_mode *out);
enum bcm6856_bob_optical_class
bcm6856_pon_bob_optical_class(const struct bcm6856_pon_dev *pon);
bool bcm6856_pon_mode_supported_by_bob(const struct bcm6856_pon_dev *pon,
				       enum bcm6856_pon_mode mode);
enum bcm6856_pon_mode
bcm6856_pon_bob_default_mode(const struct bcm6856_pon_dev *pon);
const char *bcm6856_pon_bob_supported_modes_str(const struct bcm6856_pon_dev *pon);
const char *bcm6856_pon_bob_wavelength_str(const struct bcm6856_pon_dev *pon);
const char *bcm6856_pon_bob_tx_cap_str(const struct bcm6856_pon_dev *pon);
const char *bcm6856_pon_state_code(enum bcm6856_pon_state st);
const char *bcm6856_pon_state_name(enum bcm6856_pon_state st);
void bcm6856_pon_log_event(struct bcm6856_pon_dev *pon, const char *type,
			   enum bcm6856_pon_state old_st,
			   enum bcm6856_pon_state new_st,
			   const char *fmt, ...);
void bcm6856_pon_set_state_locked(struct bcm6856_pon_dev *pon,
				  enum bcm6856_pon_state next,
				  const char *reason);
int bcm6856_pon_serial_to_8b(const char *serial, u8 out[8]);
int bcm6856_pon_handle_disable_sn(struct bcm6856_pon_dev *pon,
				  u8 ctrl, const u8 *sn_8b);
void bcm6856_pon_push_omci_rx(struct bcm6856_pon_dev *pon,
			      const u8 *data, u32 len, u16 gem_flow);
void bcm6856_pon_push_oam_rx(struct bcm6856_pon_dev *pon,
			     const u8 *data, u32 len, u8 llid_idx);
void bcm6856_pon_apply_carrier_locked(struct bcm6856_pon_dev *pon,
				      bool up, u32 speed_mbps);
void bcm6856_pon_sync_laser_gate_locked(struct bcm6856_pon_dev *pon);
void bcm6856_pon_resolve_pending_gems_locked(struct bcm6856_pon_dev *pon,
					     u16 alloc_id);

/* bcm6856_pon_bob.c */
s32 bcm6856_pon_uw01_to_mdbm(u16 raw_0p1uw);
int bcm6856_pon_bob_validate_cal_blob(const u8 *raw, size_t raw_len);
const char *bcm6856_pon_bob_cal_name(const struct bcm6856_bob_cal *cal);
int bcm6856_pon_bob_load_nvmem_cal(struct bcm6856_pon_dev *pon);
int bcm6856_pon_bob_init(struct bcm6856_pon_dev *pon);
void bcm6856_pon_bob_remove(struct bcm6856_pon_dev *pon);
int bcm6856_pon_bob_poll_ddm(struct bcm6856_pon_dev *pon);
void bcm6856_pon_bob_force_laser_off(struct bcm6856_pon_dev *pon);
int bcm6856_pon_bob_check_interlocks(struct bcm6856_pon_dev *pon,
				     const char **reason_out);
int bcm6856_pon_bob_set_tx_allow(struct bcm6856_pon_dev *pon, bool allow);

/* bcm6856_pon_serdes.c (Eagle ONU10G pure-PMI + WAN_TOP + wantypedet) */
int bcm6856_pon_pmi_read(struct bcm6856_pon_dev *pon, u32 addr, u16 *val_out);
int bcm6856_pon_pmi_write(struct bcm6856_pon_dev *pon, u32 addr,
			  u16 val, u16 mask);
void bcm6856_pon_serdes_set_laser_oe(struct bcm6856_pon_dev *pon, bool enable);
bool bcm6856_pon_serdes_get_laser_oe(struct bcm6856_pon_dev *pon);
int bcm6856_pon_serdes_init(struct bcm6856_pon_dev *pon);
int bcm6856_pon_serdes_configure_mode(struct bcm6856_pon_dev *pon,
				      enum bcm6856_pon_mode mode);
int bcm6856_pon_serdes_set_dig_lpbk(struct bcm6856_pon_dev *pon, bool enable);
void bcm6856_pon_serdes_lof_fixup(struct bcm6856_pon_dev *pon);
void bcm6856_pon_serdes_auto_probe_step(struct bcm6856_pon_dev *pon);
void bcm6856_pon_serdes_refresh(struct bcm6856_pon_dev *pon);

/* bcm6856_pon_ngpon.c (XG-PON1 0x82db4000 + GPON 0x82db0000/1000 MAC) */
int bcm6856_pon_ngpon_init(struct bcm6856_pon_dev *pon,
			   enum bcm6856_pon_mode mode);
void bcm6856_pon_ngpon_stop(struct bcm6856_pon_dev *pon);
void bcm6856_pon_ngpon_poll(struct bcm6856_pon_dev *pon);
void bcm6856_pon_ngpon_rx_ploam(struct bcm6856_pon_dev *pon,
				const u8 *data, u32 len);
int bcm6856_pon_ngpon_set_tcont(struct bcm6856_pon_dev *pon, u32 idx,
				u16 alloc_id, bool enable);
int bcm6856_pon_ngpon_set_gem(struct bcm6856_pon_dev *pon, u8 flow_id,
			      u16 gem_id, u8 tcont_q, bool is_omci,
			      bool enc, bool mcast, bool enable);
int bcm6856_pon_ngpon_set_aes_key(struct bcm6856_pon_dev *pon, bool upstream,
				  u8 key_idx, const u8 key[16]);
int bcm6856_pon_ngpon_set_ploam_ik(struct bcm6856_pon_dev *pon,
				   const u8 ik[16]);
void bcm6856_pon_ngpon_enter_o7_locked(struct bcm6856_pon_dev *pon);
void bcm6856_pon_ngpon_read_counters(struct bcm6856_pon_dev *pon);
int bcm6856_pon_ngpon_set_loopback(struct bcm6856_pon_dev *pon,
				   bool enable, u8 tcont_q);
irqreturn_t bcm6856_pon_ngpon_irq_handler(int irq, void *dev_id);
void bcm6856_pon_ngpon_irq_work(struct bcm6856_pon_dev *pon);

/* bcm6856_pon_epon.c (10G-EPON Asym + 1G-EPON 0x82dac000..0x82daffff MAC) */
int bcm6856_pon_epon_init(struct bcm6856_pon_dev *pon,
			  enum bcm6856_pon_mode mode);
void bcm6856_pon_epon_stop(struct bcm6856_pon_dev *pon);
void bcm6856_pon_epon_poll(struct bcm6856_pon_dev *pon);
void bcm6856_pon_epon_rx_frame(struct bcm6856_pon_dev *pon,
			       const u8 *data, u32 len, u8 llid_idx,
			       u16 ethertype);
int bcm6856_pon_epon_deregister(struct bcm6856_pon_dev *pon, u8 llid_idx,
				u64 expected_epoch, bool check_epoch);
int bcm6856_pon_epon_set_key(struct bcm6856_pon_dev *pon, u8 llid_idx,
			     u8 key_idx, u8 mode, const u8 key[16]);
void bcm6856_pon_epon_read_counters(struct bcm6856_pon_dev *pon);
int bcm6856_pon_epon_set_loopback(struct bcm6856_pon_dev *pon, bool enable);

#endif /* __BCM6856_PON_H__ */
