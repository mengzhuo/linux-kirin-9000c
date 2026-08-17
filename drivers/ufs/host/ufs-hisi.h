/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2017, HiSilicon. All rights reserved.
 */

#ifndef UFS_HISI_H_
#define UFS_HISI_H_

#define HBRN8_POLL_TOUT_MS	1000

/*
 * ufs sysctrl specific define
 */
#define PSW_POWER_CTRL	(0x04)
#define PHY_ISO_EN	(0x08)
#define HC_LP_CTRL	(0x0C)
#define PHY_CLK_CTRL	(0x10)
#define PSW_CLK_CTRL	(0x14)
#define CLOCK_GATE_BYPASS	(0x18)
#define RESET_CTRL_EN	(0x1C)
#define UFS_SYSCTRL	(0x5C)
#define UFS_DEVICE_RESET_CTRL	(0x60)

#define BIT_UFS_PSW_ISO_CTRL		(1 << 16)
#define BIT_UFS_PSW_MTCMOS_EN		(1 << 0)
#define BIT_UFS_REFCLK_ISO_EN		(1 << 16)
#define BIT_UFS_PHY_ISO_CTRL		(1 << 0)
#define BIT_SYSCTRL_LP_ISOL_EN		(1 << 16)
#define BIT_SYSCTRL_PWR_READY		(1 << 8)
#define BIT_SYSCTRL_REF_CLOCK_EN	(1 << 24)
#define MASK_SYSCTRL_REF_CLOCK_SEL	(0x3 << 8)
#define MASK_SYSCTRL_CFG_CLOCK_FREQ	(0xFF)
#define UFS_FREQ_CFG_CLK                (0x39)
#define BIT_SYSCTRL_PSW_CLK_EN		(1 << 4)
#define MASK_UFS_CLK_GATE_BYPASS	(0x3F)
#define BIT_SYSCTRL_LP_RESET_N		(1 << 0)
#define BIT_UFS_REFCLK_SRC_SEl		(1 << 0)
#define MASK_UFS_SYSCRTL_BYPASS		(0x3F << 16)
#define MASK_UFS_DEVICE_RESET		(0x1 << 16)
#define BIT_UFS_DEVICE_RESET		(0x1)

/*
 * M-TX Configuration Attributes for Hixxxx
 */
#define MPHY_TX_FSM_STATE	0x41
#define TX_FSM_HIBERN8	0x1

/*
 * Hixxxx UFS HC specific Registers
 */
enum {
	UFS_REG_OCPTHRTL = 0xc0,
	UFS_REG_OOCPR    = 0xc4,

	UFS_REG_CDACFG   = 0xd0,
	UFS_REG_CDATX1   = 0xd4,
	UFS_REG_CDATX2   = 0xd8,
	UFS_REG_CDARX1   = 0xdc,
	UFS_REG_CDARX2   = 0xe0,
	UFS_REG_CDASTA   = 0xe4,

	UFS_REG_LBMCFG   = 0xf0,
	UFS_REG_LBMSTA   = 0xf4,
	UFS_REG_UFSMODE  = 0xf8,

	UFS_REG_HCLKDIV  = 0xfc,
};

/* AHIT - Auto-Hibernate Idle Timer */
#define UFS_AHIT_AH8ITV_MASK	0x3FF

/* REG UFS_REG_OCPTHRTL definition */
#define UFS_HCLKDIV_NORMAL_VALUE	0xE4

/* vendor specific pre-defined parameters */
#define SLOW	1
#define FAST	2

#define UFS_HISI_CAP_RESERVED		BIT(0)
#define UFS_HISI_CAP_PHY10nm		BIT(1)

struct ufs_hisi_host {
	struct ufs_hba *hba;
	void __iomem *ufs_sys_ctrl;
	void __iomem *actrl;
	void __iomem *sysctrl;
	void __iomem *ufs_unipro_base;

	struct reset_control	*rst;

	uint64_t caps;

	bool in_suspend;
};

#define ufs_sys_ctrl_writel(host, val, reg)                                    \
	writel((val), (host)->ufs_sys_ctrl + (reg))
#define ufs_sys_ctrl_readl(host, reg) readl((host)->ufs_sys_ctrl + (reg))
#define ufs_sys_ctrl_set_bits(host, mask, reg)                                 \
	ufs_sys_ctrl_writel(                                                   \
		(host), ((mask) | (ufs_sys_ctrl_readl((host), (reg)))), (reg))
#define ufs_sys_ctrl_clr_bits(host, mask, reg)                                 \
	ufs_sys_ctrl_writel((host),                                            \
			    ((~(mask)) & (ufs_sys_ctrl_readl((host), (reg)))), \
			    (reg))
#define ufs_actrl_writel(host, val, reg) writel((val), (host)->actrl + (reg))
#define ufs_sctrl_writel(host, val, reg) writel((val), (host)->sysctrl + (reg))
#define ufs_sctrl_readl(host, reg) readl((host)->sysctrl + (reg))

/* hufs direct UniPro register access (vendor hufs_hcd.c) */
#define HUFS_UNIPRO_BIT_SHIFT	2
#define DME_LOCAL_OPC_STATE	0xD066
#define LOCAL_ATTR_BUSY		0x9
#define DME_LINKSTARTUPREQ	0xD008
/* vendor hufs polls 0xD071 after link startup completion, but the
 * actual link-up check is on 0xD053: (val & 0x3F80) == 0x80
 * (bit 7 = LINK_UP, bits 8-13 = no error). Verified in vendor
 * hufs_dme_link_startup prologue @ 0x15bee1c-0x15bee54.
 */
#define DME_UNIPRO_STATE	0xD053
/* build306: vendor clear_unipro_intr acks the link-startup-done interrupt
 * via 0xD051 (write-back CLEAR, |= status) and 0xD052 (STATUS). These are
 * the unipro interrupt regs the completion handler touches before DP is
 * checked (Oracle round11: hufs_dme_link_startup waits completion 63j). */
#define HUFS_DME_UNIPRO_INTR_CLEAR	0xD051
#define HUFS_DME_UNIPRO_INTR_STATUS	0xD052
#define DME_MPHYCFGUPDT		0xD014
#define DME_MPHYCFGUPDT_EN	BIT(0)
#define HUFS_UIC_ACCESS_REG_RETRIES	100

/* MPHY v300 attribute addresses (hufs encoding: lane<<16 | attr) */
#define ATTR_MTX0(x)	((0x00 << 16) | (x))
#define ATTR_MTX1(x)	((0x01 << 16) | (x))
#define ATTR_MRX0(x)	((0x02 << 16) | (x))
#define ATTR_MRX1(x)	((0x03 << 16) | (x))
#define RX_AFE_CTRL_IV	0x14
#define CDR_RESET_EN	BIT(2)
#define TX_DMY1		0x0052
#define RX_R_CAL	0xe7
#define AFE_CONFIG_VIII	0x56
#define TX_AFE_CONFIG_III 0x7C
#define TX_VCM_VREF_237	0xF
#define TX_TRAILING_CLOCKS_REG 0x1564
#define TX_TRAILING_CLK_NUMS 0xFA
#define VS_DDBUG_SAVE_CONFIG_TIME 0x00009529
#define SAVECFG_250NS	0x4
#define MAX_TX_R	0xF
#define MAX_RX_R	0x1F
#define MIN_TX_R	0x1
#define MIN_RX_R	0x1
#define R_MULTIPLIER	10
#define R_DIVISOR	9
#define HALF_R_DIVISOR	(R_DIVISOR / 2)
#define TX_LEVEL	12
#define RX_LEVEL	9

struct ufs_attr_cfg {
	u32 addr;
	u32 val;
};

/* SCTRL (sysctrl@0xFB21B000) UFS subsystem control — vendor hufs_plat.h */
#define IP_RST_UFS_SUBSYS		14
#define IP_RST_UFS_SUBSYS_CRG		19
#define SOC_SCTRL_SCPERRSTEN1		0x20C
#define SOC_SCTRL_SCPERRSTDIS1		0x210
#define SCTRL_SCPERRSTSTAT1_OFFSET	0x214
#define SCTRL_SCCLKDIV9_OFFSET		0x274
#define SCTRL_SCPEREN4_OFFSET		0x1B0
#define BIT_SCTRL_GT_CLK_UFS_SUBSYS	BIT(14)
#define UFS_SYS_CLK_DIV_224M		0x003F0006

/* Vendor hufs_uic_write_reg (0x15be730) polls DME_LOCAL_OPC_STATE after
 * EVERY write — up to 4 retries waiting for UniPro to process the write.
 * Without this, rapid-fire writes can be lost (VS_mphy_disable reads 0x0).
 */
static inline void ufs_hisi_unipro_write(struct ufs_hisi_host *host,
					 u32 attr, u32 value)
{
	int retries = 4;
	u32 opc;

	writel(value, host->ufs_unipro_base + (attr << HUFS_UNIPRO_BIT_SHIFT));

	do {
		opc = readl(host->ufs_unipro_base +
			    (DME_LOCAL_OPC_STATE << HUFS_UNIPRO_BIT_SHIFT));
		if (opc != LOCAL_ATTR_BUSY)
			return;
	} while (--retries);
}

static inline int ufs_hisi_unipro_read(struct ufs_hisi_host *host,
				       u32 attr, u32 *value)
{
	int retries = HUFS_UIC_ACCESS_REG_RETRIES;
	u32 opc;

	do {
		*value = readl(host->ufs_unipro_base +
			       (attr << HUFS_UNIPRO_BIT_SHIFT));
		opc = readl(host->ufs_unipro_base +
			    (DME_LOCAL_OPC_STATE << HUFS_UNIPRO_BIT_SHIFT));
	} while ((opc == LOCAL_ATTR_BUSY) && retries--);

	return (opc == LOCAL_ATTR_BUSY) ? -EBUSY : 0;
}

/* Convert standard UIC_ARG_MIB_SEL to hufs UniPro register address.
 * Standard UIC_ARG: (attr << 16) | (sel << 8).
 * HUFS UniPro address space: (lane << 16) | attr.
 *
 * Lane mapping (from vendor snps_to_hufs_addr + pre-link attr table):
 *   sel 0 → lane 0 (default/all lanes)
 *   sel 1 → lane 1 (TX1)
 *   sel 4 → lane 2 (RX0 = MRX0)
 *   sel 5 → lane 3 (RX1 = MRX1)
 *
 * Verified against vendor hufs_mphy_v300_pre_link_attr table where RX
 * attrs use 0x0002xxxx (lane 2) / 0x0003xxxx (lane 3), and against
 * vendor snps_to_hufs_addr @ 0x15be318 which maps sel 4→lane 2/4 and
 * sel 5→lane 3/5 depending on lane count argument.
 */
static inline u32 ufs_hisi_attr_to_hufs(u32 attr_sel)
{
	u32 attr = (attr_sel >> 16) & 0xFFFF;
	u32 sel = (attr_sel >> 8) & 0x7;
	u32 lane;

	switch (sel) {
	case 4:		lane = 2; break;	/* RX0 */
	case 5:		lane = 3; break;	/* RX1 */
	default:	lane = sel; break;	/* 0, 1 pass through */
	}

	return (lane << 16) | (attr & 0xFFFF);
}

static inline int ufs_hisi_dme_set(struct ufs_hisi_host *host, u32 attr_sel,
				   u32 mib_val)
{
	if (!host->ufs_unipro_base)
		return -ENODEV;
	ufs_hisi_unipro_write(host, ufs_hisi_attr_to_hufs(attr_sel), mib_val);
	return 0;
}

static inline int ufs_hisi_dme_get(struct ufs_hisi_host *host, u32 attr_sel,
				   u32 *value)
{
	if (!host->ufs_unipro_base)
		return -ENODEV;
	return ufs_hisi_unipro_read(host, ufs_hisi_attr_to_hufs(attr_sel),
				    value);
}

#endif /* UFS_HISI_H_ */
