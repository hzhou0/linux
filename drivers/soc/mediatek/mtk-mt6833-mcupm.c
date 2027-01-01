// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6833 whole-chip sleep
 *
 * The bootloader starts MCUPM, a small processor that powers the CPU
 * subsystem down once all CPUs are in the deepest idle state. It waits to be
 * told what it may control. Until then that idle state has to stay disabled.
 */

#include <linux/arm-smccc.h>
#include <linux/cpuidle.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/regmap.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#define MTK_SIP_LPM_CONTROL		MTK_SIP_SMC_CMD(0x507)
#define LPM_ID(user, fn)		(0xda000000 | (user) << 16 | (fn))
#define LPM_BLOCK			LPM_ID(1, 8)
#define   LPM_BLOCK_MAIN_CLOCK		0
#define   LPM_BLOCK_PLL			16
#define LPM_BLOCK_LATCH			LPM_ID(1, 9)
#define LPM_BLOCK_DETAIL		LPM_ID(1, 10)
#define LPM_SPM_FW_TYPE			LPM_ID(2, 3)
#define   LPM_SPM_FW_TYPE_MT6833	4
#define LPM_IRQ_ALLOC			LPM_ID(3, 1)
#define LPM_IRQ_CTRL			LPM_ID(3, 2)
#define LPM_IRQ_NUM			LPM_ID(3, 3)
#define LPM_IRQ_WAKE_CAT		LPM_ID(3, 4)
#define LPM_IRQ_WAKE_SRC		LPM_ID(3, 5)
#define LPM_ACT_SET			BIT(0)
#define LPM_ACT_GET			BIT(2)
#define LPM_ACT_PUSH			BIT(3)
#define LPM_ACT_SUBMIT			BIT(5)

/* One bit per mailbox */
#define MCUPM_CTRL_RX_CLR		0x0074
#define MCUPM_CTRL_RX_STA		0x0078
#define MCUPM_CTRL_TX_STA		0x2000
#define MCUPM_CTRL_TX_SET		0x2004

#define MCUPM_MBOX(n)			((n) * 0xa0)
#define MCUPM_MBOX_ANSWER		0x50

/* Mailbox for the power settings */
#define MCUPM_MBOX_POWER		3
#define MCUPM_AP_READY			0x00
#define   MCUPM_AP_READY_MT6360		0x6360
#define MCUPM_PWR_CTRL			0x10
#define   MCUPM_PWR_CTRL_MCUSYS		BIT(0)
#define   MCUPM_PWR_CTRL_BUCK		BIT(1)
#define   MCUPM_PWR_CTRL_ARMPLL		BIT(2)
#define   MCUPM_PWR_CTRL_CM		BIT(3)
#define MCUPM_BUCK_MODE			0x18
#define   MCUPM_BUCK_OFF		2
#define MCUPM_ARMPLL_MODE		0x1c
#define   MCUPM_ARMPLL_OFF		2
#define MCUPM_TASK_STATE		0x20
#define   MCUPM_TASK_INIT		1
#define   MCUPM_TASK_INIT_FINISH	2
#define   MCUPM_TASK_WAIT		3

/* Mailbox for the firmware's own setup */
#define MCUPM_MBOX_PLT			0
#define   MCUPM_PLT_INIT		0x504c5401
#define   MCUPM_PLT_LOG			0x504c5402
#define MCUPM_PLT_LOG_SIZE		SZ_16K
#define MCUPM_PLT_MEM_SIZE		(MCUPM_PLT_LOG_SIZE + SZ_256)

/* Mailbox for the CPU voltage calibration */
#define MCUPM_MBOX_VOLT			7
#define   MCUPM_VOLT_SET_MEM		0
#define MCUPM_VOLT_MEM_SIZE		0x568

#define MCUPM_SLEEP_STATE		"system-sleep"

/*
 * Interrupts the firmware raises again after a sleep, because the GIC is off
 * when they arrive.
 */
struct mcupm_irq {
	u32 hwirq;
	u32 wake_src;
};

#define MCUPM_SPI(n)			((n) + 32)
#define MCUPM_WAKE_KEYPAD		BIT(2)

static const struct mcupm_irq mt6833_irqs[] = {
	{ MCUPM_SPI(74), MCUPM_WAKE_KEYPAD },
	{ MCUPM_SPI(112) },		/* i2c0 */
	{ MCUPM_SPI(364) },		/* GPU */
	{ MCUPM_SPI(365) },
	{ MCUPM_SPI(366) },
	{ MCUPM_SPI(367) },
	{ MCUPM_SPI(368) },
};

/*
 * MT6359 supplies that go into low-power mode, or off, while the clock
 * requests that use them are all off. SRCLKENn is bit n in each field.
 */
#define MT6359_LP_AP			(BIT(0) | BIT(2))
#define MT6359_LP_MODEM			BIT(1)
#define MT6359_LP_CFG			0x6	/* from op_en */

struct mcupm_supply {
	u16 op_mode;
	u16 op_en;
	u8 op_mode_shift;
	u8 users;
	bool off;
};

static const struct mcupm_supply mt6359_lp_supplies[] = {
	{ 0x1520, 0x1514, 0, MT6359_LP_AP },	/* VCORE */
	{ 0x14a0, 0x1494, 0, MT6359_LP_MODEM },	/* VPU */
	{ 0x1820, 0x1814, 0, MT6359_LP_AP },	/* VS1 */
	{ 0x18a0, 0x1894, 0, MT6359_LP_AP },	/* VS2 */
	{ 0x1b9c, 0x1ba0, 10, MT6359_LP_AP },	/* VXO22 */
	{ 0x1bc0, 0x1bc4, 10, MT6359_LP_AP },	/* VRF12 */
	{ 0x1c66, 0x1c6a, 10, MT6359_LP_AP },	/* VA12 */
	{ 0x1c42, 0x1c46, 10, MT6359_LP_MODEM },	/* VA09 */
	{ 0x1c8a, 0x1c8e, 10, MT6359_LP_AP },	/* VAUX18 */
	{ 0x1d0a, 0x1d0e, 10, MT6359_LP_AP },	/* VUSB */
	{ 0x1d42, 0x1d46, 10, MT6359_LP_AP, true },	/* VBIF28 */
	{ 0x1f0a, 0x1f16, 10, MT6359_LP_AP },	/* VSRAM_OTHERS */
};

/* What the firmware checks before it switches the main clock off */
static const char * const mcupm_block_gates[] = {
	"power domains", "infra 0x90", "infra 0x94", "infra 0xac",
	"infra 0xc8", "infra 0xe8", "infra 0xd8", "mm 0x100", "mm 0x110",
	"mm 0x1a0", "mdp 0x100",
};

static const char * const mcupm_block_plls[] = {
	"univpll", "mfgpll", "msdcpll", "tvdpll", "mmpll",
};

struct mcupm {
	void __iomem *mbox;
	void __iomem *ctrl;
	void __iomem *mem;
	phys_addr_t mem_phys;
};

static long mcupm_smc(u32 id, u32 act, u32 arg, u32 arg2)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_LPM_CONTROL, id, act, arg, arg2, 0, 0, 0, &res);

	return (int)res.a0;
}

static int mcupm_set_irqs(struct device *dev)
{
	long ret;
	int i;

	ret = mcupm_smc(LPM_IRQ_ALLOC, LPM_ACT_SET, ARRAY_SIZE(mt6833_irqs), 0);

	for (i = 0; !ret && i < ARRAY_SIZE(mt6833_irqs); i++) {
		ret = mcupm_smc(LPM_IRQ_NUM, LPM_ACT_SET, mt6833_irqs[i].hwirq, 0) ?:
		      mcupm_smc(LPM_IRQ_WAKE_CAT, LPM_ACT_SET, 0, 0) ?:
		      mcupm_smc(LPM_IRQ_WAKE_SRC, LPM_ACT_SET,
				mt6833_irqs[i].wake_src, 0) ?:
		      mcupm_smc(LPM_IRQ_CTRL, LPM_ACT_PUSH, 0, 0);
	}

	if (!ret)
		ret = mcupm_smc(LPM_IRQ_CTRL, LPM_ACT_SUBMIT, 0, 0);

	return ret ? dev_err_probe(dev, -EIO, "wake interrupts refused: %ld\n", ret) : 0;
}

static struct regmap *mcupm_get_pmic(struct device *dev)
{
	struct platform_device *pmic;
	struct device_node *np;
	struct regmap *map;

	np = of_parse_phandle(dev->of_node, "mediatek,pmic", 0);
	if (!np)
		return ERR_PTR(-ENODEV);

	pmic = of_find_device_by_node(np);
	of_node_put(np);
	if (!pmic)
		return ERR_PTR(-EPROBE_DEFER);

	/* The PMIC uses the regmap of its parent, the PMIC wrapper. */
	map = dev_get_regmap(pmic->dev.parent, NULL);
	put_device(&pmic->dev);

	return map ?: ERR_PTR(-EPROBE_DEFER);
}

static int mcupm_set_supplies(struct regmap *pmic)
{
	const struct mcupm_supply *supply;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(mt6359_lp_supplies); i++) {
		supply = &mt6359_lp_supplies[i];

		/* Low power instead of off has to be set before the enable. */
		ret = regmap_set_bits(pmic, supply->op_mode,
				      supply->users << supply->op_mode_shift) ?:
		      regmap_update_bits(pmic, supply->op_en + MT6359_LP_CFG,
					 supply->users,
					 supply->off ? 0 : supply->users) ?:
		      regmap_set_bits(pmic, supply->op_en, supply->users);
		if (ret)
			return ret;
	}

	return 0;
}

static void mcupm_allow_sleep(bool allow)
{
	struct cpuidle_driver *drv;
	int cpu, i;

	for_each_possible_cpu(cpu) {
		drv = cpuidle_get_cpu_driver(per_cpu(cpuidle_devices, cpu));

		for (i = 0; drv && i < drv->state_count; i++)
			if (!strcmp(drv->states[i].name, MCUPM_SLEEP_STATE))
				cpuidle_driver_state_disabled(drv, i, !allow);
	}
}

static int mcupm_send(struct mcupm *mcupm, unsigned int ch, u32 cmd,
		      phys_addr_t addr, u32 size, u32 *answer)
{
	void __iomem *mbox = mcupm->mbox + MCUPM_MBOX(ch);
	u32 val;
	int ret;

	writel(cmd, mbox);
	writel(lower_32_bits(addr), mbox + 0x4);
	writel(size, mbox + 0x8);
	writel(BIT(ch), mcupm->ctrl + MCUPM_CTRL_TX_SET);

	ret = readl_poll_timeout(mcupm->ctrl + MCUPM_CTRL_RX_STA, val,
				 val & BIT(ch), 100, 2000000);
	if (ret)
		return ret;

	*answer = readl(mbox + MCUPM_MBOX_ANSWER);
	writel(BIT(ch), mcupm->ctrl + MCUPM_CTRL_RX_CLR);

	return 0;
}

/* The firmware wants room for a log, even though the log stays off. */
static int mcupm_init_platform(struct mcupm *mcupm)
{
	const u32 header[] = {
		MCUPM_PLT_INIT, 16, MCUPM_PLT_MEM_SIZE, 16,
		/* log: size of this header, off, where its position starts */
		MCUPM_PLT_LOG, 24, 0, 24,
		/* log buffer: offset from the log header, size, read, write */
		32, MCUPM_PLT_LOG_SIZE, 0, 0,
	};
	u32 answer;
	int ret;

	memcpy_toio(mcupm->mem, header, sizeof(header));
	writel(MCUPM_PLT_INIT, mcupm->mem + MCUPM_PLT_MEM_SIZE - sizeof(u32));

	ret = mcupm_send(mcupm, MCUPM_MBOX_PLT, MCUPM_PLT_INIT, mcupm->mem_phys,
			 MCUPM_PLT_MEM_SIZE, &answer);
	if (ret)
		return ret;

	return answer ? 0 : -EIO;
}

/* All zero leaves the calibration off, and the voltages to cpufreq. */
static int mcupm_init_volt(struct mcupm *mcupm)
{
	u32 answer;
	int ret;

	memset_io(mcupm->mem + MCUPM_PLT_MEM_SIZE, 0, MCUPM_VOLT_MEM_SIZE);

	ret = mcupm_send(mcupm, MCUPM_MBOX_VOLT, MCUPM_VOLT_SET_MEM,
			 mcupm->mem_phys + MCUPM_PLT_MEM_SIZE,
			 MCUPM_VOLT_MEM_SIZE, &answer);
	if (ret)
		return ret;

	return answer ? -EIO : 0;
}

static int mcupm_start(struct device *dev, struct mcupm *mcupm)
{
	void __iomem *mbox = mcupm->mbox + MCUPM_MBOX(MCUPM_MBOX_POWER);
	u32 state;
	int ret;

	if (readl(mbox + MCUPM_TASK_STATE) != MCUPM_TASK_INIT)
		return dev_err_probe(dev, -EBUSY, "firmware in state %u\n",
				     readl(mbox + MCUPM_TASK_STATE));

	ret = mcupm_init_platform(mcupm);
	if (ret)
		return ret;

	ret = mcupm_init_volt(mcupm);
	if (ret)
		return ret;

	writel(MCUPM_BUCK_OFF, mbox + MCUPM_BUCK_MODE);
	writel(MCUPM_ARMPLL_OFF, mbox + MCUPM_ARMPLL_MODE);
	writel(MCUPM_PWR_CTRL_MCUSYS | MCUPM_PWR_CTRL_BUCK |
	       MCUPM_PWR_CTRL_ARMPLL | MCUPM_PWR_CTRL_CM,
	       mbox + MCUPM_PWR_CTRL);
	writel(MCUPM_AP_READY_MT6360, mbox + MCUPM_AP_READY);

	return readl_poll_timeout(mbox + MCUPM_TASK_STATE, state,
				  state == MCUPM_TASK_INIT_FINISH ||
				  state == MCUPM_TASK_WAIT,
				  1000, 2000000);
}

static int mcupm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pm_qos_request qos = {};
	struct regmap *pmic;
	struct mcupm mcupm;
	struct resource res;
	long type;
	int ret;

	mcupm_allow_sleep(false);

	pmic = mcupm_get_pmic(dev);
	if (IS_ERR(pmic))
		return dev_err_probe(dev, PTR_ERR(pmic), "no PMIC\n");

	mcupm.mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(mcupm.mbox))
		return PTR_ERR(mcupm.mbox);

	mcupm.ctrl = devm_platform_ioremap_resource_byname(pdev, "ctrl");
	if (IS_ERR(mcupm.ctrl))
		return PTR_ERR(mcupm.ctrl);

	/* The firmware keeps using this memory. */
	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return ret;

	mcupm.mem = devm_ioremap_resource_wc(dev, &res);
	if (IS_ERR(mcupm.mem))
		return PTR_ERR(mcupm.mem);

	mcupm.mem_phys = res.start;

	type = mcupm_smc(LPM_SPM_FW_TYPE, LPM_ACT_GET, 0, 0);
	if (type != LPM_SPM_FW_TYPE_MT6833)
		return dev_err_probe(dev, -ENODEV,
				     "unknown power controller firmware %ld\n", type);

	ret = mcupm_set_irqs(dev);
	if (ret)
		return ret;

	/* Keep the CPUs on while MCUPM takes over. */
	cpu_latency_qos_add_request(&qos, 0);
	ret = mcupm_start(dev, &mcupm);
	cpu_latency_qos_remove_request(&qos);
	if (ret)
		return dev_err_probe(dev, ret, "firmware did not start\n");

	ret = mcupm_set_supplies(pmic);
	if (ret)
		return dev_err_probe(dev, ret, "could not set up the supplies\n");

	/* Collect all of what blocks the main clock, not only the first. */
	mcupm_smc(LPM_BLOCK_LATCH, LPM_ACT_SET, 0, 0);

	mcupm_allow_sleep(true);

	return 0;
}

static int mcupm_resume_noirq(struct device *dev)
{
	unsigned long blocked;
	int i;

	blocked = (u32)mcupm_smc(LPM_BLOCK, LPM_ACT_GET, LPM_BLOCK_MAIN_CLOCK, 0);

	for (i = 0; i < ARRAY_SIZE(mcupm_block_gates); i++)
		if (blocked & BIT(i))
			dev_warn(dev, "main clock stayed on for %s, bits %#x\n",
				 mcupm_block_gates[i],
				 (u32)mcupm_smc(LPM_BLOCK_DETAIL, LPM_ACT_GET,
						LPM_BLOCK_MAIN_CLOCK, i));

	for (i = 0; i < ARRAY_SIZE(mcupm_block_plls); i++)
		if (blocked & BIT(LPM_BLOCK_PLL + i))
			dev_warn(dev, "main clock stayed on for %s\n",
				 mcupm_block_plls[i]);

	return 0;
}

static const struct dev_pm_ops mcupm_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(NULL, mcupm_resume_noirq)
};

static const struct of_device_id mcupm_of_match[] = {
	{ .compatible = "mediatek,mt6833-mcupm" },
	{ }
};

static struct platform_driver mcupm_driver = {
	.probe = mcupm_probe,
	.driver = {
		.name = "mt6833-mcupm",
		.of_match_table = mcupm_of_match,
		.pm = pm_sleep_ptr(&mcupm_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mcupm_driver);
