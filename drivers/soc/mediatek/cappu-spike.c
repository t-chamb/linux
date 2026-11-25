// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bring-up aid for the Xiaomi Mi Pad 3, not for upstream.
 *
 * The stock LK hands over with the TOPRGU watchdog disabled, so a kernel that hangs
 * before userspace sits forever. Arm it the way the stock kernel runs it, with the
 * external (PMIC) reset on: a bare-metal canary showed that reset is clean and keeps
 * DRAM intact, so LineageOS then reads the ramoops console zone (0 bit errors in 4 KB).
 * Without the external reset the board stays stuck with no preloader on USB. mtk_wdt
 * finds it running when it probes and keeps it fed from then on.
 */
#include <linux/moduleparam.h>
#include <linux/delay.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/panic_notifier.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/sched.h>
#include <linux/string.h>

#define CAPPU_WDT_BASE		0x10007000
#define WDT_MODE		0x00
#define WDT_MODE_EN		BIT(0)
#define WDT_MODE_EXRST_EN	BIT(2)
#define WDT_MODE_KEY		0x22000000
#define WDT_LENGTH		0x04
#define WDT_LENGTH_KEY		0x8
#define WDT_RST			0x08
#define WDT_RST_RELOAD		0x1971
#define CAPPU_WDT_TIMEOUT_S	31

static int __init cappu_spike_arm_watchdog(void)
{
	void __iomem *wdt;
	u32 before;

	if (!of_machine_is_compatible("xiaomi,cappu"))
		return 0;

	wdt = ioremap(CAPPU_WDT_BASE, 0x100);
	if (!wdt)
		return -ENOMEM;

	before = readl(wdt + WDT_MODE);
	writel(((CAPPU_WDT_TIMEOUT_S << 6) << 5) | WDT_LENGTH_KEY, wdt + WDT_LENGTH);
	writel(WDT_RST_RELOAD, wdt + WDT_RST);
	writel(WDT_MODE_KEY | WDT_MODE_EXRST_EN | WDT_MODE_EN, wdt + WDT_MODE);
	pr_info("cappu-spike: watchdog armed, %d s, external reset (WDT_MODE was 0x%08x)\n",
		CAPPU_WDT_TIMEOUT_S, before);
	iounmap(wdt);
	return 0;
}
early_initcall(cappu_spike_arm_watchdog);

/*
 * Display-state tracer. LK hands over with the display pipeline scanning out
 * 0xfcf00000; by the time init runs, MMSYS is back at reset defaults (all clocks
 * gated, OVL0 off). Snapshot a few registers at early_initcall and report, with the
 * culprit's name, the first driver probe or initcall after which they differ.
 */
static void __iomem *cappu_mmsys, *cappu_ovl0, *cappu_dsi0;
static u32 cappu_mm_last[5];
static bool cappu_mm_reported;

static void cappu_mm_read(u32 *v)
{
	v[0] = readl(cappu_mmsys + 0x100);	/* MMSYS_CG_CON0 */
	v[1] = readl(cappu_mmsys + 0x110);	/* MMSYS_CG_CON1 */
	v[2] = readl(cappu_ovl0 + 0x00c);	/* OVL0 EN */
	v[3] = readl(cappu_ovl0 + 0xf40);	/* OVL0 L0_ADDR */
	v[4] = readl(cappu_dsi0 + 0x014);	/* DSI0 MODE_CTRL */
}

static void cappu_ovl_watch(const char *what);

void cappu_mm_check(const char *what)
{
	u32 now[5];

	if (!cappu_mmsys)
		return;
	cappu_ovl_watch(what);
	if (cappu_mm_reported)
		return;
	cappu_mm_read(now);
	if (!memcmp(now, cappu_mm_last, sizeof(now)))
		return;
	pr_info("cappu-mm: display state changed after %s: CG0 %08x->%08x CG1 %08x->%08x OVL0.EN %x->%x L0_ADDR %08x->%08x DSI0.MODE %x->%x\n",
		what, cappu_mm_last[0], now[0], cappu_mm_last[1], now[1], cappu_mm_last[2], now[2],
		cappu_mm_last[3], now[3], cappu_mm_last[4], now[4]);
	memcpy(cappu_mm_last, now, sizeof(now));
	/* keep reporting only while the pipeline still looks alive */
	if (now[0] == 0xffffffff)
		cappu_mm_reported = true;
}

/*
 * Overlay liveness: is OVL0 still producing pixels? Its position counter moves every
 * few microseconds while a frame is being fetched.
 */
static void __iomem *cappu_larb0, *cappu_infra, *cappu_m4u;
static bool cappu_ovl_dead_reported;
static bool cappu_ovl_watch_on;

static bool cappu_ovl_alive(void)
{
	u32 pos = readl(cappu_ovl0 + 0x244), flow = readl(cappu_ovl0 + 0x240);
	int i;

	for (i = 0; i < 5; i++) {
		udelay(400);
		if (readl(cappu_ovl0 + 0x244) != pos || readl(cappu_ovl0 + 0x240) != flow)
			return true;
	}
	return false;
}

void cappu_ovl_state(const char *tag)
{
	u32 flow, pos, rdma;
	bool alive;

	if (!cappu_mmsys)
		return;
	alive = cappu_ovl_alive();
	flow = readl(cappu_ovl0 + 0x240);
	pos = readl(cappu_ovl0 + 0x244);
	rdma = readl(cappu_ovl0 + 0x24c);
	pr_info("cappu-ovl %s: %s fsm %03x run %d flow %08x pos x %u y %u rdma0 %08x (busy %d greq %d) EN %x SRC %x CG0 %08x larb0.MMU_EN %08x INFRA_PDN %08x M4U ctrl %08x misc %08x DSI0.MODE %x\n",
		tag, alive ? "ALIVE" : "still", flow & 0x3ff, (flow >> 27) & 1, flow,
		pos & 0x1fff, (pos >> 16) & 0x1fff, rdma, (rdma >> 30) & 1, (rdma >> 31) & 1,
		readl(cappu_ovl0 + 0x00c), readl(cappu_ovl0 + 0x02c),
		readl(cappu_mmsys + 0x100), readl(cappu_larb0 + 0xf00),
		readl(cappu_infra + 0x048), readl(cappu_m4u + 0x110), readl(cappu_m4u + 0x048),
		readl(cappu_dsi0 + 0x014));
}
EXPORT_SYMBOL_GPL(cappu_ovl_state);

/* called after every probe and initcall: report the first one after which OVL0 stands still */
static void cappu_ovl_watch(const char *what)
{
	/* costs about 0.4 ms per probe: only when chasing a handover problem */
	if (!cappu_ovl_watch_on)
		return;
	if (cappu_ovl_dead_reported || !cappu_larb0)
		return;
	if (cappu_ovl_alive())
		return;
	cappu_ovl_dead_reported = true;
	pr_info("cappu-ovl: the overlay stands still after %s\n", what);
	cappu_ovl_state("standing still");
}

static int __init cappu_spike_mm_trace(void)
{
	if (!of_machine_is_compatible("xiaomi,cappu"))
		return 0;
	cappu_mmsys = ioremap(0x14000000, 0x1000);
	cappu_ovl0 = ioremap(0x1400c000, 0x1000);
	cappu_dsi0 = ioremap(0x1401b000, 0x1000);
	if (!cappu_mmsys || !cappu_ovl0 || !cappu_dsi0) {
		cappu_mmsys = NULL;
		return -ENOMEM;
	}
	cappu_larb0 = ioremap(0x14021000, 0x1000);
	cappu_infra = ioremap(0x10001000, 0x1000);
	cappu_m4u = ioremap(0x10205000, 0x1000);
	if (!cappu_larb0 || !cappu_infra || !cappu_m4u) {
		cappu_mmsys = NULL;
		return -ENOMEM;
	}
	cappu_mm_read(cappu_mm_last);
	{
		void __iomem *spm = ioremap(0x10006000, 0x1000);

		if (spm) {
			pr_info("cappu-mm: at early_initcall: SPM PWR_STATUS %08x PWR_STATUS_2ND %08x DIS_PWR_CON %08x\n",
				readl(spm + 0x60c), readl(spm + 0x610), readl(spm + 0x23c));
			iounmap(spm);
		}
	}
	pr_info("cappu-mm: at early_initcall: CG0 %08x CG1 %08x OVL0.EN %x L0_ADDR %08x DSI0.MODE %x\n",
		cappu_mm_last[0], cappu_mm_last[1], cappu_mm_last[2], cappu_mm_last[3],
		cappu_mm_last[4]);
	return 0;
}
early_initcall(cappu_spike_mm_trace);

/*
 * Make every exit from this kernel land in LK's fastboot instead of the boot partition:
 * set the stock "fast boot" flag, RTC_PDN1 bit 13, which the vendor kernel sets for
 * "reboot bootloader" (rtc_mark_fast) and LK clears when it acts on it. With it set, a
 * reboot, panic, watchdog reset or long-press reset all end in fastboot, where the host
 * can flash the next image or run "fastboot reboot" for LineageOS.
 */
#define CAPPU_RTC_BBPU			0xe000
#define CAPPU_RTC_BBPU_CBUSY		BIT(6)
#define CAPPU_RTC_PDN1			0xe02c
#define CAPPU_RTC_PDN1_FAST_BOOT	BIT(13)
#define CAPPU_RTC_WRTGR			0xe03c

/*
 * cappu_spike.fastboot: 1 (the default) sets the flag at boot, 0 leaves it alone or,
 * written at run time, takes it back, so that a system that is meant to be used
 * rather than tested restarts into the regular boot.
 */
static struct regmap *cappu_rtc_regmap;
static bool cappu_fastboot = true;

static int cappu_fastboot_flag_write(bool on)
{
	u32 before = 0, after = 0, bbpu;
	int ret;

	ret = regmap_read(cappu_rtc_regmap, CAPPU_RTC_PDN1, &before);
	if (!ret)
		ret = regmap_write(cappu_rtc_regmap, CAPPU_RTC_PDN1,
				   on ? before | CAPPU_RTC_PDN1_FAST_BOOT :
					before & ~CAPPU_RTC_PDN1_FAST_BOOT);
	if (!ret)
		ret = regmap_write(cappu_rtc_regmap, CAPPU_RTC_WRTGR, 1);
	if (!ret)
		ret = regmap_read_poll_timeout(cappu_rtc_regmap, CAPPU_RTC_BBPU, bbpu,
					       !(bbpu & CAPPU_RTC_BBPU_CBUSY), 1000, 500000);
	regmap_read(cappu_rtc_regmap, CAPPU_RTC_PDN1, &after);
	pr_info("cappu-spike: next reset lands in %s (RTC_PDN1 %#x -> %#x, ret %d)\n",
		on ? "fastboot" : "the regular boot", before, after, ret);
	return ret;
}

static int cappu_fastboot_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret = kstrtobool(val, &on);

	if (ret)
		return ret;
	/* before the PMIC is there: the initcall below applies it */
	if (cappu_rtc_regmap) {
		ret = cappu_fastboot_flag_write(on);
		if (ret)
			return ret;
	}
	cappu_fastboot = on;
	return 0;
}

static const struct kernel_param_ops cappu_fastboot_ops = {
	.set = cappu_fastboot_set,
	.get = param_get_bool,
};
module_param_cb(fastboot, &cappu_fastboot_ops, &cappu_fastboot, 0644);

static int __init cappu_spike_fastboot_flag(void)
{
	struct platform_device *pdev;
	struct mt6397_chip *chip;
	struct device_node *np;

	if (!of_machine_is_compatible("xiaomi,cappu"))
		return 0;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6397");
	if (!np)
		return -ENODEV;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -ENODEV;

	chip = platform_get_drvdata(pdev);
	if (!chip || !chip->regmap) {
		pr_warn("cappu-spike: PMIC not probed, fastboot flag not set\n");
		put_device(&pdev->dev);
		return -ENODEV;
	}

	/* the PMIC is never unbound on this board: keep its regmap for the parameter */
	cappu_rtc_regmap = chip->regmap;
	if (cappu_fastboot)
		cappu_fastboot_flag_write(true);
	return 0;
}
late_initcall(cappu_spike_fastboot_flag);

/*
 * Leave the BCM4356 in reset whenever this kernel restarts or panics. A warm reset does
 * not power-cycle the chip, and LineageOS's bcmdhd only raises WL_REG_ON and expects a
 * fresh chip; a direct reset from here into LineageOS with Wi-Fi up gave a boot loop
 * (2026-11-22). WL_REG_ON is GPIO31, BT_REG_ON is GPIO32; clear both data-out bits.
 */
#define CAPPU_GPIO_BASE		0x10005000
#define CAPPU_GPIO_DOUT1_CLR	0x418
#define CAPPU_GPIO_DOUT2_CLR	0x428

static void __iomem *cappu_gpio;

static void cappu_wifi_bt_reset(void)
{
	writel(BIT(15), cappu_gpio + CAPPU_GPIO_DOUT1_CLR);
	writel(BIT(0), cappu_gpio + CAPPU_GPIO_DOUT2_CLR);
}

static int cappu_restart_notify(struct notifier_block *nb, unsigned long mode, void *cmd)
{
	cappu_wifi_bt_reset();
	return NOTIFY_DONE;
}

static struct notifier_block cappu_restart_nb = {
	.notifier_call = cappu_restart_notify,
	.priority = 200,	/* before the watchdog's restart handler */
};

static struct notifier_block cappu_panic_nb = {
	.notifier_call = cappu_restart_notify,
};

static int __init cappu_spike_wifi_reset_init(void)
{
	if (!of_machine_is_compatible("xiaomi,cappu"))
		return 0;

	cappu_gpio = ioremap(CAPPU_GPIO_BASE, 0x1000);
	if (!cappu_gpio)
		return -ENOMEM;

	register_restart_handler(&cappu_restart_nb);
	atomic_notifier_chain_register(&panic_notifier_list, &cappu_panic_nb);
	return 0;
}
device_initcall(cappu_spike_wifi_reset_init);
