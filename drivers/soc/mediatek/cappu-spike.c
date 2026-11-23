// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bring-up aid for the Xiaomi Mi Pad 3, not for upstream.
 *
 * The stock LK hands over with the TOPRGU watchdog disabled, so a kernel that hangs
 * before userspace sits forever. Arm it the way the stock kernel runs it, with the
 * external (PMIC) reset on: that reset is clean and keeps DRAM intact, so the ramoops
 * console of the failed boot can be read after it (a bare-metal test payload read
 * back 4 KB with no bit errors). Without the external reset the board stays stuck
 * with no preloader on USB. mtk_wdt finds the watchdog running when it probes and
 * keeps it fed from then on.
 */
#include <linux/delay.h>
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

static int __init cappu_spike_fastboot_flag(void)
{
	struct platform_device *pdev;
	struct mt6397_chip *chip;
	struct device_node *np;
	u32 before = 0, after = 0, bbpu;
	int ret;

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

	ret = regmap_read(chip->regmap, CAPPU_RTC_PDN1, &before);
	if (!ret)
		ret = regmap_write(chip->regmap, CAPPU_RTC_PDN1,
				   before | CAPPU_RTC_PDN1_FAST_BOOT);
	if (!ret)
		ret = regmap_write(chip->regmap, CAPPU_RTC_WRTGR, 1);
	if (!ret)
		ret = regmap_read_poll_timeout(chip->regmap, CAPPU_RTC_BBPU, bbpu,
					       !(bbpu & CAPPU_RTC_BBPU_CBUSY), 1000, 500000);
	regmap_read(chip->regmap, CAPPU_RTC_PDN1, &after);
	pr_info("cappu-spike: next reset lands in fastboot (RTC_PDN1 %#x -> %#x, ret %d)\n",
		before, after, ret);
	put_device(&pdev->dev);
	return 0;
}
late_initcall(cappu_spike_fastboot_flag);

/*
 * Leave the BCM4356 in reset whenever this kernel restarts or panics. A warm reset
 * does not power-cycle the chip, and one direct reset from here into the stock-kernel
 * Android with Wi-Fi up was followed by a boot loop there. The cause was not confirmed;
 * putting the chip in reset costs nothing. WL_REG_ON is GPIO31, BT_REG_ON is GPIO32;
 * clear both data-out bits.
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
