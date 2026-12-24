// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bring-up aid for the Xiaomi Mi Pad 3, not for upstream.
 *
 * The stock LK hands over with the TOPRGU watchdog running in its own setting (two
 * stages of 15 s, WDT_MODE 0x5d). Arm it the way the stock kernel runs it, one stage
 * with the external (PMIC) reset on: a bare-metal canary showed that reset is clean
 * and keeps DRAM intact, so LineageOS then reads the ramoops console zone (0 bit
 * errors in 4 KB). Without the external reset the board stays stuck with no preloader
 * on USB. mtk_wdt finds it running when it probes and keeps it fed from then on.
 *
 * The preloader tells a restart from a start by the "auto restart" bit of the mode
 * register (the stock kernel sets it in wdt_arch_reset(); mainline calls the same bit
 * AUTO_START and leaves it alone). Without it a reset that is to end in the boot
 * partition is not taken for a restart: the tablet goes round preloader and LK every
 * 16 s and never starts a kernel (the fastboot and recovery flags are acted on
 * either way). With it LK reports "wdt_by_pass_pwk" and boots. mtk_wdt keeps the bit
 * through its own writes of the register, so setting it here covers restart, panic
 * and the watchdog's own reset.
 *
 * That bit has a second effect. A reset by the watchdog's timeout with it set is what
 * the preloader hands to LK as an abnormal boot, and LK then runs its crash dump
 * (kedump_mini) before it looks at anything else: it takes the stock kernel's
 * mini-dump record at 0x444f0000 and copies what that points to into the expdb
 * partition. On 2026-11-26, after a hang of this kernel and the watchdog's reset, LK
 * did not come back from that: its own watchdog reset it 36.0 s after the preloader
 * had left, which is again such a reset, twelve times in a row, until a software
 * reset from the preloader's download mode broke the chain. The record was the stock
 * kernel's, left in memory from its last boot; where in the dump LK stops is not
 * known. LK skips the dump when the record's first byte is 0x81, which is what it
 * writes there itself after a dump ("already dumped in lk"), so that byte is written
 * at every start of this kernel. The stock kernel writes its record anew when it
 * boots.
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
#include <linux/sysfs.h>

#define CAPPU_WDT_BASE		0x10007000
#define WDT_MODE		0x00
#define WDT_MODE_EN		BIT(0)
#define WDT_MODE_EXRST_EN	BIT(2)
#define WDT_MODE_AUTO_RESTART	BIT(4)
#define WDT_MODE_KEY		0x22000000
#define WDT_LENGTH		0x04
#define WDT_LENGTH_KEY		0x8
#define WDT_RST			0x08
#define WDT_RST_RELOAD		0x1971
#define WDT_STA			0x0c
#define WDT_NONRST		0x20
#define WDT_NONRST2		0x24
#define CAPPU_WDT_TIMEOUT_S	31

#define CAPPU_MINIDUMP_BASE	0x444f0000	/* reserved, no-map, in the board's DTS */
#define CAPPU_MINIDUMP_DONE	0x81

static void __iomem *cappu_wdt;

static u32 cappu_watchdog_arm(void)
{
	u32 before = readl(cappu_wdt + WDT_MODE);

	writel(((CAPPU_WDT_TIMEOUT_S << 6) << 5) | WDT_LENGTH_KEY, cappu_wdt + WDT_LENGTH);
	writel(WDT_RST_RELOAD, cappu_wdt + WDT_RST);
	writel(WDT_MODE_KEY | WDT_MODE_AUTO_RESTART | WDT_MODE_EXRST_EN | WDT_MODE_EN,
	       cappu_wdt + WDT_MODE);
	return before;
}

/*
 * For a test only: 1 puts the first byte of the mini-dump record back to what the
 * stock kernel writes there, so that LK runs its crash dump after the next watchdog reset;
 * 0 marks it as dumped again. /sys/module/cappu_spike/parameters/lk_dump
 */
static bool cappu_lk_dump;

static int cappu_lk_dump_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	u8 *dump;
	int ret = kstrtobool(val, &on);

	if (ret)
		return ret;
	dump = memremap(CAPPU_MINIDUMP_BASE, PAGE_SIZE, MEMREMAP_WB);
	if (!dump)
		return -ENOMEM;
	/* 0x7f: the record is an ELF header; the mark of an earlier boot stays in DRAM */
	dump[0] = on ? 0x7f : CAPPU_MINIDUMP_DONE;
	pr_info("cappu-spike: mini-dump record's first byte set to 0x%02x\n", dump[0]);
	memunmap(dump);
	cappu_lk_dump = on;
	return 0;
}

static const struct kernel_param_ops cappu_lk_dump_ops = {
	.set = cappu_lk_dump_set,
	.get = param_get_bool,
};
module_param_cb(lk_dump, &cappu_lk_dump_ops, &cappu_lk_dump, 0644);

static int __init cappu_spike_arm_watchdog(void)
{
	u8 *dump;

	if (!of_machine_is_compatible("xiaomi,cappu"))
		return 0;

	cappu_wdt = ioremap(CAPPU_WDT_BASE, 0x100);
	if (!cappu_wdt)
		return -ENOMEM;

	pr_info("cappu-spike: watchdog armed, %d s, external reset (WDT_MODE was 0x%08x, status 0x%08x, nonrst 0x%08x 0x%08x)\n",
		CAPPU_WDT_TIMEOUT_S, cappu_watchdog_arm(), readl(cappu_wdt + WDT_STA),
		readl(cappu_wdt + WDT_NONRST), readl(cappu_wdt + WDT_NONRST2));

	dump = memremap(CAPPU_MINIDUMP_BASE, PAGE_SIZE, MEMREMAP_WB);
	if (dump) {
		pr_info("cappu-spike: mini-dump record at %#x starts with 0x%02x, marked as dumped for LK\n",
			CAPPU_MINIDUMP_BASE, dump[0]);
		dump[0] = CAPPU_MINIDUMP_DONE;
		memunmap(dump);
	} else {
		pr_warn("cappu-spike: cannot map the mini-dump record: a watchdog reset may loop in LK\n");
	}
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
 * Where an exit from this kernel lands is decided by LK from two flags in RTC_PDN1 that
 * the vendor kernel sets for "reboot bootloader" (rtc_mark_fast, bit 13) and "reboot
 * recovery" (rtc_mark_recovery, bits 5:4 = 01), and that LK clears when it acts on them.
 * With one of them set, a reboot, panic, watchdog reset or long-press reset all end
 * there: in fastboot, where a host can flash the next image or run "fastboot reboot" for
 * LineageOS, or in the recovery slot. With neither, LK starts the boot slot.
 *
 * One slot holds the boot menu and the other LineageOS 19.1, and that can be either way
 * round, so the places an exit names are fastboot, the menu and 19.1, and the slot each
 * of the last two is in comes from how LK started the menu: the boot mode it passes in
 * /chosen/atag,boot. A kernel the menu starts with kexec gets the same device tree and
 * so the same answer.
 */
#define CAPPU_RTC_BBPU			0xe000
#define CAPPU_RTC_BBPU_CBUSY		BIT(6)
#define CAPPU_RTC_PDN1			0xe02c
#define CAPPU_RTC_PDN1_RECOVERY_MASK	GENMASK(5, 4)
#define CAPPU_RTC_PDN1_RECOVERY		BIT(4)
#define CAPPU_RTC_PDN1_FAST_BOOT	BIT(13)
#define CAPPU_RTC_WRTGR			0xe03c

enum cappu_exit { CAPPU_EXIT_LINEAGE19, CAPPU_EXIT_FASTBOOT, CAPPU_EXIT_MENU };
static const char *const cappu_exit_names[] = { "lineage19", "fastboot", "menu" };
/* The names from when the menu was always in the recovery slot: the same places. */
static const char *const cappu_exit_old_names[] = { "normal", "fastboot", "recovery" };

/*
 * cappu_spike.exit: fastboot (the default, set once the PMIC is there), menu or
 * lineage19. A system that is meant to be used rather than tested writes "menu" when
 * it is up, so that a restart or a panic brings the menu back instead of leaving the
 * tablet at the fastboot screen; a failure before that still ends in fastboot and
 * cannot loop. "reboot recovery" picks lineage19 for one restart.
 * cappu_spike.fastboot is the same switch as a boolean (off is lineage19).
 */
static struct regmap *cappu_rtc_regmap;
static enum cappu_exit cappu_exit = CAPPU_EXIT_FASTBOOT;
static bool cappu_fastboot = true;
static bool cappu_menu_in_boot;

#define CAPPU_ATAG_BOOT_RECOVERY	2	/* LK's RECOVERY_BOOT */

/*
 * LK's boot mode, the third word of atag,boot ({size 3, tag 0x41000802, mode}, in LK's
 * little-endian byte order): RECOVERY when it loaded the recovery slot (the volume up
 * key, the RTC flag or the misc partition's "boot-recovery"); NORMAL, KPOC, ALARM and
 * the other modes that start a kernel load the boot slot.
 */
static void __init cappu_menu_slot_find(void)
{
	const __le32 *tag;
	int len = 0;

	tag = of_get_property(of_chosen, "atag,boot", &len);
	if (!tag || len < 3 * sizeof(*tag)) {
		pr_warn("cappu-spike: no atag,boot, taking the menu to be in the recovery slot\n");
		return;
	}
	cappu_menu_in_boot = le32_to_cpu(tag[2]) != CAPPU_ATAG_BOOT_RECOVERY;
	pr_info("cappu-spike: LK started the menu in boot mode %u: the menu is in the %s slot\n",
		le32_to_cpu(tag[2]), cappu_menu_in_boot ? "boot" : "recovery");
}

static int cappu_exit_write(enum cappu_exit mode)
{
	u32 before = 0, after = 0, bbpu, val;
	int ret;

	ret = regmap_read(cappu_rtc_regmap, CAPPU_RTC_PDN1, &before);
	val = before & ~(CAPPU_RTC_PDN1_FAST_BOOT | CAPPU_RTC_PDN1_RECOVERY_MASK);
	if (mode == CAPPU_EXIT_FASTBOOT)
		val |= CAPPU_RTC_PDN1_FAST_BOOT;
	else if ((mode == CAPPU_EXIT_MENU) != cappu_menu_in_boot)
		val |= CAPPU_RTC_PDN1_RECOVERY;
	if (!ret)
		ret = regmap_write(cappu_rtc_regmap, CAPPU_RTC_PDN1, val);
	if (!ret)
		ret = regmap_write(cappu_rtc_regmap, CAPPU_RTC_WRTGR, 1);
	if (!ret)
		ret = regmap_read_poll_timeout(cappu_rtc_regmap, CAPPU_RTC_BBPU, bbpu,
					       !(bbpu & CAPPU_RTC_BBPU_CBUSY), 1000, 500000);
	regmap_read(cappu_rtc_regmap, CAPPU_RTC_PDN1, &after);
	pr_info("cappu-spike: next reset lands in %s (RTC_PDN1 %#x -> %#x, ret %d)\n",
		cappu_exit_names[mode], before, after, ret);
	return ret;
}

static int cappu_exit_apply(enum cappu_exit mode)
{
	int ret = 0;

	/* before the PMIC is there: the initcall below applies it */
	if (cappu_rtc_regmap)
		ret = cappu_exit_write(mode);
	if (!ret) {
		cappu_exit = mode;
		cappu_fastboot = mode == CAPPU_EXIT_FASTBOOT;
	}
	return ret;
}

static int cappu_exit_set(const char *val, const struct kernel_param *kp)
{
	int mode = sysfs_match_string(cappu_exit_names, val);

	if (mode < 0)
		mode = sysfs_match_string(cappu_exit_old_names, val);
	return mode < 0 ? mode : cappu_exit_apply(mode);
}

static int cappu_exit_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%s\n", cappu_exit_names[cappu_exit]);
}

static const struct kernel_param_ops cappu_exit_ops = {
	.set = cappu_exit_set,
	.get = cappu_exit_get,
};
module_param_cb(exit, &cappu_exit_ops, NULL, 0644);

static int cappu_fastboot_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret = kstrtobool(val, &on);

	return ret ? ret : cappu_exit_apply(on ? CAPPU_EXIT_FASTBOOT : CAPPU_EXIT_LINEAGE19);
}

static const struct kernel_param_ops cappu_fastboot_ops = {
	.set = cappu_fastboot_set,
	.get = param_get_bool,
};
module_param_cb(fastboot, &cappu_fastboot_ops, &cappu_fastboot, 0644);

/*
 * Two restarts mean a place whatever the standing choice is: "reboot bootloader" is
 * fastboot, and "reboot recovery" is LineageOS 19.1, so that the power menu's "restart
 * to recovery" leads from a system the menu started to 19.1.
 */
static int cappu_reboot_notify(struct notifier_block *nb, unsigned long code, void *cmd)
{
	/*
	 * After the watchdog core's own notifier, which stops the watchdog: from here
	 * to the end of a power-off nothing else would notice a hang (see
	 * cappu_power_off()). A halt is the same dark tablet, and is what a power-off
	 * turns into when the kernel finds no handler for it. A restart has the
	 * shutdown of every device still ahead of it.
	 */
	if (cappu_wdt)
		cappu_watchdog_arm();
	if (!cappu_rtc_regmap || code != SYS_RESTART || !cmd)
		return NOTIFY_DONE;
	if (!strcmp(cmd, "bootloader"))
		cappu_exit_write(CAPPU_EXIT_FASTBOOT);
	else if (!strcmp(cmd, "recovery"))
		cappu_exit_write(CAPPU_EXIT_LINEAGE19);
	return NOTIFY_DONE;
}

static struct notifier_block cappu_reboot_nb = {
	.notifier_call = cappu_reboot_notify,
	.priority = -1,
};

/*
 * Power off, the way the stock kernel does it (mt_power_off()): write the RTC's BBPU
 * register with its power-hold bit clear, and the PMIC takes the rails away. The
 * stock kernel then waits a second and, still running because a charger holds the
 * PMIC up, resets into its charging mode; here that case is a restart, which the
 * standing exit sends back to this system.
 *
 * Seen on 2026-11-26 with the USB cable in: the preloader was on USB 6 s after the
 * command and the log of the boot before was gone from ramoops, which a restart
 * keeps. So the rails did drop, the cable switched the tablet on again, and LK
 * started this system as the standing exit says. Without a cable it has not been
 * tried.
 *
 * The kernel only starts a power-off when a handler of the last stage is registered,
 * and halts otherwise ("Power off not available: System halted instead"). That is
 * where the first try ended, before this function was ever called, and with the
 * watchdog stopped: a dark tablet that only a long press of the Power key brought
 * back. cappu_power_off_last() is that handler; nothing is left for it to do. And
 * the watchdog, which the watchdog core stops before a power-off or a halt, is armed
 * again in the reboot notifier and here: whatever does not switch the tablet off, at
 * whatever stage, ends in a reset half a minute later.
 *
 * In the prepare stage: devices are shut down by then, and the PMIC wrapper can
 * still sleep.
 */
#define CAPPU_RTC_BBPU_PWREN		BIT(0)
#define CAPPU_RTC_BBPU_AUTO		BIT(3)
#define CAPPU_RTC_BBPU_KEY		(0x43 << 8)

static int cappu_power_off(struct sys_off_data *data)
{
	u32 bbpu;

	if (cappu_wdt)
		cappu_watchdog_arm();
	pr_emerg("cappu-spike: power off: watchdog armed again, telling the PMIC\n");
	if (!cappu_rtc_regmap)
		return NOTIFY_DONE;
	regmap_write(cappu_rtc_regmap, CAPPU_RTC_BBPU,
		     CAPPU_RTC_BBPU_KEY | CAPPU_RTC_BBPU_AUTO | CAPPU_RTC_BBPU_PWREN);
	regmap_write(cappu_rtc_regmap, CAPPU_RTC_WRTGR, 1);
	regmap_read_poll_timeout(cappu_rtc_regmap, CAPPU_RTC_BBPU, bbpu,
				 !(bbpu & CAPPU_RTC_BBPU_CBUSY), 1000, 500000);
	msleep(1500);
	pr_emerg("cappu-spike: still powered 1.5 s after the PMIC was told to switch off (a charger keeps it up): restarting\n");
	machine_restart(NULL);
	return NOTIFY_DONE;
}

static int cappu_power_off_last(struct sys_off_data *data)
{
	pr_emerg("cappu-spike: power off: still running at the last stage, the watchdog ends this\n");
	return NOTIFY_DONE;
}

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
	cappu_menu_slot_find();
	cappu_rtc_regmap = chip->regmap;
	cappu_exit_write(cappu_exit);
	register_reboot_notifier(&cappu_reboot_nb);
	register_sys_off_handler(SYS_OFF_MODE_POWER_OFF_PREPARE, SYS_OFF_PRIO_DEFAULT,
				 cappu_power_off, NULL);
	register_sys_off_handler(SYS_OFF_MODE_POWER_OFF, SYS_OFF_PRIO_DEFAULT,
				 cappu_power_off_last, NULL);
	return 0;
}
late_initcall(cappu_spike_fastboot_flag);

/*
 * Leave the BCM4356 in reset whenever this kernel restarts or panics. A warm reset does
 * not power-cycle the chip, and LineageOS's bcmdhd only raises WL_REG_ON and expects a
 * fresh chip. (The boot loop of 2026-11-22 that this was written for was the
 * watchdog's restart bit, see the top of this file; whether bcmdhd copes with a chip
 * left running has not been tried since.) WL_REG_ON is GPIO31, BT_REG_ON is GPIO32;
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
