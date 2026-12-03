// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279 系列的 LSP1 看门狗（compatible "zte,zx279131-watchdog"，照本仓 OpenWrt 里 ZX279133 的 "zte,zx279133-watchdog" 的写法；原厂 DT 写作 "zte,lsp1-watchdog"。ZX279131 有两颗：0x14f09000、0x14f0a000）。ZX279133 的看门狗与它同寄存器、同 KEY、同地址 0x14f09000，所以驱动按系列起名。
 *
 * 寄存器与序列（三方核对，ZX279131）：
 *   (1) 原厂 4.1.25 内核的 watchdog_enable（0xffffffc000411ce0）与 hw_watchdog_reset（0xffffffc000411a20）反汇编：解锁 LOCK(+0x1c)=KEY → CONFIG(+0x04)=KEY|0x1f00 → LOAD(+0x08)=KEY|(速率*秒数-1) → FEED(+0x18) 读后写 KEY|(值^0x3c) → 轮询 STATUS(+0x10) 的 bit1（就绪）→ LOCK=KEY|1；日常喂狗（超时不变）是 FEED=KEY|(FEED^0xc)；
 *   (2) 同族 ZX279133 的看门狗驱动（coolsnowwolf-lede 的 OpenWrt target zte（中兴微 ZX279133）里的 target/linux/zte/patches-7.3/140-watchdog-zx279133.patch）同样的寄存器与 KEY，喂狗异或 0x3c；
 *   (3) 2026-11-29 上机只读预检（captures/20261129-kexec-preflight/run-20261129-001812/wdt-regs.txt）读到的原厂在跑的现值：+0x04 低 16 位 0x1f00、+0x08 = 0x3fff（16 秒 × 1024 Hz - 1）、+0x10 = 0x292/0x252，与上面的常量吻合。
 *   三方一致，已核对。本驱动的喂狗取原厂内核日常路径的 0xc。
 *
 * 计数速率（1024 Hz）：原厂内核 dmesg 打印 “zxwdt[N]: heartbeat 16 sec, clock 1024”，取自 ZX279133 的 32768 Hz 输入除 32；这里写成 DT 的 clock-frequency，不去取时钟（U-Boot 没有这颗 SoC 的 clk 驱动）。
 *
 * 到期动作（复位还是中断）没有取证；内存加载验收时它是兜底：U-Boot 不喂就会到期整机复位回原厂系统。
 *
 * 超时：DT 的 timeout-sec，板级取原厂的 16 秒。喂狗由 wdt 类的周期任务经 schedule() 完成，spi-nand 的每次轮询与 zx279_sfc 的每个操作都会调 schedule()，命令行空等输入时也会调，所以 16 秒够用，不会被长操作饿死；死机或卡死时最迟 16 秒整机复位回原厂。
 *
 * stop：只让 U-Boot 不再喂狗，不关硬件：这颗看门狗在 U-Boot 里的用处就是兜底回原厂。原厂的关闭序列已取证（原厂内核 watchdog_disable，0xffffffc000412068，亲验字节：dsb st 后 LOCK=KEY，只写这一笔；写了之后硬件是否停止计时没有上机验证），EL3 上的 PSCI SYSTEM_OFF 用它（arch/arm/mach-zx279/zx279131/psci.c），这里不用。wdt_stop() 返回 0 才会注销周期喂狗任务，之后硬件继续计时、到期整机复位；板级的 reset_cpu() 先停喂再写 TOPCRM 的整机复位序列，复位没生效时原地空转，也就不会有人喂狗。
 */

#include <dm.h>
#include <errno.h>
#include <wdt.h>
#include <asm/io.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <time.h>

#define ZX_WDT_CONFIG		0x04
#define ZX_WDT_LOAD		0x08
#define ZX_WDT_STATUS		0x10
#define ZX_WDT_FEED		0x18
#define ZX_WDT_LOCK		0x1c

#define ZX_WDT_KEY		0x12340000U
#define ZX_WDT_CONFIG_VALUE	(ZX_WDT_KEY | 0x1f00)
#define ZX_WDT_STATUS_READY	(1U << 1)
#define ZX_WDT_LOCKED		(1U << 0)
#define ZX_WDT_FEED_RELOAD_MASK	0x3cU	/* 重新装载后的那次喂狗 */
#define ZX_WDT_FEED_MASK	0x0cU	/* 日常喂狗 */
#define ZX_WDT_MAX_COUNT	0xffffU
#define ZX_WDT_DEFAULT_RATE	1024
#define ZX_WDT_READY_TIMEOUT_US	10000
#define ZX_WDT_EXPIRE_WAIT_US	1500000

struct zx279_lsp1_wdt_priv {
	void __iomem *base;
	u32 rate;
};

static void zx279_lsp1_wdt_feed(struct zx279_lsp1_wdt_priv *priv, u32 mask)
{
	u32 value = readl(priv->base + ZX_WDT_FEED);

	writel(ZX_WDT_KEY | (value ^ mask), priv->base + ZX_WDT_FEED);
}

static int zx279_lsp1_wdt_start(struct udevice *dev, u64 timeout_ms, ulong flags)
{
	struct zx279_lsp1_wdt_priv *priv = dev_get_priv(dev);
	u64 count = (u64)priv->rate * timeout_ms / 1000;
	u32 status;
	int ret;

	if (!count || count - 1 > ZX_WDT_MAX_COUNT)
		return -EINVAL;
	count--;

	writel(ZX_WDT_KEY, priv->base + ZX_WDT_LOCK);
	writel(ZX_WDT_CONFIG_VALUE, priv->base + ZX_WDT_CONFIG);
	writel(ZX_WDT_KEY | (u32)count, priv->base + ZX_WDT_LOAD);
	zx279_lsp1_wdt_feed(priv, ZX_WDT_FEED_RELOAD_MASK);
	ret = readl_poll_timeout(priv->base + ZX_WDT_STATUS, status, status & ZX_WDT_STATUS_READY,
				 ZX_WDT_READY_TIMEOUT_US);
	if (ret) {
		/* 没就绪就保持解锁、不上锁：原厂内核的序列也是就绪之后才上锁 */
		return ret;
	}
	writel(ZX_WDT_KEY | ZX_WDT_LOCKED, priv->base + ZX_WDT_LOCK);
	return 0;
}

static int zx279_lsp1_wdt_reset(struct udevice *dev)
{
	struct zx279_lsp1_wdt_priv *priv = dev_get_priv(dev);

	zx279_lsp1_wdt_feed(priv, ZX_WDT_FEED_MASK);
	return 0;
}

/*
 * 与 ZX279133 驱动的 restart 同：把超时设成 1 秒再等，到期由硬件复位；等不到就返回。
 * 等待用不调 schedule() 的忙等：schedule() 会让周期任务把狗喂下去，1 秒的超时就永远到不了。
 */
static int zx279_lsp1_wdt_expire_now(struct udevice *dev, ulong flags)
{
	int ret = zx279_lsp1_wdt_start(dev, 1000, flags);
	unsigned long begin;

	if (ret)
		return ret;
	begin = timer_get_us();
	while (timer_get_us() - begin < ZX_WDT_EXPIRE_WAIT_US)
		;
	return 0;
}

static int zx279_lsp1_wdt_stop(struct udevice *dev)
{
	return 0;
}

static int zx279_lsp1_wdt_probe(struct udevice *dev)
{
	struct zx279_lsp1_wdt_priv *priv = dev_get_priv(dev);

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;
	priv->rate = dev_read_u32_default(dev, "clock-frequency", ZX_WDT_DEFAULT_RATE);
	return 0;
}

static const struct wdt_ops zx279_lsp1_wdt_ops = {
	.start = zx279_lsp1_wdt_start,
	.stop = zx279_lsp1_wdt_stop,
	.reset = zx279_lsp1_wdt_reset,
	.expire_now = zx279_lsp1_wdt_expire_now,
};

static const struct udevice_id zx279_lsp1_wdt_ids[] = {
	{ .compatible = "zte,zx279131-watchdog" },
	{ }
};

U_BOOT_DRIVER(zx279_lsp1_wdt) = {
	.name = "zx279_lsp1_wdt",
	.id = UCLASS_WDT,
	.of_match = zx279_lsp1_wdt_ids,
	.priv_auto = sizeof(struct zx279_lsp1_wdt_priv),
	.probe = zx279_lsp1_wdt_probe,
	.ops = &zx279_lsp1_wdt_ops,
};
