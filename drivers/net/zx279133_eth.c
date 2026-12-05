// SPDX-License-Identifier: GPL-2.0
/*
 * 中兴微 ZX279133 的以太网（DM 胶水）：绑控制 DT 的 "zte,zx279133-nppt" 节点，四个 LAN 口是 SMAC0–3，各口的内部 GE PHY 在 MDIO 总线上（F7615MV3：MDIO0 的 0x0a–0x0d）。
 * 硬件序列在 zx279133_np.c（照原厂 U-Boot 的引导期网口逐写移植，devices/openwrt/zte-f7615mv3 的 docs/11-UBOOT-NET.md）；这里做 DT 解析、IDM 区的映射、PHY 读状态、链路等待与 eth_ops。
 *
 * DT：reg-names "nppt"、"pps" 两段；zte,topcrm 指 TOPCRM；memory-region 指 IDM 区（/reserved-memory 下的一段，至少 ZX279133_NP_AREA_SIZE、1 MiB 对齐；LMB 保留 /reserved-memory 下的区，tftp 等载入命令不会写进去）；ports 下 port@0..3 各以 phy-handle 指 MDIO 总线上的 PHY；写 dma-coherent 时 IDM 区整块可缓存、不做 cache 维护（原厂 U-Boot 的做法），不写时描述符环与空闲环映射成不可缓存（Normal non-cacheable），收发缓冲做写回与失效，两种机理下都对（docs/11 §2.7、§4.3）。启动时打印本次用的是哪一种。
 * PHY 状态照原厂 U+0x24734 读 GE PHY 的 0x1a（先把 0x1e 存起来、写 0，读两遍 0x1a，中间 100 µs，再写回 0x1e）：bit6 链路、bit9:8 速率、bit7 全双工。不用 PHYLIB 的 phy_connect（genphy 的 config 会软复位 BMCR）；PHYLIB 只因 DM_MDIO 依赖它而选上。
 * start 每次先清四个 PHY 的 BMCR.PDOWN（只在置着时写）：经原厂取件进来时 PHY 是上电的，原厂从板载闪存载入自研 U-Boot 时是否掉电未查（docs/11 §6），两种情况都对。
 * 链路等待按内容取自 F7610M 的 zx279131_eth（其源自 GS2107 的 airoha_eth）：ethlinkrequired 为真时，没有一个口有链路就每 10 ms 再判一遍，上限 phy_aneg_timeout（缺省 CONFIG_PHY_ANEG_TIMEOUT），Ctrl-C 返回 -EINTR、不记超时；到上限 -ENOLINK，等满过一次之后、看到任一口有链路之前不再等满；等待毫秒数写进 ethlinkwaitms（与现值相同时不写）。原厂不等链路，第一次 eth_init 后固定睡 6.4 s（docs/11 §2.8），这里不睡。
 * 交给操作系统前（DM_FLAG_ACTIVE_DMA，bootm_final 移除活动 DMA 的设备时调 remove）关 SIPC 收包与四个口、等 IDM 的 AXI 请求都有应答；之后 start/send/recv 不再碰硬件，被 eth 层重新 probe 也不起来（zx279133_eth_plat）。不做全局复位：Linux 驱动 probe 时自己静默并全局软复位（docs/11 §3.1）。不经 bootm 的跳转（go、bootelf）不调 remove，NP 照收照写 IDM 区；IDM 区在 Linux 设备树的 no-map 保留区里，写不坏 Linux 的内存，但跳过去的程序要自己当心那段内存。
 * 环境变量 nptxport 改发包描述符的出口号（缺省 4，同原厂 U+0x94326；原厂的命令是 idm_tx_outport）。
 */

#include <console.h>
#include <cpu_func.h>
#include <dm.h>
#include <env.h>
#include <miiphy.h>
#include <net.h>
#include <stdio.h>
#include <time.h>
#include <vsprintf.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/system.h>
#include <dm/device_compat.h>
#include <dm/ofnode.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/mii.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include "zx279133_np.h"

DECLARE_GLOBAL_DATA_PTR;

#define ZX_GEPHY_STATUS		0x1a
#define ZX_GEPHY_STATUS_LINK	BIT(6)
#define ZX_GEPHY_STATUS_FULL	BIT(7)
#define ZX_GEPHY_PAGE		0x1e
#define ZX_LINK_POLL_MS		10
#define ZX_TX_PORT_DEFAULT	4

/*
 * plat 在设备 remove 之后仍在（到 unbind 才释放），priv 随 remove 释放：交给操作系统之后的“不再碰硬件”与 IDM 区已映射成不可缓存这两个标志放这里。
 * remove 之后若还有网络调用（stdout 含 nc 时的输出、bootm fake 之后回到命令行的网络命令），eth 层会重新 probe 本设备、拿到全新的 priv（net/eth-uclass.c 的 eth_set_current_to_next()）；
 * probe 照常成功（它不碰硬件），start 见到 handed_over 返回 -ENETDOWN，不会把 NP 再开起来。probe 不能因此失败：eth_init() 的轮换循环以“同一台设备还 probe 得起来”为前提，
 * probe 失败时 current 变成 NULL、循环永不结束。eth_pdata 必须在开头（eth 层按它取 MAC）。
 */
struct zx279133_eth_plat {
	struct eth_pdata eth;
	bool handed_over;	/* remove 已停了 NP，交给了操作系统 */
	bool nc_mapped;		/* [dma, dma + RINGS_END) 已映射成不可缓存 */
};

struct zx279133_eth_priv {
	struct zx279133_np np;
	ofnode mdio_node;
	struct udevice *mdio;
	u8 phy[ZX279133_NP_PORTS];
	ulong dma_size;
	bool hw_ready;
	bool link_required_timedout;
	bool refused_reported;
};

static int zx_mdio_read(struct zx279133_eth_priv *priv, int phy, int reg)
{
	return dm_mdio_read(priv->mdio, phy, MDIO_DEVAD_NONE, reg);
}

static int zx_mdio_write(struct zx279133_eth_priv *priv, int phy, int reg, u16 val)
{
	return dm_mdio_write(priv->mdio, phy, MDIO_DEVAD_NONE, reg, val);
}

/* 原厂 U+0x24734：PHY 状态，编码见 zx279133_np.h 的 ZX279133_NP_STATUS；MDIO 出错返回 -EIO 一类负值（与 ZX279133_NP_LINK_DOWN 区分开用 *status） */
static int zx_phy_status(struct zx279133_eth_priv *priv, int n, int *status)
{
	int phy = priv->phy[n], page, st, ret, code;

	page = zx_mdio_read(priv, phy, ZX_GEPHY_PAGE);
	if (page < 0)
		return page;
	ret = zx_mdio_write(priv, phy, ZX_GEPHY_PAGE, 0);
	if (ret)
		return ret;
	st = zx_mdio_read(priv, phy, ZX_GEPHY_STATUS);
	udelay(100);
	if (st >= 0)
		st = zx_mdio_read(priv, phy, ZX_GEPHY_STATUS);
	ret = zx_mdio_write(priv, phy, ZX_GEPHY_PAGE, page);
	if (st < 0)
		return st;
	if (ret)
		return ret;
	if (!(st & ZX_GEPHY_STATUS_LINK)) {
		*status = ZX279133_NP_LINK_DOWN;
		return 0;
	}
	code = (st >> 8) & 3;
	*status = ZX279133_NP_STATUS(code <= 2 ? code : 6, st & ZX_GEPHY_STATUS_FULL);
	return 0;
}

/* 四个口各做一遍逐口处理（原厂 eth_init 对 mac 0–3 调 U+0x2663c），*up 返回开着的口的位图 */
static int zx_ports_update(struct zx279133_eth_priv *priv, u32 *up)
{
	int n, ret, status;

	*up = 0;
	for (n = 0; n < ZX279133_NP_PORTS; n++) {
		ret = zx_phy_status(priv, n, &status);
		if (ret)
			return ret;
		ret = zx279133_np_port_update(&priv->np, n, status);
		if (ret < 0)
			return ret;
		if (ret)
			*up |= BIT(n);
	}
	return 0;
}

/* 等待毫秒数写进 ethlinkwaitms，与现值相同时不写（netconsole 见环境序号变了就重读设置，写法同 F7610M 的 zx_publish_link_wait()） */
static void zx_publish_link_wait(ulong ms)
{
	const char *val = simple_itoa(ms);
	const char *cur = env_get("ethlinkwaitms");

	if (!cur || strcmp(cur, val))
		env_set("ethlinkwaitms", val);
}

/* 链路等待，见文件头；按内容取自 F7610M 的 zx279131_eth_wait_link() */
static int zx_wait_link(struct udevice *dev, struct zx279133_eth_priv *priv)
{
	bool required = env_get_yesno("ethlinkrequired") == 1;
	ulong timeout = env_get_ulong("phy_aneg_timeout", 10, CONFIG_PHY_ANEG_TIMEOUT);
	ulong start = get_timer(0), elapsed;
	bool interrupted = false, polled = false;
	u32 up;
	int ret;

	for (;;) {
		ret = zx_ports_update(priv, &up);
		if (ret)
			return ret;
		if (up)
			priv->link_required_timedout = false;
		if (up || !required || priv->link_required_timedout)
			break;
		if (get_timer(start) > timeout)
			break;
		if (ctrlc()) {
			interrupted = true;
			break;
		}
		mdelay(ZX_LINK_POLL_MS);
		polled = true;
	}
	elapsed = get_timer(start);
	zx_publish_link_wait(polled ? elapsed : 0);
	if (up || !required)
		return 0;
	if (priv->link_required_timedout)
		return -ENOLINK;
	/* 先置超时记忆再打印：stdout 含 nc 时这行 printf 会经 netconsole 再进一次 start，记忆置着，内层只做一遍就返回 */
	priv->link_required_timedout = true;
	if (interrupted) {
		printf("%s: no link on any port after %lu ms (interrupted)\n", dev->name, elapsed);
		priv->link_required_timedout = false;
		return -EINTR;
	}
	printf("%s: no link on any port after %lu ms\n", dev->name, elapsed);
	return -ENOLINK;
}

/* 清 GE PHY 的 BMCR.PDOWN，只在置着时写 */
static int zx_phy_power_up(struct udevice *dev, struct zx279133_eth_priv *priv)
{
	int n, bmcr, ret;

	for (n = 0; n < ZX279133_NP_PORTS; n++) {
		bmcr = zx_mdio_read(priv, priv->phy[n], MII_BMCR);
		if (bmcr < 0)
			return bmcr;
		if (!(bmcr & BMCR_PDOWN))
			continue;
		ret = zx_mdio_write(priv, priv->phy[n], MII_BMCR, bmcr & ~BMCR_PDOWN);
		if (ret)
			return ret;
		printf("%s: phy 0x%x was powered down, powering up\n", dev->name, priv->phy[n]);
	}
	return 0;
}

static void zx_read_tx_port(struct zx279133_eth_priv *priv)
{
	priv->np.tx_port = env_get_ulong("nptxport", 10, ZX_TX_PORT_DEFAULT) & 0x3f;
}

static int zx279133_eth_start(struct udevice *dev)
{
	struct zx279133_eth_priv *priv = dev_get_priv(dev);
	struct zx279133_eth_plat *plat = dev_get_plat(dev);
	int ret;

	if (plat->handed_over) {
		if (!priv->refused_reported)
			printf("%s: stopped for the OS handover, not starting\n", dev->name);
		priv->refused_reported = true;
		return -ENETDOWN;
	}
	if (!priv->mdio) {
		ret = uclass_get_device_by_ofnode(UCLASS_MDIO, priv->mdio_node, &priv->mdio);
		if (ret) {
			dev_err(dev, "MDIO bus %s: %d\n", ofnode_get_name(priv->mdio_node), ret);
			return ret;
		}
	}
	zx_read_tx_port(priv);
	if (!priv->hw_ready) {
		if (!(priv->np.flags & ZX279133_NP_COHERENT) && !plat->nc_mapped) {
			/*
			 * armv8 上 DCACHE_WRITETHROUGH 是 MAIR 索引 3，即 MT_NORMAL_NC（Normal non-cacheable；asm/system.h 的 enum dcache_option 与 asm/armv8/mmu.h 的 MT_ 一一对应），不是字面的写通；
			 * DCACHE_OFF 是 Device-nGnRnE，环要 memset 清零，非对齐访问在那里会出对齐异常
			 */
			mmu_set_region_dcache_behaviour(priv->np.dma, ZX279133_NP_RINGS_END, DCACHE_WRITETHROUGH);
			plat->nc_mapped = true;
		}
		printf("%s: IDM area 0x%lx, %s\n", dev->name, priv->np.dma,
		       priv->np.flags & ZX279133_NP_COHERENT ? "dma-coherent: cached, no cache maintenance" :
		       "rings non-cacheable, buffers cleaned and invalidated");
		priv->link_required_timedout = false;
		ret = zx279133_np_init(&priv->np, plat->eth.enetaddr);
		if (ret) {
			printf("%s: network processor init failed: %d\n", dev->name, ret);
			return ret;
		}
		priv->hw_ready = true;
	}
	ret = zx_phy_power_up(dev, priv);
	if (ret)
		return ret;
	return zx_wait_link(dev, priv);
}

static int zx279133_eth_send(struct udevice *dev, void *packet, int length)
{
	struct zx279133_eth_priv *priv = dev_get_priv(dev);

	if (!priv->hw_ready)
		return -ENETDOWN;
	return zx279133_np_send(&priv->np, packet, length);
}

static int zx279133_eth_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct zx279133_eth_priv *priv = dev_get_priv(dev);

	if (!priv->hw_ready)
		return -ENETDOWN;
	return zx279133_np_recv(&priv->np, packetp);
}

static int zx279133_eth_free_pkt(struct udevice *dev, uchar *packet, int length)
{
	struct zx279133_eth_priv *priv = dev_get_priv(dev);

	if (priv->hw_ready)
		zx279133_np_recv_free(&priv->np);
	return 0;
}

/* 原厂 halt：下次 start 只重开口 */
static void zx279133_eth_stop(struct udevice *dev)
{
	struct zx279133_eth_priv *priv = dev_get_priv(dev);

	if (priv->hw_ready)
		zx279133_np_halt(&priv->np);
}

/* 初始化之后才写 NPPT 的 MAC；之前只记在 pdata 里，init 时写 */
static int zx279133_eth_write_hwaddr(struct udevice *dev)
{
	struct zx279133_eth_priv *priv = dev_get_priv(dev);
	struct zx279133_eth_plat *plat = dev_get_plat(dev);

	if (priv->hw_ready)
		zx279133_np_write_mac(&priv->np, plat->eth.enetaddr);
	return 0;
}

static int zx279133_eth_remove(struct udevice *dev)
{
	struct zx279133_eth_priv *priv = dev_get_priv(dev);
	struct zx279133_eth_plat *plat = dev_get_plat(dev);
	int ret;

	if (!priv->hw_ready)
		return 0;
	ret = zx279133_np_quiesce(&priv->np);
	priv->hw_ready = false;
	plat->handed_over = true;
	printf("%s: SIPC receive and SMAC0-3 stopped for the OS%s\n", dev->name, ret ? ", IDM AXI not idle" : "");
	return 0;
}

static void __iomem *zx_phandle_base(struct udevice *dev, const char *prop)
{
	ofnode node = ofnode_parse_phandle(dev_ofnode(dev), prop, 0);
	fdt_addr_t addr = ofnode_valid(node) ? ofnode_get_addr(node) : FDT_ADDR_T_NONE;

	if (addr == FDT_ADDR_T_NONE) {
		dev_err(dev, "%s: no node with a reg\n", prop);
		return NULL;
	}
	return (void __iomem *)(uintptr_t)addr;
}

/* 只解析控制 DT，不碰硬件（交给操作系统之后被 eth 层重新 probe 也照常成功，见 zx279133_eth_plat 上方的说明） */
static int zx279133_eth_probe(struct udevice *dev)
{
	struct zx279133_eth_priv *priv = dev_get_priv(dev);
	ofnode ports, port, phy, region;
	fdt_size_t size;
	fdt_addr_t base;
	u32 n, addr;

	priv->np.nppt = dev_read_addr_name_ptr(dev, "nppt");
	priv->np.pps = dev_read_addr_name_ptr(dev, "pps");
	if (!priv->np.nppt || !priv->np.pps) {
		dev_err(dev, "reg-names must give nppt and pps\n");
		return -EINVAL;
	}
	priv->np.topcrm = zx_phandle_base(dev, "zte,topcrm");
	if (!priv->np.topcrm)
		return -EINVAL;
	if (dev_read_bool(dev, "dma-coherent"))
		priv->np.flags |= ZX279133_NP_COHERENT;

	ports = dev_read_subnode(dev, "ports");
	priv->mdio_node = ofnode_null();
	for (n = 0; n < ZX279133_NP_PORTS; n++)
		priv->phy[n] = 0xff;
	ofnode_for_each_subnode(port, ports) {
		if (ofnode_read_u32(port, "reg", &n) || n >= ZX279133_NP_PORTS) {
			dev_err(dev, "%s: reg must be 0..%d\n", ofnode_get_name(port), ZX279133_NP_PORTS - 1);
			return -EINVAL;
		}
		phy = ofnode_parse_phandle(port, "phy-handle", 0);
		if (!ofnode_valid(phy) || ofnode_read_u32(phy, "reg", &addr) || addr > 0x1f) {
			dev_err(dev, "port %u: phy-handle must point at a PHY node with reg\n", n);
			return -EINVAL;
		}
		if (!ofnode_valid(priv->mdio_node))
			priv->mdio_node = ofnode_get_parent(phy);
		else if (!ofnode_equal(priv->mdio_node, ofnode_get_parent(phy))) {
			dev_err(dev, "port %u: all PHYs must sit on one MDIO bus\n", n);
			return -EINVAL;
		}
		priv->phy[n] = addr;
	}
	for (n = 0; n < ZX279133_NP_PORTS; n++) {
		if (priv->phy[n] == 0xff) {
			dev_err(dev, "ports: port@%u missing\n", n);
			return -EINVAL;
		}
	}

	region = ofnode_parse_phandle(dev_ofnode(dev), "memory-region", 0);
	base = ofnode_valid(region) ? ofnode_get_addr_size_index(region, 0, &size) : FDT_ADDR_T_NONE;
	if (base == FDT_ADDR_T_NONE || base & (SZ_1M - 1) || size < ZX279133_NP_AREA_SIZE ||
	    base < gd->ram_base || base + size > gd->ram_base + gd->ram_size ||
	    !ofnode_equal(ofnode_get_parent(region), ofnode_path("/reserved-memory")) || !ofnode_is_enabled(region)) {
		/*
		 * 要是根下 /reserved-memory 的直接子节点、且没被禁用：LMB 只保留这样的区（boot/image-fdt.c 的 boot_fdt_handle_mem_rsv_regions()，经 lib/lmb.c 的 lmb_reserve_common()），
		 * tftp 等载入命令才不会把文件写进 IDM 正在 DMA 的缓冲
		 */
		dev_err(dev, "memory-region must be a /reserved-memory area, 1 MiB aligned, at least 0x%x bytes, inside the mapped DRAM\n", ZX279133_NP_AREA_SIZE);
		return -EINVAL;
	}
	priv->np.dma = base;
	priv->dma_size = size;
	return 0;
}

static const struct eth_ops zx279133_eth_ops = {
	.start		= zx279133_eth_start,
	.send		= zx279133_eth_send,
	.recv		= zx279133_eth_recv,
	.free_pkt	= zx279133_eth_free_pkt,
	.stop		= zx279133_eth_stop,
	.write_hwaddr	= zx279133_eth_write_hwaddr,
};

static const struct udevice_id zx279133_eth_ids[] = {
	{ .compatible = "zte,zx279133-nppt" },
	{ }
};

U_BOOT_DRIVER(zx279133_eth) = {
	.name		= "zx279133_eth",
	.id		= UCLASS_ETH,
	.of_match	= zx279133_eth_ids,
	.probe		= zx279133_eth_probe,
	.remove		= zx279133_eth_remove,
	.ops		= &zx279133_eth_ops,
	.priv_auto	= sizeof(struct zx279133_eth_priv),
	.plat_auto	= sizeof(struct zx279133_eth_plat),
	.flags		= DM_FLAG_ACTIVE_DMA,
};
