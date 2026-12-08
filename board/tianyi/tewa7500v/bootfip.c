// SPDX-License-Identifier: GPL-2.0+
/*
 * 天邑 TEWA-7500V（海思 HSAN Tiangong0）FIP 引导命令（bootfip / bootfip_mtd）。
 *
 * 严格对照原厂 U-Boot 2022.07 的 do_bootfip（0x80135868–0x80135fe0）：
 * - 先对传入的实际装载长度做防溢出边界检查（ToC、各条目 offset+size、uImage、附加 DTB 完整长度）、
 *   目的区重叠与 DTB 对齐校验，全部通过后才写内存并调用 dm_remove_devices_flags(DM_REMOVE_OS_PREPARE)
 *   与 cleanup_before_linux() 静默外设和缓存；
 * - bootfip_mtd 按分区边界做逻辑读（仅跳过明确判坏的块，遇到读坏块标记/ECC/超时错误立即报出槽名与偏移
 *   并返回失败以尝试下一槽），先读 4 KiB FIP 头算精确长度，再只读实际 FIP 字节，避免槽尾部坏块误弃好镜像。
 */

#include <command.h>
#include <cpu_func.h>
#include <dm/device.h>
#include <dm/device-internal.h>
#include <dm/root.h>
#include <env.h>
#include <fdt_support.h>
#include <image.h>
#include <malloc.h>
#include <mtd.h>
#include <version.h>
#include <linux/bitops.h>
#include <linux/libfdt.h>
#include <linux/mtd/mtd.h>
#include <linux/string.h>
#include <asm/cache.h>
#include <asm/system.h>

#define FIP_TOC_HEADER_NAME	0xaa640001U
#define FIP_MAX_ENTRIES		16
#define FIP_HEADER_PROBE_SIZE	0x1000U

#define DT_TABLE_MAGIC		0xd7b7ab1eU
#define DTBO_MAX_ENTRIES	64U
#define DTBO_MERGED_MAX_SIZE	0x20000U

#define ATAG_CORE_TAG		0x54410001U
#define ATAG_CONSOLE_TAG	0x54410006U
#define ATAG_FLASH_TAG		0x5441000aU
#define ATAG_CONSOLE_PL011	0x11U
#define ATAG_CONSOLE_DW8250	0x8250U
#define HSAN_ATAG_MIN_ROOM	0x400U
#define HSAN_NAND_NAME_LEN	64U

#define BL31_LOAD_ADDR		0x8e400000UL
#define BL_PARAMS_ADDR		0x8e4ff400UL
#define BL32_EP_ADDR		0x8e4ff800UL
#define BL33_EP_ADDR		0x8e4ffc00UL
#define BL31_REGION_END		0x8e500000UL

#define SPSR_AARCH32_SVC	0x1d3U
#define SPSR_AARCH64_EL2H	0x3c9U

struct dt_table_header {
	__be32 magic;
	__be32 total_size;
	__be32 header_size;
	__be32 dt_entry_size;
	__be32 dt_entry_count;
	__be32 dt_entries_offset;
	__be32 page_size;
	__be32 version;
} __packed;

struct dt_table_entry {
	__be32 dt_size;
	__be32 dt_offset;
	__be32 id;
	__be32 rev;
	__be32 custom[4];
} __packed;

/* 对照原厂 uboota 0x80139490 + 0x801208e4 (GD5F2GM7UEYIGR 表项 0x80157360) 与 hi_flash.ko 的 56 B 头结构 */
struct hsan_nand_atag_info {
	u32 options;		/* +0x00: 0x400 (uboota 0x80139758; bit0=0 保持片上 ECC 关闭) */
	u32 chipsize;		/* +0x04 */
	u32 erasesize;		/* +0x08 */
	u32 writesize;		/* +0x0c */
	u32 oobsize;		/* +0x10 */
	u32 page_shift;		/* +0x14 */
	u32 erase_shift;	/* +0x18 */
	u32 bbt_erase_shift;	/* +0x1c */
	u32 bbt_len;		/* +0x20 */
	u32 ecctype;		/* +0x24: 2 (8-bit HW ECC) */
	u8 read_addr_cycle;	/* +0x28: [x20,#45] = 0x05 */
	u8 write_addr_cycle;	/* +0x29: [x20,#46] = 0x05 */
	u8 erase_addr_cycle;	/* +0x2a: [x20,#47] = 0x03 */
	u8 pad0;		/* +0x2b */
	u8 read_iftype;		/* +0x2c: [x20,#48] = 0x03 (Quad) */
	u8 read_cmd;		/* +0x2d: [x20,#49] = 0x6b */
	u8 read_dummy;		/* +0x2e: [x20,#50] = 0x01 */
	u8 write_iftype;	/* +0x2f: [x20,#51] = 0x03 (Quad) */
	u8 write_cmd;		/* +0x30: [x20,#52] = 0x32 */
	u8 write_dummy;		/* +0x31: [x20,#53] = 0x00 */
	u8 pad1[2];		/* +0x32..0x33 */
	u8 unlock_val;		/* +0x34: [x20,#60] = 0x00 */
	u8 qe_mask;		/* +0x35: [x20,#61] = 0x01 */
	u8 protect_val;		/* +0x36: [x20,#62] = 0x00 */
	u8 pad2;		/* +0x37 */
} __packed;

struct fip_toc_header {
	u32 name;
	u32 serial_number;
	u64 flags;
} __packed;

struct fip_toc_entry {
	u8 uuid[16];
	u64 offset_address;
	u64 size;
	u64 flags;
} __packed;

struct hsan_bl_params {
	u64 pad0[2];
	u64 bl32_ep;
	u64 pad1;
	u64 bl33_ep;
	u64 pad2;
};

struct hsan_ep_info {
	u64 pad0;
	u64 pc;
	u32 spsr;
	u32 pad1;
	u64 arg0;
	u64 arg1;
	u64 arg2;
	u64 arg3;
	u64 arg4;
	u64 pad2[3];
};

static const u8 uuid_null[16] = { 0 };
static const u8 uuid_bl31[16] = {
	0x47, 0xd4, 0x08, 0x6d, 0x4c, 0xfe, 0x98, 0x46,
	0x9b, 0x95, 0x29, 0x50, 0xcb, 0xbd, 0x5a, 0x00,
};
static const u8 uuid_bl32[16] = {
	0x05, 0xd0, 0xe1, 0x89, 0x53, 0xdc, 0x13, 0x47,
	0x8d, 0x2b, 0x50, 0x0a, 0x4b, 0x7a, 0x3e, 0x38,
};
static const u8 uuid_bl33[16] = {
	0xd6, 0xd0, 0xee, 0xa7, 0xfc, 0xea, 0xd5, 0x4b,
	0x97, 0x82, 0x99, 0x34, 0xf2, 0x34, 0xb6, 0xe4,
};

static bool range_within(u64 off, u64 sz, u64 limit)
{
	return off <= limit && sz <= limit - off;
}

static bool ranges_overlap(u64 a_start, u64 a_len, u64 b_start, u64 b_len)
{
	if (!a_len || !b_len)
		return false;
	return a_start < b_start + b_len && b_start < a_start + a_len;
}

static int parse_fip_toc(const u8 *buf, u64 avail_size,
			 const struct fip_toc_entry **out_bl31,
			 const struct fip_toc_entry **out_bl32,
			 const struct fip_toc_entry **out_bl33,
			 u64 *out_needed_end)
{
	const struct fip_toc_header *hdr;
	const struct fip_toc_entry *ent;
	u64 max_end = sizeof(*hdr);
	bool found_end = false;
	int i;

	*out_bl31 = NULL;
	*out_bl32 = NULL;
	*out_bl33 = NULL;

	if (avail_size < sizeof(*hdr) + sizeof(*ent)) {
		printf("bootfip: buffer too small (%llu B)\n", (unsigned long long)avail_size);
		return -EINVAL;
	}

	hdr = (const struct fip_toc_header *)buf;
	if (hdr->name != FIP_TOC_HEADER_NAME) {
		printf("bootfip: bad FIP magic 0x%08x\n", hdr->name);
		return -EINVAL;
	}

	for (i = 0; i < FIP_MAX_ENTRIES; i++) {
		u64 ent_off = sizeof(*hdr) + (u64)i * sizeof(*ent);

		if (!range_within(ent_off, sizeof(*ent), avail_size)) {
			printf("bootfip: ToC truncated before end marker\n");
			return -EINVAL;
		}
		ent = (const struct fip_toc_entry *)(buf + ent_off);
		if (memcmp(ent->uuid, uuid_null, 16) == 0) {
			found_end = true;
			break;
		}
		if (ent->offset_address > (u64)-1 - ent->size) {
			printf("bootfip: ToC entry %d offset+size overflow\n", i);
			return -EINVAL;
		}
		if (ent->offset_address + ent->size > max_end)
			max_end = ent->offset_address + ent->size;

		if (memcmp(ent->uuid, uuid_bl31, 16) == 0)
			*out_bl31 = ent;
		else if (memcmp(ent->uuid, uuid_bl32, 16) == 0)
			*out_bl32 = ent;
		else if (memcmp(ent->uuid, uuid_bl33, 16) == 0)
			*out_bl33 = ent;
	}

	if (!found_end) {
		printf("bootfip: missing end ToC entry\n");
		return -EINVAL;
	}
	if (!*out_bl31 || !*out_bl33 || (*out_bl31)->size == 0 ||
	    (*out_bl33)->size <= sizeof(struct legacy_img_hdr)) {
		printf("bootfip: missing or empty BL31/BL33 entry\n");
		return -EINVAL;
	}
	*out_needed_end = max_end;
	return 0;
}

/*
 * 若 FDT[0] 紧跟 Android DTBO 表（magic 0xd7b7ab1e），按 board_id/vendor_id 匹配并合入覆盖层
 * （对照原厂 uboota 0x8013632c，缺省 board_id=13, vendor_id="scty"）。
 * 返回值：0=无 DTBO 表；1=合入成功（*out_merged 非空，调用方负责 free）；<0=有表但损坏/未匹配/合入失败。
 */
static int hsan_merge_dtbo(const void *fdt0, u32 fdt0_size, u64 tail_avail,
			   void **out_merged)
{
	const struct dt_table_header *hdr;
	const u8 *dtbo_base = (const u8 *)fdt0 + fdt0_size;
	u32 total_sz, hdr_sz, ent_sz, ent_cnt, ent_off;
	u32 want_bid = (u32)env_get_ulong("board_id", 10, 13);
	const char *want_vid = env_get("vendor_id");
	size_t want_vid_len;
	void *merged = NULL;
	u32 i;

	*out_merged = NULL;
	if (!want_vid || !want_vid[0])
		want_vid = "scty";
	want_vid_len = strlen(want_vid);

	if (tail_avail < sizeof(*hdr))
		return 0;

	hdr = (const struct dt_table_header *)dtbo_base;
	if (be32_to_cpu(hdr->magic) != DT_TABLE_MAGIC)
		return 0;

	total_sz = be32_to_cpu(hdr->total_size);
	hdr_sz = be32_to_cpu(hdr->header_size);
	ent_sz = be32_to_cpu(hdr->dt_entry_size);
	ent_cnt = be32_to_cpu(hdr->dt_entry_count);
	ent_off = be32_to_cpu(hdr->dt_entries_offset);

	if (total_sz > tail_avail || hdr_sz != sizeof(*hdr) ||
	    ent_sz != sizeof(struct dt_table_entry) ||
	    ent_cnt == 0 || ent_cnt > DTBO_MAX_ENTRIES ||
	    !range_within(ent_off, (u64)ent_cnt * ent_sz, total_sz)) {
		printf("bootfip: invalid DTBO table header (cnt=%u total=0x%x)\n",
		       ent_cnt, total_sz);
		return -EINVAL;
	}

	for (i = 0; i < ent_cnt; i++) {
		const struct dt_table_entry *ent =
			(const struct dt_table_entry *)(dtbo_base + ent_off + i * ent_sz);
		u32 d_off = be32_to_cpu(ent->dt_offset);
		u32 d_sz = be32_to_cpu(ent->dt_size);
		const __be32 *bid_prop;
		const char *vid_prop;
		int bid_len = 0, vid_len = 0, ret;
		void *ov_copy;

		if (d_sz < sizeof(struct fdt_header) || d_sz > DTBO_MERGED_MAX_SIZE ||
		    !range_within(d_off, d_sz, total_sz))
			continue;

		/* 先拷贝到 8 字节对齐缓冲再做 libfdt 校验，兼容原厂表中仅 4 字节对齐的条目 */
		ov_copy = memalign(8, d_sz);
		if (!ov_copy)
			return -ENOMEM;
		memcpy(ov_copy, dtbo_base + d_off, d_sz);

		if (fdt_check_full(ov_copy, d_sz) != 0) {
			free(ov_copy);
			continue;
		}

		bid_prop = fdt_getprop(ov_copy, 0, "board_id", &bid_len);
		vid_prop = fdt_getprop(ov_copy, 0, "vendor_id", &vid_len);
		if (!bid_prop || bid_len != sizeof(__be32) || !vid_prop ||
		    vid_len != (int)(want_vid_len + 1) ||
		    be32_to_cpu(*bid_prop) != want_bid ||
		    memcmp(vid_prop, want_vid, want_vid_len + 1) != 0) {
			free(ov_copy);
			continue;
		}

		merged = memalign(8, DTBO_MERGED_MAX_SIZE);
		if (!merged) {
			free(ov_copy);
			return -ENOMEM;
		}
		ret = fdt_open_into(fdt0, merged, DTBO_MERGED_MAX_SIZE);
		if (!ret)
			ret = fdt_overlay_apply(merged, ov_copy);
		if (!ret)
			ret = fdt_pack(merged);
		free(ov_copy);
		if (ret) {
			printf("bootfip: DTBO[%u] apply failed (%d)\n", i, ret);
			free(merged);
			return ret;
		}
		printf("bootfip: applied DTBO[%u] (board_id=%u vendor_id=%s, FDT %u -> %u B)\n",
		       i, want_bid, want_vid, fdt0_size, fdt_totalsize(merged));
		*out_merged = merged;
		return 1;
	}

	printf("bootfip: no DTBO matched board_id=%u vendor_id=%s\n",
	       want_bid, want_vid);
	return -ENOENT;
}

/*
 * 交给内核的设备树副本：在 /chosen/bootargs 末尾加 homeiot.bootsrc=<usb|net|flash|unknown> 与
 * homeiot.uboot=<本版 U-Boot 的提交>，撤 TTL 之后在 Linux 里读 /proc/cmdline 就知道这次走的哪一级、跑的哪一版。
 * 来源取 boot_usb/boot_net/boot_flash 设的 boot_source（flash-kernela 记为 flash）；提交取 PLAIN_VERSION 里最后一个 -g 之后的部分
 * （setlocalversion 把 scm 段放在最后，未提交的改动带 -dirty；CONFIG_LOCALVERSION 里也可能有 -g）。
 * 标记只是诊断：加不上（命令行超长、/chosen 建不出来等）时醒目告警，交未标记的副本照常引导，验证工作流按命令行里缺这两项判出来。
 * 返回新分配的副本（调用方 free）；只有复制设备树本身失败时返回 NULL。
 */
#define HSAN_CMDLINE_MAX	1024U	/* 32 位 ARM 内核的 COMMAND_LINE_SIZE：再长会被内核截断 */

static const char *hsan_uboot_commit(void)
{
	const char *p = PLAIN_VERSION, *last = NULL;

	while ((p = strstr(p, "-g"))) {
		p += 2;
		last = p;
	}
	return last ? last : PLAIN_VERSION;
}

static void *hsan_mark_cmdline(const void *src)
{
	const char *bootsrc = env_get("boot_source");
	const char *old;
	char mark[96];
	char *line;
	void *fdt;
	u32 size;
	size_t mlen;
	int node, len = 0, olen, ret;

	if (!bootsrc || !bootsrc[0])
		bootsrc = "unknown";
	else if (!strncmp(bootsrc, "flash", 5))
		bootsrc = "flash";
	snprintf(mark, sizeof(mark), "homeiot.bootsrc=%.16s homeiot.uboot=%.40s", bootsrc, hsan_uboot_commit());
	mlen = strlen(mark);

	/* 留白：这一段标记，加上 /chosen 与 bootargs 本来没有时新建节点、属性与属性名的开销 */
	size = fdt_totalsize(src) + mlen + 128;
	fdt = memalign(8, size);
	if (!fdt)
		return NULL;
	ret = fdt_open_into(src, fdt, size);
	if (ret) {
		printf("bootfip: device tree copy failed (%d)\n", ret);
		free(fdt);
		return NULL;
	}

	node = fdt_path_offset(fdt, "/chosen");
	if (node == -FDT_ERR_NOTFOUND)
		node = fdt_add_subnode(fdt, 0, "chosen");
	if (node < 0) {
		ret = node;
		goto unmarked;
	}
	/* bootargs 在属性长度之内未必以 NUL 结尾，按 strnlen 取 */
	old = fdt_getprop(fdt, node, "bootargs", &len);
	olen = old && len > 0 ? strnlen(old, len) : 0;
	if (olen + 1 + mlen >= HSAN_CMDLINE_MAX) {
		ret = -E2BIG;
		goto unmarked;
	}
	line = malloc(olen + 1 + mlen + 1);
	if (!line) {
		ret = -ENOMEM;
		goto unmarked;
	}
	sprintf(line, "%.*s%s%s", olen, olen ? old : "", olen ? " " : "", mark);
	ret = fdt_setprop_string(fdt, node, "bootargs", line);
	free(line);
	if (!ret)
		ret = fdt_pack(fdt);
	if (ret)
		goto unmarked;
	printf("bootfip: bootargs += %s\n", mark);
	return fdt;

unmarked:
	printf("bootfip: WARNING: cannot mark bootargs (%d), booting without homeiot.* marks\n", ret);
	ret = fdt_open_into(src, fdt, size);
	if (!ret)
		ret = fdt_pack(fdt);
	if (ret) {
		printf("bootfip: device tree copy failed (%d)\n", ret);
		free(fdt);
		return NULL;
	}
	return fdt;
}

static bool hsan_fdt_decode_reg(const void *fdt, int node, u64 *out_base, u64 *out_size)
{
	int parent = fdt_parent_offset(fdt, node);
	int ac, sc, len = 0;
	const __be32 *reg;

	if (parent < 0)
		return false;
	ac = fdt_address_cells(fdt, parent);
	sc = fdt_size_cells(fdt, parent);
	if ((ac != 1 && ac != 2) || (sc != 1 && sc != 2))
		return false;

	reg = fdt_getprop(fdt, node, "reg", &len);
	if (!reg || len < (ac + sc) * (int)sizeof(__be32))
		return false;

	*out_base = (ac == 2) ? (((u64)be32_to_cpu(reg[0]) << 32) | be32_to_cpu(reg[1]))
			      : be32_to_cpu(reg[0]);
	*out_size = (sc == 2) ? (((u64)be32_to_cpu(reg[ac]) << 32) | be32_to_cpu(reg[ac + 1]))
			      : be32_to_cpu(reg[ac]);
	return true;
}

struct hsan_atag_plan {
	bool enabled;
	u64 atag_addr;
	u32 console_base;
	u32 console_type;
	struct hsan_nand_atag_info nand_info;
	u8 *bbt;
	u32 bbt_len;
	u32 bad_cnt;
	u32 flash_payload_len;
	u32 flash_tag_words;
	u32 total_bytes;
};

/*
 * 预校验并组装海思原厂内核 hi_flash.ko 所需的 flashinfo_reserved ATAG（不写目标内存，
 * 任一校验或坏块扫描错误即在改写 BL31/BL33 前干净失败）。
 */
static int hsan_prepare_flashinfo_atags(const void *fdt, ulong ih_ep, u64 bl33_len,
					u64 bl32_pc, u64 bl32_len,
					struct hsan_atag_plan *plan)
{
	int node, off_len = 0;
	const __be32 *off_prop;
	u64 res_base = 0, res_size = 0, atag_off, room;
	const char *con_path;
	struct mtd_info *mtd;
	u32 chipsize, erase_shift, page_shift, num_blks, bbt_len, payload_len, tag_words;
	u32 total_bytes, blk;

	memset(plan, 0, sizeof(*plan));
	node = fdt_node_offset_by_compatible(fdt, -1, "hsan,flashinfo_reserved");
	if (node < 0)
		return 0;

	if (!hsan_fdt_decode_reg(fdt, node, &res_base, &res_size)) {
		printf("bootfip: invalid hsan,flashinfo_reserved reg\n");
		return -EINVAL;
	}
	off_prop = fdt_getprop(fdt, node, "atag-offset", &off_len);
	if (!off_prop || off_len != sizeof(__be32)) {
		printf("bootfip: invalid hsan,flashinfo_reserved atag-offset\n");
		return -EINVAL;
	}
	atag_off = be32_to_cpu(*off_prop);
	if (atag_off >= res_size || res_size - atag_off < HSAN_ATAG_MIN_ROOM) {
		printf("bootfip: flashinfo_reserved room too small\n");
		return -EINVAL;
	}

	plan->atag_addr = res_base + atag_off;
	room = res_size - atag_off;
	if ((plan->atag_addr & 0x3) != 0 ||
	    plan->atag_addr < 0x80000000ULL ||
	    plan->atag_addr + room > 0x90000000ULL) {
		printf("bootfip: flashinfo ATAG 0x%llx outside DRAM or unaligned\n",
		       (unsigned long long)plan->atag_addr);
		return -EINVAL;
	}

	plan->console_base = 0x10119000U;
	plan->console_type = ATAG_CONSOLE_PL011;
	con_path = fdt_get_alias(fdt, "console");
	if (con_path) {
		int cnode = fdt_path_offset(fdt, con_path);

		if (cnode >= 0) {
			u64 cbase = 0, csize = 0;

			if (hsan_fdt_decode_reg(fdt, cnode, &cbase, &csize))
				plan->console_base = (u32)cbase;
			if (fdt_node_check_compatible(fdt, cnode, "arm,pl011") == 0)
				plan->console_type = ATAG_CONSOLE_PL011;
			else if (fdt_node_check_compatible(fdt, cnode, "snps,dw-apb-uart") == 0)
				plan->console_type = ATAG_CONSOLE_DW8250;
		}
	}

	mtd_probe_devices();
	mtd = get_mtd_device_nm("spi-nand0");
	if (IS_ERR_OR_NULL(mtd)) {
		printf("bootfip: spi-nand0 unavailable for flashinfo ATAG\n");
		return -ENODEV;
	}
	if (!mtd->erasesize || !mtd->writesize || mtd->size == 0 || mtd->size > 0xffffffffULL) {
		printf("bootfip: invalid spi-nand0 geometry\n");
		put_mtd_device(mtd);
		return -EINVAL;
	}

	chipsize = (u32)mtd->size;
	erase_shift = fls(mtd->erasesize) - 1;
	page_shift = fls(mtd->writesize) - 1;
	num_blks = chipsize >> erase_shift;
	bbt_len = num_blks >> 2;
	payload_len = sizeof(struct hsan_nand_atag_info) + bbt_len + HSAN_NAND_NAME_LEN;
	tag_words = ((payload_len + 10U) >> 2) + 1U;
	/* ATAG_CORE(5w) + ATAG_CONSOLE(4w) + ATAG_FLASH(tag_words) + ATAG_NONE(2w) */
	total_bytes = (5U + 4U + tag_words + 2U) * 4U;

	if (total_bytes > room ||
	    ranges_overlap(plan->atag_addr, total_bytes, ih_ep, bl33_len) ||
	    ranges_overlap(plan->atag_addr, total_bytes, BL31_LOAD_ADDR,
			   BL31_REGION_END - BL31_LOAD_ADDR) ||
	    ranges_overlap(plan->atag_addr, total_bytes, bl32_pc, bl32_len)) {
		printf("bootfip: flashinfo ATAG [0x%llx, +0x%x) overlaps payload or exceeds reserved area\n",
		       (unsigned long long)plan->atag_addr, total_bytes);
		put_mtd_device(mtd);
		return -ENOSPC;
	}

	plan->bbt = calloc(1, bbt_len);
	if (!plan->bbt) {
		put_mtd_device(mtd);
		return -ENOMEM;
	}
	for (blk = 0; blk < num_blks; blk++) {
		u64 off = (u64)blk * mtd->erasesize;
		int bad = mtd_block_isbad(mtd, off);

		if (bad < 0) {
			printf("bootfip: spi-nand0 block_isbad error %d at 0x%llx\n",
			       bad, (unsigned long long)off);
			free(plan->bbt);
			plan->bbt = NULL;
			put_mtd_device(mtd);
			return bad;
		}
		if (bad > 0) {
			plan->bbt[blk >> 2] |= (u8)(0x3U << ((blk & 3U) * 2U));
			plan->bad_cnt++;
		}
	}

	plan->nand_info.options = 0x400U;
	plan->nand_info.chipsize = chipsize;
	plan->nand_info.erasesize = mtd->erasesize;
	plan->nand_info.writesize = mtd->writesize;
	plan->nand_info.oobsize = mtd->oobsize;
	plan->nand_info.page_shift = page_shift;
	plan->nand_info.erase_shift = erase_shift;
	plan->nand_info.bbt_erase_shift = erase_shift;
	plan->nand_info.bbt_len = bbt_len;
	plan->nand_info.ecctype = mtd->ecc_strength >> 2;
	/* GD5F2GM7UEYIGR Quad 读/写与 QE 位（逐字节核对自原厂 uboota 0x80157360 与 0x801208e4） */
	plan->nand_info.read_addr_cycle = 5;
	plan->nand_info.write_addr_cycle = 5;
	plan->nand_info.erase_addr_cycle = 3;
	plan->nand_info.read_iftype = 3;
	plan->nand_info.read_cmd = 0x6b;
	plan->nand_info.read_dummy = 1;
	plan->nand_info.write_iftype = 3;
	plan->nand_info.write_cmd = 0x32;
	plan->nand_info.write_dummy = 0;
	plan->nand_info.unlock_val = 0;
	plan->nand_info.qe_mask = 1;
	plan->nand_info.protect_val = 0;
	plan->bbt_len = bbt_len;
	plan->flash_payload_len = payload_len;
	plan->flash_tag_words = tag_words;
	plan->total_bytes = total_bytes;
	plan->enabled = true;
	put_mtd_device(mtd);
	return 0;
}

static void hsan_emit_flashinfo_atags(const struct hsan_atag_plan *plan)
{
	u32 *p;
	u8 *base_u8, *bbt_dst;
	char *name_dst;

	if (!plan->enabled)
		return;

	memset((void *)(uintptr_t)plan->atag_addr, 0, plan->total_bytes);
	p = (u32 *)(uintptr_t)plan->atag_addr;

	/* 1. ATAG_CORE */
	p[0] = 5;
	p[1] = ATAG_CORE_TAG;
	p += 5;

	/* 2. ATAG_CONSOLE (0x54410006) */
	p[0] = 4;
	p[1] = ATAG_CONSOLE_TAG;
	p[2] = plan->console_base;
	p[3] = plan->console_type;
	p += 4;

	/* 3. ATAG_FLASH (0x5441000a) */
	base_u8 = (u8 *)p;
	base_u8[8] = 0;
	base_u8[9] = 0;
	memcpy(base_u8 + 10, &plan->nand_info, sizeof(plan->nand_info));
	bbt_dst = base_u8 + 10 + sizeof(plan->nand_info);
	memcpy(bbt_dst, plan->bbt, plan->bbt_len);
	name_dst = (char *)(bbt_dst + plan->bbt_len);
	strlcpy(name_dst, "GD5F2GM7UEYIGR", HSAN_NAND_NAME_LEN);
	base_u8[10 + plan->flash_payload_len] = 0;
	p[0] = plan->flash_tag_words;
	p[1] = ATAG_FLASH_TAG;
	p += plan->flash_tag_words;

	/* 4. ATAG_NONE */
	p[0] = 0;
	p[1] = 0;

	printf("bootfip: wrote flashinfo ATAG @ 0x%llx (%u B, chip=%u MiB, bbt=%u B, bad=%u)\n",
	       (unsigned long long)plan->atag_addr, plan->total_bytes,
	       plan->nand_info.chipsize >> 20, plan->bbt_len, plan->bad_cnt);
}

static int bootfip_mem(ulong fip_addr, u64 fip_size)
{
	const u8 *fip_buf = (const u8 *)(uintptr_t)fip_addr;
	const struct fip_toc_entry *e_bl31, *e_bl32, *e_bl33;
	struct hsan_bl_params *params;
	struct hsan_ep_info *ep32, *ep33;
	const struct legacy_img_hdr *uhdr;
	u64 needed_end, copy_size, dtb_off_in_bl33, tail_avail, final_copy_size;
	u32 ih_size, ih_ep, dtb_size, final_dtb_size;
	uintptr_t src_payload, src_dtb, reloc_dtb;
	void *merged_dtb = NULL;
	struct hsan_atag_plan atag_plan;
	u64 bl32_pc = 0, bl32_len = 0;
	const u8 *bl32_src = NULL;
	u32 bl32_arg0 = 0;
	int ret;
	void (*bl31_entry)(ulong params_addr, ulong dtb_addr);

	memset(&atag_plan, 0, sizeof(atag_plan));

	if (fip_size == 0) {
		printf("bootfip: missing loaded image size (pass [size] or set filesize)\n");
		return CMD_RET_FAILURE;
	}

	if (parse_fip_toc(fip_buf, fip_size, &e_bl31, &e_bl32, &e_bl33, &needed_end))
		return CMD_RET_FAILURE;

	if (!range_within(e_bl31->offset_address, e_bl31->size, fip_size) ||
	    !range_within(e_bl33->offset_address, e_bl33->size, fip_size) ||
	    (e_bl32 && !range_within(e_bl32->offset_address, e_bl32->size, fip_size))) {
		printf("bootfip: FIP entries exceed loaded size 0x%llx (need 0x%llx)\n",
		       (unsigned long long)fip_size, (unsigned long long)needed_end);
		return CMD_RET_FAILURE;
	}

	/* 校验 BL31 不得覆盖 0x8e4ff400 的交接参数区 */
	if (e_bl31->size > BL_PARAMS_ADDR - BL31_LOAD_ADDR) {
		printf("bootfip: BL31 size 0x%llx overlaps bl_params\n",
		       (unsigned long long)e_bl31->size);
		return CMD_RET_FAILURE;
	}

	uhdr = (const struct legacy_img_hdr *)(fip_buf + e_bl33->offset_address);
	if (be32_to_cpu(uhdr->ih_magic) != IH_MAGIC) {
		printf("bootfip: BL33 is not legacy uImage (magic=0x%08x)\n",
		       be32_to_cpu(uhdr->ih_magic));
		return CMD_RET_FAILURE;
	}

	ih_size = be32_to_cpu(uhdr->ih_size);
	ih_ep = be32_to_cpu(uhdr->ih_ep);
	copy_size = e_bl33->size - sizeof(*uhdr);
	if ((u64)ih_size + sizeof(struct fdt_header) > copy_size) {
		printf("bootfip: uImage size 0x%x exceeds BL33 payload 0x%llx\n",
		       ih_size, (unsigned long long)copy_size);
		return CMD_RET_FAILURE;
	}

	src_payload = (uintptr_t)uhdr + sizeof(*uhdr);
	src_dtb = src_payload + ih_size;
	dtb_off_in_bl33 = (u64)sizeof(*uhdr) + ih_size;
	if (fdt_check_header((const void *)src_dtb) != 0) {
		printf("bootfip: invalid appended FDT at 0x%lx\n", (ulong)src_dtb);
		return CMD_RET_FAILURE;
	}
	dtb_size = fdt_totalsize((const void *)src_dtb);
	if (dtb_size < sizeof(struct fdt_header) ||
	    !range_within(dtb_off_in_bl33, dtb_size, e_bl33->size)) {
		printf("bootfip: FDT size 0x%x exceeds BL33 bounds\n", dtb_size);
		return CMD_RET_FAILURE;
	}

	tail_avail = e_bl33->size - (dtb_off_in_bl33 + dtb_size);
	ret = hsan_merge_dtbo((const void *)src_dtb, dtb_size, tail_avail, &merged_dtb);
	if (ret < 0)
		return CMD_RET_FAILURE;
	{
		/* 之后设备树一律用堆上的副本 merged_dtb（无覆盖层时也复制一份） */
		void *marked = hsan_mark_cmdline(merged_dtb ? merged_dtb : (const void *)src_dtb);

		free(merged_dtb);
		merged_dtb = marked;
		if (!merged_dtb)
			return CMD_RET_FAILURE;
	}
	final_dtb_size = fdt_totalsize(merged_dtb);
	final_copy_size = (u64)ih_size + final_dtb_size;

	reloc_dtb = (uintptr_t)ih_ep + ih_size;
	if ((reloc_dtb & 0x7) != 0) {
		printf("bootfip: relocated DTB 0x%lx not 8-byte aligned\n", (ulong)reloc_dtb);
		free(merged_dtb);
		return CMD_RET_FAILURE;
	}

	/* 校验 BL33 目的区与 BL31/参数区不重叠 */
	if (ranges_overlap(ih_ep, final_copy_size, BL31_LOAD_ADDR,
			   BL31_REGION_END - BL31_LOAD_ADDR)) {
		printf("bootfip: BL33 target [0x%x, +0x%llx) overlaps BL31 region\n",
		       ih_ep, (unsigned long long)final_copy_size);
		free(merged_dtb);
		return CMD_RET_FAILURE;
	}

	/* 若存在 OP-TEE（BL32），先完成校验再写内存 */
	if (e_bl32 && e_bl32->size > 0x1c) {
		const u8 *op = fip_buf + e_bl32->offset_address;

		if (memcmp(op, "OPTE", 4) == 0) {
			u32 hi = *(const u32 *)(op + 0x0c);
			u32 lo = *(const u32 *)(op + 0x10);

			bl32_pc = ((u64)hi << 32) | lo;
			bl32_len = e_bl32->size - 0x1c;
			bl32_src = op + 0x1c;
			bl32_arg0 = (op[5] == 0) ? 1 : 0;
			if (ranges_overlap(bl32_pc, bl32_len, BL31_LOAD_ADDR,
					   BL31_REGION_END - BL31_LOAD_ADDR) ||
			    ranges_overlap(bl32_pc, bl32_len, ih_ep, final_copy_size)) {
				printf("bootfip: BL32 target overlaps BL31 or BL33\n");
				free(merged_dtb);
				return CMD_RET_FAILURE;
			}
		}
	}

	/* 在写任何目标内存前预检并构造 flashinfo_reserved ATAG（坏块表扫描出错可安全退回试下一槽） */
	ret = hsan_prepare_flashinfo_atags(merged_dtb,
					   ih_ep, final_copy_size, bl32_pc, bl32_len,
					   &atag_plan);
	if (ret) {
		free(merged_dtb);
		return CMD_RET_FAILURE;
	}

	/* 全部边界校验通过：装填交接参数、拷贝 BL31/BL32/BL33 与合入后 FDT */
	params = (struct hsan_bl_params *)BL_PARAMS_ADDR;
	ep32 = (struct hsan_ep_info *)BL32_EP_ADDR;
	ep33 = (struct hsan_ep_info *)BL33_EP_ADDR;
	memset(params, 0, sizeof(*params));
	memset(ep32, 0, sizeof(*ep32));
	memset(ep33, 0, sizeof(*ep33));

	params->bl32_ep = BL32_EP_ADDR;
	params->bl33_ep = BL33_EP_ADDR;

	printf("bootfip: BL31 -> 0x%lx (%llu B), BL33 -> 0x%x (%llu B), DTB -> 0x%lx (%u B)\n",
	       BL31_LOAD_ADDR, (unsigned long long)e_bl31->size,
	       ih_ep, (unsigned long long)final_copy_size, (ulong)reloc_dtb, final_dtb_size);

	memcpy((void *)BL31_LOAD_ADDR, fip_buf + e_bl31->offset_address, e_bl31->size);

	if (bl32_src) {
		ep32->pc = bl32_pc;
		ep32->arg0 = bl32_arg0;
		ep32->arg3 = reloc_dtb;
		memmove((void *)(uintptr_t)bl32_pc, bl32_src, bl32_len);
	}

	ep33->pc = ih_ep;
	ep33->spsr = (uhdr->ih_arch == IH_ARCH_ARM64) ? SPSR_AARCH64_EL2H : SPSR_AARCH32_SVC;
	ep33->arg0 = reloc_dtb;
	ep33->arg1 = final_dtb_size;
	ep33->arg2 = ih_size;
	ep33->arg3 = src_payload;
	ep33->arg4 = final_copy_size;

	/* 设备树已在堆上的副本里（合入覆盖层、标记命令行），内核先按 memmove 就位，再把副本拷到紧随内核处 */
	memmove((void *)(uintptr_t)ih_ep, (const void *)src_payload, ih_size);
	memcpy((void *)reloc_dtb, merged_dtb, final_dtb_size);
	free(merged_dtb);
	merged_dtb = NULL;

	hsan_emit_flashinfo_atags(&atag_plan);
	free(atag_plan.bbt);
	atag_plan.bbt = NULL;

	/* 停用所有挂 DM_FLAG_OS_PREPARE 的外设并刷回缓存 */
	dm_remove_devices_flags(DM_REMOVE_OS_PREPARE);
	flush_dcache_all();
	cleanup_before_linux();

	asm volatile("msr daifset, #0xf" : : : "memory");
	isb();
	dsb();

	bl31_entry = (void (*)(ulong, ulong))BL31_LOAD_ADDR;
	bl31_entry(BL_PARAMS_ADDR, (ulong)reloc_dtb);
	return CMD_RET_FAILURE;
}

static int hsan_mtd_read_logical(struct mtd_info *mtd, u64 len, u8 *dst)
{
	u64 phys = 0, got = 0;

	if (!mtd->erasesize || len > mtd->size)
		return -EINVAL;

	while (got < len) {
		u64 blk_off, chunk;
		size_t retlen = 0;
		int bad, ret;

		if (phys >= mtd->size) {
			printf("bootfip_mtd: %s reached EOF at 0x%llx (got 0x%llx / 0x%llx)\n",
			       mtd->name, (unsigned long long)phys,
			       (unsigned long long)got, (unsigned long long)len);
			return -ENOSPC;
		}

		if ((phys % mtd->erasesize) == 0) {
			bad = mtd_block_isbad(mtd, phys);
			if (bad < 0) {
				printf("bootfip_mtd: %s block_isbad failed at 0x%llx (err=%d)\n",
				       mtd->name, (unsigned long long)phys, bad);
				return bad;
			}
			if (bad > 0) {
				printf("bootfip_mtd: %s skipping bad block at 0x%llx\n",
				       mtd->name, (unsigned long long)phys);
				phys += mtd->erasesize;
				continue;
			}
		}

		blk_off = phys % mtd->erasesize;
		chunk = min_t(u64, len - got, mtd->erasesize - blk_off);
		ret = mtd_read(mtd, phys, chunk, &retlen, dst + got);
		if (ret || retlen != chunk) {
			printf("bootfip_mtd: %s read error at 0x%llx (ret=%d got=0x%zx/0x%llx)\n",
			       mtd->name, (unsigned long long)phys, ret, retlen,
			       (unsigned long long)chunk);
			return ret ? ret : -EIO;
		}
		phys += chunk;
		got += chunk;
	}
	return 0;
}

static int do_bootfip(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	ulong fip_addr = 0x86000000UL;
	u64 fip_size = 0;

	if (argc > 1)
		fip_addr = hextoul(argv[1], NULL);
	if (argc > 2)
		fip_size = simple_strtoull(argv[2], NULL, 16);
	else
		fip_size = env_get_hex("filesize", 0);

	return bootfip_mem(fip_addr, fip_size);
}

static int do_bootfip_mtd(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	const char *part_name;
	ulong load_addr = 0x86000000UL;
	struct mtd_info *mtd;
	const struct fip_toc_entry *e_bl31, *e_bl32, *e_bl33;
	u64 needed_end = 0;
	u8 hdr_buf[FIP_HEADER_PROBE_SIZE];
	int ret;

	if (argc < 2)
		return CMD_RET_USAGE;
	part_name = argv[1];
	if (argc > 2)
		load_addr = hextoul(argv[2], NULL);

	mtd_probe_devices();
	mtd = get_mtd_device_nm(part_name);
	if (IS_ERR_OR_NULL(mtd)) {
		printf("bootfip_mtd: MTD partition '%s' not found\n", part_name);
		return CMD_RET_FAILURE;
	}

	ret = hsan_mtd_read_logical(mtd, sizeof(hdr_buf), hdr_buf);
	if (ret) {
		put_mtd_device(mtd);
		return CMD_RET_FAILURE;
	}

	ret = parse_fip_toc(hdr_buf, sizeof(hdr_buf), &e_bl31, &e_bl32, &e_bl33, &needed_end);
	if (ret || needed_end > mtd->size) {
		printf("bootfip_mtd: invalid FIP header in %s (need 0x%llx, part 0x%llx)\n",
		       part_name, (unsigned long long)needed_end,
		       (unsigned long long)mtd->size);
		put_mtd_device(mtd);
		return CMD_RET_FAILURE;
	}

	printf("bootfip_mtd: reading %s exact FIP (%llu B) -> 0x%lx\n",
	       part_name, (unsigned long long)needed_end, load_addr);
	ret = hsan_mtd_read_logical(mtd, needed_end, (u8 *)(uintptr_t)load_addr);
	put_mtd_device(mtd);
	if (ret)
		return CMD_RET_FAILURE;

	return bootfip_mem(load_addr, needed_end);
}

U_BOOT_CMD(
	bootfip, 3, 0, do_bootfip,
	"boot HSAN Tiangong0 FIP image in RAM via BL31",
	"[addr [size]] - boot FIP image at addr (default 0x86000000, size from $filesize)"
);

U_BOOT_CMD(
	bootfip_mtd, 3, 0, do_bootfip_mtd,
	"read exact FIP image from MTD partition (skipping bad blocks) and boot via BL31",
	"<part> [addr] - read FIP from MTD partition to addr (default 0x86000000) and boot"
);
