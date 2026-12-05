// SPDX-License-Identifier: GPL-2.0-only
/*
 *	Copied from Linux Monitor (LiMon) - Networking.
 *
 *	Copyright 1994 - 2000 Neil Russell.
 *	Copyright 2000 Roland Borde
 *	Copyright 2000 Paolo Scaffardi
 *	Copyright 2000-2002 Wolfgang Denk, wd@denx.de
 */

#include <env.h>
#include <log.h>
#include <net.h>
#include <vsprintf.h>
#include <u-boot/schedule.h>
#include <linux/delay.h>
#include <linux/errno.h>

#include "arp.h"

struct in_addr net_arp_wait_packet_ip;
static struct in_addr net_arp_wait_reply_ip;
/* MAC address of waiting packet's destination */
uchar	       *arp_wait_packet_ethaddr;
int		arp_wait_tx_packet_size;
ulong		arp_wait_timer_start;
int		arp_wait_try;
/*
 * 本次网络命令的 ARP 重发间隔（毫秒）与放弃门槛：环境变量 arptimeout（1–60000）、arpretrycount（1–99999）显式给值时用它们，没给时用 CONFIG_ARP_TIMEOUT、CONFIG_NET_RETRY_COUNT；
 * 每次 net_loop 开始时由 arp_params_from_env 读一遍，值不合法时这次网络命令直接失败、不进重试；间隔的生效值在每次 ARP 等待开始时写进运行期变量 arptimeoutms（只在内存里），供启动脚本回显，值没变就不写（见 arp_publish_timeout）。
 */
static ulong	arp_timeout = CONFIG_ARP_TIMEOUT;
static ulong	arp_retry_count = CONFIG_NET_RETRY_COUNT;
uchar	       *arp_tx_packet; /* THE ARP transmit packet */
static uchar	arp_tx_packet_buf[PKTSIZE_ALIGN + PKTALIGN];

void arp_init(void)
{
	/* XXX problem with bss workaround */
	arp_wait_packet_ethaddr = NULL;
	net_arp_wait_packet_ip.s_addr = 0;
	net_arp_wait_reply_ip.s_addr = 0;
	arp_wait_tx_packet_size = 0;
	arp_tx_packet = &arp_tx_packet_buf[0] + (PKTALIGN - 1);
	arp_tx_packet -= (ulong)arp_tx_packet % PKTALIGN;
}

void arp_raw_request(struct in_addr source_ip, const uchar *target_ethaddr,
	struct in_addr target_ip)
{
	uchar *pkt;
	struct arp_hdr *arp;
	int eth_hdr_size;

	debug_cond(DEBUG_DEV_PKT, "ARP broadcast %d\n", arp_wait_try);

	pkt = arp_tx_packet;

	eth_hdr_size = net_set_ether(pkt, net_bcast_ethaddr, PROT_ARP);
	pkt += eth_hdr_size;

	arp = (struct arp_hdr *)pkt;

	arp->ar_hrd = htons(ARP_ETHER);
	arp->ar_pro = htons(PROT_IP);
	arp->ar_hln = ARP_HLEN;
	arp->ar_pln = ARP_PLEN;
	arp->ar_op = htons(ARPOP_REQUEST);

	memcpy(&arp->ar_sha, net_ethaddr, ARP_HLEN);	/* source ET addr */
	net_write_ip(&arp->ar_spa, source_ip);		/* source IP addr */
	memcpy(&arp->ar_tha, target_ethaddr, ARP_HLEN);	/* target ET addr */
	net_write_ip(&arp->ar_tpa, target_ip);		/* target IP addr */

	net_send_packet(arp_tx_packet, eth_hdr_size + ARP_HDR_SIZE);
}

/* 读十进制的环境变量 name 到 *out：没设时取 def；设了就只认十进制数字（不认 0x 前缀、正负号、空白与单位），最多 5 位（免得长数字回绕），取值在 [min, max] 之外时报错、返回 -EINVAL，不悄悄换成缺省值 */
static int arp_env_ulong(const char *name, const char *what, ulong min, ulong max, ulong def, ulong *out)
{
	const char *s = env_get(name);
	ulong v = 0;
	int n = 0;

	if (!s) {
		*out = def;
		return 0;
	}
	for (; s[n] >= '0' && s[n] <= '9' && n < 5; n++)
		v = v * 10 + (s[n] - '0');
	if (!n || s[n] || v < min || v > max) {
		printf("\n%s=%s is not %s (%lu..%lu); fix it or unset it for the default %lu\n", name, s, what, min, max, def);
		return -EINVAL;
	}
	*out = v;
	return 0;
}

int arp_params_from_env(void)
{
	if (arp_env_ulong("arptimeout", "a retransmit interval in ms", 1, 60000, CONFIG_ARP_TIMEOUT, &arp_timeout))
		return -EINVAL;
	/* 门槛 N 时共发 max(1, N − 1) 个请求（见 arp_timeout_check），N ≤ 2 都只发一个；0 没有意义，不收 */
	return arp_env_ulong("arpretrycount", "an ARP give-up count (max(1, N - 1) requests)", 1, 99999, CONFIG_NET_RETRY_COUNT,
			     &arp_retry_count);
}

/*
 * 把重发间隔的生效值写进 arptimeoutms，与现值逐字相同时不写：env_set() 每次都让环境序号加一，而 netconsole 见序号变了就重读设置、清掉缓存的对端 MAC，
 * 每次 ARP 都写的话，netconsole 输出做完一次 ARP，下一次输出又得 ARP（ARP 等待里 net_loop 的 ctrlc() 还会读走串口上已到的字节）。
 */
static void arp_publish_timeout(void)
{
	const char *val = simple_itoa(arp_timeout);
	const char *cur = env_get("arptimeoutms");

	if (!cur || strcmp(cur, val))
		env_set("arptimeoutms", val);
}

void arp_request(void)
{
	if (arp_wait_try == 1)
		arp_publish_timeout();

	if ((net_arp_wait_packet_ip.s_addr & net_netmask.s_addr) !=
	    (net_ip.s_addr & net_netmask.s_addr)) {
		if (net_gateway.s_addr == 0) {
			puts("## Warning: gatewayip needed but not set\n");
			net_arp_wait_reply_ip = net_arp_wait_packet_ip;
		} else {
			net_arp_wait_reply_ip = net_gateway;
		}
	} else {
		net_arp_wait_reply_ip = net_arp_wait_packet_ip;
	}

	arp_raw_request(net_ip, net_null_ethaddr, net_arp_wait_reply_ip);
}

int arp_timeout_check(void)
{
	ulong t;

	if (!arp_is_waiting())
		return 0;

	t = get_timer(0);

	/* check for arp timeout */
	if ((t - arp_wait_timer_start) > arp_timeout) {
		arp_wait_try++;

		/*
		 * 放弃的门槛 arp_retry_count（环境变量 arpretrycount，缺省 CONFIG_NET_RETRY_COUNT）。arp_wait_try 从 1 起算、每过一个重发间隔（arptimeout，缺省 CONFIG_ARP_TIMEOUT）加 1，到门槛 N 时放弃。第一个请求在进入等待之前就已发出（net.c、ping.c 先置 arp_wait_try = 1 再调 arp_request），第一次超时后 arp_wait_try 是 2，所以共发 max(1, N − 1) 个请求、约 max(1, N − 1) 个间隔后失败，N ≤ 2 都是发一个、过一个间隔就放弃。
		 */
		if (arp_wait_try >= arp_retry_count) {
			puts("\nARP Retry count exceeded; starting again\n");
			arp_wait_try = 0;
			net_set_state(NETLOOP_FAIL);
		} else {
			arp_wait_timer_start = t;
			arp_request();
		}
	}
	return 1;
}

void arp_receive(struct ethernet_hdr *et, struct ip_udp_hdr *ip, int len)
{
	struct arp_hdr *arp;
	struct in_addr reply_ip_addr;
	int eth_hdr_size;
	uchar *tx_packet;

	/*
	 * We have to deal with two types of ARP packets:
	 * - REQUEST packets will be answered by sending  our
	 *   IP address - if we know it.
	 * - REPLY packates are expected only after we asked
	 *   for the TFTP server's or the gateway's ethernet
	 *   address; so if we receive such a packet, we set
	 *   the server ethernet address
	 */
	debug_cond(DEBUG_NET_PKT, "Got ARP\n");

	arp = (struct arp_hdr *)ip;
	if (len < ARP_HDR_SIZE) {
		printf("bad length %d < %d\n", len, ARP_HDR_SIZE);
		return;
	}
	if (ntohs(arp->ar_hrd) != ARP_ETHER)
		return;
	if (ntohs(arp->ar_pro) != PROT_IP)
		return;
	if (arp->ar_hln != ARP_HLEN)
		return;
	if (arp->ar_pln != ARP_PLEN)
		return;

	if (net_ip.s_addr == 0)
		return;

	if (net_read_ip(&arp->ar_tpa).s_addr != net_ip.s_addr)
		return;

	switch (ntohs(arp->ar_op)) {
	case ARPOP_REQUEST:
		/* reply with our IP address */
		debug_cond(DEBUG_DEV_PKT, "Got ARP REQUEST, return our IP\n");
		eth_hdr_size = net_update_ether(et, et->et_src, PROT_ARP);
		arp->ar_op = htons(ARPOP_REPLY);
		memcpy(&arp->ar_tha, &arp->ar_sha, ARP_HLEN);
		net_copy_ip(&arp->ar_tpa, &arp->ar_spa);
		memcpy(&arp->ar_sha, net_ethaddr, ARP_HLEN);
		net_copy_ip(&arp->ar_spa, &net_ip);

#ifdef CONFIG_CMD_LINK_LOCAL
		/*
		 * Work-around for brain-damaged Cisco equipment with
		 *   arp-proxy enabled.
		 *
		 *   If the requesting IP is not on our subnet, wait 5ms to
		 *   reply to ARP request so that our reply will overwrite
		 *   the arp-proxy's instead of the other way around.
		 */
		if ((net_read_ip(&arp->ar_tpa).s_addr & net_netmask.s_addr) !=
		    (net_read_ip(&arp->ar_spa).s_addr & net_netmask.s_addr))
			udelay(5000);
#endif
		tx_packet = net_get_async_tx_pkt_buf();
		memcpy(tx_packet, et, eth_hdr_size + ARP_HDR_SIZE);
		net_send_packet(tx_packet, eth_hdr_size + ARP_HDR_SIZE);
		return;

	case ARPOP_REPLY:		/* arp reply */
		/* are we waiting for a reply? */
		if (!arp_is_waiting())
			break;

		if (IS_ENABLED(CONFIG_KEEP_SERVERADDR) &&
		    net_server_ip.s_addr == net_arp_wait_packet_ip.s_addr) {
			char buf[20];
			sprintf(buf, "%pM", &arp->ar_sha);
			env_set("serveraddr", buf);
		}

		reply_ip_addr = net_read_ip(&arp->ar_spa);

		/* matched waiting packet's address */
		if (reply_ip_addr.s_addr == net_arp_wait_reply_ip.s_addr) {
			debug_cond(DEBUG_DEV_PKT,
				   "Got ARP REPLY, set eth addr (%pM)\n",
				   arp->ar_data);

			/* save address for later use */
			if (arp_wait_packet_ethaddr != NULL)
				memcpy(arp_wait_packet_ethaddr,
				       &arp->ar_sha, ARP_HLEN);

			net_get_arp_handler()((uchar *)arp, 0, reply_ip_addr,
					      0, len);

			/* set the mac address in the waiting packet's header
			   and transmit it */
			memcpy(((struct ethernet_hdr *)net_tx_packet)->et_dest,
			       &arp->ar_sha, ARP_HLEN);
			net_send_packet(net_tx_packet, arp_wait_tx_packet_size);

			/* no arp request pending now */
			net_arp_wait_packet_ip.s_addr = 0;
			arp_wait_tx_packet_size = 0;
			arp_wait_packet_ethaddr = NULL;
		}
		return;
	default:
		debug("Unexpected ARP opcode 0x%x\n",
		      ntohs(arp->ar_op));
		return;
	}
}

bool arp_is_waiting(void)
{
	return !!net_arp_wait_packet_ip.s_addr;
}

/*
 * 在 net_loop 之外等一个已由 net_send_ip_packet() 发出的 ARP 请求的应答（netconsole 的输出用）：只收包，最多等一个重发间隔 arp_timeout、且不超过 max_ms，不重发、不调 ctrlc()（不读走控制台输入设备上已到的字节）、不经 net_start_again() 重启网卡；收包之间照常 schedule()。
 * 应答到时 arp_receive() 填好对端 MAC 并发出等着的包；到时没应答就撤掉这次等待，等着的包丢掉。返回 0 表示包已发出，-ETIMEDOUT 表示没等到。
 */
int arp_wait_reply(ulong max_ms)
{
	ulong start = get_timer(0);
	ulong limit = min(arp_timeout, max_ms);

	while (arp_is_waiting()) {
		if (get_timer(start) > limit) {
			net_arp_wait_packet_ip.s_addr = 0;
			arp_wait_tx_packet_size = 0;
			arp_wait_packet_ethaddr = NULL;
			return -ETIMEDOUT;
		}
		schedule();
		eth_rx();
	}

	return 0;
}
