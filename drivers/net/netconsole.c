// SPDX-License-Identifier: GPL-2.0+
/*
 * (C) Copyright 2004
 * Wolfgang Denk, DENX Software Engineering, wd@denx.de.
 */

#include <command.h>
#include <env.h>
#include <log.h>
#include <stdio_dev.h>
#include <net.h>
#include <time.h>
#include <vsprintf.h>

#ifndef CFG_NETCONSOLE_BUFFER_SIZE
#define CFG_NETCONSOLE_BUFFER_SIZE 512
#endif

#define NC_DEFAULT_PORT 6666

static char input_buffer[CFG_NETCONSOLE_BUFFER_SIZE];
static int input_size; /* char count in input buffer */
static int input_offset; /* offset to valid chars in input buffer */
static int input_recursion;
static int output_recursion;
static int net_timeout;
static uchar nc_ether[6]; /* server enet address */
static struct in_addr nc_ip = { .s_addr = ~0 }; /* server ip */
static u16 nc_out_port = NC_DEFAULT_PORT; /* target output port */
static u16 nc_in_port = NC_DEFAULT_PORT; /* source input port */
/*
 * Start with a default last protocol.
 * We are only interested in NETCONS or not.
 */
enum proto_t net_loop_last_protocol = BOOTP;

static void nc_handler(uchar *pkt, unsigned dest, struct in_addr sip,
		       unsigned src, unsigned len)
{
	if (input_size)
		net_set_state(NETLOOP_SUCCESS); /* got input - quit net loop */
}

static void nc_timeout_handler(void)
{
	net_set_state(NETLOOP_SUCCESS);
}

static int is_broadcast(struct in_addr ip)
{
	static struct in_addr netmask;
	static struct in_addr our_ip;
	static int env_changed_id;
	int env_id = env_get_id();

	/* update only when the environment has changed */
	if (env_changed_id != env_id) {
		netmask = string_to_ip(env_get("netmask"));
		our_ip = string_to_ip(env_get("ipaddr"));

		env_changed_id = env_id;
	}

	return (ip.s_addr == ~0 || /* 255.255.255.255 (global bcast) */
		((netmask.s_addr & our_ip.s_addr) ==
		 (netmask.s_addr & ip.s_addr) && /* on the same net and */
		 (netmask.s_addr | ip.s_addr) == ~0)); /* bcast to our net */
}

static int refresh_settings_from_env(void)
{
	struct in_addr ip = { .s_addr = ~0 }; /* ncip is not set, so broadcast */
	u16 out_port = NC_DEFAULT_PORT;
	u16 in_port = NC_DEFAULT_PORT;
	const char *p;
	static int env_changed_id = -1;
	int env_id = env_get_id();

	/* update only when the environment has changed */
	if (env_changed_id != env_id) {
		char *tmp = env_get("ncip");
		if (tmp) {
			ip = string_to_ip(tmp);
			if (!ip.s_addr)
				return -1;	/* ncip is 0.0.0.0 */
			p = strchr(tmp, ':');
			if (p != NULL) {
				out_port = dectoul(p + 1, NULL);
				in_port = out_port;
			}
		}

		p = env_get("ncoutport");
		if (p != NULL)
			out_port = dectoul(p, NULL);
		p = env_get("ncinport");
		if (p != NULL)
			in_port = dectoul(p, NULL);

		/*
		 * 对端 MAC 只在对端变了时清：环境里任何变量的改动（tftp 写 filesize、启动脚本里的一串 setenv）都会走到这里，一律清掉的话每次改环境之后的下一个输出都要先 ARP——等应答期间不读控制台、Ctrl-C 打断不了（最长 min(arptimeout, NC_ARP_WAIT_MAX_MS)），对端那一刻没应答时这一包丢掉、随后退避一段。
		 * 对端是广播的照旧用广播 MAC；从广播换成单播（ncip 或 ipaddr、netmask 变了）、或单播的 IP 变了才强制重新 ARP。同一 IP 换了主机（MAC 变）而 ncip 没改时，输出发往旧 MAC，要把 ncip 改成别的值、出过一次 nc 输出之后再改回才重新 ARP。
		 */
		if (is_broadcast(ip))
			memset(nc_ether, 0xff, sizeof(nc_ether));
		else if (ip.s_addr != nc_ip.s_addr || is_broadcast_ethaddr(nc_ether))
			memset(nc_ether, 0, sizeof(nc_ether));

		nc_ip = ip;
		nc_out_port = out_port;
		nc_in_port = in_port;
		env_changed_id = env_id;
	}
	return 0;
}

/**
 * Called from net_loop in net/net.c before each packet
 *
 * net_loop(NETCONS) 只用来收输入（tstc、getc）；输出要先 ARP 时由 nc_send_packet() 自己等应答，不经 net_loop。
 */
void nc_start(void)
{
	refresh_settings_from_env();
	net_set_udp_handler(nc_handler);
	net_set_timeout_handler(net_timeout, nc_timeout_handler);
}

int nc_input_packet(uchar *pkt, struct in_addr src_ip, unsigned dest_port,
	unsigned src_port, unsigned len)
{
	int end, chunk;

	if (dest_port != nc_in_port || !len)
		return 0; /* not for us */

	if (src_ip.s_addr != nc_ip.s_addr && !is_broadcast(nc_ip))
		return 0; /* not from our client */

	debug_cond(DEBUG_DEV_PKT, "input: \"%*.*s\"\n", len, len, pkt);

	if (input_size == sizeof(input_buffer))
		return 1; /* no space */
	if (len > sizeof(input_buffer) - input_size)
		len = sizeof(input_buffer) - input_size;

	end = input_offset + input_size;
	if (end >= sizeof(input_buffer))
		end -= sizeof(input_buffer);

	chunk = len;
	/* Check if packet will wrap in input_buffer */
	if (end + len >= sizeof(input_buffer)) {
		chunk = sizeof(input_buffer) - end;
		/* Copy the second part of the pkt to start of input_buffer */
		memcpy(input_buffer, pkt + chunk, len - chunk);
	}
	/* Copy first (or only) part of pkt after end of current valid input*/
	memcpy(input_buffer + end, pkt, chunk);

	input_size += len;

	return 1;
}

/*
 * 输出要 ARP 时最多等多久：arptimeout 与 NC_ARP_WAIT_MAX_MS 取小。等待期间不读控制台（arp_wait_reply() 不调 ctrlc()），Ctrl-C 打断不了，而 arptimeout 可以设到 60 s、上游缺省 CONFIG_ARP_TIMEOUT 是 5 s。
 * 500 ms 盖得住局域网里的 ARP 应答：主机内核直接应答，通常在毫秒级；节能模式下的无线主机要等 DTIM 信标，几百毫秒。
 */
#define NC_ARP_WAIT_MAX_MS	500
/*
 * 没等到应答之后，在这一次等待用时的 NC_ARP_HOLDOFF_FACTOR 倍之内、环境也没变时，要 ARP 的输出直接丢掉、不再等：对端不在而输出不断时（一行回显逐字各是一个输出），花在 ARP 等待上的时间不超过 1/(1 + NC_ARP_HOLDOFF_FACTOR)。
 * 对端起来之后，最晚这段时间之后的第一个输出重新 ARP（本板 arptimeout 200 ms 时 2 s）；改了环境（如 setenv ncip）则下一个输出就 ARP。
 */
#define NC_ARP_HOLDOFF_FACTOR	10

static ulong nc_arp_holdoff_ms;	/* 不为输出 ARP 的时长，0 表示不在退避 */
static ulong nc_arp_holdoff_start;	/* 退避开始时的 get_timer(0) */
static int nc_arp_holdoff_env_id;	/* 退避开始时的环境序号 */

static bool nc_arp_held_off(void)
{
	if (!nc_arp_holdoff_ms)
		return false;
	if (env_get_id() == nc_arp_holdoff_env_id && get_timer(nc_arp_holdoff_start) < nc_arp_holdoff_ms)
		return true;
	nc_arp_holdoff_ms = 0;
	return false;
}

/*
 * 对端 MAC 还不知道（nc_ether 全 0）时，这一包由 net_send_udp_packet() 存下并发 ARP 请求，arp_wait_reply() 只收包等应答，最多一个 ARP 重发间隔（arptimeout，缺省 CONFIG_ARP_TIMEOUT）、不超过 NC_ARP_WAIT_MAX_MS，应答到了 arp_receive() 填好 nc_ether 并发出这一包，没等到就丢掉这一包，并按 NC_ARP_HOLDOFF_FACTOR 退避一段（环境没变时不再为输出 ARP）。
 * 不为 ARP 跑 net_loop：那里的 ctrlc() 会经 console_tstc() 把串口等别的输入设备上已到的字节读走、不是 0x03 就丢（doc/README.iomux 的 CAVEATS：stdout 加 nc 之后串口粘贴丢字），主机不应答时又要等满 ARP 重发上限、经 net_start_again() 重启网卡，期间只能靠 Ctrl-C 打断。
 */
static void nc_send_packet(const char *buf, int len)
{
	struct udevice *eth;
	int inited = 0;
	bool resolve;
	uchar *pkt;

	debug_cond(DEBUG_DEV_PKT, "output: \"%*.*s\"\n", len, len, buf);

	eth = eth_get_dev();
	if (eth == NULL)
		return;

	/*
	 * 不在 net_loop 里时先按环境重读设置（ncip 等，环境没变时只比一次序号）：stdin 不含 nc、只有 stdout 含 nc 时，没有别的地方会重读——nc_start() 只在 net_loop(NETCONS) 里跑，nc_stdio_tstc() 只在 stdin 含 nc 时被调。
	 * 别的命令的 net_loop 里不重读：DHCP 等会在循环里改环境，重读会清掉缓存的对端 MAC，循环里余下的输出就都因要 ARP 而丢掉；留到循环结束后的下一个输出。
	 */
	if (!eth_is_active(eth))
		refresh_settings_from_env();

	resolve = !memcmp(nc_ether, net_null_ethaddr, 6);
	if (resolve && eth_is_active(eth))
		return;	/* inside net loop */
	if (resolve && nc_arp_held_off())
		return;

	if (!eth_is_active(eth)) {
		/*
		 * 驱动被 net_loop 之外的 eth_halt() 停过（如 bootm 失败返回前的 eth_halt()，boot/bootm.c）而上次协议仍是 NETCONS 时，只置状态（eth_init_state_only）就会在停着的驱动上发包；改记成别的协议，下面按需重新 start，与 nc_stdio_tstc() 同一处理。
		 */
		if (!eth_is_started(eth))
			eth_set_last_protocol(BOOTP);
		if (eth_is_on_demand_init()) {
			if (eth_init() < 0)
				return;
			eth_set_last_protocol(NETCONS);
		} else {
			eth_init_state_only();
		}

		inited = 1;
	}
	/* ARP 请求要用当前的本机 MAC 与 arptimeout，照 net_loop 开头的做法刷新；arptimeout 不合法时（已打印原因）这一包不发 */
	if (resolve) {
		net_init();
		if (arp_params_from_env())
			goto out;
	}
	pkt = (uchar *)net_tx_packet + net_eth_hdr_size() + IP_UDP_HDR_SIZE;
	memcpy(pkt, buf, len);
	if (net_send_udp_packet(nc_ether, nc_ip, nc_out_port, nc_in_port, len) > 0) {
		ulong start = get_timer(0);

		if (arp_wait_reply(NC_ARP_WAIT_MAX_MS)) {
			nc_arp_holdoff_ms = NC_ARP_HOLDOFF_FACTOR * max(get_timer(start), 1UL);
			nc_arp_holdoff_start = get_timer(0);
			nc_arp_holdoff_env_id = env_get_id();
		}
	}

out:
	if (inited) {
		if (eth_is_on_demand_init())
			eth_halt();
		else
			eth_halt_state_only();
	}
}

static int nc_stdio_start(struct stdio_dev *dev)
{
	int retval;

	retval = refresh_settings_from_env();
	if (retval != 0)
		return retval;

	/*
	 * Initialize the static IP settings and buffer pointers
	 * incase we call net_send_udp_packet before net_loop
	 */
	net_init();

	return 0;
}

static void nc_stdio_putc(struct stdio_dev *dev, char c)
{
	if (output_recursion)
		return;
	output_recursion = 1;

	nc_send_packet(&c, 1);

	output_recursion = 0;
}

static void nc_stdio_puts(struct stdio_dev *dev, const char *s)
{
	int len;

	if (output_recursion)
		return;
	output_recursion = 1;

	len = strlen(s);
	while (len) {
		int send_len = min(len, (int)sizeof(input_buffer));
		nc_send_packet(s, send_len);
		len -= send_len;
		s += send_len;
	}

	output_recursion = 0;
}

static int nc_stdio_getc(struct stdio_dev *dev)
{
	uchar c;

	input_recursion = 1;

	net_timeout = 0;	/* no timeout */
	while (!input_size)
		net_loop(NETCONS);

	input_recursion = 0;

	c = input_buffer[input_offset++];

	if (input_offset >= sizeof(input_buffer))
		input_offset -= sizeof(input_buffer);
	input_size--;

	return c;
}

static int nc_stdio_tstc(struct stdio_dev *dev)
{
	struct udevice *eth;

	if (input_recursion)
		return 0;

	if (input_size)
		return 1;

	eth = eth_get_dev();
	if (eth_is_active(eth))
		return 0;	/* inside net loop */

	input_recursion = 1;

	if (!eth_is_on_demand_init() && eth_is_started(eth)) {
		/*
		 * 网卡已由上一次 net_loop(NETCONS) 留在运行态：把收包环里现有的帧处理一遍就返回，不跑带计时的 net_loop。
		 * tstc 要立即返回：CONSOLE_MUX 在同一个轮询循环里轮流问各输入设备，stdin 同时含串口时，一次至少 1 ms 的 net_loop 期间 CPU 不碰 UART，16 字节接收 FIFO 在 115200 下 1.39 ms 就满，整行粘贴丢在硬件里（doc/README.iomux 的 CAVEATS）。
		 * nc 输入仍由 net_process_received_packet() 对每个 UDP 包调 nc_input_packet() 收进缓冲，ARP 请求与 ping 照常应答；net_loop 收尾时已把 UDP、ARP 与超时的处理函数清成空，循环外处理帧不会触发别的协议。
		 * 设置的重读（ncip 等）与本机 MAC 的刷新照 net_loop 里 nc_start()、net_init() 的做法；少掉的只有 net_loop 的超时与 ARP 重发检查，nc 的输入轮询本来不发 ARP。
		 */
		refresh_settings_from_env();
		net_init();
		eth_init_state_only();
		eth_rx();
		eth_halt_state_only();
	} else {
		/*
		 * 网卡还没起（第一次轮询、别的网络命令之后）：这一次由 net_loop 按需初始化。
		 * 驱动被 net_loop 之外的 eth_halt() 停过（如 bootm 失败返回）而上次协议仍是 NETCONS 时，net_loop 只会置状态、在停着的驱动上收包，这里改记成别的协议，让它重新 start。
		 */
		if (!eth_is_started(eth))
			eth_set_last_protocol(BOOTP);
		net_timeout = 1;
		net_loop(NETCONS);	/* kind of poll */
	}

	input_recursion = 0;

	return input_size != 0;
}

int drv_nc_init(void)
{
	struct stdio_dev dev;
	int rc;

	memset(&dev, 0, sizeof(dev));

	strcpy(dev.name, "nc");
	dev.flags = DEV_FLAGS_OUTPUT | DEV_FLAGS_INPUT;
	dev.start = nc_stdio_start;
	dev.putc = nc_stdio_putc;
	dev.puts = nc_stdio_puts;
	dev.getc = nc_stdio_getc;
	dev.tstc = nc_stdio_tstc;

	rc = stdio_register(&dev);

	return (rc == 0) ? 1 : rc;
}
