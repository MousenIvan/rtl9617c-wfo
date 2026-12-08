// SPDX-License-Identifier: GPL-2.0-only
/*
 * Standalone RTL9617C Packet Engine (PE0/PE1) Wi-Fi Hardware Offload (WFO)
 * accelerator for Realtek 802.11ax radios (rtw89 8852CE / 8192XBE).
 *
 * Interfaces exclusively through the pure kernel ABI <linux/rtl9617c-wfo.h>,
 * with full multi-SSID (per-VIF BSSID & NI wifi_id) hardware uplink/downlink
 * offload and zero dependency on backports/mac80211 headers.
 */
#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/hrtimer.h>
#include <linux/ieee80211.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irqdomain.h>
#include <linux/mempool.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <net/dst.h>

#include <linux/rtl9617c-qm-layout.h>
#include <linux/rtl9617c-wfo.h>
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
#include <linux/rtl9617c-wifi.h>
#endif
#include <linux/rtl9617c/pe_probe.h>
#include <linux/rtl9617c/pe/amsdu-queue.h>
#include <linux/rtl9617c/pe/qos.h>
#include <linux/rtl9617c/pe/rx-geometry.h>
#include <linux/rtl9617c/pe/traffic-flow.h>
#include <linux/rtl9617c/pe/tx-ownership.h>

static bool rtw89_pe_enable = true;
module_param_named(pe_enable, rtw89_pe_enable, bool, 0444);
MODULE_PARM_DESC(pe_enable, "Enable RTL9617C PE hardware Wi-Fi offload");

/* Subset of hardware TX constants matching rtw89 mac/pci/core definitions */
#define WFO_TXCH_ACH4			4U
#define WFO_TXCH_CH8			8U
#define WFO_TXCH_CH9			9U
#define WFO_HW_RATE_CCK1		0x00U
#define WFO_HW_RATE_OFDM6		0x04U
#define WFO_AC_BE			2U

#define R_AX_HAXI_INIT_CFG1		0x1000U
#define  B_AX_RST_BDRAM			BIT(3)
#define  B_AX_TXHCI_EN_V1		BIT(7)
#define  B_AX_RXHCI_EN_V1		BIT(15)
#define  B_AX_STOP_AXI_MST		BIT(17)
#define R_AX_HAXI_DMA_STOP1		0x1010U
#define  B_AX_STOP_RXQ			BIT(0)
#define  B_AX_STOP_RPQ			BIT(1)
#define  B_AX_STOP_ACH0			BIT(8)
#define  B_AX_STOP_ACH1			BIT(9)
#define  B_AX_STOP_ACH2			BIT(10)
#define  B_AX_STOP_ACH3			BIT(11)
#define  B_AX_STOP_CH8			BIT(16)
#define  B_AX_STOP_CH9			BIT(17)
#define R_AX_TXBD_RWPTR_CLR1		0x1014U
#define R_AX_HAXI_DMA_BUSY1		0x101CU
#define R_AX_HAXI_DMA_STOP2		0x11C0U
#define  B_AX_TX_STOP2_ALL		GENMASK(1, 0)
#define R_AX_RXBD_RWPTR_CLR_V1		0x1200U
#define R_AX_HAXI_EXP_CTRL		0x1204U
#define R_AX_HAXI_DMA_BUSY3		0x1208U
#define R_AX_RXQ_RXBD_NUM_V1		0x1210U
#define R_AX_RXQ_RXBD_IDX_V1		0x1218U
#define R_AX_RPQ_RXBD_IDX_V1		0x121CU
#define R_AX_RXQ_RXBD_DESA_L_V1		0x1220U
#define R_AX_RXQ_RXBD_DESA_H_V1		0x1224U
#define R_AX_RPQ_RXBD_DESA_L_V1		0x1228U
#define R_AX_AGG_LEN_HT_0		0xC614U
#define R_AX_CTN_DRV_TXEN		0xC398U
#define R_AX_TXPKTCTL_B0_PRELD_CFG0	0x9F48U
#define  B_AX_B0_PRELD_CAM_G0ENTNUM_MASK GENMASK(4, 0)
#define  B_AX_B0_PRELD_CAM_G1ENTNUM_MASK GENMASK(12, 8)
#define R_AX_TSFTR_LOW_P0		0xC438U
#define R_AX_TSFTR_HIGH_P0		0xC43CU

#define WFO_PE_TX_ENTRIES		RTL_AX_TX_ENTRIES
#define WFO_PE_TX_MASK			RTL_AX_TX_MASK
#define WFO_PE_TX_STOP			(WFO_PE_TX_ENTRIES - 32)
#define WFO_PE_TX_WAKE			(WFO_PE_TX_ENTRIES - 128)
#define WFO_PE_TX_REQ_ENTRIES		RTL_AX_TX_REQ_ENTRIES
#define WFO_PE_TX_REQ_MASK		RTL_AX_TX_REQ_MASK
#define WFO_PE_TX_REQ_STOP		(WFO_PE_TX_REQ_ENTRIES - 32)
#define WFO_PE_TX_WP_BYTES		128U
#define WFO_PE_TX_WP_FRAGMENT_BYTES	2047U
#define WFO_PE_TX_WP_ADDRESS_MAX	10U
#define WFO_PE_TX_WP_SHORT_ADDRESS_MAX	((WFO_PE_TX_WP_BYTES - 32U - 8U) / 6U)
#define WFO_PE_TX_MAX_DMA_SEGMENTS	(WFO_PE_TX_WP_SHORT_ADDRESS_MAX - 1U)
#define WFO_PE_TX_PAGES			RTL_AX_NI_ID_END
#define WFO_PE_TX_HEADERS		(WFO_PE_TX_PAGES * 128)
#define WFO_PE_TX_RING_BYTES		(6 * WFO_PE_TX_ENTRIES * 8)
#define WFO_PE_TX_WD_BYTES		(RTL_AX_TX_WD_PAGES * WFO_PE_TX_WP_BYTES)

#define WFO_PE_TXQ_OWNED		BIT(0)
#define WFO_PE_TXQ_RERUN		BIT(1)
#define WFO_PE_TXQ_EXPEDITE		BIT(2)
#define WFO_PE_TXQ_FLUSH		BIT(3)
#define WFO_PE_HE160_TX_BATCH_US	300U
#define WFO_PE_HE160_TX_RX_BATCH_US	800U
#define WFO_PE_HE160_TX_BULK_RX_BATCH_US 1600U
#define WFO_PE_HE160_TX_BATCH_FRAMES	8U
#define WFO_PE_HE160_TX_BIDIR_BATCH_FRAMES 6U
#define WFO_PE_HE160_TX_TAIL_BYTES	9500U
#define WFO_PE_HE160_TX_BATCH_CPU	1U
#define WFO_PE_HE160_TX_BATCH_ALT_CPU	3U

#define WFO_PE_RX_ENTRIES		RTL_AX_RX_ENTRIES
#define WFO_PE_RX_BUFFERS		RTL_AX_RX_BUFFERS
#define WFO_PE_RX_BUFFER_BYTES		RTL_AX_RXQ_BUFFER_BYTES
#define WFO_PE_RPQ_BUFFER_BYTES		RTL_AX_RPQ_BUFFER_BYTES
#define WFO_PE_FORWARD_BYTES		(WFO_PE_RX_ENTRIES * WFO_PE_RPQ_BUFFER_BYTES)

#define WFO_PE_SLOT0_BAR		0xb1000000U
#define WFO_PE_SLOT1_BAR		0xb2000000U
#define WFO_PE_EPP_CONSUMERS		0x11c00U
#define WFO_PE_SOFTIRQ_EVENT		0xb0029014U
#define WFO_PE_SOFTIRQ_FAULT		0xb0029018U
#define WFO_PE_VP_BASE			0xb3001100U
#define WFO_PE_VP_STRIDE		0xa0U
#define WFO_PE_PS_TIMEOUT_SEC		10U
#define WFO_PE_EDCA_BE_REG		0xc300U
#define WFO_PE_EDCA_BK_REG		0xc304U
#define WFO_PE_PRELOAD_MAX		4U
#define WFO_PE_BFEE_MAX_STS		3U

static const u32 wfo_pe_tx_indices[6] = {
	0x1058, 0x105c, 0x1060, 0x1064, 0x1078, 0x107c
};
static const u32 wfo_pe_tx_channels[6] = { 0, 1, 2, 3, 8, 9 };
static const u32 wfo_pe_tx_desa[6] = {
	0x1230, 0x1238, 0x1240, 0x1248, 0x1270, 0x1278
};
static const u32 wfo_pe_tx_numbers[6] = {
	0x1024, 0x1026, 0x1028, 0x102a, 0x1034, 0x1036
};
static const u32 wfo_pe_tx_bdram[6] = {
	0x1300, 0x1304, 0x1308, 0x130c, 0x1320, 0x1324
};
static const u8 wfo_pe_tid_indicators[8] = { 0, 0, 1, 1, 0, 1, 0, 1 };
static const u8 wfo_pe_tid_ac[8] = { 0, 1, 1, 0, 2, 2, 3, 3 };

struct wfo_pe_rx_payload {
	u8 *data;
	dma_addr_t dma;
	struct sk_buff *skb;
};

struct wfo_pe_tx_mapping {
	struct scatterlist sg[WFO_PE_TX_MAX_DMA_SEGMENTS + 1];
	unsigned int count;
	unsigned int dma_count;
};

struct wfo_pe_tx_slot {
	struct sk_buff *skb;
	struct wfo_pe_tx_mapping *mapping;
	dma_addr_t dma;
	unsigned int bytes;
	unsigned int id;
	u8 ring;
	u8 key_index;
	u8 macid;
	u8 tid;
	bool encrypted;
	bool pe_sequence;
	bool firmware_rate;
	bool quota_counted;
};

struct wfo_pe_shortcut_seen {
	u32 frames;
	u32 bytes;
	u32 msdus;
};

struct wfo_pe_traffic_peer {
	u64 sample_ns;
	u32 tx_seen, rx_seen, packets_seen;
	u32 tx_kbits, rx_kbits, smooth_tx, smooth_rx, packets;
	u16 rate, max_bytes, amsdu_bytes;
	u8 max_num, amsdu_num, bandwidth, nss, mode, smooth_mode;
	bool band5g, he, vht;
};

struct wfo_pe_traffic_wmm {
	u64 sample_ns;
	u32 ac_seen[4], hold_ms;
	u8 streams;
	bool enabled;
};

struct wfo_pe_bfee_params {
	u32 rrsc;
	u8 nc, nr, cb;
	bool he;
};

struct wfo_pe_vif_slot {
	bool valid;
	enum rtl9617c_wfo_iftype iftype;
	u8 mac_id;
	u8 addr[ETH_ALEN];
	struct net_device *netdev;
	u32 wifi_id;
};

struct wfo_pe_ni_info {
	u32 cpu;
	u32 eq;
	u32 vp;
	u32 vp_read;
	dma_addr_t uplink_dma;
	u32 epp_base;
	u32 epp_cursor;
	u32 epp_shift;
	u32 epp_cursors[8];
};

struct wfo_pe {
	struct device *host_dma_dev;
	struct device *dma_device;
	const struct rtl9617c_wfo_host_ops *host_ops;
	void *host_ctx;
	enum rtl9617c_wfo_chip chip;
	bool is_ap_fw;
	u8 rfe_type;
	u8 hw_queues;
	unsigned int slot;

	struct pe_probe tx;
	struct pe_probe rx;
	bool attached;
	bool running;
	bool tx_active;
	bool rx_owned;
	bool pool_initialized;

	u32 tx_command;
	u32 rx_command;
	unsigned int tx_producer;
	unsigned int tx_consumer_cached;
	DECLARE_BITMAP(tx_pending, WFO_PE_TX_ENTRIES);
	struct wfo_pe_tx_slot tx_slots[WFO_PE_TX_ENTRIES];
	mempool_t *tx_mappings;
	unsigned int tx_occupied;
	unsigned int tx_producer_ring[6];
	bool tx_queues_stopped;
	bool tx_paused;
	bool tx_credit_wake;
	struct delayed_work credit_poll;
	atomic_t txq_schedule;
	struct tasklet_struct tx_tasklet;
	struct hrtimer tx_batch_timer;
	struct work_struct tx_batch_dispatch;
	ktime_t tx_tail_deadline;
	unsigned int tx_batch_cpu;
	unsigned int tx_batch_us;
	unsigned int tx_batch_frames;
	u32 scheduler_saved;
	bool checksum_enabled;
	u8 *tx_ring;
	u8 *tx_pages;
	u8 *tx_headers;
	dma_addr_t tx_ring_dma;
	dma_addr_t tx_pages_dma;
	dma_addr_t tx_headers_dma;

	struct wfo_pe_vif_slot vifs[RTL9617C_WFO_MAX_VIFS];
	bool peer_is_sta[RTL9617C_WFO_MAX_MACIDS];
	bool peer_qos[RTL9617C_WFO_MAX_MACIDS];
	bool peer_client[RTL9617C_WFO_MAX_MACIDS];
	bool peer_asleep[RTL9617C_WFO_MAX_MACIDS];
	bool peer_authorized[RTL9617C_WFO_MAX_MACIDS];
	bool peer_preload[RTL9617C_WFO_MAX_MACIDS];
	bool peer_short_wd[RTL9617C_WFO_MAX_MACIDS];
	bool peer_offloaded[RTL9617C_WFO_MAX_MACIDS];
	DECLARE_BITMAP(preload_peers, RTL9617C_WFO_MAX_MACIDS);
	u8 peer_addr[RTL9617C_WFO_MAX_MACIDS][ETH_ALEN];
	u8 peer_bssid[RTL9617C_WFO_MAX_MACIDS][ETH_ALEN];
	struct net_device *peer_netdev[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_wifi_id[RTL9617C_WFO_MAX_MACIDS];
	bool peer_has_key[RTL9617C_WFO_MAX_MACIDS];
	u8 peer_keyidx[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_rates[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_key_word[RTL9617C_WFO_MAX_MACIDS];
	u8 peer_ampdu_density[RTL9617C_WFO_MAX_MACIDS];
	u8 peer_bw[RTL9617C_WFO_MAX_MACIDS];
	u16 peer_ra_rate[RTL9617C_WFO_MAX_MACIDS];
	u16 peer_tx_ba[RTL9617C_WFO_MAX_MACIDS][8];
	u16 peer_rx_ba0[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_arm_rx_bytes[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_arm_tx_bytes[RTL9617C_WFO_MAX_MACIDS];
	u32 peer_arm_tx_pkts[RTL9617C_WFO_MAX_MACIDS];
	struct wfo_pe_bfee_params bfee[RTL9617C_WFO_MAX_MACIDS];
	u16 bfee_default[2];
	bool bfee_active;
	struct wfo_pe_traffic_peer traffic[RTL9617C_WFO_MAX_MACIDS];
	struct wfo_pe_traffic_wmm traffic_wmm;
	unsigned int traffic_peer;
	bool traffic_busy;
	u32 edca_be_saved;
	bool edca_be_valid;
	u32 traffic_edca_saved[2];
	u16 route_tim[RTL9617C_WFO_MAX_MACIDS];
	u32 tx_activity_seen[RTL9617C_WFO_MAX_MACIDS][8];
	unsigned long ba_retry[RTL9617C_WFO_MAX_MACIDS][8];

	u32 wmm_quota;
	u32 ac_pending[RTL9617C_WFO_MAX_MACIDS][4];

	spinlock_t lock;
	struct mutex state_lock;
	wait_queue_head_t wait;

	u8 *pe_forward;
	dma_addr_t pe_forward_dma;
	struct wfo_pe_rx_payload *payloads;
	u32 *rx_addresses;
	dma_addr_t rx_addresses_dma;
	u8 *rx_descriptors;
	dma_addr_t rx_descriptors_dma;
	u8 *rpq_descriptors;
	dma_addr_t rpq_descriptors_dma;
	u8 *rpq_buffers;
	dma_addr_t rpq_buffers_dma;
	u16 rx_slot_ids[WFO_PE_RX_ENTRIES];
	unsigned int rx_consumer;
	unsigned int rx_tag;
	unsigned int rpq_consumer;
	unsigned int rpq_tag;
	u32 dfs_epoch[4];

	void *uplink_states;
	dma_addr_t uplink_states_dma;
	struct mutex uplink_lock;
	u8 uplink_trigger_tids[RTL9617C_WFO_MAX_MACIDS];
	u16 uplink_pending_tids[RTL9617C_WFO_MAX_MACIDS];
	struct wfo_pe_shortcut_seen uplink_seen[RTL9617C_WFO_MAX_MACIDS][16];
	u32 uplink_default_wifi_id;
	u32 uplink_forwarded_seen;

	struct device *ni_dev;
	struct wfo_pe_ni_info ni_info;
	bool ni_active;
	bool uplink_armed;

	u32 pe_rdu_seen[2];
	u64 pe_captured;
	u64 pe_rx_delivered;
	u64 pe_rx_malformed;
	u64 tx_submitted;
	u64 tx_completed;
	u64 tx_full;
	u64 tx_scatter_packets;
	u64 tx_scatter_segments;
	u64 tx_amsdu_packets;
	u64 tx_linearized_packets;
	u64 tx_short_wd_packets;
	u64 tx_queue_stops;
	u64 tx_queue_wakes;
	u64 tx_status_count[8];
	u64 tx_polluted;
	unsigned int tx_max_occupied;
	u32 tx_last_fail_report;
	u16 tx_last_fail_seq;
	u32 ps_buffered_seen;
	u32 ps_ni_sent_seen;
	u64 ba_refreshes;

	struct delayed_work work;
	struct work_struct ps_work;
	struct delayed_work traffic_work;
};

/* Host register helpers */
static inline u16 wfo_read16(struct wfo_pe *pe, u32 addr)
{
	return pe->host_ops->read16(pe->host_ctx, addr);
}

static inline u32 wfo_read32(struct wfo_pe *pe, u32 addr)
{
	return pe->host_ops->read32(pe->host_ctx, addr);
}

static inline void wfo_write16(struct wfo_pe *pe, u32 addr, u16 val)
{
	pe->host_ops->write16(pe->host_ctx, addr, val);
}

static inline void wfo_write32(struct wfo_pe *pe, u32 addr, u32 val)
{
	pe->host_ops->write32(pe->host_ctx, addr, val);
}

static inline void wfo_write8_clr(struct wfo_pe *pe, u32 addr, u8 mask)
{
	pe->host_ops->write8_clr(pe->host_ctx, addr, mask);
}

static inline void wfo_write32_set(struct wfo_pe *pe, u32 addr, u32 mask)
{
	pe->host_ops->write32_set(pe->host_ctx, addr, mask);
}

static inline void wfo_write32_clr(struct wfo_pe *pe, u32 addr, u32 mask)
{
	pe->host_ops->write32_clr(pe->host_ctx, addr, mask);
}

static inline void wfo_write32_mask(struct wfo_pe *pe, u32 addr, u32 mask,
				    u32 data)
{
	pe->host_ops->write32_mask(pe->host_ctx, addr, mask, data);
}

static inline void wfo_sync_host_state(struct wfo_pe *pe)
{
	if (pe->host_ops->set_state)
		pe->host_ops->set_state(pe->host_ctx,
					READ_ONCE(pe->attached),
					READ_ONCE(pe->tx_active),
					READ_ONCE(pe->rx_owned));
}

/* Byte-offset mailbox accessors matching pe-radio.bin layout */
static inline u8 *pe_tx_mb(struct wfo_pe *pe)
{
	return (u8 *)pe->tx.memory + PE_PROBE_MAILBOX;
}

static inline u8 *pe_rx_mb(struct wfo_pe *pe)
{
	return (u8 *)pe->rx.memory + PE_PROBE_MAILBOX;
}

static inline u32 pe_tx_mb_read(struct wfo_pe *pe, unsigned int byte_off)
{
	return get_unaligned_le32(pe_tx_mb(pe) + byte_off);
}

static inline void pe_tx_mb_write(struct wfo_pe *pe, unsigned int byte_off,
				  u32 value)
{
	put_unaligned_le32(value, pe_tx_mb(pe) + byte_off);
}

static inline u32 pe_rx_mb_read(struct wfo_pe *pe, unsigned int byte_off)
{
	return get_unaligned_le32(pe_rx_mb(pe) + byte_off);
}

static inline void pe_rx_mb_write(struct wfo_pe *pe, unsigned int byte_off,
				  u32 value)
{
	put_unaligned_le32(value, pe_rx_mb(pe) + byte_off);
}

static inline int wfo_work_cpu(void)
{
	return cpu_online(2) ? 2 : WORK_CPU_UNBOUND;
}

static void wfo_pe_wake(struct wfo_pe *pe)
{
	if (READ_ONCE(pe->running))
		mod_delayed_work_on(wfo_work_cpu(), system_wq, &pe->work, 0);
}

/* Shared dual-radio SOFT1 (event) / SOFT0 (fault) interrupt controller */
static DEFINE_MUTEX(wfo_event_lock);
static void __iomem *wfo_event_soft;
static unsigned int wfo_event_irq;
static unsigned int wfo_fault_irq;
static struct wfo_pe *wfo_event_radios[2];
static u64 wfo_event_irqs;
static u64 wfo_fault_irqs;

static irqreturn_t wfo_fault_interrupt(int irq, void *context)
{
	unsigned int slot;

	writel(0, wfo_event_soft + 4);
	readl(wfo_event_soft + 4);
	wfo_fault_irqs++;
	pe_probe_report_faults();
	for (slot = 0; slot < 2; slot++) {
		struct wfo_pe *pe = READ_ONCE(wfo_event_radios[slot]);

		if (pe)
			wake_up_all(&pe->wait);
	}
	return IRQ_HANDLED;
}

static bool wfo_rx_event_ack(struct wfo_pe *pe)
{
	u32 gen, ack;

	if (!READ_ONCE(pe->rx_owned) || !pe->rx.memory)
		return false;
	gen = pe_rx_mb_read(pe, 276);
	ack = pe_rx_mb_read(pe, 264);
	if (gen == ack)
		return false;
	pe_rx_mb_write(pe, 264, gen);
	return true;
}

static irqreturn_t wfo_event_interrupt(int irq, void *context)
{
	unsigned int slot;

	writel(0, wfo_event_soft);
	readl(wfo_event_soft);
	wfo_event_irqs++;
	for (slot = 0; slot < 2; slot++) {
		struct wfo_pe *pe = READ_ONCE(wfo_event_radios[slot]);
		bool rx_event, tx_event;
		u32 gen, ack;

		if (!pe || !pe->tx.memory)
			continue;
		gen = pe_tx_mb_read(pe, 276);
		ack = pe_tx_mb_read(pe, 264);
		tx_event = gen != ack;
		if (tx_event)
			pe_tx_mb_write(pe, 264, gen);
		rx_event = wfo_rx_event_ack(pe);
		if (rx_event || tx_event) {
			if (wq_has_sleeper(&pe->wait))
				wake_up_all(&pe->wait);
			wfo_pe_wake(pe);
		}
		if (tx_event && READ_ONCE(pe->running)) {
			u32 ni_sent = pe_tx_mb_read(pe, 112);
			u32 ps_buf = pe_tx_mb_read(pe, 260);

			if (ni_sent != pe->ps_ni_sent_seen ||
			    ps_buf != pe->ps_buffered_seen) {
				pe->ps_ni_sent_seen = ni_sent;
				pe->ps_buffered_seen = ps_buf;
				queue_work_on(wfo_work_cpu(), system_wq,
					      &pe->ps_work);
			}
		}
	}
	return IRQ_HANDLED;
}

static void wfo_event_release(struct wfo_pe *pe)
{
	unsigned int slot;

	mutex_lock(&wfo_event_lock);
	if (!wfo_event_soft || wfo_event_radios[pe->slot] != pe)
		goto unlock;
	if (pe->tx.memory)
		pe_tx_mb_write(pe, 256, 0);
	if (pe->rx.memory)
		pe_rx_mb_write(pe, 256, 0);
	dma_wmb();
	WRITE_ONCE(wfo_event_radios[pe->slot], NULL);
	synchronize_irq(wfo_event_irq);
	synchronize_irq(wfo_fault_irq);
	for (slot = 0; slot < 2; slot++)
		if (wfo_event_radios[slot])
			goto unlock;
	pe_probe_fault_notify(0);
	disable_irq(wfo_fault_irq);
	writel(0, wfo_event_soft + 4);
	free_irq(wfo_fault_irq, wfo_event_radios);
	disable_irq(wfo_event_irq);
	writel(0, wfo_event_soft);
	free_irq(wfo_event_irq, wfo_event_radios);
	iounmap(wfo_event_soft);
	wfo_event_soft = NULL;
unlock:
	mutex_unlock(&wfo_event_lock);
}

static int wfo_event_prepare(struct wfo_pe *pe)
{
	struct device_node *node;
	struct irq_domain *domain;
	u32 count;
	int ret = 0;

	mutex_lock(&wfo_event_lock);
	if (!wfo_event_soft) {
		node = of_find_node_by_path("/soc/interrupt-controller@f4329004");
		if (!node) {
			ret = -ENODEV;
			goto unlock;
		}
		domain = irq_find_host(node);
		of_node_put(node);
		if (!domain) {
			ret = -ENODEV;
			goto unlock;
		}
		wfo_event_irq = irq_create_mapping(domain, 1);
		if (!wfo_event_irq) {
			ret = -ENODEV;
			goto unlock;
		}
		wfo_fault_irq = irq_create_mapping(domain, 0);
		if (!wfo_fault_irq) {
			ret = -ENODEV;
			goto unlock;
		}
		wfo_event_soft = ioremap(0xf4329014, 8);
		if (!wfo_event_soft) {
			ret = -ENOMEM;
			goto unlock;
		}
		if (readl(wfo_event_soft) || readl(wfo_event_soft + 4)) {
			ret = -EBUSY;
			goto unmap;
		}
		ret = request_irq(wfo_event_irq, wfo_event_interrupt,
				  IRQF_NO_AUTOEN, "rtl9617c-wfo-event",
				  wfo_event_radios);
		if (ret)
			goto unmap;
		ret = request_irq(wfo_fault_irq, wfo_fault_interrupt,
				  IRQF_NO_AUTOEN, "rtl9617c-wfo-fault",
				  wfo_event_radios);
		if (ret) {
			free_irq(wfo_event_irq, wfo_event_radios);
			goto unmap;
		}
		enable_irq(wfo_fault_irq);
		enable_irq(wfo_event_irq);
		pe_probe_fault_notify(WFO_PE_SOFTIRQ_FAULT);
	}
	WRITE_ONCE(wfo_event_radios[pe->slot], pe);
	count = pe_tx_mb_read(pe, 268);
	pe_tx_mb_write(pe, 260, 0);
	pe_tx_mb_write(pe, 264, count);
	pe_tx_mb_write(pe, 276, count);
	pe_tx_mb_write(pe, 256, WFO_PE_SOFTIRQ_EVENT);
	dma_wmb();
	goto unlock;
unmap:
	iounmap(wfo_event_soft);
	wfo_event_soft = NULL;
unlock:
	mutex_unlock(&wfo_event_lock);
	return ret;
}

static struct device *wfo_ni_device(void)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	struct platform_device *pdev;
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "realtek,rtl9617c-ni");
	if (!np)
		return NULL;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	return pdev ? &pdev->dev : NULL;
#else
	return NULL;
#endif
}

static int wfo_ni_wifi_id(struct wfo_pe *pe, struct net_device *netdev)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	if (!pe->ni_dev || !netdev)
		return -ENODEV;
	return rtl9617c_ni_wifi_id(pe->ni_dev, netdev);
#else
	return -ENODEV;
#endif
}

static void wfo_dma_pause(struct wfo_pe *pe)
{
	wfo_write32_set(pe, R_AX_HAXI_DMA_STOP1,
			B_AX_STOP_ACH0 | B_AX_STOP_ACH1 | B_AX_STOP_ACH2 |
			B_AX_STOP_ACH3 | B_AX_STOP_CH8 | B_AX_STOP_CH9 |
			B_AX_STOP_RPQ | B_AX_STOP_RXQ);
	wfo_write32_set(pe, R_AX_HAXI_DMA_STOP2, B_AX_TX_STOP2_ALL);
	wfo_write32_clr(pe, R_AX_HAXI_INIT_CFG1,
			B_AX_TXHCI_EN_V1 | B_AX_RXHCI_EN_V1);
	wfo_write32_set(pe, R_AX_HAXI_INIT_CFG1, B_AX_STOP_AXI_MST);
}

static void wfo_dma_resume(struct wfo_pe *pe)
{
	wfo_write32_clr(pe, R_AX_HAXI_DMA_STOP1,
			B_AX_STOP_ACH0 | B_AX_STOP_ACH1 | B_AX_STOP_ACH2 |
			B_AX_STOP_ACH3 | B_AX_STOP_CH8 | B_AX_STOP_CH9 |
			B_AX_STOP_RPQ | B_AX_STOP_RXQ);
	wfo_write32_clr(pe, R_AX_HAXI_DMA_STOP2, B_AX_TX_STOP2_ALL);
	wfo_write32_clr(pe, R_AX_HAXI_INIT_CFG1, B_AX_STOP_AXI_MST);
	wfo_write32_set(pe, R_AX_HAXI_INIT_CFG1,
			B_AX_TXHCI_EN_V1 | B_AX_RXHCI_EN_V1);
}

static int wfo_rx_configure(struct wfo_pe *pe)
{
	u32 last;
	int ret, i;

	ret = read_poll_timeout(wfo_read32, last, !(last & 3), 10, 100000,
				false, pe, R_AX_HAXI_DMA_BUSY3);
	if (ret)
		return ret;
	wfo_write32(pe, R_AX_RXBD_RWPTR_CLR_V1, 3);
	for (i = 0; i < 2; i++) {
		u32 desa = i ? lower_32_bits(pe->rpq_descriptors_dma) :
			       lower_32_bits(pe->rx_descriptors_dma);

		ret = read_poll_timeout(wfo_read32, last, !(last & 0x3ff03ff),
					10, 100000, false, pe,
					R_AX_RXQ_RXBD_IDX_V1 + i * 4);
		if (ret)
			return ret;
		wfo_write16(pe, R_AX_RXQ_RXBD_NUM_V1 + i * 2,
			    WFO_PE_RX_ENTRIES);
		wfo_write32(pe, R_AX_RXQ_RXBD_DESA_L_V1 + i * 8,
			    desa | 0x80000000U);
		wfo_write32(pe, R_AX_RXQ_RXBD_DESA_H_V1 + i * 8, 0);
	}
	wfo_write32_set(pe, R_AX_HAXI_INIT_CFG1, B_AX_RST_BDRAM);
	ret = read_poll_timeout(wfo_read32, last, !(last & B_AX_RST_BDRAM),
				50, 500000, false, pe, R_AX_HAXI_INIT_CFG1);
	if (ret)
		return ret;
	pe->rx_consumer = 0;
	pe->rx_tag = 0;
	pe->rpq_consumer = 0;
	pe->rpq_tag = 0;
	return 0;
}

static int wfo_tx_hw_configure(struct wfo_pe *pe)
{
	u32 last;
	int ret, ring;

	wfo_write32_set(pe, R_AX_HAXI_DMA_STOP1,
			GENMASK(11, 8) | BIT(16) | BIT(17));
	ret = read_poll_timeout(wfo_read32, last,
				!(last & (GENMASK(11, 8) | BIT(16) | BIT(17))),
				10, 100000, false, pe, R_AX_HAXI_DMA_BUSY1);
	if (ret)
		return ret;
	wfo_write32(pe, R_AX_TXBD_RWPTR_CLR1,
		    GENMASK(3, 0) | BIT(8) | BIT(9));
	for (ring = 0; ring < 6; ring++) {
		unsigned int channel = wfo_pe_tx_channels[ring];

		ret = read_poll_timeout(wfo_read32, last, !(last & 0x3ff03ff),
					10, 100000, false, pe,
					wfo_pe_tx_indices[ring]);
		if (ret)
			return ret;
		wfo_write32(pe, wfo_pe_tx_desa[ring],
			    lower_32_bits(pe->tx_ring_dma +
					  ring * WFO_PE_TX_ENTRIES * 8) |
			    0x80000000U);
		wfo_write32(pe, wfo_pe_tx_desa[ring] + 4, 0);
		wfo_write16(pe, wfo_pe_tx_numbers[ring], WFO_PE_TX_ENTRIES);
		wfo_write32(pe, wfo_pe_tx_bdram[ring],
			    channel * 5 | (5U << 8) |
			    ((channel < 8 ? 2U : 1U) << 16));
		pe->tx_producer_ring[ring] = 0;
	}
	return 0;
}

static void wfo_tx_dma_free(struct wfo_pe *pe)
{
	if (pe->tx_headers)
		dma_free_coherent(pe->dma_device, WFO_PE_TX_HEADERS,
				  pe->tx_headers, pe->tx_headers_dma);
	if (pe->tx_pages)
		dma_free_coherent(pe->dma_device, WFO_PE_TX_WD_BYTES,
				  pe->tx_pages, pe->tx_pages_dma);
	if (pe->tx_ring)
		dma_free_coherent(pe->dma_device, WFO_PE_TX_RING_BYTES,
				  pe->tx_ring, pe->tx_ring_dma);
	pe->tx_headers = NULL;
	pe->tx_pages = NULL;
	pe->tx_ring = NULL;
}

static int wfo_tx_dma_alloc(struct wfo_pe *pe)
{
	pe->tx_ring = dma_alloc_coherent(pe->dma_device, WFO_PE_TX_RING_BYTES,
					 &pe->tx_ring_dma, GFP_KERNEL);
	pe->tx_pages = dma_alloc_coherent(pe->dma_device, WFO_PE_TX_WD_BYTES,
					  &pe->tx_pages_dma, GFP_KERNEL);
	pe->tx_headers = dma_alloc_coherent(pe->dma_device, WFO_PE_TX_HEADERS,
					    &pe->tx_headers_dma, GFP_KERNEL);
	if (!pe->tx_ring || !pe->tx_pages || !pe->tx_headers) {
		wfo_tx_dma_free(pe);
		return -ENOMEM;
	}
	memset(pe->tx_ring, 0, WFO_PE_TX_RING_BYTES);
	memset(pe->tx_pages, 0, WFO_PE_TX_WD_BYTES);
	memset(pe->tx_headers, 0, WFO_PE_TX_HEADERS);
	return 0;
}

static int wfo_rx_buffer_alloc(struct wfo_pe *pe, unsigned int bytes,
			       struct wfo_pe_rx_payload *payload)
{
	struct sk_buff *skb = alloc_skb(bytes + NET_SKB_PAD, GFP_KERNEL);
	dma_addr_t dma;

	if (!skb)
		return -ENOMEM;
	skb_reserve(skb, NET_SKB_PAD);
	put_unaligned_le32(0, skb->data);
	dma = dma_map_single(pe->dma_device, skb->data, bytes,
			     DMA_BIDIRECTIONAL);
	if (dma_mapping_error(pe->dma_device, dma)) {
		kfree_skb(skb);
		return -EIO;
	}
	payload->data = skb->data;
	payload->dma = dma;
	payload->skb = skb;
	return 0;
}

static void wfo_rx_buffers_free(struct wfo_pe *pe)
{
	unsigned int id;

	if (pe->payloads) {
		for (id = 0; id < WFO_PE_RX_BUFFERS; id++)
			if (pe->payloads[id].skb) {
				dma_unmap_single(pe->dma_device,
						 pe->payloads[id].dma,
						 WFO_PE_RX_BUFFER_BYTES,
						 DMA_BIDIRECTIONAL);
				dev_kfree_skb_any(pe->payloads[id].skb);
			}
	}
	kfree(pe->payloads);
	pe->payloads = NULL;
	if (pe->rx_addresses)
		dma_free_coherent(pe->dma_device,
				  WFO_PE_RX_BUFFERS * sizeof(u32),
				  pe->rx_addresses, pe->rx_addresses_dma);
	if (pe->rx_descriptors)
		dma_free_coherent(pe->dma_device, WFO_PE_RX_ENTRIES * 8,
				  pe->rx_descriptors, pe->rx_descriptors_dma);
	if (pe->rpq_descriptors)
		dma_free_coherent(pe->dma_device, WFO_PE_RX_ENTRIES * 8,
				  pe->rpq_descriptors, pe->rpq_descriptors_dma);
	if (pe->rpq_buffers)
		dma_free_coherent(pe->dma_device, WFO_PE_FORWARD_BYTES,
				  pe->rpq_buffers, pe->rpq_buffers_dma);
	pe->rx_addresses = NULL;
	pe->rx_descriptors = NULL;
	pe->rpq_descriptors = NULL;
	pe->rpq_buffers = NULL;
}

static int wfo_rx_buffers_alloc(struct wfo_pe *pe)
{
	unsigned int id;
	int ret;

	pe->payloads = kcalloc(WFO_PE_RX_BUFFERS, sizeof(*pe->payloads),
			       GFP_KERNEL);
	if (!pe->payloads)
		return -ENOMEM;
	pe->rx_addresses = dma_alloc_coherent(pe->dma_device,
					      WFO_PE_RX_BUFFERS * sizeof(u32),
					      &pe->rx_addresses_dma,
					      GFP_KERNEL);
	pe->rx_descriptors = dma_alloc_coherent(pe->dma_device,
						WFO_PE_RX_ENTRIES * 8,
						&pe->rx_descriptors_dma,
						GFP_KERNEL);
	pe->rpq_descriptors = dma_alloc_coherent(pe->dma_device,
						 WFO_PE_RX_ENTRIES * 8,
						 &pe->rpq_descriptors_dma,
						 GFP_KERNEL);
	pe->rpq_buffers = dma_alloc_coherent(pe->dma_device,
					     WFO_PE_FORWARD_BYTES,
					     &pe->rpq_buffers_dma,
					     GFP_KERNEL);
	if (!pe->rx_addresses || !pe->rx_descriptors ||
	    !pe->rpq_descriptors || !pe->rpq_buffers) {
		wfo_rx_buffers_free(pe);
		return -ENOMEM;
	}
	memset(pe->rpq_buffers, 0, WFO_PE_FORWARD_BYTES);
	for (id = 0; id < WFO_PE_RX_BUFFERS; id++) {
		ret = wfo_rx_buffer_alloc(pe, WFO_PE_RX_BUFFER_BYTES,
					  &pe->payloads[id]);
		if (ret) {
			wfo_rx_buffers_free(pe);
			return ret;
		}
		pe->rx_addresses[id] = cpu_to_le32(pe->payloads[id].dma);
	}
	for (id = 0; id < WFO_PE_RX_ENTRIES; id++) {
		u8 *rx_entry = pe->rx_descriptors + id * 8;
		u8 *rpq_entry = pe->rpq_descriptors + id * 8;

		put_unaligned_le32(WFO_PE_RX_BUFFER_BYTES, rx_entry);
		put_unaligned_le32(lower_32_bits(pe->payloads[id].dma),
				   rx_entry + 4);
		pe->rx_slot_ids[id] = id;

		put_unaligned_le32(WFO_PE_RPQ_BUFFER_BYTES, rpq_entry);
		put_unaligned_le32(lower_32_bits(pe->rpq_buffers_dma +
						 id * WFO_PE_RPQ_BUFFER_BYTES),
				   rpq_entry + 4);
	}
	dma_wmb();
	return 0;
}

static void wfo_uplink_activate_peer_locked(struct wfo_pe *pe,
					    unsigned int macid)
{
	u32 wifi_id = pe->peer_wifi_id[macid];
	unsigned int tid;

	if (!pe->uplink_states || !wifi_id || !pe->peer_has_key[macid] ||
	    !READ_ONCE(pe->peer_authorized[macid]))
		return;
	if (!(get_unaligned_le32(pe->uplink_states + 0x10000 + macid * 4) & BIT(31))) {
		for (tid = 0; tid < 16; tid++)
			put_unaligned_le32(0, pe->uplink_states +
					      (macid * 16 + tid) * 32);
		pe->uplink_pending_tids[macid] = 0;
	}
	dma_wmb();
	put_unaligned_le32(BIT(31) | (wifi_id << 8) | pe->peer_keyidx[macid] |
			   ((u32)pe->uplink_trigger_tids[macid] << 16),
			   pe->uplink_states + 0x10000 + macid * 4);
	dma_wmb();
}

static struct wfo_pe_vif_slot *wfo_vif_select_primary(struct wfo_pe *pe);

static void wfo_uplink_arm(struct wfo_pe *pe)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	struct wfo_pe_vif_slot *primary;
	unsigned int macid, tid;
	u32 def_wid = 0;

	if (!pe->ni_active || !pe->rx.memory || !pe->uplink_states)
		return;

	mutex_lock(&pe->uplink_lock);
	pe->ni_info.vp_read = rtl9617c_ni_wifi_vp_read(pe->ni_dev, pe->slot) &
			      RTL_AX_NI_TX_MASK;
	primary = wfo_vif_select_primary(pe);
	if (primary)
		def_wid = primary->wifi_id;
	pe->uplink_default_wifi_id = def_wid;

	pe_rx_mb_write(pe, 356, lower_32_bits(pe->ni_info.uplink_dma));
	pe_rx_mb_write(pe, 360, pe->ni_info.vp_read);
	pe_rx_mb_write(pe, 364, pe->ni_info.vp_read);
	pe_rx_mb_write(pe, 472, pe->ni_info.vp_read);
	pe_rx_mb_write(pe, 368, def_wid ?: 1);
	pe_rx_mb_write(pe, 372, 1);
	pe_rx_mb_write(pe, 424, lower_32_bits(pe->uplink_states_dma));
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		for (tid = 0; tid < 16; tid++)
			put_unaligned_le32(0, pe->uplink_states +
					      (macid * 16 + tid) * 32);
		put_unaligned_le32(0, pe->uplink_states + 0x10200 + macid * 4);
		if (pe->peer_has_key[macid] && pe->peer_wifi_id[macid] &&
		    pe->tx.memory &&
		    get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4))
			wfo_uplink_activate_peer_locked(pe, macid);
	}
	dma_wmb();
	pe_rx_mb_write(pe, 352,
		       WFO_PE_VP_BASE + pe->ni_info.vp * WFO_PE_VP_STRIDE);
	pe->uplink_armed = true;
	dma_wmb();
	mutex_unlock(&pe->uplink_lock);
#endif
}

static struct wfo_pe_vif_slot *wfo_vif_find(struct wfo_pe *pe,
					    struct net_device *netdev,
					    const u8 *addr)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
		if (!pe->vifs[i].valid)
			continue;
		if (netdev && pe->vifs[i].netdev == netdev)
			return &pe->vifs[i];
		if (!netdev && addr && !is_zero_ether_addr(addr) &&
		    ether_addr_equal(pe->vifs[i].addr, addr))
			return &pe->vifs[i];
	}
	return NULL;
}

static bool wfo_vif_better(const struct wfo_pe_vif_slot *cand,
			   const struct wfo_pe_vif_slot *best)
{
	bool cand_ap = cand->iftype == RTL9617C_WFO_IFTYPE_AP;
	bool best_ap = best->iftype == RTL9617C_WFO_IFTYPE_AP;

	if (!best)
		return true;
	if (!!cand->wifi_id != !!best->wifi_id)
		return !!cand->wifi_id;
	if (cand_ap != best_ap)
		return cand_ap;
	return cand->mac_id < best->mac_id;
}

static struct wfo_pe_vif_slot *wfo_vif_select_primary(struct wfo_pe *pe)
{
	struct wfo_pe_vif_slot *best = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
		struct wfo_pe_vif_slot *slot = &pe->vifs[i];

		if (!slot->valid)
			continue;
		if (!slot->wifi_id && slot->netdev) {
			int wid = wfo_ni_wifi_id(pe, slot->netdev);

			if (wid > 0)
				slot->wifi_id = wid;
		}
		if (wfo_vif_better(slot, best))
			best = slot;
	}
	return best;
}

static void wfo_vif_refresh_default(struct wfo_pe *pe)
{
	struct wfo_pe_vif_slot *primary = wfo_vif_select_primary(pe);
	u32 def_wid = primary ? primary->wifi_id : 0;

	pe->uplink_default_wifi_id = def_wid;
	if (pe->uplink_armed && pe->rx.memory) {
		pe_rx_mb_write(pe, 368, def_wid ?: 1);
		dma_wmb();
	}
}

static struct wfo_pe_vif_slot *wfo_vif_upsert(struct wfo_pe *pe,
					      enum rtl9617c_wfo_iftype iftype,
					      int mac_id, const u8 *addr,
					      struct net_device *netdev)
{
	struct wfo_pe_vif_slot *slot = wfo_vif_find(pe, netdev, addr);
	int wid;
	unsigned int i;

	if (!slot) {
		for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
			if (!pe->vifs[i].valid) {
				slot = &pe->vifs[i];
				break;
			}
		}
		if (!slot)
			return NULL;
		memset(slot, 0, sizeof(*slot));
		slot->valid = true;
		slot->mac_id = mac_id >= 0 ? mac_id : 0;
		if (netdev) {
			dev_hold(netdev);
			slot->netdev = netdev;
		}
	} else if (mac_id >= 0) {
		slot->mac_id = mac_id;
	}
	slot->iftype = iftype;
	if (addr)
		ether_addr_copy(slot->addr, addr);
	wid = wfo_ni_wifi_id(pe, slot->netdev);
	slot->wifi_id = wid > 0 ? wid : 0;
	wfo_vif_refresh_default(pe);
	return slot;
}

static void wfo_vifs_release(struct wfo_pe *pe)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
		if (pe->vifs[i].netdev)
			dev_put(pe->vifs[i].netdev);
		memset(&pe->vifs[i], 0, sizeof(pe->vifs[i]));
	}
	pe->uplink_default_wifi_id = 0;
}

static int wfo_ni_prepare(struct wfo_pe *pe)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	struct rtl9617c_wifi_radio_info info = {};
	unsigned int i;
	int ret;

	if (!pe->ni_dev)
		return -ENODEV;
	ret = rtl9617c_ni_wifi_radio_attach(pe->ni_dev, pe->slot, &info);
	if (ret) {
		dev_warn(pe->host_dma_dev, "wfo radio%u NI attach failed: %d\n",
			 pe->slot, ret);
		return ret;
	}
	pe->ni_info.cpu = info.cpu;
	pe->ni_info.eq = info.eq;
	pe->ni_info.vp = info.vp;
	pe->ni_info.vp_read = info.vp_read;
	pe->ni_info.uplink_dma = info.uplink_dma;
	pe->ni_info.epp_base = info.epp_base;
	pe->ni_info.epp_cursor = info.epp_cursor;
	pe->ni_info.epp_shift = info.epp_shift;
	memcpy(pe->ni_info.epp_cursors, info.epp_cursors,
	       sizeof(pe->ni_info.epp_cursors));
	pe->ni_active = true;

	memset(pe->tx.memory + 0x11000, 0, 0xc00);
	memset(pe->tx.memory + 0x13000, 0, 0x4000);
	memset(pe->tx.memory + 0x18000, 0, 0x1000);
	memset(pe->tx.memory + 0x19000, 0, 0x400);
	memset(pe->tx.memory + RTL_AX_TX_AMSDU_QUEUES, 0, 0x4000);
	memset(pe->tx.memory + RTL_AX_TX_PEER_BSSID, 0,
	       RTL9617C_WFO_MAX_MACIDS * 8);
	pe_tx_mb_write(pe, 680, 0);
	pe_tx_mb_write(pe, 684, 0);
	pe_tx_mb_write(pe, 152, 0);
	pe_tx_mb_write(pe, 224, 0);
	pe_tx_mb_write(pe, 228, 0);
	pe_tx_mb_write(pe, 456, 0x7000 + info.cpu * 32);
	pe_tx_mb_write(pe, 460, 0x7100 + info.cpu * 32);
	pe_tx_mb_write(pe, 464, 0x6368 + info.cpu * 8);
	pe_tx_mb_write(pe, 468, info.eq);
	pe_tx_mb_write(pe, 668, info.epp_shift);
	pe_tx_mb_write(pe, 100, info.epp_base);
	pe_tx_mb_write(pe, 104, info.epp_cursor);
	pe_tx_mb_write(pe, 108, 0);
	for (i = 0; i < 8; i++)
		put_unaligned_le32(info.epp_cursors[i],
				   pe->tx.memory + WFO_PE_EPP_CONSUMERS + i * 4);
	for (i = 0; i < 6; i++) {
		pe_tx_mb_write(pe, 128 + i * 4, 0);
		pe_tx_mb_write(pe, (RTL_AX_TX_WD_NEXT + i) * 4, 0);
	}
	pe_tx_mb_write(pe, RTL_AX_TX_PUBLISH_WRITE * 4, 0);
	pe_tx_mb_write(pe, RTL_AX_TX_PUBLISH_READ * 4, 0);
	pe_tx_mb_write(pe, 96, 1);
	dma_wmb();
	return 0;
#else
	return -ENODEV;
#endif
}

static void wfo_ni_release(struct wfo_pe *pe)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	if (!pe->ni_active)
		return;
	if (pe->tx.memory) {
		pe_tx_mb_write(pe, 96, 0);
		dma_wmb();
	}
	if (pe->rx.memory) {
		pe_rx_mb_write(pe, 372, 0);
		pe_rx_mb_write(pe, 352, 0);
		dma_wmb();
	}
	rtl9617c_ni_wifi_radio_detach(pe->ni_dev, pe->slot);
	pe->ni_active = false;
	pe->uplink_armed = false;
	pe->uplink_default_wifi_id = 0;
#endif
}

static int wfo_tx_context_start(struct wfo_pe *pe)
{
	u32 status;
	int ret;

	pe->tx_command = 0;
	pe->tx_producer = 0;
	pe_tx_mb_write(pe, 0, 0);
	pe_tx_mb_write(pe, 8, pe->slot ? WFO_PE_SLOT1_BAR : WFO_PE_SLOT0_BAR);
	pe_tx_mb_write(pe, 12, 0);
	pe_tx_mb_write(pe, 32, 0);
	pe_tx_mb_write(pe, 36, 0);
	pe_tx_mb_write(pe, 44, lower_32_bits(pe->tx_ring_dma));
	pe_tx_mb_write(pe, 48, lower_32_bits(pe->tx_pages_dma));
	pe_tx_mb_write(pe, 56, lower_32_bits(pe->tx_headers_dma));
	rtl_ax_tx_ownership_init(pe->tx.memory, pe->slot ? 1024 : 2048);
	dma_wmb();
	ret = pe_probe_start(&pe->tx);
	if (ret)
		return ret;
	ret = read_poll_timeout(get_unaligned_le32, status,
				status == PE_PROBE_MAGIC, 10, 100000, false,
				pe->tx.memory + PE_PROBE_MAILBOX);
	if (ret) {
		pe_probe_stop(&pe->tx);
		return ret;
	}
	WRITE_ONCE(pe->tx_active, true);
	wfo_sync_host_state(pe);
	pe->checksum_enabled = !!(wfo_read32(pe, 0x8830) & BIT(0));
	return 0;
}

static int wfo_rx_context_start(struct wfo_pe *pe)
{
	u8 *mailbox = pe_rx_mb(pe);
	u8 *tx_mailbox = pe_tx_mb(pe);
	bool mapped[WFO_PE_RX_BUFFERS] = {};
	unsigned int i, idle = 0;
	u32 status, count;
	int ret;

	pe->rx_command = 0;
	pe_rx_mb_write(pe, 0, 0);
	for (i = 0; i < WFO_PE_RX_ENTRIES; i++) {
		put_unaligned_le32(pe->rx_slot_ids[i],
				   pe->rx.memory + RTL_AX_RX_SLOT_MAP + i * 4);
		mapped[pe->rx_slot_ids[i]] = true;
	}
	if (!pe->pool_initialized) {
		memset(pe->rx.memory + RTL_AX_RX_NI_TAIL, 0, 16);
		for (i = 0; i < WFO_PE_RX_BUFFERS; i++)
			if (!mapped[i])
				put_unaligned_le32(i, pe->rx.memory +
						      RTL_AX_RX_IDLE_IDS +
						      idle++ * 4);
		put_unaligned_le32(idle, mailbox + RTL_AX_RX_IDLE_COUNT * 4);
		pe->pool_initialized = true;
	}
	memset(pe->rx.memory + RTL_AX_RX_WORK_STATUS, 0, 0x800);
	memset(pe->rx.memory + RTL_AX_RX_REORDER_SEARCH, 0, 12);
	for (i = RTL_AX_RX_WORK_WRITE; i <= RTL_AX_RX_WORK_READ; i++)
		put_unaligned_le32(0, mailbox + i * 4);
	for (i = 0; i < 2; i++) {
		put_unaligned_le32(pe->dfs_epoch[i],
				   mailbox + (RTL_AX_PE_DFS_EPOCH + i) * 4);
		put_unaligned_le32(0, mailbox + (RTL_AX_RX_RDU + i) * 4);
		pe->pe_rdu_seen[i] = 0;
		pe->dfs_epoch[2 + i] = 0;
	}
	put_unaligned_le32(0, mailbox + RTL_AX_RX_ARM_BARRIER * 4);
	put_unaligned_le32(lower_32_bits(pe->rx_descriptors_dma),
			   mailbox + 134 * 4);
	put_unaligned_le32(pe->rx_consumer, mailbox + 324);
	put_unaligned_le32(pe->rx_tag, mailbox + 328);
	put_unaligned_le32(pe->rx_consumer, mailbox + 332);
	put_unaligned_le32(pe->rx_consumer, mailbox + 336);
	put_unaligned_le32(pe->rx_consumer, mailbox + RTL_AX_RX_HW_PRODUCER * 4);
	put_unaligned_le32(0, mailbox + 376);
	put_unaligned_le32(0, mailbox + 380);

	put_unaligned_le32(pe->rpq_consumer, tx_mailbox + 280);
	put_unaligned_le32(pe->rpq_tag, tx_mailbox + 284);
	put_unaligned_le32(lower_32_bits(pe->pe_forward_dma), tx_mailbox + 288);
	put_unaligned_le32(0, tx_mailbox + 292);
	put_unaligned_le32(0, tx_mailbox + 296);

	put_unaligned_le32(get_unaligned_le32(tx_mailbox + 8), mailbox + 8);
	put_unaligned_le32(lower_32_bits(pe->tx.dma), mailbox + 187 * 4);
	put_unaligned_le32(0, mailbox + 12);
	count = get_unaligned_le32(mailbox + 268);
	put_unaligned_le32(get_unaligned_le32(tx_mailbox + 256), mailbox + 256);
	put_unaligned_le32(count, mailbox + 264);
	put_unaligned_le32(count, mailbox + 276);
	put_unaligned_le32(pe->dfs_epoch[1],
			   tx_mailbox + (RTL_AX_PE_DFS_EPOCH + 1) * 4);
	put_unaligned_le32(lower_32_bits(pe->uplink_states_dma), mailbox + 424);
	put_unaligned_le32(0, mailbox + 352);
	put_unaligned_le32(0, mailbox + 372);
	dma_wmb();

	put_unaligned_le32(lower_32_bits(pe->rpq_buffers_dma), tx_mailbox + 272);
	put_unaligned_le32(0, tx_mailbox + 320);
	put_unaligned_le32(lower_32_bits(pe->rx_addresses_dma), mailbox + 320);
	dma_wmb();

	ret = pe_probe_start(&pe->rx);
	if (ret)
		return ret;
	ret = read_poll_timeout(get_unaligned_le32, status,
				status == PE_PROBE_MAGIC, 10, 100000, false,
				pe->rx.memory + PE_PROBE_MAILBOX);
	if (ret) {
		pe_probe_stop(&pe->rx);
		return ret;
	}
	WRITE_ONCE(pe->rx_owned, true);
	wfo_sync_host_state(pe);
	put_unaligned_le32(lower_32_bits(pe->rx.dma) + PE_PROBE_MAILBOX,
			   tx_mailbox + RTL_AX_RX_EVENT_CONTEXT * 4);
	dma_wmb();
	if (pe->ni_active)
		wfo_uplink_arm(pe);
	return 0;
}

static void wfo_rx_idle_put(struct wfo_pe *pe, u32 id)
{
	struct wfo_pe_rx_payload *payload;
	u32 count;

	if (id >= WFO_PE_RX_BUFFERS)
		return;
	count = pe_rx_mb_read(pe, RTL_AX_RX_IDLE_COUNT * 4);
	if (count >= WFO_PE_RX_BUFFERS)
		return;
	payload = &pe->payloads[id];
	WRITE_ONCE(*(__le32 *)payload->data, 0);
	dma_sync_single_for_device(pe->dma_device, payload->dma,
				   WFO_PE_RX_BUFFER_BYTES, DMA_BIDIRECTIONAL);
	put_unaligned_le32(id, pe->rx.memory + RTL_AX_RX_IDLE_IDS + count * 4);
	dma_wmb();
	pe_rx_mb_write(pe, RTL_AX_RX_IDLE_COUNT * 4, count + 1);
}

static void wfo_rx_tail_recycle(struct wfo_pe *pe)
{
	u8 *memory = pe->rx.memory;
	u32 read = pe_rx_mb_read(pe, 364);
	unsigned int i;

	for (i = 0; i < 2; i++) {
		u8 *held = memory + RTL_AX_RX_NI_TAIL + i * 8;
		u32 id = get_unaligned_le32(held);

		if (!id || (s32)((read - get_unaligned_le32(held + 4) - 2) << 1) < 0)
			continue;
		if (id - 1 < WFO_PE_RX_BUFFERS)
			wfo_rx_idle_put(pe, id - 1);
		put_unaligned_le32(0, held);
	}
}

/* Must only run while PE0 is paused/stopped! */
static void wfo_rx_work_recycle(struct wfo_pe *pe)
{
	u8 *mailbox = pe_rx_mb(pe);
	u8 *memory = pe->rx.memory;
	u32 read = get_unaligned_le32(mailbox + RTL_AX_RX_WORK_READ * 4) &
		   (WFO_PE_RX_ENTRIES - 1);
	u32 process = get_unaligned_le32(mailbox + RTL_AX_RX_WORK_PROCESS * 4) &
		      (WFO_PE_RX_ENTRIES - 1);
	unsigned int budget = WFO_PE_RX_ENTRIES;

	wfo_rx_tail_recycle(pe);
	while (budget-- && read != process) {
		u32 owner = get_unaligned_le32(memory + RTL_AX_RX_WORK_STATUS + read * 4);
		u32 id = get_unaligned_le32(memory + RTL_AX_RX_WORK_IDS + read * 4) &
			 ~RTL_AX_RX_WORK_OLD;

		if ((owner & BIT(31)) &&
		    (s32)((get_unaligned_le32(mailbox + 364) -
			   (owner & 0x7fffffff) - 2) << 1) < 0) {
			unsigned int i = get_unaligned_le32(memory + RTL_AX_RX_NI_TAIL) ? 1 : 0;

			if (id < WFO_PE_RX_BUFFERS) {
				put_unaligned_le32(id + 1, memory + RTL_AX_RX_NI_TAIL + i * 8);
				put_unaligned_le32(owner & 0x7fffffff,
						   memory + RTL_AX_RX_NI_TAIL + i * 8 + 4);
			}
		} else if (id < WFO_PE_RX_BUFFERS) {
			wfo_rx_idle_put(pe, id);
		}
		put_unaligned_le32(0, memory + RTL_AX_RX_WORK_STATUS + read * 4);
		read = (read + 1) & (WFO_PE_RX_ENTRIES - 1);
	}
	put_unaligned_le32(read, mailbox + RTL_AX_RX_WORK_READ * 4);
}

static bool wfo_uplink_publish(struct wfo_pe *pe, unsigned int macid,
			       unsigned int tid)
{
	u8 *state = pe->uplink_states + (macid * 16 + tid) * 32;
	u16 next;
	u8 pn[6];

	if (!pe->host_ops->rx_shortcut_snapshot(pe->host_ctx,
						pe->peer_addr[macid],
						pe->peer_bssid[macid],
						macid, tid, &next, pn))
		return false;
	put_unaligned_le32(((u32)pn[2] << 24) | ((u32)pn[3] << 16) |
			   ((u32)pn[4] << 8) | pn[5], state + 4);
	put_unaligned_le32(((u32)pn[0] << 8) | pn[1], state + 8);
	dma_wmb();
	put_unaligned_le32(BIT(31) | next, state);
	pe->uplink_pending_tids[macid] &= ~BIT(tid);
	return true;
}

static void wfo_uplink_sync(struct wfo_pe *pe)
{
	unsigned int macid, tid;
	u32 forwarded;
	bool changed, retry = false;

	if (!pe->uplink_armed || !pe->uplink_states || !pe->rx.memory)
		return;
	mutex_lock(&pe->uplink_lock);
	forwarded = pe_rx_mb_read(pe, 384);
	changed = forwarded != pe->uplink_forwarded_seen;
	if (changed)
		dma_rmb();
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		if (!pe->peer_has_key[macid] || !pe->peer_wifi_id[macid])
			continue;
		for (tid = 0; tid < 16; tid++) {
			u8 *state = pe->uplink_states + (macid * 16 + tid) * 32;
			struct wfo_pe_shortcut_seen *seen = &pe->uplink_seen[macid][tid];
			u32 guard, snapshot[6], count, i;
			u8 pn[6];

			if (!changed || get_unaligned_le32(state + 12) == seen->frames)
				goto resume;
			guard = get_unaligned_le32(state + 24);
			if (guard & 1) {
				retry = true;
				continue;
			}
			dma_rmb();
			for (i = 0; i < 6; i++)
				snapshot[i] = get_unaligned_le32(state + i * 4);
			dma_rmb();
			if (guard != get_unaligned_le32(state + 24)) {
				retry = true;
				continue;
			}
			count = snapshot[3] - seen->frames;
			if (!count)
				goto resume;
			pn[0] = snapshot[2] >> 8;
			pn[1] = snapshot[2];
			pn[2] = snapshot[1] >> 24;
			pn[3] = snapshot[1] >> 16;
			pn[4] = snapshot[1] >> 8;
			pn[5] = snapshot[1];
			pe->host_ops->rx_shortcut_sync(pe->host_ctx,
						       pe->peer_addr[macid],
						       pe->peer_bssid[macid],
						       macid, tid,
						       snapshot[0] & 4095, pn,
						       count,
						       snapshot[5] - seen->msdus,
						       snapshot[4] - seen->bytes);
			if (pe->host_ops->rx_shortcut_rate) {
				u32 rx_wd1 = get_unaligned_le32(pe->uplink_states +
								0x10200 + macid * 4);

				if (rx_wd1)
					pe->host_ops->rx_shortcut_rate(pe->host_ctx,
								       pe->peer_addr[macid],
								       pe->peer_bssid[macid],
								       macid, rx_wd1);
			}
			seen->frames = snapshot[3];
			seen->bytes = snapshot[4];
			seen->msdus = snapshot[5];
resume:
			if ((pe->uplink_pending_tids[macid] & BIT(tid)) &&
			    (get_unaligned_le32(pe->uplink_states + 0x10000 + macid * 4) & BIT(31)))
				if (!wfo_uplink_publish(pe, macid, tid))
					retry = true;
		}
	}
	if (!retry)
		pe->uplink_forwarded_seen = forwarded;
	mutex_unlock(&pe->uplink_lock);
	if (retry && READ_ONCE(pe->running))
		queue_delayed_work_on(wfo_work_cpu(), system_wq, &pe->work, 1);
}

static void wfo_uplink_seed(struct wfo_pe *pe,
			    const struct rtl9617c_wfo_rx_meta *meta)
{
	unsigned int macid, tid;

	if (!pe->uplink_armed || !pe->uplink_states || !meta->is_wifi)
		return;
	if ((meta->fc & 0x00fc) == 0x0084) {
		tid = meta->tid;
	} else {
		if (meta->pkt_size < 54 ||
		    ((meta->fc & 0x47ff) != 0x4188 && (meta->fc & 0x47ff) != 0x4288) ||
		    (meta->seq_ctrl & 15))
			return;
		tid = meta->tid;
	}
	if (tid >= 16)
		return;

	mutex_lock(&pe->uplink_lock);
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		if (!pe->peer_has_key[macid] || !pe->peer_wifi_id[macid])
			continue;
		if (ether_addr_equal(meta->ta, pe->peer_addr[macid]) &&
		    (is_zero_ether_addr(pe->peer_bssid[macid]) ||
		     ether_addr_equal(meta->bssid, pe->peer_bssid[macid])))
			break;
	}
	if (macid == RTL9617C_WFO_MAX_MACIDS)
		goto unlock;
	pe->uplink_pending_tids[macid] |= BIT(tid);
	if (!wfo_uplink_publish(pe, macid, tid))
		put_unaligned_le32(0, pe->uplink_states + (macid * 16 + tid) * 32);
unlock:
	mutex_unlock(&pe->uplink_lock);
}

static void wfo_rx_deliver(struct wfo_pe *pe, unsigned int work)
{
	struct rtl9617c_wfo_rx_meta meta = {};
	struct wfo_pe_rx_payload *payload;
	unsigned int synced = dma_get_cache_alignment();
	u32 item, id, info, written;
	dma_addr_t dma;
	u8 *buffer;

	wfo_uplink_sync(pe);
	item = get_unaligned_le32(pe->rx.memory + RTL_AX_RX_WORK_IDS + work * 4);
	id = item & ~RTL_AX_RX_WORK_OLD;
	if (id >= WFO_PE_RX_BUFFERS) {
		pe->pe_rx_malformed++;
		goto done;
	}
	payload = &pe->payloads[id];
	dma = payload->dma;
	buffer = payload->data;

	dma_sync_single_for_cpu(pe->dma_device, dma, synced, DMA_BIDIRECTIONAL);
	info = get_unaligned_le32(buffer);
	written = info & 0x3fff;
	if ((info & 0xc000) != 0xc000 ||
	    written > WFO_PE_RX_BUFFER_BYTES || written < 20) {
		pe->pe_rx_malformed++;
		goto resync;
	}
	if (ALIGN(written, dma_get_cache_alignment()) > synced) {
		unsigned int span = ALIGN(written, dma_get_cache_alignment());

		dma_sync_single_range_for_cpu(pe->dma_device, dma, synced,
					      span - synced,
					      DMA_BIDIRECTIONAL);
		synced = span;
	}
	if (pe->host_ops->deliver_rx(pe->host_ctx, buffer, written, &meta)) {
		pe->pe_rx_malformed++;
		goto resync;
	}
	if (meta.is_wifi) {
		if (meta.macid && meta.macid < RTL9617C_WFO_MAX_MACIDS &&
		    meta.is_data_present)
			pe->peer_arm_rx_bytes[meta.macid] += meta.pkt_size;
		wfo_uplink_seed(pe, &meta);
	}
	pe->pe_rx_delivered++;
resync:
	dma_sync_single_for_device(pe->dma_device, dma, synced,
				   DMA_BIDIRECTIONAL);
done:
	dma_wmb();
	put_unaligned_le32(BIT(30),
			   pe->rx.memory + RTL_AX_RX_WORK_STATUS + work * 4);
}

static void wfo_rx_work_drain(struct wfo_pe *pe)
{
	u32 consumer = pe_rx_mb_read(pe, 380) & (WFO_PE_RX_ENTRIES - 1);
	u32 budget = 64;

	while (budget-- && consumer != (pe_rx_mb_read(pe, 376) & (WFO_PE_RX_ENTRIES - 1))) {
		u32 work;

		dma_rmb();
		work = get_unaligned_le32(pe->rx.memory + RTL_AX_RX_ARM_RING +
					  (consumer & (WFO_PE_RX_ENTRIES - 1)) * 4);
		if (work < WFO_PE_RX_ENTRIES)
			wfo_rx_deliver(pe, work);
		consumer = (consumer + 1) & (WFO_PE_RX_ENTRIES - 1);
		dma_wmb();
		pe_rx_mb_write(pe, 380, consumer);
	}
}

static unsigned int wfo_tx_req_used(struct wfo_pe *pe, bool refresh)
{
	unsigned int used = (pe->tx_producer - pe->tx_consumer_cached) &
			    WFO_PE_TX_REQ_MASK;

	if (refresh || used >= WFO_PE_TX_REQ_STOP - 1) {
		pe->tx_consumer_cached = pe_tx_mb_read(pe, 36);
		used = (pe->tx_producer - pe->tx_consumer_cached) &
		       WFO_PE_TX_REQ_MASK;
	}
	return used;
}

static void wfo_tx_batch_kick(struct wfo_pe *pe);

static void wfo_tx_wake_check(struct wfo_pe *pe)
{
	unsigned int prev;

	if (!pe->tx_queues_stopped || !pe->running || pe->tx_paused ||
	    pe->tx_occupied > WFO_PE_TX_WAKE ||
	    (pe->tx_active &&
	     wfo_tx_req_used(pe, true) > WFO_PE_TX_REQ_ENTRIES / 2))
		return;
	pe->tx_queues_stopped = false;
	pe->tx_queue_wakes++;
	WRITE_ONCE(pe->tx_credit_wake, true);
	pe->host_ops->wake_queues(pe->host_ctx);
	prev = atomic_fetch_or(WFO_PE_TXQ_OWNED | WFO_PE_TXQ_RERUN |
			       WFO_PE_TXQ_FLUSH, &pe->txq_schedule);
	if (!(prev & WFO_PE_TXQ_OWNED) ||
	    hrtimer_try_to_cancel(&pe->tx_batch_timer) > 0)
		wfo_tx_batch_kick(pe);
}

static void wfo_tx_credit_poll(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(to_delayed_work(work),
					 struct wfo_pe, credit_poll);
	unsigned long flags;

	spin_lock_irqsave(&pe->lock, flags);
	wfo_tx_wake_check(pe);
	if (pe->tx_queues_stopped && pe->running && !pe->tx_paused)
		schedule_delayed_work(&pe->credit_poll, 1);
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_tx_stop_for_credit(struct wfo_pe *pe)
{
	if (pe->tx_queues_stopped)
		return;
	pe->tx_queues_stopped = true;
	pe->tx_queue_stops++;
	pe->host_ops->stop_queues(pe->host_ctx);
	if (pe->tx_active)
		schedule_delayed_work(&pe->credit_poll, 1);
}

static void wfo_tx_unmap(struct wfo_pe *pe, const struct wfo_pe_tx_slot *slot)
{
	struct device *dev = pe->host_dma_dev;

	if (slot->mapping) {
		dma_unmap_sg(dev, slot->mapping->sg, slot->mapping->count,
			     DMA_TO_DEVICE);
		mempool_free(slot->mapping, pe->tx_mappings);
	} else {
		dma_unmap_single(dev, slot->dma, slot->bytes, DMA_TO_DEVICE);
	}
}

static void wfo_tx_free_one_defer(struct sk_buff *skb)
{
	if (refcount_read(&skb->users) == 1 && !skb_cloned(skb) &&
	    skb->fclone == SKB_FCLONE_UNAVAILABLE &&
	    !skb_shinfo(skb)->nr_frags && !skb_has_frag_list(skb)) {
		skb_dst_drop(skb);
		skb_orphan(skb);
		nf_reset_ct(skb);
		skb_ext_reset(skb);
		dev_consume_skb_any(skb);
		return;
	}
	dev_kfree_skb(skb);
}

static void wfo_tx_free_defer_list(struct list_head *free_list)
{
	struct sk_buff *skb, *next;

	list_for_each_entry_safe(skb, next, free_list, list) {
		list_del_init(&skb->list);
		if (refcount_read(&skb->users) == 1 && !skb_cloned(skb) &&
		    skb->fclone == SKB_FCLONE_UNAVAILABLE &&
		    !skb_shinfo(skb)->nr_frags) {
			struct sk_buff *sub = skb_shinfo(skb)->frag_list;

			skb_shinfo(skb)->frag_list = NULL;
			while (sub) {
				struct sk_buff *sub_next = sub->next;

				sub->next = NULL;
				wfo_tx_free_one_defer(sub);
				sub = sub_next;
			}
			skb_dst_drop(skb);
			skb_orphan(skb);
			nf_reset_ct(skb);
			skb_ext_reset(skb);
			dev_consume_skb_any(skb);
			continue;
		}
		dev_kfree_skb(skb);
	}
}

static void wfo_tx_report(struct wfo_pe *pe, const u8 *buffer,
			  unsigned int bytes)
{
	LIST_HEAD(free_list);
	unsigned int offset;
	unsigned long flags;
	bool completed_any = false;

	local_bh_disable();
	for (offset = 0; offset + 4 <= bytes; offset += 4) {
		u32 report = get_unaligned_le32(buffer + offset);
		unsigned int id = (report >> 16) & 0xfff;
		unsigned int status = (report >> 13) & 7;
		unsigned int qsel = (report >> 8) & 31;
		unsigned int ring = qsel < 8 ? (qsel & 3) :
				    qsel == 0x12 ? 4 :
				    qsel == 0x11 ? 5 : 6;
		bool polluted = !!(report & BIT(31));
		struct wfo_pe_tx_slot slot;
		__le16 completed_seq = 0;

		if (id >= WFO_PE_TX_ENTRIES || ring >= 6)
			continue;
		spin_lock_irqsave(&pe->lock, flags);
		if (!test_bit(id, pe->tx_pending) ||
		    pe->tx_slots[id].ring != ring || !pe->tx_slots[id].skb) {
			spin_unlock_irqrestore(&pe->lock, flags);
			continue;
		}
		slot = pe->tx_slots[id];
		if (slot.pe_sequence)
			completed_seq = get_unaligned((__le16 *)(pe->tx_headers + id * 128 + 22));
		pe->tx_slots[id].skb = NULL;
		pe->tx_slots[id].mapping = NULL;
		if (slot.quota_counted) {
			if (pe->ac_pending[slot.macid][ring])
				pe->ac_pending[slot.macid][ring]--;
			put_unaligned_le32(pe->ac_pending[slot.macid][ring],
					   pe->tx.memory + RTL_AX_TX_ARM_AC_PENDING +
					   (slot.macid * 4 + ring) * 4);
			dma_wmb();
		}
		__clear_bit(id, pe->tx_pending);
		if (pe->tx_occupied)
			pe->tx_occupied--;
		pe->tx_completed++;
		pe->tx_status_count[status & 7]++;
		if (polluted)
			pe->tx_polluted++;
		if (status || polluted) {
			pe->tx_last_fail_report = report;
			pe->tx_last_fail_seq = le16_to_cpu(completed_seq) >> 4;
		}
		wfo_tx_wake_check(pe);
		spin_unlock_irqrestore(&pe->lock, flags);
		completed_any = true;

		wfo_tx_unmap(pe, &slot);
		pe->host_ops->complete_tx(pe->host_ctx, slot.skb, status,
					  polluted, slot.firmware_rate,
					  slot.macid,
					  slot.macid && slot.macid < RTL9617C_WFO_MAX_MACIDS ?
					  pe->peer_addr[slot.macid] : NULL,
					  slot.macid && slot.macid < RTL9617C_WFO_MAX_MACIDS ?
					  pe->peer_bssid[slot.macid] : NULL,
					  completed_seq, slot.pe_sequence,
					  &free_list);
	}
	if (!list_empty(&free_list))
		wfo_tx_free_defer_list(&free_list);
	local_bh_enable();
	if (completed_any && wq_has_sleeper(&pe->wait))
		wake_up_all(&pe->wait);
}

static void wfo_rx_forward_drain(struct wfo_pe *pe)
{
	u32 consumer = pe_tx_mb_read(pe, 296) & (WFO_PE_RX_ENTRIES - 1);
	u32 budget = 256;

	while (budget-- && consumer != (pe_tx_mb_read(pe, 292) & (WFO_PE_RX_ENTRIES - 1))) {
		struct rtl9617c_wfo_rx_meta meta = {};
		u8 *buffer;
		u32 info, wd, written, bytes, offset, type;
		bool old;

		dma_rmb();
		buffer = pe->pe_forward + (consumer & (WFO_PE_RX_ENTRIES - 1)) * WFO_PE_RPQ_BUFFER_BYTES;
		info = get_unaligned_le32(buffer);
		wd = get_unaligned_le32(buffer + 4);
		written = info & 0x3fff;
		bytes = wd & 0x3fff;
		type = (wd >> 24) & 15;
		old = rtl_ax_rx_epoch_old(&pe->dfs_epoch[3], consumer);
		if (type == 8 && old)
			goto advance;
		if (type == 7) {
			offset = 4 + (wd & BIT(31) ? 32 : 16) +
				 ((wd >> 14) & 3) * 2 + ((wd >> 28) & 7) * 16;
			if ((wd & BIT(23)) && type != 1)
				offset += 4;
			if ((info & 0xc000) == 0xc000 &&
			    written <= WFO_PE_RPQ_BUFFER_BYTES &&
			    offset <= written && bytes <= written - offset)
				wfo_tx_report(pe, buffer + offset, bytes);
			goto advance;
		}
		if ((info & 0xc000) != 0xc000 ||
		    written > WFO_PE_RPQ_BUFFER_BYTES || written < 20 ||
		    pe->host_ops->deliver_rx(pe->host_ctx, buffer, written, &meta))
			pe->pe_rx_malformed++;
		else
			pe->pe_rx_delivered++;
advance:
		consumer = (consumer + 1) & (WFO_PE_RX_ENTRIES - 1);
		dma_mb();
		pe_tx_mb_write(pe, 296, consumer);
	}
}

static void wfo_rdu_sync(struct wfo_pe *pe)
{
	unsigned long flags;
	unsigned int i;

	if (!pe->rx.memory)
		return;
	spin_lock_irqsave(&pe->lock, flags);
	for (i = 0; i < 2; i++)
		pe->pe_rdu_seen[i] = pe_rx_mb_read(pe, (RTL_AX_RX_RDU + i) * 4);
	pe->pe_captured = pe_rx_mb_read(pe, 344);
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_drain(struct wfo_pe *pe)
{
	wfo_rx_forward_drain(pe);
	wfo_rx_work_drain(pe);
	wfo_rx_forward_drain(pe);
	wfo_uplink_sync(pe);
	wfo_rdu_sync(pe);
}

static void wfo_pe_work(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(to_delayed_work(work),
					 struct wfo_pe, work);
	bool more;

	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->rx_owned))
		return;
	wfo_drain(pe);
	more = (pe_rx_mb_read(pe, 376) & (WFO_PE_RX_ENTRIES - 1)) !=
	       (pe_rx_mb_read(pe, 380) & (WFO_PE_RX_ENTRIES - 1));
	more |= (pe_tx_mb_read(pe, 292) & (WFO_PE_RX_ENTRIES - 1)) !=
		(pe_tx_mb_read(pe, 296) & (WFO_PE_RX_ENTRIES - 1));
	if (more && READ_ONCE(pe->running))
		mod_delayed_work_on(wfo_work_cpu(), system_wq, &pe->work, 0);
}

static void wfo_tx_activity(struct wfo_pe *pe, unsigned int macid)
{
	unsigned int tid, changed = 0;

	if (!READ_ONCE(pe->peer_authorized[macid]))
		return;
	dma_rmb();
	for (tid = 0; tid < 8; tid++) {
		u32 packets = get_unaligned_le32(pe->tx.memory +
						 RTL_AX_NI_TX_ACTIVITY +
						 (macid * 8 + tid) * 4);
		if (packets == pe->tx_activity_seen[macid][tid])
			continue;
		pe->tx_activity_seen[macid][tid] = packets;
		changed |= BIT(tid);
	}
	if (!changed)
		return;
	for (tid = 0; tid < 8; tid++) {
		if (!(changed & BIT(tid)))
			continue;
		if (!get_unaligned_le32(pe->tx.memory + 0x12000 +
					(macid * 8 + tid) * 4)) {
			if (!pe->ba_retry[macid][tid] ||
			    time_after_eq(jiffies, pe->ba_retry[macid][tid])) {
				pe->ba_retry[macid][tid] = jiffies + HZ;
				pe->host_ops->sta_tx_ba_activity(pe->host_ctx,
								 pe->peer_addr[macid],
								 pe->peer_bssid[macid],
								 tid, true);
			}
		} else {
			pe->host_ops->sta_tx_ba_activity(pe->host_ctx,
							 pe->peer_addr[macid],
							 pe->peer_bssid[macid],
							 tid, false);
			pe->ba_refreshes++;
		}
	}
}

static void wfo_ps_work(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(work, struct wfo_pe, ps_work);
	u16 pending[RTL9617C_WFO_MAX_MACIDS] = {};
	unsigned int macid, tid, id;
	unsigned long flags;

	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active))
		return;
	spin_lock_irqsave(&pe->lock, flags);
	for_each_set_bit(id, pe->tx_pending, WFO_PE_TX_ENTRIES)
		if (pe->tx_slots[id].tid < 8 &&
		    pe->tx_slots[id].macid < RTL9617C_WFO_MAX_MACIDS)
			pending[pe->tx_slots[id].macid] |= BIT(pe->tx_slots[id].tid);
	spin_unlock_irqrestore(&pe->lock, flags);

	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		u16 mask = 0;

		wfo_tx_activity(pe, macid);
		if (!READ_ONCE(pe->peer_authorized[macid]) &&
		    !READ_ONCE(pe->route_tim[macid]))
			continue;
		if (READ_ONCE(pe->peer_asleep[macid])) {
			mask = pending[macid];
			for (tid = 0; tid < 8; tid++)
				if (get_unaligned_le32(pe->tx.memory + 0x18000 +
						       (macid * 8 + tid) * 4))
					mask |= BIT(tid);
		}
		if (mask != READ_ONCE(pe->route_tim[macid])) {
			pe->host_ops->sta_set_buffered(pe->host_ctx,
						       pe->peer_addr[macid],
						       pe->peer_bssid[macid],
						       mask);
			WRITE_ONCE(pe->route_tim[macid], mask);
		}
	}
}

static void wfo_route_peer(struct wfo_pe *pe, unsigned int macid, bool add)
{
#if IS_ENABLED(CONFIG_RTL9617C_WIFI)
	unsigned int destination = add ? 16 + pe->ni_info.cpu : 0;
	struct net_device *ndev;

	if (!pe->ni_dev || !pe->ni_active || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	ndev = pe->peer_netdev[macid];
	if (!ndev)
		return;
	rtl9617c_ni_wifi_peer_route(pe->ni_dev, ndev, pe->peer_addr[macid],
				    destination);
#endif
}

static int wfo_tx_pause(struct wfo_pe *pe)
{
	u32 consumed, acknowledged, pe_command;
	int ret;

	if (!READ_ONCE(pe->tx_active))
		return 0;
	ret = read_poll_timeout(get_unaligned_le32, consumed,
				consumed == pe->tx_producer,
				10, 100000, false,
				pe->tx.memory + PE_PROBE_MAILBOX + 36);
	if (ret)
		return ret;
	pe_command = pe->tx_command + 2;
	pe_tx_mb_write(pe, 12, pe_command);
	dma_wmb();
	ret = read_poll_timeout(get_unaligned_le32, acknowledged,
				acknowledged == pe_command,
				10, 100000, false,
				pe->tx.memory + PE_PROBE_MAILBOX + 16);
	if (!ret)
		pe->tx_command = pe_command;
	return ret;
}

static void wfo_tx_open(struct wfo_pe *pe)
{
	unsigned long flags;

	if (!READ_ONCE(pe->tx_active))
		return;
	spin_lock_irqsave(&pe->lock, flags);
	pe->tx_command += 2;
	pe_tx_mb_write(pe, 12, pe->tx_command | 1);
	dma_wmb();
	pe->tx_paused = false;
	wfo_tx_wake_check(pe);
	if (pe->tx_queues_stopped && pe->tx_active)
		schedule_delayed_work(&pe->credit_poll, 1);
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_rx_open(struct wfo_pe *pe)
{
	if (!READ_ONCE(pe->rx_owned))
		return;
	pe->rx_command += 2;
	pe_rx_mb_write(pe, 12, pe->rx_command | 1);
	dma_wmb();
}

static int wfo_rx_pause(struct wfo_pe *pe)
{
	u32 acknowledged, command;
	int ret;

	if (!READ_ONCE(pe->rx_owned) || !pe->rx.memory)
		return 0;
	command = pe->rx_command + 2;
	pe_rx_mb_write(pe, 12, command);
	dma_wmb();
	ret = read_poll_timeout(get_unaligned_le32, acknowledged,
				acknowledged == command, 10, 100000, false,
				pe->rx.memory + PE_PROBE_MAILBOX + 16);
	if (!ret)
		pe->rx_command = command;
	return ret;
}

static bool wfo_tx_slot_pending(struct wfo_pe *pe, unsigned int macid,
				unsigned int tid, unsigned int key, bool by_key)
{
	unsigned long flags;
	unsigned int id;
	bool pending = false;

	spin_lock_irqsave(&pe->lock, flags);
	for_each_set_bit(id, pe->tx_pending, WFO_PE_TX_ENTRIES) {
		if (by_key ? (pe->tx_slots[id].encrypted &&
			      pe->tx_slots[id].key_index == key) :
			     (!macid || (pe->tx_slots[id].macid == macid &&
					 (tid == IEEE80211_NUM_TIDS ||
					  pe->tx_slots[id].tid == tid)))) {
			pending = true;
			break;
		}
	}
	spin_unlock_irqrestore(&pe->lock, flags);
	return pending;
}

static int wfo_flush_key(void *wfo_ctx, unsigned int index)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;
	int ret;

	if (!pe || !READ_ONCE(pe->tx_active))
		return 0;
	spin_lock_irqsave(&pe->lock, flags);
	if (!READ_ONCE(pe->tx_active) || !pe->tx.memory) {
		spin_unlock_irqrestore(&pe->lock, flags);
		return 0;
	}
	pe_tx_mb_write(pe, 312, pe_tx_mb_read(pe, 312) + 1);
	dma_wmb();
	spin_unlock_irqrestore(&pe->lock, flags);
	ret = wait_event_timeout(pe->wait,
				 !wfo_tx_slot_pending(pe, 0, IEEE80211_NUM_TIDS,
						      index, true),
				 msecs_to_jiffies(1000)) ? 0 : -ETIMEDOUT;
	spin_lock_irqsave(&pe->lock, flags);
	if (pe->tx.memory) {
		u32 cur = pe_tx_mb_read(pe, 312);

		if (cur > 0)
			pe_tx_mb_write(pe, 312, cur - 1);
		dma_wmb();
	}
	spin_unlock_irqrestore(&pe->lock, flags);
	return ret;
}

static void wfo_flush(void *wfo_ctx, bool drop)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;

	if (!pe || !READ_ONCE(pe->tx_active) || drop)
		return;
	spin_lock_irqsave(&pe->lock, flags);
	if (!READ_ONCE(pe->tx_active) || !pe->tx.memory) {
		spin_unlock_irqrestore(&pe->lock, flags);
		return;
	}
	pe_tx_mb_write(pe, 312, pe_tx_mb_read(pe, 312) + 1);
	dma_wmb();
	spin_unlock_irqrestore(&pe->lock, flags);
	wait_event_timeout(pe->wait,
			   !wfo_tx_slot_pending(pe, 0, IEEE80211_NUM_TIDS,
						0, false),
			   msecs_to_jiffies(500));
	spin_lock_irqsave(&pe->lock, flags);
	if (pe->tx.memory) {
		u32 cur = pe_tx_mb_read(pe, 312);

		if (cur > 0)
			pe_tx_mb_write(pe, 312, cur - 1);
		dma_wmb();
	}
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_tx_slots_release(struct wfo_pe *pe)
{
	unsigned long flags;
	unsigned int id;

	for (id = 0; id < WFO_PE_TX_ENTRIES; id++) {
		struct wfo_pe_tx_slot slot;

		spin_lock_irqsave(&pe->lock, flags);
		if (!pe->tx_slots[id].skb) {
			spin_unlock_irqrestore(&pe->lock, flags);
			continue;
		}
		slot = pe->tx_slots[id];
		pe->tx_slots[id].skb = NULL;
		pe->tx_slots[id].mapping = NULL;
		__clear_bit(id, pe->tx_pending);
		spin_unlock_irqrestore(&pe->lock, flags);

		wfo_tx_unmap(pe, &slot);
		pe->host_ops->free_tx_skb(pe->host_ctx, slot.skb);
	}
}

static int wfo_rx_context_stop(struct wfo_pe *pe)
{
	u8 *mailbox = pe_rx_mb(pe);
	u8 *tx_mailbox = pe_tx_mb(pe);
	unsigned int i;
	int pause_ret, stop_ret;

	if (!READ_ONCE(pe->rx_owned))
		return 0;
	pause_ret = wfo_rx_pause(pe);
	stop_ret = pe_probe_stop(&pe->rx);
	WRITE_ONCE(pe->rx_owned, false);
	wfo_sync_host_state(pe);

	cancel_delayed_work_sync(&pe->work);
	if (stop_ret) {
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE0 RX stop failed (pause=%d stop=%d); skipping live ring recycle\n",
			pe->slot, pause_ret, stop_ret);
		return stop_ret;
	}
	for (i = 0; i < 8 && get_unaligned_le32(tx_mailbox + 296) !=
			     get_unaligned_le32(tx_mailbox + 292); i++)
		wfo_rx_forward_drain(pe);
	for (i = 0; i < 8 && get_unaligned_le32(mailbox + 380) !=
			     get_unaligned_le32(mailbox + 376); i++)
		wfo_rx_work_drain(pe);
	wfo_uplink_sync(pe);
	wfo_rx_work_recycle(pe);

	for (i = 0; i < WFO_PE_RX_ENTRIES; i++)
		pe->rx_slot_ids[i] = get_unaligned_le32(pe->rx.memory +
							RTL_AX_RX_SLOT_MAP + i * 4);
	pe->rx_consumer = get_unaligned_le32(mailbox + 324);
	pe->rx_tag = get_unaligned_le32(mailbox + 328);
	pe->rpq_consumer = get_unaligned_le32(tx_mailbox + 280);
	pe->rpq_tag = get_unaligned_le32(tx_mailbox + 284);
	put_unaligned_le32(0, tx_mailbox + 272);
	put_unaligned_le32(0, tx_mailbox + RTL_AX_RX_EVENT_CONTEXT * 4);
	put_unaligned_le32(0, mailbox + 320);
	dma_wmb();
	for (i = 0; i < 2; i++)
		pe->dfs_epoch[i] = get_unaligned_le32((i ? tx_mailbox : mailbox) +
						      (RTL_AX_PE_DFS_EPOCH + i) * 4);
	return pause_ret;
}

static void wfo_peer_tables_clear(struct wfo_pe *pe, unsigned int macid)
{
	if (pe->tx.memory) {
		memset(pe->tx.memory + 0x10000 + macid * 8 * 4, 0, 8 * 4);
		memset(pe->tx.memory + 0xd000 + macid * 32, 0, 32);
		memset(pe->tx.memory + 0x12000 + macid * 8 * 4, 0, 8 * 4);
		memset(pe->tx.memory + 0xe400 + macid * 8, 0, 8);
		memset(pe->tx.memory + RTL_AX_TX_PEER_BSSID + macid * 8, 0, 8);
		memset(pe->tx.memory + 0xe800 + macid * 16, 0, 16);
		memset(pe->tx.memory + RTL_AX_NI_PS_CANCEL + macid * 8, 0, 8);
		memset(pe->tx.memory + RTL_AX_NI_PS_DONE + macid * 8, 0, 8);
		put_unaligned_le32(0, pe->tx.memory + RTL_AX_NI_PS_VERSION + macid * 4);
		put_unaligned_le32(0, pe->tx.memory + RTL_AX_NI_PS_TIMEOUT + macid * 4);
		memset(pe->tx.memory + 0x18000 + macid * 32, 0, 32);
		put_unaligned_le32(0, pe->tx.memory + 0xe200 + macid * 4);
		put_unaligned_le32(0, pe->tx.memory + RTL_AX_TX_PEER_AMSDU + macid * 4);
		memset(pe->tx.memory + RTL_AX_TX_PEER_FLOWS + macid * 256, 0, 256);
		memset(pe->tx.memory + RTL_AX_TX_AMSDU_QUEUES + macid * 128, 0, 128);
		put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
		dma_wmb();
	}
	memset(pe->ac_pending[macid], 0, sizeof(pe->ac_pending[macid]));
	memset(pe->tx_activity_seen[macid], 0, sizeof(pe->tx_activity_seen[macid]));
	memset(pe->ba_retry[macid], 0, sizeof(pe->ba_retry[macid]));
	memset(pe->peer_tx_ba[macid], 0, sizeof(pe->peer_tx_ba[macid]));
	memset(&pe->traffic[macid], 0, sizeof(pe->traffic[macid]));
	pe->peer_rx_ba0[macid] = 0;
	pe->peer_arm_rx_bytes[macid] = 0;
	pe->peer_arm_tx_bytes[macid] = 0;
	pe->peer_arm_tx_pkts[macid] = 0;
	memset(&pe->bfee[macid], 0, sizeof(pe->bfee[macid]));
	pe->route_tim[macid] = 0;
	pe->peer_is_sta[macid] = false;
	eth_zero_addr(pe->peer_addr[macid]);
	eth_zero_addr(pe->peer_bssid[macid]);
	pe->peer_netdev[macid] = NULL;
	pe->peer_wifi_id[macid] = 0;
	pe->peer_has_key[macid] = false;
	pe->peer_keyidx[macid] = 0;
	pe->peer_qos[macid] = false;
	pe->peer_client[macid] = false;
	pe->peer_asleep[macid] = false;
	pe->peer_authorized[macid] = false;
	pe->peer_preload[macid] = false;
	pe->peer_short_wd[macid] = false;
	clear_bit(macid, pe->preload_peers);
	pe->peer_offloaded[macid] = false;
	pe->peer_rates[macid] = 0;
	pe->peer_key_word[macid] = 0;
	pe->peer_ampdu_density[macid] = 0;
	pe->peer_bw[macid] = 0;
	pe->peer_ra_rate[macid] = 0;
}

static u64 wfo_tsf(struct wfo_pe *pe)
{
	u32 high, low;
	unsigned int i;

	for (i = 0; i < 8; i++) {
		high = wfo_read32(pe, R_AX_TSFTR_HIGH_P0);
		low = wfo_read32(pe, R_AX_TSFTR_LOW_P0);
		if (high == wfo_read32(pe, R_AX_TSFTR_HIGH_P0))
			break;
	}
	return ((u64)high << 32) | low;
}

static unsigned int wfo_peer_flows(struct wfo_pe *pe, unsigned int macid)
{
	struct rtl_ax_traffic_flow flows[8] = {};
	unsigned int i, active = 0;
	u64 pe_now;

	if (!READ_ONCE(pe->tx_active) || !pe->tx.memory)
		return 0;
	memcpy(flows, pe->tx.memory + RTL_AX_TX_PEER_FLOWS + macid * 256,
	       sizeof(flows));
	pe_now = wfo_tsf(pe);
	for (i = 0; i < ARRAY_SIZE(flows); i++) {
		if (flows[i].valid &&
		    rtl_ax_traffic_flow_age(&flows[i], pe_now) <= 80000 &&
		    flows[i].average > 50)
			active++;
	}
	return active;
}

static void wfo_write_peer_w5(struct wfo_pe *pe, unsigned int macid)
{
	u32 w5;

	if (!pe->tx.memory || !macid || macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	w5 = ((u32)(pe->peer_ampdu_density[macid] & 7) << 8) |
	     pe->peer_key_word[macid] |
	     (pe->peer_preload[macid] ? RTL_AX_TX_AGG_PRELOAD : 0);
	put_unaligned_le32(w5, pe->tx.memory + 0xd000 + macid * 32 + 20);
	dma_wmb();
}

static void wfo_rate_caps_from_sta(struct wfo_pe *pe,
				   const struct rtl9617c_wfo_sta_caps *caps,
				   u32 *rate_out, u32 *caps_out)
{
	bool band5g = pe->slot == 0;
	unsigned int max_amsdu = caps->max_amsdu_len;
	u32 amsdu_cap = 0, rate, hw_caps;
	u8 bw = caps->bw;

	if (max_amsdu)
		amsdu_cap = min_t(u32, max_amsdu,
				  caps->has_he && max_amsdu >= 11454 ?
				  10896 : max_amsdu >= 7935 ? 7433 : 3793);
	hw_caps = BIT(17) | (amsdu_cap << 18);

	if (caps->has_he) {
		rate = 0x180 | (caps->ldpc ? BIT(21) : 0);
	} else if (band5g && caps->has_vht) {
		rate = 0x100 | (caps->ldpc ? BIT(21) : 0);
		hw_caps |= caps->ht_mcs_mask | (caps->sgi ? BIT(16) : 0);
	} else if (caps->has_ht) {
		rate = 0x80 | (caps->ldpc ? BIT(21) : 0);
		hw_caps |= caps->ht_mcs_mask | (caps->sgi ? BIT(16) : 0);
	} else {
		rate = band5g ? WFO_HW_RATE_OFDM6 : WFO_HW_RATE_CCK1;
		hw_caps = BIT(17);
		bw = 0;
	}
	rate |= (u32)bw << 16;
	if (caps->smps_dynamic)
		rate |= BIT(22);
	*rate_out = rate;
	*caps_out = hw_caps;
}

static bool wfo_traffic_wmm_update(struct wfo_pe_traffic_wmm *w,
				   const u32 ac[4], u64 now_ns)
{
	u64 elapsed_ms = div_u64(now_ns - w->sample_ns, NSEC_PER_MSEC);
	unsigned int i;
	u8 streams = 0;

	if (!elapsed_ms)
		return w->enabled;
	w->sample_ns = now_ns;
	for (i = 0; i < 4; i++) {
		streams += (u64)(u32)(ac[i] - w->ac_seen[i]) * 1000 >
			   250 * elapsed_ms;
		w->ac_seen[i] = ac[i];
	}
	if (streams > 1) {
		u64 hold_ms = w->hold_ms + elapsed_ms;

		w->hold_ms = hold_ms >= 2500 ? 16500 : (u32)hold_ms;
		if (streams > w->streams)
			w->streams = streams;
		w->enabled = true;
	} else {
		w->hold_ms = w->hold_ms > elapsed_ms ?
			     w->hold_ms - (u32)elapsed_ms : 0;
		if (w->hold_ms < 1500) {
			w->hold_ms = 0;
			w->streams = 1;
			w->enabled = false;
		}
	}
	return w->enabled;
}

static u8 wfo_traffic_mode(u32 tx, u32 rx)
{
	if (tx > 8192 && tx > (rx << 3))
		return 1;
	if (rx > 8192 && rx > (tx << 3))
		return 2;
	if (tx > 8192 && rx > 8192)
		return 3;
	return 0;
}

static void wfo_traffic_sample(struct wfo_pe_traffic_peer *p, u32 tx, u32 rx,
			       u32 packets, u64 now_ns)
{
	u64 elapsed_us = div_u64(now_ns - p->sample_ns, NSEC_PER_USEC);

	if (!elapsed_us)
		return;
	p->sample_ns = now_ns;
	p->tx_kbits = div64_u64((u64)(u32)(tx - p->tx_seen) * 8 * USEC_PER_SEC,
				elapsed_us * 1024);
	p->rx_kbits = div64_u64((u64)(u32)(rx - p->rx_seen) * 8 * USEC_PER_SEC,
				elapsed_us * 1024);
	p->packets = div64_u64((u64)(u32)(packets - p->packets_seen) * 2 *
			       USEC_PER_SEC, elapsed_us);
	p->tx_seen = tx;
	p->rx_seen = rx;
	p->packets_seen = packets;
	p->smooth_tx = p->smooth_tx * 6 / 10 + p->tx_kbits * 4 / 10;
	p->smooth_rx = p->smooth_rx * 6 / 10 + p->rx_kbits * 4 / 10;
	p->mode = wfo_traffic_mode(p->tx_kbits, p->rx_kbits);
	p->smooth_mode = wfo_traffic_mode(p->smooth_tx, p->smooth_rx);
}

static void wfo_bfee_init(struct wfo_pe *pe)
{
	if (pe->chip != RTL9617C_WFO_CHIP_8852C)
		return;
	wfo_write32_set(pe, 0xcd78, BIT(2));
	wfo_write32(pe, 0xcd8c, 0x29292911);
	wfo_write32(pe, 0xcd80, 0xff000007);
	wfo_write32_set(pe, 0xcd88, 0x10520000);
	wfo_write32_set(pe, 0xce64, 0x03000000);
}

static u16 wfo_bfee_encode(const struct wfo_pe_bfee_params *params)
{
	return params->nc | (params->nr << 3) | (params->cb << 8) | BIT(10);
}

static struct wfo_pe_bfee_params
wfo_bfee_params_from_caps(struct wfo_pe *pe,
			  const struct rtl9617c_wfo_sta_caps *caps)
{
	struct wfo_pe_bfee_params params = {};
	u8 dimensions, nss;

	if (pe->chip != RTL9617C_WFO_CHIP_8852C || !caps || !caps->bfee_capable)
		return params;
	dimensions = caps->bfee_dimensions;
	nss = caps->smps_static ? 1 : min_t(u8, caps->rx_nss, 2);
	params.he = caps->bfee_he;
	params.cb = caps->bfee_cb;
	params.nr = min_t(u8, dimensions, WFO_PE_BFEE_MAX_STS);
	params.nc = min_t(u8, nss ? nss - 1 : 0, params.nr);
	params.rrsc = 0x11 | (caps->has_ht ? 0x2900U : 0) |
		      (caps->has_vht ? 0x290000U : 0) |
		      (params.he ? 0x29000000U : 0);
	return params;
}

static void wfo_bfee_set_peer(struct wfo_pe *pe, unsigned int macid,
			      struct wfo_pe_bfee_params params)
{
	struct wfo_pe_bfee_params shared[2] = {};
	unsigned int id;
	u16 csi[2];
	u32 rrsc;

	if (pe->chip != RTL9617C_WFO_CHIP_8852C)
		return;
	mutex_lock(&pe->uplink_lock);
	if (!params.rrsc && !pe->bfee[macid].rrsc)
		goto unlock;
	pe->bfee[macid] = params;
	for (id = 1; id < ARRAY_SIZE(pe->bfee); id++) {
		const struct wfo_pe_bfee_params *peer = &pe->bfee[id];
		struct wfo_pe_bfee_params *common = &shared[peer->he];

		if (!peer->rrsc)
			continue;
		if (!common->rrsc) {
			*common = *peer;
			continue;
		}
		common->nc = min(common->nc, peer->nc);
		common->nr = min(common->nr, peer->nr);
		common->cb &= peer->cb;
		common->rrsc |= peer->rrsc;
	}
	if (!pe->bfee_active) {
		pe->bfee_default[0] = wfo_read16(pe, 0xcd88);
		pe->bfee_default[1] = wfo_read16(pe, 0xcd94);
	}
	for (id = 0; id < ARRAY_SIZE(shared); id++)
		csi[id] = shared[id].rrsc ? wfo_bfee_encode(&shared[id]) :
					    pe->bfee_default[id];
	rrsc = shared[0].rrsc | shared[1].rrsc;
	wfo_write32_set(pe, 0xcd88, BIT(28));
	wfo_write16(pe, 0xcd88, csi[0]);
	wfo_write16(pe, 0xcd94, csi[1]);
	wfo_write32(pe, 0xcd8c, rrsc ? rrsc : 0x29292911);
	pe->bfee_active = !!rrsc;
unlock:
	mutex_unlock(&pe->uplink_lock);
}

static bool wfo_traffic_high_rate(const struct wfo_pe_traffic_peer *p)
{
	u16 rate = p->rate;

	return p->smooth_mode == 2 || rate == 0x8e || rate == 0x8f ||
	       (rate >= 0x117 && rate <= 0x119) ||
	       (rate >= 0x197 && rate <= 0x19b) ||
	       ((p->nss == 1 || (p->tx_kbits >> 10) > 300) &&
		(rate == 0x87 ||
		 (rate >= 0x107 && rate <= 0x109) ||
		 (rate >= 0x187 && rate <= 0x18b)));
}

static u16 wfo_traffic_amsdu_size(u8 num)
{
	return num < 2 ? 0 : num <= 2 ? 3793 : num <= 4 ? 7433 : 10896;
}

static void wfo_traffic_amsdu(struct wfo_pe_traffic_peer *p)
{
	u32 tp = p->tx_kbits >> 10;
	u8 num;

	if (p->bandwidth == 3 && tp > 1300)
		num = p->max_num <= 4 ? p->max_num : 7;
	else if (!p->mode)
		num = (p->he && p->band5g) ? p->max_num : 0;
	else if (tp > (p->band5g ? 600 : 300) || wfo_traffic_high_rate(p))
		num = p->max_num;
	else if (tp > (p->band5g ? 300 : 100))
		num = p->max_num / 2;
	else
		num = 0;
	if (num == 1)
		num = 0;
	p->amsdu_num = num;
	p->amsdu_bytes = wfo_traffic_amsdu_size(num);
}

static u32 wfo_traffic_edca(const struct wfo_pe_traffic_peer *p, bool rx_ba,
			    u16 rx_window, u8 flows, u8 channel_busy,
			    bool *busy)
{
	if (p->rx_kbits > 8192 && p->tx_kbits <= p->rx_kbits * 4)
		return 0x642b;
	if (p->tx_kbits <= 8192 && p->rx_kbits <= 8192)
		return 0x003f642b;
	if (!p->band5g || (p->vht && !p->he))
		return 0x0138641f;
	if (p->bandwidth == 3 && (p->tx_kbits >> 10) > 1300) {
		if (rx_ba && rx_window <= 64)
			return 0x01786615;
		return flows == 3 ? 0x00bc643f : 0x00bc863f;
	}
	*busy = channel_busy >= 10 || (*busy && channel_busy >= 8);
	if (*busy)
		return 0x0138642b;
	return p->bandwidth == 2 && flows == 1 ? 0x005e862b : 0x005e642b;
}

static void wfo_conf_tx(void *wfo_ctx, u16 ac, u32 val)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe || ac != WFO_AC_BE)
		return;
	pe->edca_be_saved = val;
	pe->edca_be_valid = true;
}

static void wfo_traffic_work(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(to_delayed_work(work), struct wfo_pe,
					 traffic_work);
	u64 now_ns = ktime_get_ns();
	u64 total = 0, peak = 0;
	unsigned int macid, tid, best = 0, peers = 0, previous = pe->traffic_peer;
	unsigned int batch_us = WFO_PE_HE160_TX_BATCH_US;
	unsigned int batch_frames = WFO_PE_HE160_TX_BATCH_FRAMES;
	bool was_wmm = pe->traffic_wmm.enabled;
	u32 ac[4] = {};
	u32 quota;

	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active))
		return;
	if (pe->uplink_armed && pe->rx.memory &&
	    pe_rx_mb_read(pe, 384) != pe->uplink_forwarded_seen)
		wfo_uplink_sync(pe);
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		struct wfo_pe_traffic_peer *p = &pe->traffic[macid];
		struct rtl9617c_wfo_sta_caps caps = {};
		u32 tx_bytes, tx_pkts, rx_bytes, policy;
		u64 throughput;

		if (!READ_ONCE(pe->peer_authorized[macid]))
			continue;
		peers++;
		for (tid = 0; tid < 8; tid++)
			ac[wfo_pe_tid_ac[tid]] +=
				get_unaligned_le32(pe->tx.memory +
						   RTL_AX_NI_TX_ACTIVITY +
						   (macid * 8 + tid) * 4);
		tx_bytes = pe->peer_arm_tx_bytes[macid] +
			   get_unaligned_le32(pe->tx.memory +
					      RTL_AX_TX_PEER_STATS + macid * 8);
		tx_pkts = pe->peer_arm_tx_pkts[macid] +
			  get_unaligned_le32(pe->tx.memory +
					     RTL_AX_TX_PEER_STATS + macid * 8 + 4);
		rx_bytes = pe->peer_arm_rx_bytes[macid];
		if (pe->rx.memory)
			rx_bytes += get_unaligned_le32(pe->rx.memory +
						       RTL_AX_RX_PEER_BYTES +
						       macid * 4);
		wfo_traffic_sample(p, tx_bytes, rx_bytes, tx_pkts, now_ns);
		throughput = (u64)p->tx_kbits + p->rx_kbits;
		total += throughput;
		if (throughput > peak || (throughput == peak && macid == previous)) {
			peak = throughput;
			best = macid;
		}
		p->rate = pe->peer_ra_rate[macid];

		if (pe->host_ops->get_sta_caps(pe->host_ctx,
					       pe->peer_addr[macid],
					       pe->peer_bssid[macid], &caps) &&
		    caps.max_amsdu_len) {
			p->bandwidth = caps.bw;
			p->nss = caps.rx_nss;
			wfo_traffic_amsdu(p);
			pe->host_ops->set_sta_rc_amsdu(pe->host_ctx,
						       pe->peer_addr[macid],
						       pe->peer_bssid[macid],
						       p->amsdu_num ? p->amsdu_bytes : 1);
			policy = rtl_ax_amsdu_queue_policy(p->amsdu_bytes,
							   p->amsdu_num,
							   p->bandwidth,
							   p->band5g,
							   p->tx_kbits,
							   p->rx_kbits,
							   caps.max_amsdu_subframes);
			put_unaligned_le32(policy, pe->tx.memory +
						   RTL_AX_TX_PEER_AMSDU + macid * 4);
			dma_wmb();
		}
	}

	wfo_traffic_wmm_update(&pe->traffic_wmm, ac, now_ns);
	quota = pe->traffic_wmm.enabled ?
		(pe->slot ? 1024 : 2048) / max_t(u32, pe->traffic_wmm.streams, 1U) : 0;
	spin_lock_bh(&pe->lock);
	pe->wmm_quota = quota;
	spin_unlock_bh(&pe->lock);
	put_unaligned_le32(quota, pe->tx.memory + RTL_AX_TX_WMM_QUOTA);
	dma_wmb();

	if (pe->traffic_wmm.enabled && !was_wmm) {
		pe->traffic_edca_saved[0] = wfo_read32(pe, WFO_PE_EDCA_BE_REG);
		pe->traffic_edca_saved[1] = wfo_read32(pe, WFO_PE_EDCA_BK_REG);
		wfo_write32(pe, WFO_PE_EDCA_BE_REG, 0x642b);
	} else if (!pe->traffic_wmm.enabled && was_wmm) {
		wfo_write32(pe, WFO_PE_EDCA_BE_REG, pe->traffic_edca_saved[0]);
		wfo_write32(pe, WFO_PE_EDCA_BK_REG, pe->traffic_edca_saved[1]);
	}

	macid = peak && peak * 4 >= total ? best : 0;
	WRITE_ONCE(pe->traffic_peer, macid);
	if (macid && pe->traffic[macid].mode == 2) {
		const struct wfo_pe_traffic_peer *peer = &pe->traffic[macid];

		batch_us = WFO_PE_HE160_TX_RX_BATCH_US;
		if (peers == 1 && !pe->traffic_wmm.enabled && peer->he &&
		    peer->bandwidth == 3 && peer->rx_kbits > (1024U << 10))
			batch_us = WFO_PE_HE160_TX_BULK_RX_BATCH_US;
	}
	if (macid && !pe->traffic_wmm.enabled) {
		struct wfo_pe_traffic_peer *peer = &pe->traffic[macid];
		u16 window = pe->peer_rx_ba0[macid];
		u8 cca = pe->host_ops->get_channel_busy(pe->host_ctx);
		u32 edca = wfo_traffic_edca(peer, !!window, window,
					    wfo_peer_flows(pe, macid),
					    cca, &pe->traffic_busy);

		if (pe->chip == RTL9617C_WFO_CHIP_8852C && peer->he &&
		    peer->bandwidth == 3 && edca == 0x0138642b &&
		    peer->tx_kbits > (100U << 10)) {
			if (peer->rx_kbits >= 1024) {
				edca = 0x0138863f;
				batch_frames = WFO_PE_HE160_TX_BIDIR_BATCH_FRAMES;
			} else {
				edca = 0x01ff4322;
			}
		}
		if (wfo_read32(pe, WFO_PE_EDCA_BE_REG) != edca)
			wfo_write32(pe, WFO_PE_EDCA_BE_REG, edca);
	} else if (!macid && !pe->traffic_wmm.enabled && (previous || was_wmm) &&
		   pe->edca_be_valid) {
		pe->traffic_busy = false;
		if (wfo_read32(pe, WFO_PE_EDCA_BE_REG) != pe->edca_be_saved)
			wfo_write32(pe, WFO_PE_EDCA_BE_REG, pe->edca_be_saved);
	}
	WRITE_ONCE(pe->tx_batch_us, batch_us);
	WRITE_ONCE(pe->tx_batch_frames, batch_frames);

	if (READ_ONCE(pe->running))
		schedule_delayed_work(&pe->traffic_work, HZ / 10);
}

static int wfo_tx_checksum_finish(struct sk_buff *skb)
{
	struct sk_buff *frags = skb_shinfo(skb)->frag_list, *part;
	int ret = 0;

	if (skb->ip_summed == CHECKSUM_PARTIAL) {
		if (frags) {
			unsigned int frag_bytes = 0;

			for (part = frags; part; part = part->next)
				frag_bytes += part->len;
			skb_shinfo(skb)->frag_list = NULL;
			skb->len -= frag_bytes;
			skb->data_len -= frag_bytes;
			ret = skb_checksum_help(skb);
			skb->len += frag_bytes;
			skb->data_len += frag_bytes;
			skb_shinfo(skb)->frag_list = frags;
		} else {
			ret = skb_checksum_help(skb);
		}
		if (ret)
			return ret;
	}
	for (part = frags; part; part = part->next) {
		if (part->ip_summed == CHECKSUM_PARTIAL) {
			ret = skb_checksum_help(part);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int wfo_tx_sgvec(struct sk_buff *skb, struct scatterlist *sg,
			bool skip_first_head)
{
	const struct sk_buff *part = skb;
	unsigned int count = 0;

	do {
		const struct skb_shared_info *shared = skb_shinfo(part);
		unsigned int head = (part == skb && skip_first_head) ?
				    0 : skb_headlen(part);
		unsigned int i;

		if ((part != skb && shared->frag_list) ||
		    count + !!head + shared->nr_frags > WFO_PE_TX_MAX_DMA_SEGMENTS) {
			if (!skip_first_head && !skb_has_frag_list(skb) &&
			    skb_shinfo(skb)->nr_frags <= WFO_PE_TX_MAX_DMA_SEGMENTS)
				return skb_to_sgvec(skb, sg, 0, skb->len);
			return -EMSGSIZE;
		}
		if (head)
			sg_set_buf(&sg[count++], part->data, head);
		for (i = 0; i < shared->nr_frags; i++) {
			const skb_frag_t *frag = &shared->frags[i];
			unsigned int length = skb_frag_size(frag);

			if (length)
				sg_set_page(&sg[count++], skb_frag_page(frag),
					    length, skb_frag_off(frag));
		}
		part = part == skb ? shared->frag_list : part->next;
	} while (part);

	if (!count)
		return -EMSGSIZE;
	sg_mark_end(&sg[count - 1]);
	return count;
}

static int wfo_tx_map(struct wfo_pe *pe, struct sk_buff *skb,
		      struct wfo_pe_tx_slot *slot, bool *linearized,
		      unsigned int max_addresses, bool *inline_head)
{
	struct device *dev = pe->host_dma_dev;
	struct scatterlist *sg;
	unsigned int i, addresses = 0;
	int count, ret;

	if (skb_is_nonlinear(skb)) {
		slot->mapping = mempool_alloc_preallocated(pe->tx_mappings);
		if (!slot->mapping)
			return -ENOMEM;
		sg_init_table(slot->mapping->sg, WFO_PE_TX_MAX_DMA_SEGMENTS + 1);
		count = wfo_tx_sgvec(skb, slot->mapping->sg, *inline_head);
		if (count > 0 && count <= max_addresses) {
			slot->mapping->count = count;
			slot->mapping->dma_count = dma_map_sg(dev,
							      slot->mapping->sg,
							      count,
							      DMA_TO_DEVICE);
			if (!slot->mapping->dma_count) {
				mempool_free(slot->mapping, pe->tx_mappings);
				slot->mapping = NULL;
				return -ENOMEM;
			}
			for_each_sg(slot->mapping->sg, sg,
				    slot->mapping->dma_count, i)
				addresses += DIV_ROUND_UP(sg_dma_len(sg),
							  WFO_PE_TX_WP_FRAGMENT_BYTES);
			if (slot->mapping->dma_count <= WFO_PE_TX_MAX_DMA_SEGMENTS &&
			    addresses <= max_addresses)
				return addresses;
			wfo_tx_unmap(pe, slot);
		} else {
			mempool_free(slot->mapping, pe->tx_mappings);
		}
		slot->mapping = NULL;
		*inline_head = false;
		ret = skb_linearize(skb);
		if (ret)
			return ret;
		*linearized = true;
	}
	*inline_head = false;
	slot->dma = dma_map_single(dev, skb->data, skb->len, DMA_TO_DEVICE);
	if (dma_mapping_error(dev, slot->dma))
		return -ENOMEM;
	return DIV_ROUND_UP(skb->len, WFO_PE_TX_WP_FRAGMENT_BYTES);
}

static unsigned int wfo_ieee80211_hdrlen(__le16 fc)
{
	unsigned int hdrlen = 24;

	if (ieee80211_is_ext(fc))
		return 4;

	if (ieee80211_is_data(fc)) {
		if (ieee80211_has_a4(fc))
			hdrlen = 30;
		if (ieee80211_is_data_qos(fc)) {
			hdrlen += IEEE80211_QOS_CTL_LEN;
			if (ieee80211_has_order(fc))
				hdrlen += IEEE80211_HT_CTL_LEN;
		}
		return hdrlen;
	}

	if (ieee80211_is_mgmt(fc)) {
		if (ieee80211_has_order(fc))
			hdrlen += IEEE80211_HT_CTL_LEN;
		return hdrlen;
	}

	if (ieee80211_is_ctl(fc))
		return (fc & cpu_to_le16(0x00E0)) == cpu_to_le16(0x00C0) ? 10 : 16;

	return hdrlen;
}

static int wfo_tx_request(void *wfo_ctx, struct sk_buff *skb,
			  const struct rtl9617c_wfo_tx_info *tinfo)
{
	struct wfo_pe *pe = wfo_ctx;
	struct ieee80211_hdr *header;
	struct wfo_pe_tx_slot slot = { .skb = skb, .bytes = skb->len };
	u32 request[RTL_AX_TX_REQ_WORDS] = {};
	u32 packet_bytes, header_bytes, request_flags, key = 0, rate_word;
	unsigned int id, next, ring, tid = 0, macid, req_used = 0;
	unsigned int original_header_bytes, max_addresses, addresses, segments;
	unsigned int data_packets = 1;
	u8 original_header[128];
	unsigned long flags;
	bool encap, pe_sequence, data_frame, mcast, inline_head;
	bool linearized = false, amsdu = false, use_short_wd = false;
	bool template_ready = false, is_peer;
	int ret;

	if (!pe || !READ_ONCE(pe->tx_active))
		return -EOPNOTSUPP;
	macid = tinfo->macid;
	if (macid >= RTL9617C_WFO_MAX_MACIDS)
		return -EINVAL;
	is_peer = macid && READ_ONCE(pe->peer_is_sta[macid]);
	encap = tinfo->encap;
	header = (void *)skb->data;
	header_bytes = encap ? (pe->peer_qos[macid] ? 26 : 24) :
		       wfo_ieee80211_hdrlen(header->frame_control);
	packet_bytes = encap ? skb->len + header_bytes + 8 - 14 : skb->len;
	if (packet_bytes > 0x3fff)
		return -EMSGSIZE;

	ret = wfo_tx_checksum_finish(skb);
	if (ret)
		return ret;
	header = (void *)skb->data;
	data_frame = encap || ieee80211_is_data_present(header->frame_control);
	mcast = encap && is_peer && pe->peer_client[macid] ? false :
		is_multicast_ether_addr(encap ? skb->data : header->addr1);
	pe_sequence = !encap && is_peer &&
		      ieee80211_is_data_qos(header->frame_control) &&
		      ieee80211_is_data_present(header->frame_control) &&
		      !ieee80211_has_morefrags(header->frame_control) &&
		      !(le16_to_cpu(header->seq_ctrl) & 15);
	if (!encap && ieee80211_is_data_qos(header->frame_control) &&
	    (*ieee80211_get_qos_ctl(header) & IEEE80211_QOS_CTL_A_MSDU_PRESENT)) {
		struct sk_buff *part;

		amsdu = true;
		skb_walk_frags(skb, part)
			data_packets++;
	}
	if (tinfo->ch_dma < WFO_TXCH_ACH4) {
		ring = tinfo->ch_dma;
		if (!encap && ieee80211_is_data_qos(header->frame_control))
			tid = *ieee80211_get_qos_ctl(header) & 7;
		else if (encap)
			tid = tinfo->tid & 7;
	} else if (tinfo->ch_dma == WFO_TXCH_CH8) {
		ring = 4;
	} else if (tinfo->ch_dma == WFO_TXCH_CH9) {
		ring = 5;
	} else {
		return -EOPNOTSUPP;
	}

	inline_head = pe_sequence && skb_is_nonlinear(skb) &&
		      skb_headlen(skb) > header_bytes &&
		      skb_headlen(skb) <= sizeof(original_header) &&
		      (skb_shinfo(skb)->nr_frags || skb_has_frag_list(skb));
	original_header_bytes = encap ? ETH_HLEN :
				inline_head ? skb_headlen(skb) :
				pe_sequence ? header_bytes : 0;
	if (original_header_bytes > sizeof(original_header))
		return -EMSGSIZE;

	if (!tinfo->use_rate && is_peer && !mcast && data_frame) {
		u32 fallback = pe->slot == 0 ? WFO_HW_RATE_OFDM6 :
					       WFO_HW_RATE_CCK1;
		u32 cached_rate = READ_ONCE(pe->peer_rates[macid]);

		rate_word = (cached_rate & BIT(31)) ?
			    (cached_rate & ~GENMASK(31, 24)) :
			    fallback;
		rate_word |= BIT(20);
	} else {
		rate_word = (tinfo->data_rate & 0x1ff) |
			    ((u32)(tinfo->gi_ltf & 7) << 12) |
			    ((u32)(tinfo->data_bw & 3) << 16);
	}

	max_addresses = WFO_PE_TX_WP_ADDRESS_MAX - (encap || pe_sequence);
	if (pe->chip == RTL9617C_WFO_CHIP_8852C && !pe->checksum_enabled &&
	    READ_ONCE(pe->peer_short_wd[macid]) && pe_sequence &&
	    tinfo->agg_en && !tid && packet_bytes > 2300 &&
	    (rate_word & BIT(20)) && !(rate_word & BIT(22)) &&
	    (!tinfo->sec_en || !tinfo->has_hw_key ||
	     (tinfo->sec_pairwise_ccmp && !mcast)))
		max_addresses = WFO_PE_TX_MAX_DMA_SEGMENTS;

	if (original_header_bytes)
		memcpy(original_header, skb->data, original_header_bytes);
	ret = wfo_tx_map(pe, skb, &slot, &linearized, max_addresses,
			 &inline_head);
	if (ret < 0)
		return ret;
	addresses = ret;
	if (!inline_head && pe_sequence)
		original_header_bytes = header_bytes;
	header = (void *)skb->data;

	spin_lock_irqsave(&pe->lock, flags);
	if (!READ_ONCE(pe->running)) {
		ret = -ENETDOWN;
		goto unmap;
	}
	if (is_peer && data_frame && ring < 4 && pe->wmm_quota &&
	    pe->ac_pending[macid][ring] +
	    get_unaligned_le32(pe->tx.memory + RTL_AX_TX_NI_AC_PENDING +
			       (macid * 4 + ring) * 4) >= pe->wmm_quota) {
		ret = -ENOSPC;
		goto unmap;
	}
	id = find_first_zero_bit(pe->tx_pending, WFO_PE_TX_ENTRIES);
	req_used = wfo_tx_req_used(pe, false);
	if (id == WFO_PE_TX_ENTRIES || req_used == WFO_PE_TX_REQ_MASK) {
		wfo_tx_stop_for_credit(pe);
		pe->tx_full++;
		ret = -ENOSPC;
		goto unmap;
	}
	next = (pe->tx_producer_ring[ring] + 1) & WFO_PE_TX_MASK;

	request_flags = (encap ? tid :
			 ieee80211_is_ctl(header->frame_control) ? 0 :
			 le16_to_cpu(header->seq_ctrl) >> 4) |
			((u32)wfo_pe_tid_indicators[tid] << 12) |
			((u32)tinfo->no_ack << 13) |
			((u32)mcast << 14) |
			((u32)pe->checksum_enabled << 17) |
			((u32)encap << 18) |
			((u32)pe->peer_client[macid] << 23) |
			((u32)macid << 24);
	if (pe_sequence)
		request_flags = (request_flags & ~0xfffU) | tid | BIT(22);

	if (tinfo->sec_en && tinfo->has_hw_key) {
		key = ((u32)tinfo->sec_cam_idx << 16) |
		      ((u32)tinfo->sec_keyid << 24);
		if (tinfo->sec_pairwise_ccmp && data_frame && !mcast) {
			request_flags |= BIT(16);
		} else {
			u64 pn = (u64)tinfo->sec_seq[0] |
				 ((u64)tinfo->sec_seq[1] << 8) |
				 ((u64)tinfo->sec_seq[2] << 16) |
				 ((u64)tinfo->sec_seq[3] << 24) |
				 ((u64)tinfo->sec_seq[4] << 32) |
				 ((u64)tinfo->sec_seq[5] << 40);

			request_flags |= BIT(15);
			request[6] = lower_32_bits(pn);
			request[7] = upper_32_bits(pn);
		}
	}

	if (inline_head)
		rate_word |= (u32)original_header_bytes << 24;
	if (addresses + (encap || pe_sequence) > WFO_PE_TX_WP_ADDRESS_MAX) {
		request_flags |= RTL_AX_TX_REQ_SHORT_WD;
		use_short_wd = true;
	}
	segments = slot.mapping ? slot.mapping->dma_count : 1;

	request[0] = id;
	request[1] = ring | (pe->tx_producer_ring[ring] << 8) | (next << 20);
	request[2] = packet_bytes | (header_bytes << 16) | (segments << 24);
	request[3] = rate_word;
	request[4] = request_flags;
	request[5] = (tinfo->agg_en ?
		      (pe->peer_tx_ba[macid][tid] ?:
		       min_t(unsigned int, tinfo->ampdu_num + 1, 128)) : 0) |
		     ((u32)tinfo->ampdu_density << 8) | key |
		     (pe->peer_preload[macid] ? RTL_AX_TX_AGG_PRELOAD : 0);

	if (slot.mapping) {
		struct scatterlist *sg;
		unsigned int i;

		for_each_sg(slot.mapping->sg, sg, segments, i) {
			unsigned int word = rtl_ax_tx_req_dma_word(i);

			request[word] = lower_32_bits(sg_dma_address(sg));
			request[word + 1] = sg_dma_len(sg);
		}
		pe->tx_scatter_packets++;
		pe->tx_scatter_segments += segments;
	} else {
		request[8] = lower_32_bits(slot.dma);
		request[9] = skb->len;
	}

	if (original_header_bytes)
		memcpy(pe->tx_headers + id * 128, original_header,
		       original_header_bytes);

	if (encap && is_peer && !tid) {
		memcpy(pe->tx.memory + 0xd000 + macid * 32, request, 32);
		if (pe->peer_rates[macid] & BIT(31))
			put_unaligned_le32(pe->peer_rates[macid] & ~BIT(31),
					   pe->tx.memory + 0xd000 + macid * 32 + 12);
		if (!pe->peer_client[macid])
			memcpy(pe->tx.memory + 0xe400 + macid * 8,
			       skb->data, ETH_ALEN);
	}
	if (!encap && is_peer && !tid && pe_sequence && (request_flags & BIT(16)) &&
	    READ_ONCE(pe->peer_authorized[macid]) && tinfo->is_ap_vif &&
	    ieee80211_has_fromds(header->frame_control) &&
	    !ieee80211_has_tods(header->frame_control) &&
	    !tinfo->no_ack && !tinfo->no_ps_buffer && !tinfo->ps_response) {
		u32 peer[8] = {
			0, 0, 26U << 16,
			(pe->peer_rates[macid] & ~BIT(31)) | BIT(20),
			((u32)macid << 24) | BIT(18) | BIT(16) |
			((u32)pe->checksum_enabled << 17) |
			((u32)pe->peer_client[macid] << 23),
			(tinfo->agg_en ?
			 (pe->peer_tx_ba[macid][tid] ?:
			  min_t(unsigned int, tinfo->ampdu_num + 1, 128)) : 0) |
			((u32)tinfo->ampdu_density << 8) | key |
			(pe->peer_preload[macid] ? RTL_AX_TX_AGG_PRELOAD : 0),
			0, 0
		};

		memcpy(pe->tx.memory + 0xd000 + macid * 32, peer, sizeof(peer));
		memcpy(pe->tx.memory + 0xe400 + macid * 8, header->addr1, ETH_ALEN);
		template_ready = true;
	}

	memcpy(pe->tx.memory + 0x4000 + pe->tx_producer * 128, request,
	       rtl_ax_tx_req_words(segments) * sizeof(*request));
	slot.id = id;
	slot.ring = ring;
	slot.pe_sequence = pe_sequence;
	slot.macid = macid;
	slot.tid = encap ? tid :
		   ieee80211_is_data_qos(header->frame_control) ?
		   tid : IEEE80211_NUM_TIDS;
	slot.encrypted = tinfo->sec_en && tinfo->has_hw_key;
	slot.key_index = slot.encrypted ? tinfo->sec_cam_idx : 0;
	slot.firmware_rate = !!(rate_word & BIT(20));
	slot.quota_counted = is_peer && data_frame && ring < 4;
	if (slot.quota_counted) {
		pe->ac_pending[macid][ring]++;
		put_unaligned_le32(pe->ac_pending[macid][ring],
				   pe->tx.memory + RTL_AX_TX_ARM_AC_PENDING +
				   (macid * 4 + ring) * 4);
	}
	pe->tx_slots[id] = slot;
	__set_bit(id, pe->tx_pending);
	if (is_peer && data_frame) {
		pe->peer_arm_tx_bytes[macid] += skb->len;
		pe->peer_arm_tx_pkts[macid] += data_packets;
	}
	pe->tx_linearized_packets += linearized;
	pe->tx_amsdu_packets += amsdu;
	pe->tx_short_wd_packets += use_short_wd;
	pe->tx_occupied++;
	if (pe->tx_occupied > pe->tx_max_occupied)
		pe->tx_max_occupied = pe->tx_occupied;
	pe->tx_producer_ring[ring] = next;
	pe->tx_submitted++;
	skb_tx_timestamp(skb);
	dma_wmb();
	pe->tx_producer = (pe->tx_producer + 1) & WFO_PE_TX_REQ_MASK;
	pe_tx_mb_write(pe, 32, pe->tx_producer);
	dma_wmb();
	if (pe->tx_occupied >= WFO_PE_TX_STOP ||
	    req_used + 1 >= WFO_PE_TX_REQ_STOP)
		wfo_tx_stop_for_credit(pe);
	spin_unlock_irqrestore(&pe->lock, flags);
	if (template_ready && is_peer && !READ_ONCE(pe->peer_offloaded[macid]))
		WRITE_ONCE(pe->peer_offloaded[macid], true);
	return 0;
unmap:
	spin_unlock_irqrestore(&pe->lock, flags);
	wfo_tx_unmap(pe, &slot);
	return ret;
}

static bool wfo_tx_take_credit_wake(struct wfo_pe *pe)
{
	return xchg(&pe->tx_credit_wake, false);
}

static bool wfo_tx_credit_wake_pending(const struct wfo_pe *pe)
{
	return READ_ONCE(pe->tx_credit_wake);
}

static bool wfo_txq_should_hold(void *wfo_ctx, u8 macid, u8 ac, u8 tid)
{
	struct wfo_pe *pe = wfo_ctx;

	return !tid && ac == WFO_AC_BE && pe->slot == 0 &&
	       READ_ONCE(pe->peer_is_sta[macid]) &&
	       READ_ONCE(pe->peer_bw[macid]) == RTL9617C_WFO_BW_160 &&
	       READ_ONCE(pe->peer_tx_ba[macid][0]);
}

static void wfo_tx_queues(struct tasklet_struct *tasklet)
{
	struct wfo_pe *pe = from_tasklet(pe, tasklet, tx_tasklet);
	unsigned int flags;
	bool flush_tail, rearm_tail = false;

	flags = atomic_fetch_andnot(WFO_PE_TXQ_RERUN | WFO_PE_TXQ_EXPEDITE |
				    WFO_PE_TXQ_FLUSH, &pe->txq_schedule);
	if (!READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active))
		goto complete;
	flush_tail = !(flags & WFO_PE_TXQ_EXPEDITE) ||
		     (flags & WFO_PE_TXQ_FLUSH);
	if (wfo_tx_take_credit_wake(pe) ||
	    (pe->tx_tail_deadline &&
	     ktime_compare(ktime_get(), pe->tx_tail_deadline) >= 0))
		flush_tail = true;
	if (flush_tail)
		pe->tx_tail_deadline = 0;

	pe->host_ops->drain_txqs(pe->host_ctx, flush_tail,
				 WFO_PE_HE160_TX_TAIL_BYTES,
				 wfo_txq_should_hold, pe, &rearm_tail);

	if (rearm_tail && !pe->tx_tail_deadline)
		pe->tx_tail_deadline = ktime_add_us(ktime_get(),
			READ_ONCE(pe->tx_batch_us) ?: WFO_PE_HE160_TX_BATCH_US);
	else if (!rearm_tail)
		pe->tx_tail_deadline = 0;
	if (rearm_tail && READ_ONCE(pe->running) &&
	    !(atomic_read(&pe->txq_schedule) &
	      (WFO_PE_TXQ_EXPEDITE | WFO_PE_TXQ_FLUSH)) &&
	    !hrtimer_active(&pe->tx_batch_timer)) {
		ktime_t remaining = ktime_sub(pe->tx_tail_deadline, ktime_get());

		if (remaining <= 0) {
			atomic_or(WFO_PE_TXQ_RERUN | WFO_PE_TXQ_EXPEDITE,
				  &pe->txq_schedule);
		} else {
			WRITE_ONCE(pe->tx_batch_cpu,
				   READ_ONCE(pe->traffic_peer) &&
				   READ_ONCE(pe->traffic[READ_ONCE(pe->traffic_peer)].mode) == 1 &&
				   cpu_online(WFO_PE_HE160_TX_BATCH_ALT_CPU) ?
				   WFO_PE_HE160_TX_BATCH_ALT_CPU :
				   WFO_PE_HE160_TX_BATCH_CPU);
			hrtimer_start(&pe->tx_batch_timer, remaining,
				      HRTIMER_MODE_REL_PINNED_SOFT);
		}
	}
complete:
	smp_mb__before_atomic();
	if ((atomic_fetch_andnot(WFO_PE_TXQ_OWNED, &pe->txq_schedule) &
	     WFO_PE_TXQ_RERUN) &&
	    READ_ONCE(pe->running) && READ_ONCE(pe->tx_active) &&
	    !READ_ONCE(pe->tx_queues_stopped) &&
	    !(atomic_fetch_or(WFO_PE_TXQ_OWNED, &pe->txq_schedule) &
	      WFO_PE_TXQ_OWNED))
		tasklet_schedule(&pe->tx_tasklet);
}

static void wfo_tx_batch_dispatch(struct work_struct *work)
{
	struct wfo_pe *pe = container_of(work, struct wfo_pe,
					 tx_batch_dispatch);

	if (READ_ONCE(pe->running) && READ_ONCE(pe->tx_active))
		tasklet_schedule(&pe->tx_tasklet);
}

static void wfo_tx_batch_kick(struct wfo_pe *pe)
{
	unsigned int cpu = READ_ONCE(pe->tx_batch_cpu);

	if (cpu >= nr_cpu_ids || !cpu_online(cpu))
		cpu = WFO_PE_HE160_TX_BATCH_CPU;
	if (smp_processor_id() == cpu || !cpu_online(cpu))
		tasklet_schedule(&pe->tx_tasklet);
	else
		queue_work_on(cpu, system_bh_highpri_wq,
			      &pe->tx_batch_dispatch);
}

static enum hrtimer_restart wfo_tx_batch_timer(struct hrtimer *timer)
{
	struct wfo_pe *pe = container_of(timer, struct wfo_pe, tx_batch_timer);

	if (READ_ONCE(pe->running) && READ_ONCE(pe->tx_active))
		wfo_tx_batch_kick(pe);
	return HRTIMER_NORESTART;
}

static bool wfo_wake_tx_queue(void *wfo_ctx, u8 macid, u8 ac, u8 tid,
			      bool is_ap, unsigned long depth_frames)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned int request = WFO_PE_TXQ_OWNED | WFO_PE_TXQ_RERUN;
	bool batchable;

	if (!pe || !READ_ONCE(pe->running) || !READ_ONCE(pe->tx_active))
		return false;

	batchable = macid && macid < RTL9617C_WFO_MAX_MACIDS && !tid &&
		    ac == WFO_AC_BE && is_ap && pe->slot == 0 &&
		    READ_ONCE(pe->peer_is_sta[macid]) &&
		    READ_ONCE(pe->peer_bw[macid]) == RTL9617C_WFO_BW_160 &&
		    READ_ONCE(pe->peer_tx_ba[macid][0]);
	if (!batchable)
		request |= WFO_PE_TXQ_EXPEDITE | WFO_PE_TXQ_FLUSH;
	else if (depth_frames >= (READ_ONCE(pe->tx_batch_frames) ?:
				  WFO_PE_HE160_TX_BATCH_FRAMES))
		request |= WFO_PE_TXQ_EXPEDITE;

	if (!(atomic_fetch_or(request, &pe->txq_schedule) & WFO_PE_TXQ_OWNED)) {
		if (batchable) {
			unsigned int cpu = WFO_PE_HE160_TX_BATCH_CPU;
			unsigned int batch_us = READ_ONCE(pe->tx_batch_us) ?:
						WFO_PE_HE160_TX_BATCH_US;

			if (READ_ONCE(pe->traffic_peer) == macid &&
			    READ_ONCE(pe->traffic[macid].mode) == 1 &&
			    cpu_online(WFO_PE_HE160_TX_BATCH_ALT_CPU))
				cpu = WFO_PE_HE160_TX_BATCH_ALT_CPU;
			WRITE_ONCE(pe->tx_batch_cpu, cpu);
			if (wfo_tx_take_credit_wake(pe) ||
			    (atomic_read(&pe->txq_schedule) & WFO_PE_TXQ_EXPEDITE)) {
				wfo_tx_batch_kick(pe);
				return true;
			}
			hrtimer_start(&pe->tx_batch_timer,
				      ns_to_ktime(batch_us * NSEC_PER_USEC),
				      HRTIMER_MODE_REL_PINNED_SOFT);
			smp_mb();
		} else {
			tasklet_schedule(&pe->tx_tasklet);
			return true;
		}
	}
	if (((atomic_read(&pe->txq_schedule) & WFO_PE_TXQ_EXPEDITE) ||
	     wfo_tx_credit_wake_pending(pe)) &&
	    hrtimer_try_to_cancel(&pe->tx_batch_timer) > 0)
		wfo_tx_batch_kick(pe);
	return true;
}

static int wfo_rx_poll(void *wfo_ctx, int budget)
{
	struct wfo_pe *pe = wfo_ctx;

	if (pe && READ_ONCE(pe->attached) && READ_ONCE(pe->rx_owned))
		wfo_pe_wake(pe);
	return 0;
}

static void wfo_rate_report(void *wfo_ctx, u8 macid, u16 hw_rate, bool is_eht,
			    const struct rtl9617c_wfo_sta_caps *caps)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;
	u32 rate, rate_caps;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS || is_eht || !caps)
		return;
	pe->peer_ra_rate[macid] = hw_rate & 0x1ff;
	wfo_rate_caps_from_sta(pe, caps, &rate, &rate_caps);

	spin_lock_irqsave(&pe->lock, flags);
	pe->peer_bw[macid] = caps->bw;
	pe->peer_rates[macid] = rate | BIT(31);
	put_unaligned_le32(rate, pe->tx.memory + 0xd000 + macid * 32 + 12);
	put_unaligned_le32(rate_caps, pe->tx.memory + 0xe200 + macid * 4);
	dma_wmb();
	spin_unlock_irqrestore(&pe->lock, flags);
}

static void wfo_ba_update_cmac(struct wfo_pe *pe, unsigned int macid)
{
	unsigned int tid, max_agg = 0;
	u16 tid0 = pe->peer_tx_ba[macid][0];
	bool short_wd = READ_ONCE(pe->peer_short_wd[macid]) && tid0;
	u32 w1 = 0, m1 = 0, w3 = 0, m3 = 0, w4 = 0;

	if (short_wd) {
		for (tid = 1; tid < 8; tid++)
			if (pe->peer_tx_ba[macid][tid])
				tid0 = min(tid0, pe->peer_tx_ba[macid][tid]);
		max_agg = tid0;
		m1 = GENMASK(26, 25);
		w3 = BIT(7);
		m3 = BIT(7);
		w4 = ((tid0 - 1) & 0xff) | (tid0 > 64 ? BIT(8) : 0);
	} else {
		for (tid = 0; tid < 8; tid++)
			if (pe->peer_tx_ba[macid][tid] > max_agg)
				max_agg = pe->peer_tx_ba[macid][tid];
		if (READ_ONCE(pe->peer_short_wd[macid]))
			m3 = BIT(7);
		if (max_agg)
			w4 = (max_agg > 1 ? min_t(unsigned int, max_agg - 2, 255) : 0) |
			     (max_agg > 64 ? BIT(8) : 0);
	}
	pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid, w1, m1, 0, 0,
					w3, m3, w4, 0x3ff, 0, 0);
}

static int wfo_peer_ssn(void *wfo_ctx, u8 macid, u16 tid)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe || !READ_ONCE(pe->tx_active) || !pe->tx.memory ||
	    !macid || macid >= RTL9617C_WFO_MAX_MACIDS ||
	    !pe->peer_is_sta[macid] || tid >= 8)
		return -1;
	return get_unaligned_le32(pe->tx.memory + 0x10000 +
				  (macid * 8 + tid) * 4) & 0xfff;
}

static bool wfo_can_aggregate_in_amsdu(void *wfo_ctx, u8 macid, u8 subframes,
				       u8 segments, u16 total_len, u8 tid,
				       bool has_tx_flags, bool is_ap_vif,
				       bool smps_dynamic)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe || !READ_ONCE(pe->tx_active))
		return true;
	if (has_tx_flags || subframes > RTL_AX_AMSDU_MAX_SUBFRAMES)
		return false;
	if (pe->chip != RTL9617C_WFO_CHIP_8852C)
		return true;
	if (segments < WFO_PE_TX_WP_ADDRESS_MAX)
		return true;
	if (!is_ap_vif || total_len <= 2300 || tid ||
	    !macid || macid >= RTL9617C_WFO_MAX_MACIDS)
		return false;
	return READ_ONCE(pe->peer_short_wd[macid]) &&
	       READ_ONCE(pe->peer_tx_ba[macid][0]) && !smps_dynamic;
}

static void wfo_ba_session(void *wfo_ctx, u8 macid,
			   enum rtl9617c_wfo_ba_action action, u16 tid,
			   u16 buf_size)
{
	struct wfo_pe *pe = wfo_ctx;
	u16 agg;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	switch (action) {
	case RTL9617C_WFO_BA_TX_OPERATIONAL:
		if (tid >= 8)
			break;
		agg = clamp_t(u16, buf_size ?: 64, 1, 128);
		wfo_write8_clr(pe, 0xc604, 7);
		wfo_write32_mask(pe, 0xc610, 0xff0000ff, 0xa000007f);
		pe->peer_tx_ba[macid][tid] = agg;
		if (pe->tx.memory) {
			put_unaligned_le32(agg, pe->tx.memory + 0x12000 +
					   (macid * 8 + tid) * 4);
			dma_wmb();
			wfo_ba_update_cmac(pe, macid);
		}
		break;
	case RTL9617C_WFO_BA_TX_STOP:
		if (tid >= 8)
			break;
		pe->peer_tx_ba[macid][tid] = 0;
		if (pe->tx.memory) {
			put_unaligned_le32(0, pe->tx.memory + 0x12000 +
					   (macid * 8 + tid) * 4);
			dma_wmb();
			wfo_ba_update_cmac(pe, macid);
		}
		break;
	case RTL9617C_WFO_BA_RX_START:
		if (tid >= 16)
			break;
		if (!tid)
			pe->peer_rx_ba0[macid] = buf_size;
		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(buf_size,
					   pe->uplink_states +
					   (macid * 16 + tid) * 32 + 28);
			dma_wmb();
		}
		mutex_unlock(&pe->uplink_lock);
		break;
	case RTL9617C_WFO_BA_RX_STOP:
		if (tid >= 16)
			break;
		if (!tid)
			pe->peer_rx_ba0[macid] = 0;
		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(0,
					   pe->uplink_states +
					   (macid * 16 + tid) * 32 + 28);
			dma_wmb();
		}
		mutex_unlock(&pe->uplink_lock);
		break;
	default:
		break;
	}
}

static void wfo_key(void *wfo_ctx, u8 macid, u8 keyidx, u8 hw_key_idx, u64 tx_pn,
		    bool pairwise_ccmp, bool added)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned int tid;

	if (!pe || !READ_ONCE(pe->tx_active) || !pairwise_ccmp ||
	    !macid || macid >= RTL9617C_WFO_MAX_MACIDS)
		return;

	mutex_lock(&pe->uplink_lock);
	if (pe->uplink_states) {
		put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
		put_unaligned_le32(0, pe->uplink_states + 0x10200 + macid * 4);
		dma_wmb();
	}
	pe->peer_has_key[macid] = added;
	pe->peer_keyidx[macid] = added ? keyidx : 0;
	pe->uplink_pending_tids[macid] = 0;
	if (added && pe->uplink_states) {
		for (tid = 0; tid < 16; tid++)
			memset(pe->uplink_states + (macid * 16 + tid) * 32, 0, 28);
		memset(pe->uplink_seen[macid], 0, sizeof(pe->uplink_seen[macid]));
		wfo_uplink_activate_peer_locked(pe, macid);
	}
	mutex_unlock(&pe->uplink_lock);

	if (added) {
		u32 peer_key = ((u32)hw_key_idx << 16) | ((u32)keyidx << 24);
		u32 w4 = ((u32)macid << 24) | BIT(18) | BIT(16) |
			 ((u32)pe->checksum_enabled << 17) |
			 ((u32)pe->peer_client[macid] << 23);

		pe->peer_key_word[macid] = peer_key;
		put_unaligned_le32(w4, pe->tx.memory + 0xd000 + macid * 32 + 16);
		wfo_write_peer_w5(pe, macid);
		pe->host_ops->send_h2c_dctl_key_pn(pe->host_ctx, macid, keyidx,
						   tx_pn);
	} else {
		pe->peer_key_word[macid] = 0;
		wfo_write_peer_w5(pe, macid);
	}
}

static void wfo_sta_add(void *wfo_ctx, const struct rtl9617c_wfo_sta_caps *caps)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned int macid = caps->macid;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	wfo_peer_tables_clear(pe, macid);
	pe->peer_is_sta[macid] = true;
	pe->peer_qos[macid] = caps->wme;
	pe->peer_client[macid] = caps->iftype == RTL9617C_WFO_IFTYPE_STA;
	ether_addr_copy(pe->peer_addr[macid], caps->addr);
	ether_addr_copy(pe->peer_bssid[macid], caps->bssid);
	pe->peer_netdev[macid] = caps->netdev;

	put_unaligned_le32(WFO_PE_PS_TIMEOUT_SEC,
			   pe->tx.memory + RTL_AX_NI_PS_TIMEOUT + macid * 4);
	put_unaligned_le32((caps->wme ? 26U : 24U) << 16,
			   pe->tx.memory + 0xd000 + macid * 32 + 8);
	memcpy(pe->tx.memory + 0xe400 + macid * 8, caps->addr, ETH_ALEN);
	memcpy(pe->tx.memory + RTL_AX_TX_PEER_BSSID + macid * 8,
	       caps->bssid, ETH_ALEN);
	put_unaligned_le32(((u32)macid << 24) | BIT(18) |
			   ((u32)pe->checksum_enabled << 17) |
			   ((u32)pe->peer_client[macid] << 23),
			   pe->tx.memory + 0xd000 + macid * 32 + 16);
	dma_wmb();
}

static void wfo_sta_remove(void *wfo_ctx, u8 macid)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	mutex_lock(&pe->state_lock);
	if (!READ_ONCE(pe->tx_active)) {
		mutex_unlock(&pe->state_lock);
		return;
	}
	wfo_bfee_set_peer(pe, macid, (struct wfo_pe_bfee_params){});
	wfo_route_peer(pe, macid, false);
	if (test_and_clear_bit(macid, pe->preload_peers)) {
		bool had_swd = READ_ONCE(pe->peer_short_wd[macid]);

		pe->peer_preload[macid] = false;
		WRITE_ONCE(pe->peer_short_wd[macid], false);
		wfo_write_peer_w5(pe, macid);
		pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
						0, had_swd ? 0xf0000000U : 0,
						0, had_swd ? 0x1ffU : 0,
						0, BIT(15) | (had_swd ? BIT(7) : 0),
						0, 0,
						0, had_swd ? BIT(14) : 0);
	}
	mutex_lock(&pe->uplink_lock);
	if (pe->uplink_states) {
		put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
		put_unaligned_le32(0, pe->uplink_states + 0x10200 + macid * 4);
		dma_wmb();
	}
	pe->peer_has_key[macid] = false;
	pe->peer_keyidx[macid] = 0;
	pe->uplink_trigger_tids[macid] = 0;
	pe->uplink_pending_tids[macid] = 0;
	mutex_unlock(&pe->uplink_lock);
	wfo_peer_tables_clear(pe, macid);
	mutex_unlock(&pe->state_lock);
}

static void wfo_sta_assoc(void *wfo_ctx,
			  const struct rtl9617c_wfo_sta_caps *caps,
			  bool associated)
{
	static const u8 queue_mask[8] = { 8, 4, 4, 8, 2, 2, 1, 1 };
	struct wfo_pe *pe = wfo_ctx;
	unsigned int macid = caps->macid;
	u8 trigger_tids = 0;
	unsigned int tid;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;
	WRITE_ONCE(pe->peer_authorized[macid], associated);
	if (associated) {
		struct wfo_pe_traffic_peer *traffic = &pe->traffic[macid];
		struct wfo_pe_vif_slot *vslot;
		unsigned long flags;
		u32 rate, rate_caps, policy;
		int wid;

		pe->peer_is_sta[macid] = true;
		pe->peer_client[macid] = caps->iftype == RTL9617C_WFO_IFTYPE_STA;
		pe->peer_qos[macid] = caps->wme;
		pe->peer_ampdu_density[macid] = caps->ampdu_density;
		ether_addr_copy(pe->peer_addr[macid], caps->addr);
		ether_addr_copy(pe->peer_bssid[macid], caps->bssid);
		pe->peer_netdev[macid] = caps->netdev;

		vslot = wfo_vif_upsert(pe, caps->iftype,
				       caps->iftype == RTL9617C_WFO_IFTYPE_STA ?
				       (int)macid : -1,
				       caps->bssid, caps->netdev);
		wid = vslot ? (int)vslot->wifi_id : wfo_ni_wifi_id(pe, caps->netdev);
		pe->peer_wifi_id[macid] = wid > 0 ? wid : 0;

		put_unaligned_le32(WFO_PE_PS_TIMEOUT_SEC,
				   pe->tx.memory + RTL_AX_NI_PS_TIMEOUT + macid * 4);
		put_unaligned_le32((caps->wme ? 26U : 24U) << 16,
				   pe->tx.memory + 0xd000 + macid * 32 + 8);
		memcpy(pe->tx.memory + 0xe400 + macid * 8, caps->addr, ETH_ALEN);
		memcpy(pe->tx.memory + RTL_AX_TX_PEER_BSSID + macid * 8,
		       caps->bssid, ETH_ALEN);

		wfo_rate_caps_from_sta(pe, caps, &rate, &rate_caps);
		spin_lock_irqsave(&pe->lock, flags);
		pe->peer_bw[macid] = caps->bw;
		pe->peer_rates[macid] = rate | BIT(31);
		put_unaligned_le32(rate, pe->tx.memory + 0xd000 + macid * 32 + 12);
		put_unaligned_le32(rate_caps, pe->tx.memory + 0xe200 + macid * 4);
		dma_wmb();
		spin_unlock_irqrestore(&pe->lock, flags);

		if (caps->iftype == RTL9617C_WFO_IFTYPE_AP &&
		    pe->chip == RTL9617C_WFO_CHIP_8852C &&
		    !test_bit(macid, pe->preload_peers) &&
		    bitmap_weight(pe->preload_peers, RTL9617C_WFO_MAX_MACIDS) < WFO_PE_PRELOAD_MAX) {
			bool swd = !pe->checksum_enabled && caps->has_he &&
				   caps->ldpc;
			u32 density = pe->peer_ampdu_density[macid] & 7;

			set_bit(macid, pe->preload_peers);
			if (!pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
							     swd ? (density << 28) : 0,
							     swd ? (0xf0000000U | GENMASK(26, 25)) : 0,
							     swd ? 0x180U : 0,
							     swd ? 0x1ffU : 0,
							     BIT(15), BIT(15) | (swd ? BIT(7) : 0),
							     0, 0,
							     swd ? BIT(14) : 0,
							     swd ? BIT(14) : 0)) {
				pe->peer_preload[macid] = true;
				WRITE_ONCE(pe->peer_short_wd[macid], swd);
			} else {
				clear_bit(macid, pe->preload_peers);
			}
		}
		wfo_write_peer_w5(pe, macid);
		wfo_bfee_set_peer(pe, macid, wfo_bfee_params_from_caps(pe, caps));

		memset(traffic, 0, sizeof(*traffic));
		traffic->band5g = pe->slot == 0;
		traffic->he = caps->has_he;
		traffic->vht = caps->has_vht;
		traffic->bandwidth = caps->bw;
		traffic->nss = caps->rx_nss;
		traffic->max_bytes = rate_caps >> 18;
		traffic->max_num = traffic->max_bytes > 7433 ? 7 :
				   traffic->max_bytes > 3793 ? 4 : 2;
		traffic->amsdu_num = traffic->max_num;
		traffic->amsdu_bytes = traffic->max_bytes;
		pe->host_ops->set_sta_rc_amsdu(pe->host_ctx, caps->addr,
					       caps->bssid,
					       traffic->amsdu_num ? traffic->amsdu_bytes : 1);
		traffic->tx_seen = pe->peer_arm_tx_bytes[macid] +
				   get_unaligned_le32(pe->tx.memory +
						      RTL_AX_TX_PEER_STATS + macid * 8);
		traffic->packets_seen = pe->peer_arm_tx_pkts[macid] +
					get_unaligned_le32(pe->tx.memory +
							   RTL_AX_TX_PEER_STATS + macid * 8 + 4);
		traffic->rx_seen = pe->peer_arm_rx_bytes[macid] +
				   (pe->rx.memory ?
				    get_unaligned_le32(pe->rx.memory +
						       RTL_AX_RX_PEER_BYTES + macid * 4) : 0);
		traffic->sample_ns = ktime_get_ns();
		policy = rtl_ax_amsdu_queue_policy(traffic->amsdu_bytes,
						   traffic->amsdu_num,
						   traffic->bandwidth,
						   traffic->band5g,
						   0, 0, caps->max_amsdu_subframes);
		put_unaligned_le32(policy, pe->tx.memory +
					   RTL_AX_TX_PEER_AMSDU + macid * 4);
		dma_wmb();

		for (tid = 0; tid < 8; tid++)
			if (caps->uapsd_queues & queue_mask[tid])
				trigger_tids |= BIT(tid);
		if (pe->ni_active && !pe->uplink_armed)
			wfo_uplink_arm(pe);
		mutex_lock(&pe->uplink_lock);
		pe->uplink_trigger_tids[macid] = trigger_tids;
		wfo_uplink_activate_peer_locked(pe, macid);
		mutex_unlock(&pe->uplink_lock);
		if (pe->ni_active && pe->peer_wifi_id[macid]) {
			put_unaligned_le32(1, pe->tx.memory + 0x11a00 + macid * 4);
			dma_wmb();
			wfo_route_peer(pe, macid, true);
		}
	} else {
		put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
		dma_wmb();
		wfo_bfee_set_peer(pe, macid, (struct wfo_pe_bfee_params){});
		wfo_route_peer(pe, macid, false);
		if (test_and_clear_bit(macid, pe->preload_peers)) {
			bool had_swd = READ_ONCE(pe->peer_short_wd[macid]);

			pe->peer_preload[macid] = false;
			WRITE_ONCE(pe->peer_short_wd[macid], false);
			wfo_write_peer_w5(pe, macid);
			pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
							0, had_swd ? 0xf0000000U : 0,
							0, had_swd ? 0x1ffU : 0,
							0, BIT(15) | (had_swd ? BIT(7) : 0),
							0, 0,
							0, had_swd ? BIT(14) : 0);
		}
		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
			dma_wmb();
		}
		mutex_unlock(&pe->uplink_lock);
	}
}

static void wfo_sta_notify(void *wfo_ctx, u8 macid, bool asleep)
{
	struct wfo_pe *pe = wfo_ctx;
	unsigned long flags;

	if (!pe || !READ_ONCE(pe->tx_active) || !macid ||
	    macid >= RTL9617C_WFO_MAX_MACIDS)
		return;

	spin_lock_irqsave(&pe->lock, flags);
	WRITE_ONCE(pe->peer_asleep[macid], asleep);
	if (READ_ONCE(pe->tx_active)) {
		u8 *ps = pe->tx.memory + 0xe800 + macid * 16;
		u8 *ver = pe->tx.memory + RTL_AX_NI_PS_VERSION + macid * 4;

		if (!asleep) {
			put_unaligned_le32(get_unaligned_le32(ver) + 1, ver);
			dma_wmb();
			put_unaligned_le32(0, ps + 12);
		}
		put_unaligned_le32(asleep ? 1 : 0, ps);
		dma_wmb();
		if (!asleep)
			put_unaligned_le32(get_unaligned_le32(ver) + 1, ver);
	}
	spin_unlock_irqrestore(&pe->lock, flags);
	WRITE_ONCE(pe->route_tim[macid], U16_MAX);
	if (READ_ONCE(pe->peer_authorized[macid]) && READ_ONCE(pe->running))
		schedule_work(&pe->ps_work);
}

static void wfo_vif_up(void *wfo_ctx, const struct rtl9617c_wfo_vif_info *vif)
{
	struct wfo_pe *pe = wfo_ctx;
	struct wfo_pe_vif_slot *vslot;
	unsigned int macid;

	if (!pe || !READ_ONCE(pe->tx_active) || !vif)
		return;

	vslot = wfo_vif_upsert(pe, vif->iftype, vif->mac_id, vif->addr,
			       vif->netdev);
	if (vif->iftype == RTL9617C_WFO_IFTYPE_AP) {
		if (!vif->mac_id ||
		    is_zero_ether_addr(pe->tx.memory + PE_PROBE_MAILBOX + 64))
			memcpy(pe->tx.memory + PE_PROBE_MAILBOX + 64,
			       vif->addr, ETH_ALEN);
		if (vif->mac_id < RTL9617C_WFO_MAX_MACIDS &&
		    !pe->peer_is_sta[vif->mac_id])
			memcpy(pe->tx.memory + RTL_AX_TX_PEER_BSSID + vif->mac_id * 8,
			       vif->addr, ETH_ALEN);
	}
	dma_wmb();

	if (pe->ni_active && vslot && vslot->wifi_id) {
		if (!pe->uplink_armed || !pe->uplink_default_wifi_id)
			wfo_uplink_arm(pe);
		/* Refresh any already-authorized peers bound to this VIF */
		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
			if (!pe->peer_authorized[macid])
				continue;
			if (pe->peer_netdev[macid] != vslot->netdev &&
			    !ether_addr_equal(pe->peer_bssid[macid], vif->addr))
				continue;
			pe->peer_wifi_id[macid] = vslot->wifi_id;
			memcpy(pe->tx.memory + RTL_AX_TX_PEER_BSSID + macid * 8,
			       vif->addr, ETH_ALEN);
			put_unaligned_le32(1, pe->tx.memory + 0x11a00 + macid * 4);
			dma_wmb();
			mutex_lock(&pe->uplink_lock);
			wfo_uplink_activate_peer_locked(pe, macid);
			mutex_unlock(&pe->uplink_lock);
			wfo_route_peer(pe, macid, true);
		}
	}
}

static void wfo_vif_down(void *wfo_ctx,
			 const struct rtl9617c_wfo_vif_info *vif)
{
	struct wfo_pe *pe = wfo_ctx;
	struct wfo_pe_vif_slot *vslot;
	unsigned int macid;

	if (!pe || !vif)
		return;

	mutex_lock(&pe->state_lock);
	for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
		bool match = vif->netdev ?
			     (pe->peer_netdev[macid] == vif->netdev) :
			     (!is_zero_ether_addr(vif->addr) &&
			      ether_addr_equal(pe->peer_bssid[macid], vif->addr));
		if (!match)
			continue;
		if (pe->peer_authorized[macid] ||
		    (pe->tx.memory &&
		     get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4)))
			wfo_route_peer(pe, macid, false);
		if (pe->tx.memory) {
			put_unaligned_le32(0, pe->tx.memory + 0x11a00 + macid * 4);
			dma_wmb();
		}
		mutex_lock(&pe->uplink_lock);
		if (pe->uplink_states) {
			put_unaligned_le32(0, pe->uplink_states + 0x10000 + macid * 4);
			dma_wmb();
		}
		pe->peer_wifi_id[macid] = 0;
		pe->peer_netdev[macid] = NULL;
		mutex_unlock(&pe->uplink_lock);
	}

	if (pe->tx.memory && vif->mac_id < RTL9617C_WFO_MAX_MACIDS &&
	    !pe->peer_is_sta[vif->mac_id]) {
		memset(pe->tx.memory + RTL_AX_TX_PEER_BSSID + vif->mac_id * 8,
		       0, 8);
		dma_wmb();
	}

	vslot = wfo_vif_find(pe, vif->netdev, vif->addr);
	if (vslot) {
		if (vslot->netdev)
			dev_put(vslot->netdev);
		memset(vslot, 0, sizeof(*vslot));
	}
	wfo_vif_refresh_default(pe);
	if (pe->tx.memory && vif->iftype == RTL9617C_WFO_IFTYPE_AP &&
	    ether_addr_equal(pe->tx.memory + PE_PROBE_MAILBOX + 64,
			     vif->addr)) {
		struct wfo_pe_vif_slot *primary = wfo_vif_select_primary(pe);

		if (primary && primary->iftype == RTL9617C_WFO_IFTYPE_AP)
			memcpy(pe->tx.memory + PE_PROBE_MAILBOX + 64,
			       primary->addr, ETH_ALEN);
		else
			eth_zero_addr(pe->tx.memory + PE_PROBE_MAILBOX + 64);
		dma_wmb();
	}
	mutex_unlock(&pe->state_lock);
}

static void wfo_cleanup(struct wfo_pe *pe, bool restore_host, bool freeing_radio)
{
	DECLARE_BITMAP(preload_save, RTL9617C_WFO_MAX_MACIDS);
	DECLARE_BITMAP(swd_save, RTL9617C_WFO_MAX_MACIDS);
	unsigned long flags;
	unsigned int macid;
	u32 last;
	int ret, rx_stop_err, tx_stop_err = 0;
	bool rx_dma_safe, tx_dma_safe;

	mutex_lock(&pe->state_lock);
	pe->host_ops->quiesce_irq_napi(pe->host_ctx);

	WRITE_ONCE(pe->attached, false);
	spin_lock_irqsave(&pe->lock, flags);
	WRITE_ONCE(pe->running, false);
	spin_unlock_irqrestore(&pe->lock, flags);
	wfo_sync_host_state(pe);

	cancel_delayed_work_sync(&pe->traffic_work);
	cancel_delayed_work_sync(&pe->credit_poll);
	/* Kill tx_tasklet before cancelling tx_batch_timer so a running
	 * tasklet cannot re-arm the timer, then kill again after dispatch.
	 */
	tasklet_kill(&pe->tx_tasklet);
	hrtimer_cancel(&pe->tx_batch_timer);
	cancel_work_sync(&pe->tx_batch_dispatch);
	tasklet_kill(&pe->tx_tasklet);
	atomic_set(&pe->txq_schedule, 0);
	pe->tx_tail_deadline = 0;

	if (READ_ONCE(pe->tx_active))
		wfo_tx_pause(pe);

	wfo_dma_pause(pe);
	ret = read_poll_timeout(wfo_read32, last,
				!(last & (GENMASK(11, 8) | BIT(16) | BIT(17))),
				10, 100000, false, pe, R_AX_HAXI_DMA_BUSY1);
	if (ret) {
		dev_warn(pe->host_dma_dev,
			 "wfo radio%u TX DMA pause timed out (busy1=0x%08x)\n",
			 pe->slot, last);
		usleep_range(1000, 2000);
	}
	ret = read_poll_timeout(wfo_read32, last, !(last & 3),
				10, 100000, false, pe, R_AX_HAXI_DMA_BUSY3);
	if (ret) {
		dev_warn(pe->host_dma_dev,
			 "wfo radio%u RX DMA pause timed out (busy3=0x%08x)\n",
			 pe->slot, last);
		usleep_range(1000, 2000);
	}

	/* Stop both PE0 (RX) and PE1 (TX) and detach shared IRQs before
	 * cancelling deferred work or releasing any SKBs / DMA buffers.
	 * Also stop slots left attached by a timed-out pe_probe_start().
	 */
	rx_stop_err = wfo_rx_context_stop(pe);
	if (!rx_stop_err && READ_ONCE(pe->rx.attached))
		rx_stop_err = pe_probe_stop(&pe->rx);
	if (READ_ONCE(pe->tx_active)) {
		WRITE_ONCE(pe->tx_active, false);
		wfo_sync_host_state(pe);
		tx_stop_err = pe_probe_stop(&pe->tx);
	} else if (READ_ONCE(pe->tx.attached)) {
		tx_stop_err = pe_probe_stop(&pe->tx);
	}
	wfo_event_release(pe);
	cancel_delayed_work_sync(&pe->work);
	cancel_work_sync(&pe->ps_work);

	if (pe->tx.memory) {
		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++)
			if (pe->peer_authorized[macid] ||
			    get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4))
				wfo_route_peer(pe, macid, false);
	}
	wfo_vifs_release(pe);

	rx_dma_safe = (rx_stop_err == 0);
	tx_dma_safe = (tx_stop_err == 0);
	if (freeing_radio) {
		/* Halt PE core immediately if we are the last user while
		 * pe->dma_device is still alive, before releasing NI or
		 * secondary DMA buffers. */
		if (pe_probe_quiesce_for_free(&pe->rx))
			rx_dma_safe = true;
		if (pe_probe_quiesce_for_free(&pe->tx))
			tx_dma_safe = true;
	}

	/* Only release NI uplink coherent DMA once PE0/PE1 are confirmed stopped. */
	if (rx_dma_safe && tx_dma_safe) {
		wfo_ni_release(pe);
	} else if (pe->ni_active || pe->uplink_armed) {
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE still active (rx=%d tx=%d); retaining NI uplink DMA to avoid live DMA UAF\n",
			pe->slot, rx_stop_err, tx_stop_err);
		pe->ni_active = false;
		pe->uplink_armed = false;
		pe->uplink_default_wifi_id = 0;
	}

	if (tx_dma_safe) {
		wfo_tx_slots_release(pe);
		wfo_tx_dma_free(pe);
	} else {
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE1 TX stop failed (%d); retaining TX DMA buffers to avoid live DMA UAF\n",
			pe->slot, tx_stop_err);
		pe->tx_ring = NULL;
		pe->tx_pages = NULL;
		pe->tx_headers = NULL;
	}
	if (rx_dma_safe) {
		wfo_rx_buffers_free(pe);
	} else {
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE0 RX stop failed (%d); retaining RX DMA buffers to avoid live DMA UAF\n",
			pe->slot, rx_stop_err);
		pe->payloads = NULL;
		pe->rx_addresses = NULL;
		pe->rx_descriptors = NULL;
		pe->rpq_descriptors = NULL;
		pe->rpq_buffers = NULL;
	}
	if (pe->pe_forward) {
		if (rx_dma_safe && tx_dma_safe)
			dma_free_coherent(pe->dma_device, WFO_PE_FORWARD_BYTES,
					  pe->pe_forward, pe->pe_forward_dma);
		pe->pe_forward = NULL;
	}
	if (pe->uplink_states) {
		if (rx_dma_safe)
			dma_free_coherent(pe->dma_device, SZ_128K,
					  pe->uplink_states, pe->uplink_states_dma);
		pe->uplink_states = NULL;
	}
	pe->pool_initialized = false;
	pe->tx_producer = 0;
	pe->tx_consumer_cached = 0;
	pe->tx_occupied = 0;
	pe->tx_paused = false;
	pe->tx_queues_stopped = false;
	WRITE_ONCE(pe->tx_credit_wake, false);
	bitmap_copy(preload_save, pe->preload_peers, RTL9617C_WFO_MAX_MACIDS);
	bitmap_zero(swd_save, RTL9617C_WFO_MAX_MACIDS);
	for_each_set_bit(macid, preload_save, RTL9617C_WFO_MAX_MACIDS)
		if (READ_ONCE(pe->peer_short_wd[macid]))
			__set_bit(macid, swd_save);
	bitmap_zero(pe->tx_pending, WFO_PE_TX_ENTRIES);
	bitmap_zero(pe->preload_peers, RTL9617C_WFO_MAX_MACIDS);
	memset(pe->tx_producer_ring, 0, sizeof(pe->tx_producer_ring));
	memset(pe->tx_slots, 0, sizeof(pe->tx_slots));
	memset(pe->peer_is_sta, 0, sizeof(pe->peer_is_sta));
	memset(pe->peer_addr, 0, sizeof(pe->peer_addr));
	memset(pe->peer_bssid, 0, sizeof(pe->peer_bssid));
	memset(pe->peer_netdev, 0, sizeof(pe->peer_netdev));
	memset(pe->peer_wifi_id, 0, sizeof(pe->peer_wifi_id));
	memset(pe->peer_has_key, 0, sizeof(pe->peer_has_key));
	memset(pe->peer_keyidx, 0, sizeof(pe->peer_keyidx));
	memset(pe->peer_authorized, 0, sizeof(pe->peer_authorized));
	memset(pe->peer_asleep, 0, sizeof(pe->peer_asleep));
	memset(pe->peer_preload, 0, sizeof(pe->peer_preload));
	memset(pe->peer_short_wd, 0, sizeof(pe->peer_short_wd));
	memset(pe->peer_key_word, 0, sizeof(pe->peer_key_word));
	memset(pe->peer_ampdu_density, 0, sizeof(pe->peer_ampdu_density));
	memset(pe->peer_ra_rate, 0, sizeof(pe->peer_ra_rate));
	memset(pe->peer_tx_ba, 0, sizeof(pe->peer_tx_ba));
	memset(pe->peer_rx_ba0, 0, sizeof(pe->peer_rx_ba0));
	memset(pe->peer_arm_rx_bytes, 0, sizeof(pe->peer_arm_rx_bytes));
	memset(pe->peer_arm_tx_bytes, 0, sizeof(pe->peer_arm_tx_bytes));
	memset(pe->peer_arm_tx_pkts, 0, sizeof(pe->peer_arm_tx_pkts));
	memset(pe->bfee, 0, sizeof(pe->bfee));
	pe->bfee_active = false;
	memset(pe->traffic, 0, sizeof(pe->traffic));
	memset(&pe->traffic_wmm, 0, sizeof(pe->traffic_wmm));
	memset(pe->route_tim, 0, sizeof(pe->route_tim));
	pe->traffic_peer = 0;
	pe->traffic_busy = false;

	if (restore_host) {
		if (rx_dma_safe && tx_dma_safe) {
			pe->host_ops->restore_irq(pe->host_ctx);
			wfo_dma_resume(pe);
			for_each_set_bit(macid, preload_save, RTL9617C_WFO_MAX_MACIDS) {
				bool had_swd = test_bit(macid, swd_save);

				pe->host_ops->send_h2c_cmac_ext(pe->host_ctx, macid,
								0, had_swd ? 0xf0000000U : 0,
								0, had_swd ? 0x1ffU : 0,
								0, BIT(15) | (had_swd ? BIT(7) : 0),
								0, 0,
								0, had_swd ? BIT(14) : 0);
			}
			if (pe->edca_be_valid)
				wfo_write32(pe, WFO_PE_EDCA_BE_REG, pe->edca_be_saved);
		} else {
			dev_err(pe->host_dma_dev,
				"wfo radio%u PE still active (rx=%d tx=%d); skipping host PCIe DMA resume to avoid concurrent ring corruption\n",
				pe->slot, rx_stop_err, tx_stop_err);
		}
	}
	pe->host_ops->wake_queues(pe->host_ctx);
	mutex_unlock(&pe->state_lock);
}

static void *wfo_probe_radio(const struct rtl9617c_wfo_radio_info *info,
			     struct rtl9617c_wfo_hw_caps *hw_caps)
{
	struct wfo_pe *pe;
	bool is_5g;
	int ret;

	if (!rtw89_pe_enable)
		return ERR_PTR(-EOPNOTSUPP);
	if (!info || info->abi_version != RTL9617C_WFO_ABI_VERSION ||
	    !info->host_ops || !info->dev || info->slot >= 2)
		return ERR_PTR(-EINVAL);

	pe = kzalloc(sizeof(*pe), GFP_KERNEL);
	if (!pe)
		return ERR_PTR(-ENOMEM);
	pe->host_dma_dev = info->dev;
	pe->host_ops = info->host_ops;
	pe->host_ctx = info->host_ctx;
	pe->chip = info->chip;
	pe->is_ap_fw = info->is_ap_fw;
	pe->rfe_type = info->rfe_type;
	pe->hw_queues = info->hw_queues;
	pe->slot = info->slot;

	spin_lock_init(&pe->lock);
	mutex_init(&pe->state_lock);
	mutex_init(&pe->uplink_lock);
	init_waitqueue_head(&pe->wait);
	INIT_DELAYED_WORK(&pe->work, wfo_pe_work);
	INIT_DELAYED_WORK(&pe->credit_poll, wfo_tx_credit_poll);
	INIT_WORK(&pe->ps_work, wfo_ps_work);
	INIT_WORK(&pe->tx_batch_dispatch, wfo_tx_batch_dispatch);
	INIT_DELAYED_WORK(&pe->traffic_work, wfo_traffic_work);
	tasklet_setup(&pe->tx_tasklet, wfo_tx_queues);
	hrtimer_setup(&pe->tx_batch_timer, wfo_tx_batch_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL_PINNED_SOFT);
	pe->tx_batch_us = WFO_PE_HE160_TX_BATCH_US;
	pe->tx_batch_frames = WFO_PE_HE160_TX_BATCH_FRAMES;
	pe->tx_batch_cpu = WFO_PE_HE160_TX_BATCH_CPU;

	pe->tx_mappings = mempool_create_kmalloc_pool(WFO_PE_TX_ENTRIES +
						      num_possible_cpus(),
						      sizeof(struct wfo_pe_tx_mapping));
	if (!pe->tx_mappings) {
		kfree(pe);
		return ERR_PTR(-ENOMEM);
	}

	pe->ni_dev = wfo_ni_device();
	ret = pe_probe_alloc(&pe->tx, pe->slot, 1);
	if (ret)
		goto err;
	pe->dma_device = &pe->tx.device->dev;
	ret = pe_probe_alloc(&pe->rx, pe->slot, 0);
	if (ret)
		goto err;

	/* Program the PE ATU radio-BAR2 window from the actual PCI BAR.
	 * RTL9617C assumed slot0=0xa0400000 / slot1=0xb0400000, but boards
	 * with a second PCIe controller (e.g. RTL9607DM/TYFCA1) place the
	 * 2.4 GHz radio at 0xc0400000.  Using the hard-coded value makes the
	 * PE hang on its first BAR read.  BAR2 is 1 MiB aligned and mapped
	 * into ATU window 2 (slot 0) or 3 (slot 1). */
	if (info->dev && dev_is_pci(info->dev)) {
		struct pci_dev *pdev = to_pci_dev(info->dev);
		u64 bar2 = pci_resource_start(pdev, 2);

		if (bar2 && bar2 <= U32_MAX && IS_ALIGNED(bar2, SZ_1M)) {
			int tx_ret = pe_probe_set_bar(&pe->tx, (u32)bar2);
			int rx_ret = pe_probe_set_bar(&pe->rx, (u32)bar2);

			if (tx_ret || rx_ret) {
				dev_warn(pe->host_dma_dev,
					 "radio%u PE ATU BAR2 0x%08llx program failed (tx=%d rx=%d)\n",
					 pe->slot, bar2, tx_ret, rx_ret);
				ret = tx_ret ? tx_ret : rx_ret;
				goto err;
			}
			dev_info(pe->host_dma_dev,
				 "radio%u PE ATU BAR2 programmed from PCI: 0x%08llx\n",
				 pe->slot, bar2);
		} else {
			dev_warn(pe->host_dma_dev,
				 "radio%u invalid PCI BAR2 0x%08llx, using default ATU map\n",
				 pe->slot, bar2);
		}
	}

	if (hw_caps) {
		is_5g = pe->chip == RTL9617C_WFO_CHIP_8852C;
		hw_caps->rx_inline = true;
		hw_caps->tx_status_no_ampdu_len = true;
		hw_caps->tx_frag_list = true;
		hw_caps->netdev_sg = true;
		hw_caps->netdev_ip_csum = is_5g;
		hw_caps->max_tx_fragments = is_5g ?
					    WFO_PE_TX_MAX_DMA_SEGMENTS + 1 :
					    WFO_PE_TX_WP_ADDRESS_MAX - 1;
		hw_caps->max_rx_agg_subframes = is_5g ? 256 : 0;
		hw_caps->tx_sk_pacing_shift = is_5g ? 5 : 0;
	}

	dev_info(pe->host_dma_dev,
		 "RTL9617C PE WFO initialized for radio%u (ni=%s)\n",
		 pe->slot, pe->ni_dev ? dev_name(pe->ni_dev) : "none");
	return pe;
err:
	pe_probe_free(&pe->rx);
	pe_probe_free(&pe->tx);
	if (pe->ni_dev)
		put_device(pe->ni_dev);
	mempool_destroy(pe->tx_mappings);
	kfree(pe);
	return ERR_PTR(ret);
}

static void wfo_free_radio(void *wfo_ctx)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe)
		return;
	if (READ_ONCE(pe->attached)) {
		wfo_cleanup(pe, true, true);
	} else {
		pe_probe_quiesce_for_free(&pe->rx);
		pe_probe_quiesce_for_free(&pe->tx);
	}
	cancel_delayed_work_sync(&pe->traffic_work);
	cancel_delayed_work_sync(&pe->credit_poll);
	tasklet_kill(&pe->tx_tasklet);
	hrtimer_cancel(&pe->tx_batch_timer);
	cancel_work_sync(&pe->tx_batch_dispatch);
	tasklet_kill(&pe->tx_tasklet);
	cancel_delayed_work_sync(&pe->work);
	cancel_work_sync(&pe->ps_work);
	pe_probe_free(&pe->rx);
	pe_probe_free(&pe->tx);
	if (pe->ni_dev)
		put_device(pe->ni_dev);
	mempool_destroy(pe->tx_mappings);
	kfree(pe);
}

static int wfo_attach(void *wfo_ctx)
{
	struct wfo_pe *pe = wfo_ctx;
	bool hw_taken = false;
	int ret;

	if (!pe || READ_ONCE(pe->attached))
		return 0;
	if (READ_ONCE(pe->rx.attached) || READ_ONCE(pe->tx.attached)) {
		dev_err(pe->host_dma_dev,
			"wfo radio%u PE slot still attached after prior teardown failure; refusing re-attach\n",
			pe->slot);
		return -EBUSY;
	}

	ret = wfo_tx_dma_alloc(pe);
	if (ret)
		goto err_alloc;
	ret = wfo_rx_buffers_alloc(pe);
	if (ret)
		goto err_alloc;
	pe->pe_forward = dma_alloc_coherent(pe->dma_device,
					    WFO_PE_FORWARD_BYTES,
					    &pe->pe_forward_dma, GFP_KERNEL);
	if (!pe->pe_forward) {
		ret = -ENOMEM;
		goto err_alloc;
	}
	memset(pe->pe_forward, 0, WFO_PE_FORWARD_BYTES);
	pe->uplink_states = dma_alloc_coherent(pe->dma_device, SZ_128K,
					       &pe->uplink_states_dma,
					       GFP_KERNEL);
	if (!pe->uplink_states) {
		ret = -ENOMEM;
		goto err_alloc;
	}
	memset(pe->uplink_states, 0, SZ_128K);

	pe->host_ops->quiesce_irq_napi(pe->host_ctx);
	pe->scheduler_saved = wfo_read32(pe, R_AX_CTN_DRV_TXEN) & 0x3ffff;
	wfo_dma_pause(pe);

	hw_taken = true;
	ret = wfo_tx_hw_configure(pe);
	if (ret)
		goto err;
	ret = wfo_rx_configure(pe);
	if (ret)
		goto err;

	wfo_ni_prepare(pe);

	ret = wfo_tx_context_start(pe);
	if (ret)
		goto err;
	ret = wfo_event_prepare(pe);
	if (ret)
		goto err;
	ret = wfo_rx_context_start(pe);
	if (ret)
		goto err;

	if (pe->chip == RTL9617C_WFO_CHIP_8852C) {
		wfo_write32_mask(pe, R_AX_TXPKTCTL_B0_PRELD_CFG0,
				 B_AX_B0_PRELD_CAM_G1ENTNUM_MASK, 2);
		wfo_write32_mask(pe, R_AX_TXPKTCTL_B0_PRELD_CFG0,
				 B_AX_B0_PRELD_CAM_G0ENTNUM_MASK, 8);
		wfo_write32_mask(pe, 0xc33c, 0x7f, 0x3e);
		wfo_write32_mask(pe, 0xc340, 0xff000000, 0x6a);
		wfo_bfee_init(pe);
	} else {
		wfo_write32_mask(pe, 0xc33c, 0x7f, 0x40);
	}
	wfo_write16(pe, R_AX_AGG_LEN_HT_0, 0);
	wfo_write16(pe, 0xc674, 0);
	wfo_write16(pe, 0xc678, 0);
	wfo_write32_mask(pe, 0x9414, 0x00ff0000, 0x20);
	if (pe->is_ap_fw && pe->rfe_type >= 51) {
		wfo_write32_clr(pe, 0xd208, 0x00300000);
		wfo_write32_clr(pe, 0xd21c, 0x00040000);
	}

	wfo_dma_resume(pe);

	if (!pe->edca_be_valid) {
		pe->edca_be_saved = wfo_read32(pe, WFO_PE_EDCA_BE_REG);
		pe->edca_be_valid = true;
	}
	pe->traffic_wmm.sample_ns = ktime_get_ns();

	WRITE_ONCE(pe->running, true);
	WRITE_ONCE(pe->attached, true);
	wfo_sync_host_state(pe);

	pe->host_ops->restore_irq(pe->host_ctx);

	if (pe->host_ops->replay_state)
		pe->host_ops->replay_state(pe->host_ctx);

	wfo_tx_open(pe);
	wfo_rx_open(pe);
	wfo_pe_wake(pe);
	schedule_delayed_work(&pe->traffic_work, HZ);

	dev_info(pe->host_dma_dev,
		 "RTL9617C PE WFO attached radio%u (ni=%u cpu=%u eq=%u vp=%u wifi_id=%u)\n",
		 pe->slot, pe->ni_active, pe->ni_info.cpu, pe->ni_info.eq,
		 pe->ni_info.vp, pe->uplink_default_wifi_id);
	return 0;
err:
	dev_err(pe->host_dma_dev, "RTL9617C PE WFO attach failed on radio%u: %d\n",
		pe->slot, ret);
	wfo_cleanup(pe, !hw_taken, false);
	return ret;
err_alloc:
	dev_err(pe->host_dma_dev,
		"RTL9617C PE WFO DMA alloc failed on radio%u: %d\n",
		pe->slot, ret);
	wfo_tx_dma_free(pe);
	wfo_rx_buffers_free(pe);
	if (pe->pe_forward) {
		dma_free_coherent(pe->dma_device, WFO_PE_FORWARD_BYTES,
				  pe->pe_forward, pe->pe_forward_dma);
		pe->pe_forward = NULL;
	}
	if (pe->uplink_states) {
		dma_free_coherent(pe->dma_device, SZ_128K,
				  pe->uplink_states, pe->uplink_states_dma);
		pe->uplink_states = NULL;
	}
	return ret;
}

static void wfo_detach(void *wfo_ctx, bool restore_host)
{
	struct wfo_pe *pe = wfo_ctx;

	if (!pe || !READ_ONCE(pe->attached))
		return;
	wfo_cleanup(pe, restore_host, false);
}

static int wfo_status_show(void *wfo_ctx, struct seq_file *m)
{
	struct wfo_pe *pe = wfo_ctx;
	struct wfo_pe_vif_slot *primary_vif = NULL;
	unsigned int i, macid, vif_count = 0;

	if (!pe) {
		seq_printf(m, "pe_enable: %u (inactive)\n", rtw89_pe_enable);
		return 0;
	}
	mutex_lock(&pe->state_lock);
	primary_vif = wfo_vif_select_primary(pe);
	for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
		if (pe->vifs[i].valid)
			vif_count++;
	}
	seq_printf(m, "slot: %u attached=%u running=%u tx_active=%u rx_owned=%u\n",
		   pe->slot, READ_ONCE(pe->attached), READ_ONCE(pe->running),
		   READ_ONCE(pe->tx_active), READ_ONCE(pe->rx_owned));
	seq_printf(m, "ni: active=%u cpu=%u eq=%u vp=%u uplink_armed=%u wifi_id=%u route_dev=%s vifs=%u\n",
		   pe->ni_active, pe->ni_info.cpu, pe->ni_info.eq,
		   pe->ni_info.vp, pe->uplink_armed,
		   primary_vif ? primary_vif->wifi_id : pe->uplink_default_wifi_id,
		   (primary_vif && primary_vif->netdev) ? primary_vif->netdev->name : "none",
		   vif_count);
	seq_printf(m, "irqs: event=%llu fault=%llu\n",
		   wfo_event_irqs, wfo_fault_irqs);
	{
		unsigned int core;

		for (core = 0; core < 2; core++) {
			struct pe_probe_core_stats st;

			if (!pe_probe_get_core_stats(core, &st))
				seq_printf(m, "pe%u_util: util_permille=%u busy_ns=%u win_ns=%u uptime_ms=%u hb=%u prid=%08x\n",
					   core, st.util_permille,
					   st.busy_cycles, st.window_cycles,
					   st.uptime_ms, st.heartbeat,
					   st.cp0_prid);
		}
	}
	seq_printf(m, "tx: submitted=%llu completed=%llu occupied=%u full=%llu prod=%u ba_refreshes=%llu stops=%llu wakes=%llu\n",
		   pe->tx_submitted, pe->tx_completed, pe->tx_occupied,
		   pe->tx_full, pe->tx_producer, pe->ba_refreshes,
		   pe->tx_queue_stops, pe->tx_queue_wakes);
	seq_printf(m, "tx_sg: scatter=%llu segs=%llu amsdu=%llu lin=%llu short_wd=%llu batch_us=%u batch_fr=%u\n",
		   pe->tx_scatter_packets, pe->tx_scatter_segments,
		   pe->tx_amsdu_packets, pe->tx_linearized_packets,
		   pe->tx_short_wd_packets, READ_ONCE(pe->tx_batch_us),
		   READ_ONCE(pe->tx_batch_frames));
	seq_printf(m, "tx_rpt: s0=%llu s1=%llu s2=%llu s3=%llu s4=%llu s5=%llu pol=%llu max_occ=%u last_fail=%08x seq=%u\n",
		   pe->tx_status_count[0], pe->tx_status_count[1],
		   pe->tx_status_count[2], pe->tx_status_count[3],
		   pe->tx_status_count[4], pe->tx_status_count[5],
		   pe->tx_polluted, pe->tx_max_occupied,
		   pe->tx_last_fail_report, pe->tx_last_fail_seq);
	seq_printf(m, "rx: captured=%llu delivered=%llu malformed=%llu rdu=%u/%u\n",
		   pe->pe_captured, pe->pe_rx_delivered, pe->pe_rx_malformed,
		   pe->pe_rdu_seen[0], pe->pe_rdu_seen[1]);
	if (pe->tx.memory) {
		u32 rpq_trace = get_unaligned_le32(pe->tx.memory +
						   RTL_AX_RPQ_FAULT_TRACE);

		seq_printf(m, "pe1_tx_mb: magic=%08x cmd=%u ack=%u prod=%u cons=%u ni_en=%u ni_sent=%u ni_rec=%u ni_pend=%u fwd=%u/%u rpq=%u/%u\n",
			   pe_tx_mb_read(pe, 0), pe_tx_mb_read(pe, 12),
			   pe_tx_mb_read(pe, 16), pe_tx_mb_read(pe, 32),
			   pe_tx_mb_read(pe, 36), pe_tx_mb_read(pe, 96),
			   pe_tx_mb_read(pe, 112), pe_tx_mb_read(pe, 116),
			   pe_tx_mb_read(pe, 120), pe_tx_mb_read(pe, 292),
			   pe_tx_mb_read(pe, 296), pe_tx_mb_read(pe, 280),
			   pe_tx_mb_read(pe, 284));
		seq_printf(m, "pe1_ni: mpdu=%u amsdu=%u queued=%u inv_epp=%u ret_epp=%u rpq_fault=%u rpq_trace=%u comp=%u/%u drop=%u wmm_q=%u wmm_drop=%u ni_rep=%u ni_fail=%u\n",
			   pe_tx_mb_read(pe, 224), pe_tx_mb_read(pe, 228),
			   pe_tx_mb_read(pe, 152), pe_tx_mb_read(pe, 160),
			   pe_tx_mb_read(pe, 252), pe_tx_mb_read(pe, 308),
			   rpq_trace, pe_tx_mb_read(pe, 180),
			   pe_tx_mb_read(pe, 184), pe_tx_mb_read(pe, 188),
			   get_unaligned_le32(pe->tx.memory + RTL_AX_TX_WMM_QUOTA),
			   get_unaligned_le32(pe->tx.memory + RTL_AX_TX_WMM_QUOTA + 4),
			   pe_tx_mb_read(pe, 300), pe_tx_mb_read(pe, 304));
		if (rpq_trace) {
			unsigned int idx, n = min_t(u32, rpq_trace, 4);

			for (idx = 0; idx < n; idx++) {
				u32 seq = rpq_trace - idx;
				u8 *e = pe->tx.memory + RTL_AX_RPQ_FAULT_TRACE + 4 +
					((seq - 1) & (RTL_AX_RPQ_FAULT_SLOTS - 1)) *
					RTL_AX_RPQ_FAULT_WORDS * 4;

				seq_printf(m, "pe1_rpq_err[%u]: reason=%u info=%08x wd=%08x rep=%08x own=%08x det=%08x slot=%u\n",
					   seq, get_unaligned_le32(e + 4),
					   get_unaligned_le32(e + 8),
					   get_unaligned_le32(e + 12),
					   get_unaligned_le32(e + 16),
					   get_unaligned_le32(e + 20),
					   get_unaligned_le32(e + 24),
					   get_unaligned_le32(e + 28));
			}
		}
		seq_printf(m, "pe1_fault: cause=%08x epc=%08x badvaddr=%08x\n",
			   pe_tx_mb_read(pe, 20), pe_tx_mb_read(pe, 24),
			   pe_tx_mb_read(pe, 28));
	}
	if (pe->rx.memory) {
		seq_printf(m, "pe0_rx_mb: magic=%08x cmd=%u ack=%u cons=%u tag=%u hw_prod=%u arm=%u/%u cap=%u ul_fwd=%u vp=%08x ul_en=%u\n",
			   pe_rx_mb_read(pe, 0), pe_rx_mb_read(pe, 12),
			   pe_rx_mb_read(pe, 16), pe_rx_mb_read(pe, 324),
			   pe_rx_mb_read(pe, 328),
			   pe_rx_mb_read(pe, RTL_AX_RX_HW_PRODUCER * 4),
			   pe_rx_mb_read(pe, 376), pe_rx_mb_read(pe, 380),
			   pe_rx_mb_read(pe, 344), pe_rx_mb_read(pe, 384),
			   pe_rx_mb_read(pe, 352), pe_rx_mb_read(pe, 372));
		seq_printf(m, "pe0_ul: fail=%u no_ba=%u ooo=%u replay=%u ni_busy=%u amsdu=%u ps=%u\n",
			   pe_rx_mb_read(pe, 107 * 4),
			   pe_rx_mb_read(pe, 108 * 4),
			   pe_rx_mb_read(pe, 109 * 4),
			   pe_rx_mb_read(pe, 110 * 4),
			   pe_rx_mb_read(pe, 111 * 4),
			   pe_rx_mb_read(pe, 113 * 4),
			   pe_rx_mb_read(pe, 121 * 4));
		seq_printf(m, "pe0_fault: cause=%08x epc=%08x badvaddr=%08x\n",
			   pe_rx_mb_read(pe, 20), pe_rx_mb_read(pe, 24),
			   pe_rx_mb_read(pe, 28));
	}
	if (READ_ONCE(pe->attached)) {
		seq_printf(m, "hw_idx: rxq=%08x rpq=%08x cfg1=%08x exp=%08x rx_desa=%08x rpq_desa=%08x edca_be=%08x preld=%08x d208=%08x bfee=%08x/%08x\n",
			   wfo_read32(pe, R_AX_RXQ_RXBD_IDX_V1),
			   wfo_read32(pe, R_AX_RPQ_RXBD_IDX_V1),
			   wfo_read32(pe, R_AX_HAXI_INIT_CFG1),
			   wfo_read32(pe, R_AX_HAXI_EXP_CTRL),
			   wfo_read32(pe, R_AX_RXQ_RXBD_DESA_L_V1),
			   wfo_read32(pe, R_AX_RPQ_RXBD_DESA_L_V1),
			   wfo_read32(pe, WFO_PE_EDCA_BE_REG),
			   wfo_read32(pe, R_AX_TXPKTCTL_B0_PRELD_CFG0),
			   wfo_read32(pe, 0xd208),
			   wfo_read32(pe, 0xcd88),
			   wfo_read32(pe, 0xcd94));
		for (i = 0; i < ARRAY_SIZE(pe->vifs); i++) {
			if (!pe->vifs[i].valid)
				continue;
			seq_printf(m, "vif[%u]: %s type=%u mac_id=%u bssid=%pM wifi_id=%u\n",
				   i,
				   pe->vifs[i].netdev ? pe->vifs[i].netdev->name : "none",
				   pe->vifs[i].iftype, pe->vifs[i].mac_id,
				   pe->vifs[i].addr, pe->vifs[i].wifi_id);
		}
		for (macid = 1; macid < RTL9617C_WFO_MAX_MACIDS; macid++) {
			u8 *p;

			if (!pe->peer_authorized[macid] || !pe->tx.memory)
				continue;
			p = pe->tx.memory + 0xd000 + macid * 32;
			seq_printf(m, "peer[%u]: %pM vif=%s wid=%u ni=%u ul=%08x rate=%08x ra=%03x bw=%u asleep=%u ba0=%u preload=%u swd=%u caps=%08x w3=%08x w4=%08x w5=%08x amsdu=%08x tx_mbps=%u rx_mbps=%u\n",
				   macid, pe->tx.memory + 0xe400 + macid * 8,
				   pe->peer_netdev[macid] ? pe->peer_netdev[macid]->name : "none",
				   pe->peer_wifi_id[macid],
				   get_unaligned_le32(pe->tx.memory + 0x11a00 + macid * 4),
				   pe->uplink_states ?
				   get_unaligned_le32(pe->uplink_states + 0x10000 + macid * 4) : 0,
				   pe->peer_rates[macid], pe->peer_ra_rate[macid],
				   pe->peer_bw[macid], pe->peer_asleep[macid],
				   get_unaligned_le32(pe->tx.memory + 0x12000 + macid * 8 * 4),
				   pe->peer_preload[macid],
				   READ_ONCE(pe->peer_short_wd[macid]),
				   get_unaligned_le32(pe->tx.memory + 0xe200 + macid * 4),
				   get_unaligned_le32(p + 12),
				   get_unaligned_le32(p + 16),
				   get_unaligned_le32(p + 20),
				   get_unaligned_le32(pe->tx.memory + RTL_AX_TX_PEER_AMSDU + macid * 4),
				   pe->traffic[macid].tx_kbits >> 10,
				   pe->traffic[macid].rx_kbits >> 10);
		}
	}
	mutex_unlock(&pe->state_lock);
	return 0;
}

static int wfo_reboot_notify(struct notifier_block *nb,
			     unsigned long action, void *data)
{
	pe_probe_halt_all();
	return NOTIFY_DONE;
}

static struct notifier_block wfo_reboot_nb = {
	.notifier_call = wfo_reboot_notify,
};

static const struct rtl9617c_wfo_backend_ops rtl9617c_wfo_ops = {
	.owner = THIS_MODULE,
	.abi_version = RTL9617C_WFO_ABI_VERSION,
	.probe_radio = wfo_probe_radio,
	.free_radio = wfo_free_radio,
	.attach = wfo_attach,
	.detach = wfo_detach,
	.wake_tx_queue = wfo_wake_tx_queue,
	.tx_request = wfo_tx_request,
	.rx_poll = wfo_rx_poll,
	.rate_report = wfo_rate_report,
	.ba_session = wfo_ba_session,
	.peer_ssn = wfo_peer_ssn,
	.can_aggregate_in_amsdu = wfo_can_aggregate_in_amsdu,
	.key = wfo_key,
	.flush_key = wfo_flush_key,
	.flush = wfo_flush,
	.sta_add = wfo_sta_add,
	.sta_remove = wfo_sta_remove,
	.sta_assoc = wfo_sta_assoc,
	.sta_notify = wfo_sta_notify,
	.vif_up = wfo_vif_up,
	.vif_down = wfo_vif_down,
	.conf_tx = wfo_conf_tx,
	.status_show = wfo_status_show,
};

static int __init rtl9617c_wfo_init(void)
{
	int ret;

	register_reboot_notifier(&wfo_reboot_nb);
	ret = rtl9617c_wfo_register_backend(&rtl9617c_wfo_ops);
	if (ret)
		unregister_reboot_notifier(&wfo_reboot_nb);
	return ret;
}

static void __exit rtl9617c_wfo_exit(void)
{
	rtl9617c_wfo_unregister_backend(&rtl9617c_wfo_ops);
	unregister_reboot_notifier(&wfo_reboot_nb);
	pe_probe_halt_all();
}

module_init(rtl9617c_wfo_init);
module_exit(rtl9617c_wfo_exit);
MODULE_DESCRIPTION("Realtek RTL9617C Packet Engine Wi-Fi offload (WFO) accelerator");
MODULE_LICENSE("GPL");
