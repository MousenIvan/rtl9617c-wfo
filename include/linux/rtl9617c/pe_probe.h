/* SPDX-License-Identifier: GPL-2.0-only */
/* Native physical PE ownership and independently allocated radio contexts. */
#ifndef RTL9617C_PE_PROBE_H
#define RTL9617C_PE_PROBE_H

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#define PE_PROBE_BYTES		SZ_128K
#define PE_PROBE_TX_BYTES	SZ_512K
#define PE_PROBE_MAILBOX	0x2000
#define PE_PROBE_MAGIC		0x50455744U

struct pe_probe_core_stats {
	bool configured;
	bool running;
	bool fault;
	u32 cp0_prid;
	u32 heartbeat;
	u32 uptime_ms;
	u32 window_cycles;
	u32 busy_cycles;
	u32 util_permille;
};

struct pe_probe {
	struct platform_device *device;
	struct regmap *glb;
	void __iomem *reset, *atu, *ram, *debug;
	void *memory;
	dma_addr_t dma;
	u32 reset_saved, ram_saved, staging[8], entries[6][7], reset_mask;
	/* Optional physical PCIe BAR2 addresses, indexed by radio slot.
	 * PE0 and PE1 are shared by both radios, so an engine must keep both
	 * mappings instead of only the most recently registered slot. */
	u32 bar2_phys[2];
	bool configured, staging_saved, attached, fault_reported, stats_file;
	unsigned int slot, core;
};

int pe_probe_alloc(struct pe_probe *pe, unsigned int slot, unsigned int core);
int pe_probe_set_bar(struct pe_probe *pe, u32 bar2_phys);
int pe_probe_start(struct pe_probe *pe);
int pe_probe_stop(struct pe_probe *pe);
bool pe_probe_quiesce_for_free(struct pe_probe *pe);
void pe_probe_free(struct pe_probe *pe);
void pe_probe_halt_all(void);
void *pe_probe_engine_memory(struct pe_probe *pe);
void pe_probe_fault_notify(u32 address);
void pe_probe_report_faults(void);
int pe_probe_get_core_stats(unsigned int core, struct pe_probe_core_stats *out);

#endif
