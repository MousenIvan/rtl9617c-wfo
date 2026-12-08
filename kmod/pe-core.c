// SPDX-License-Identifier: GPL-2.0-only
/*
 * Realtek RTL9617C Packet Engine (PE0/PE1) firmware loader for Wi-Fi Hardware
 * Offload (WFO). Reset, SRAM and ATU sequencing follows taurus_pe_reset and
 * PonWRT v0.9.0 pe-core.
 */
#include <linux/export.h>
#include <linux/firmware.h>
#include <linux/mfd/syscon.h>
#include <linux/slab.h>
#include <linux/rtl9617c/pe_probe.h>

#define RTL9617C_PE_RADIO_FW		"rtl9617c/pe-radio.bin"
#define RTL9617C_PE_FW_MIN_BYTES	0x388U
#define RTL9617C_PE_FW_MAX_BYTES	0x8000U

#define TAURUS_GLB_BIST_OFF		0x004U
#define TAURUS_GLB_RST_OFF		0x098U
#define TAURUS_GLB_CFG_OFF		0x0c0U
#define TAURUS_GLB_CFG_PD_OFFLOAD(c)	BIT(28 + (c))
#define TAURUS_GLB_PEDIV_OFF		0x210U
#define TAURUS_GLB_FPLL0_REG_OFF	0x240U
#define TAURUS_GLB_PEDIV_ADDR		0xf4320210UL
#define TAURUS_GLB_FPLL0_OFF		0x30U
#define TAURUS_PEDIV_FPLL_DIV_MASK	0x3fU
#define TAURUS_PEDIV_FPLL_DIV_DEF	0x04U
#define TAURUS_PEDIV_OFFLOAD_SEL_BIT	BIT(6)
#define TAURUS_FPLL_RSTB_MASK		(0x3U << 10)
#define TAURUS_RST_ALL_RCPU_MASK	(BIT(20) | BIT(21))

static u32 pe_probe_read_reset(struct pe_probe *pe)
{
	u32 val = 0;

	if (pe->glb) {
		regmap_read(pe->glb, TAURUS_GLB_RST_OFF, &val);
		return val;
	}
	return readl(pe->reset);
}

static int pe_probe_access(struct pe_probe *pe, u32 command)
{
	u32 state;

	writel(command, pe->atu);
	return readl_poll_timeout(pe->atu, state,
				  !(state & (BIT(30) | BIT(31))), 1, 10000);
}

static void pe_probe_reset(struct pe_probe *pe, u32 bits)
{
	if (pe->glb) {
		u32 val = 0;

		regmap_update_bits(pe->glb, TAURUS_GLB_RST_OFF,
				   pe->reset_mask, bits);
		regmap_read(pe->glb, TAURUS_GLB_RST_OFF, &val);
		return;
	}
	writel((readl(pe->reset) & ~pe->reset_mask) | bits, pe->reset);
	readl(pe->reset);
}

static void pe_probe_ungate_clk(struct pe_probe *pe)
{
	if (pe->glb) {
		u32 val = 0;

		regmap_update_bits(pe->glb, TAURUS_GLB_CFG_OFF,
				   TAURUS_GLB_CFG_PD_OFFLOAD(pe->core), 0);
		regmap_read(pe->glb, TAURUS_GLB_CFG_OFF, &val);
		return;
	}
	{
		void __iomem *cfg = ioremap(0xf4320000UL + TAURUS_GLB_CFG_OFF, 4);

		if (cfg) {
			writel(readl(cfg) & ~TAURUS_GLB_CFG_PD_OFFLOAD(pe->core), cfg);
			readl(cfg);
			iounmap(cfg);
		}
	}
}

static void pe_probe_core_stop(struct pe_probe *pe)
{
	if (!pe->configured)
		return;
	pe_probe_reset(pe, pe->reset_mask);
	writel(readl(pe->ram) | BIT(5), pe->ram);
	udelay(1000);
}

static void pe_probe_ensure_fpll_clk(struct pe_probe *pe)
{
	void __iomem *clk_regs;
	u32 pediv = 0, fpll0 = 0, rst;

	if (pe->glb) {
		u32 mask = TAURUS_PEDIV_OFFLOAD_SEL_BIT, val = 0;

		regmap_read(pe->glb, TAURUS_GLB_PEDIV_OFF, &pediv);
		if (!(pediv & TAURUS_PEDIV_OFFLOAD_SEL_BIT))
			return;
		regmap_read(pe->glb, TAURUS_GLB_FPLL0_REG_OFF, &fpll0);
		rst = pe_probe_read_reset(pe);
		if (!(fpll0 & TAURUS_FPLL_RSTB_MASK) ||
		    (rst & TAURUS_RST_ALL_RCPU_MASK) != TAURUS_RST_ALL_RCPU_MASK) {
			pr_warn("rtl9617c-pe-radio: PE%u keeping PEDIV.offload_sel=1 (fpll0=0x%08x rst=0x%08x)\n",
				pe->core, fpll0, rst);
			return;
		}
		if (!(pediv & TAURUS_PEDIV_FPLL_DIV_MASK)) {
			mask |= TAURUS_PEDIV_FPLL_DIV_MASK;
			val |= TAURUS_PEDIV_FPLL_DIV_DEF;
		}
		regmap_update_bits(pe->glb, TAURUS_GLB_PEDIV_OFF, mask, val);
		regmap_read(pe->glb, TAURUS_GLB_PEDIV_OFF, &pediv);
		udelay(20);
		pr_info("rtl9617c-pe-radio: PE%u switched PE clock mux from CPLL to FPLL (PEDIV=0x%08x)\n",
			pe->core, pediv);
		return;
	}

	clk_regs = ioremap(TAURUS_GLB_PEDIV_ADDR, 0x34);
	if (!clk_regs)
		return;

	pediv = readl(clk_regs);
	if (!(pediv & TAURUS_PEDIV_OFFLOAD_SEL_BIT))
		goto out;

	/*
	 * Switch shared mux_pe from CPLL (div_c2f) back to FPLL (div_fpll)
	 * only when FPLL is active and both Taroko RCPU cores are held in
	 * reset so an active sibling PE is never glitched.
	 */
	fpll0 = readl(clk_regs + TAURUS_GLB_FPLL0_OFF);
	rst = pe_probe_read_reset(pe);
	if (!(fpll0 & TAURUS_FPLL_RSTB_MASK) ||
	    (rst & TAURUS_RST_ALL_RCPU_MASK) != TAURUS_RST_ALL_RCPU_MASK) {
		pr_warn("rtl9617c-pe-radio: PE%u keeping PEDIV.offload_sel=1 (fpll0=0x%08x rst=0x%08x)\n",
			pe->core, fpll0, rst);
		goto out;
	}

	if (!(pediv & TAURUS_PEDIV_FPLL_DIV_MASK))
		pediv |= TAURUS_PEDIV_FPLL_DIV_DEF;
	pediv &= ~TAURUS_PEDIV_OFFLOAD_SEL_BIT;
	writel(pediv, clk_regs);
	readl(clk_regs);
	udelay(20);
	pr_info("rtl9617c-pe-radio: PE%u switched PE clock mux from CPLL to FPLL (PEDIV=0x%08x)\n",
		pe->core, readl(clk_regs));
out:
	iounmap(clk_regs);
}

static struct pe_probe *pe_engines[2];
static unsigned int pe_engine_users[2];
static bool pe_slot_used[2][2];
static bool pe_engine_hw_dirty[2];
/*
 * Lock ordering (strictly acyclic):
 *   pe_lifecycle_lock -> kernfs (sysfs create/remove) -> pe_engine_lock -> pe_fault_lock
 * stats_show() only takes pe_engine_lock, never pe_lifecycle_lock, and
 * device_create_file()/device_remove_file()/platform_device_unregister() are
 * never called while holding pe_engine_lock.
 */
static DEFINE_MUTEX(pe_lifecycle_lock);
static DEFINE_MUTEX(pe_engine_lock);
static DEFINE_SPINLOCK(pe_fault_lock);
static u32 pe_fault_notify_address;

static void pe_probe_read_stats_locked(const struct pe_probe *pe_engine,
				       struct pe_probe_core_stats *out)
{
	memset(out, 0, sizeof(*out));
	if (!pe_engine || !pe_engine->memory || !pe_engine->configured)
		return;

	out->configured = true;
	dma_rmb();
	{
		const u8 *ctrl = pe_engine->memory + PE_PROBE_MAILBOX;
		u32 magic = get_unaligned_le32(ctrl);
		u32 fault = get_unaligned_le32(ctrl + 36);

		out->fault = (fault != 0);
		out->running = (magic == PE_PROBE_MAGIC && !out->fault);
		out->cp0_prid = get_unaligned_le32(ctrl + 48 * 4);
		out->heartbeat = get_unaligned_le32(ctrl + 150 * 4);
		out->uptime_ms = get_unaligned_le32(ctrl + 151 * 4);
		out->window_cycles = get_unaligned_le32(ctrl + 152 * 4);
		out->busy_cycles = get_unaligned_le32(ctrl + 153 * 4);
		out->util_permille = min_t(u32,
					   get_unaligned_le32(ctrl + 154 * 4),
					   1000U);
	}
}

int pe_probe_get_core_stats(unsigned int core, struct pe_probe_core_stats *out)
{
	struct pe_probe *pe_engine;

	if (core >= 2 || !out)
		return -EINVAL;

	mutex_lock(&pe_engine_lock);
	pe_engine = pe_engines[core];
	pe_probe_read_stats_locked(pe_engine, out);
	mutex_unlock(&pe_engine_lock);
	return pe_engine ? 0 : -ENODEV;
}

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct pe_probe_core_stats st;
	const char *state;
	int len = 0;

	if (pdev->id < 0 || pdev->id >= 2)
		return -ENODEV;

	pe_probe_get_core_stats((unsigned int)pdev->id, &st);
	state = st.fault ? "fault" : (st.running ? "running" : "stopped");

	len += sysfs_emit_at(buf, len, "state=%s\n", state);
	len += sysfs_emit_at(buf, len, "mode=wifi_wfo\n");
	len += sysfs_emit_at(buf, len, "cp0_prid=0x%08x\n", st.cp0_prid);
	len += sysfs_emit_at(buf, len, "heartbeat=%u\n", st.heartbeat);
	len += sysfs_emit_at(buf, len, "uptime_ms=%u\n", st.uptime_ms);
	len += sysfs_emit_at(buf, len, "window_cycles=%u\n", st.window_cycles);
	len += sysfs_emit_at(buf, len, "busy_cycles=%u\n", st.busy_cycles);
	len += sysfs_emit_at(buf, len, "util_permille=%u\n", st.util_permille);
	return len;
}
static DEVICE_ATTR_RO(stats);

static void pe_probe_core_free(struct pe_probe *pe)
{
	unsigned int index, i;

	pe_probe_core_stop(pe);
	if (pe->configured || (pe->core < 2 && pe_engine_hw_dirty[pe->core])) {
		for (index = 0; index < 6; index++) {
			for (i = 0; i < 7; i++)
				writel(pe->entries[index][i],
				       pe->atu + 4 + i * 4);
			pe_probe_access(pe, (pe->staging[0] & 255) |
					(index << 24) | BIT(31));
		}
		writel(pe->ram_saved, pe->ram);
		/* Keep the PE core held in reset after teardown; never un-reset
		 * it before freeing its ATU/coherent DDR backing memory.
		 */
		pe_probe_reset(pe, pe->reset_mask);
		writel(readl(pe->ram) | BIT(5), pe->ram);
		udelay(1000);
		pe->configured = false;
		if (pe->core < 2)
			pe_engine_hw_dirty[pe->core] = false;
	}
	if (pe->staging_saved) {
		for (i = 1; i < 8; i++)
			writel(pe->staging[i], pe->atu + i * 4);
		writel(pe->staging[0] & ~(BIT(30) | BIT(31)), pe->atu);
	}
	if (pe->memory)
		dma_free_coherent(&pe->device->dev, PE_PROBE_BYTES,
				  pe->memory, pe->dma);
	if (pe->stats_file && pe->device) {
		device_remove_file(&pe->device->dev, &dev_attr_stats);
		pe->stats_file = false;
	}
	if (pe->device)
		platform_device_unregister(pe->device);
	if (pe->ram)
		iounmap(pe->ram);
	if (pe->debug)
		iounmap(pe->debug);
	if (pe->atu)
		iounmap(pe->atu);
	if (pe->reset)
		iounmap(pe->reset);
}

static int pe_probe_core_alloc(struct pe_probe *pe)
{
	unsigned int i, index;
	int ret;

	struct regmap *glb;

	glb = syscon_regmap_lookup_by_compatible("realtek,taurus-soc");
	if (!IS_ERR(glb))
		pe->glb = glb;
	else
		pe->reset = ioremap(0xf4320098, 4);
	pe->reset_mask = BIT(18 + pe->core) | BIT(20 + pe->core);
	pe->atu = ioremap(0x90300000 + pe->core * 0x100, 0x20);
	pe->ram = ioremap(0x9030306c + pe->core * 8, 4);
	pe->debug = ioremap(0x90303050, 8);
	if ((!pe->glb && !pe->reset) || !pe->atu || !pe->ram || !pe->debug)
		return -ENOMEM;

	/* Ungate PE clock before reading SRAM/ATU registers to avoid SError/timeout */
	pe_probe_ungate_clk(pe);

	pe->reset_saved = pe_probe_read_reset(pe);
	pe->ram_saved = readl(pe->ram);
	for (i = 0; i < 8; i++)
		pe->staging[i] = readl(pe->atu + i * 4);

	/* Fail gracefully if wired rtl9617c-pe.ko or bootloader already owns PE. */
	if (!(pe->reset_saved & BIT(20 + pe->core)) || (pe->staging[0] & 14))
		return -EBUSY;

	pe->staging_saved = true;

	for (index = 0; index < 6; index++) {
		ret = pe_probe_access(pe, (pe->staging[0] & 255) |
				      (index << 24) | BIT(30));
		if (ret)
			return ret;
		for (i = 0; i < 7; i++)
			pe->entries[index][i] = readl(pe->atu + 4 + i * 4);
	}

	pe->device = platform_device_register_simple("rtl9617c-pe-radio",
						     pe->core, NULL, 0);
	if (IS_ERR(pe->device)) {
		ret = PTR_ERR(pe->device);
		pe->device = NULL;
		return ret;
	}
	ret = device_create_file(&pe->device->dev, &dev_attr_stats);
	if (!ret)
		pe->stats_file = true;
	ret = dma_coerce_mask_and_coherent(&pe->device->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	pe->memory = dma_alloc_coherent(&pe->device->dev, PE_PROBE_BYTES,
					&pe->dma, GFP_KERNEL);
	if (!pe->memory)
		return -ENOMEM;
	if (!IS_ALIGNED(pe->dma, PE_PROBE_BYTES) ||
	    (u64)pe->dma + PE_PROBE_BYTES > 0x20000000ULL) {
		pr_err("rtl9617c-pe-radio: PE%u engine DMA %pad invalid align or exceeds 512M kseg1\n",
		       pe->core, &pe->dma);
		return -EINVAL;
	}
	memset(pe->memory, 0, PE_PROBE_BYTES);
	return 0;
}

/*
 * Program the Taroko CP3 ATU windows. Windows 2 and 3 are the radio BAR2
 * apertures for slot 0 and slot 1. Because each PE engine is shared by both
 * radios, both BAR2 values must be present at the same time; using only the
 * most recently registered slot leaves the other radio pointed at the
 * RTL9617C default and makes its first PE BAR read hang.
 */
static int pe_probe_program_atu_window(struct pe_probe *pe, unsigned int index)
{
	/*
	 * Stock DSP CP3 windows use 28-bit addresses:
	 *  0: 0x1fc00000 -> pe->dma         (reset vector, 64 KiB)
	 *  1: 0x10000000 -> 0xf4300000      (NI/QM/PER MMIO, 1 MiB)
	 *  2: 0x11000000 -> radio slot 0 BAR2 (1 MiB)
	 *  3: 0x12000000 -> radio slot 1 BAR2 (1 MiB)
	 *  4: 0x13000000 -> 0xf7000000      (DMA LSO MMIO, 1 MiB)
	 *  5: 0x0fc00000 -> pe->dma         (IMEM fill alias, 64 KiB)
	 */
	static const u32 input[]  = { 0x1fc0, 0x1000, 0x1100, 0x1200, 0x1300, 0x0fc0 };
	static const u32 output[] = { 0,      0xf430, 0xa040, 0xb040, 0xf700, 0 };
	unsigned int i;
	u32 out;

	if (index >= 6)
		return -EINVAL;

	out = output[index];
	if (index == 2 && pe->bar2_phys[0])
		out = pe->bar2_phys[0] >> 16;
	else if (index == 3 && pe->bar2_phys[1])
		out = pe->bar2_phys[1] >> 16;

	writel(input[index], pe->atu + 4);
	writel(index && index != 5 ? 0xfff0 : 0xffff, pe->atu + 8);
	writel(index && index != 5 ? out : pe->dma >> 16,
	       pe->atu + 12);
	for (i = 3; i < 7; i++)
		writel(pe->entries[0][i], pe->atu + 4 + i * 4);
	return pe_probe_access(pe, (pe->staging[0] & 255) | 63 |
			       (index << 24) | BIT(31));
}

static int pe_probe_program_atu(struct pe_probe *pe)
{
	unsigned int index;
	int ret;

	for (index = 0; index < 6; index++) {
		ret = pe_probe_program_atu_window(pe, index);
		if (ret)
			return ret;
	}
	return 0;
}

int pe_probe_set_bar(struct pe_probe *pe, u32 bar2_phys)
{
	struct pe_probe *pe_engine;
	int ret = 0;

	if (!pe || pe->core >= 2 || pe->slot >= 2 || !pe->device)
		return -EINVAL;
	/* Radio BAR2 is 1 MiB aligned; ATU window output uses its high 16 bits. */
	if (!bar2_phys || !IS_ALIGNED(bar2_phys, SZ_1M))
		return -EINVAL;

	mutex_lock(&pe_engine_lock);
	pe->bar2_phys[pe->slot] = bar2_phys;
	pe_engine = pe_engines[pe->core];
	if (pe_engine) {
		pe_engine->bar2_phys[pe->slot] = bar2_phys;
		/*
		 * A radio may register after the shared engine was already booted
		 * for the other slot. Update only this slot's window (2 + slot)
		 * so we never disturb live ATU windows 0, 1, 4, 5 or the peer
		 * radio's active window while the PE is executing.
		 */
		if (pe_engine->configured)
			ret = pe_probe_program_atu_window(pe_engine, 2 + pe->slot);
	}
	mutex_unlock(&pe_engine_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(pe_probe_set_bar);

static int pe_probe_core_start(struct pe_probe *pe)
{
	void __iomem *bist;
	u32 bist_control;
	int ret;

	pe->configured = true;
	if (pe->core < 2)
		pe_engine_hw_dirty[pe->core] = true;
	pe_probe_ungate_clk(pe);
	pe_probe_core_stop(pe);
	pe_probe_ensure_fpll_clk(pe);

	if (pe->glb) {
		regmap_update_bits(pe->glb, TAURUS_GLB_BIST_OFF, BIT(18), 0);
		regmap_read(pe->glb, TAURUS_GLB_BIST_OFF, &bist_control);
	} else {
		bist = ioremap(0xf4320004, 4);
		if (!bist)
			return -ENOMEM;
		bist_control = readl(bist);
		writel(bist_control & ~BIT(18), bist);
		readl(bist);
		iounmap(bist);
	}

	ret = pe_probe_program_atu(pe);
	if (ret)
		return ret;

	writel(readl(pe->ram) & ~BIT(5), pe->ram);
	pe_probe_reset(pe, BIT(20 + pe->core));
	udelay(1000);
	pe_probe_reset(pe, 0);
	return 0;
}

void pe_probe_report_faults(void)
{
	unsigned int core;
	unsigned long flags;

	spin_lock_irqsave(&pe_fault_lock, flags);
	for (core = 0; core < 2; core++) {
		struct pe_probe *pe = READ_ONCE(pe_engines[core]);
		u8 *control;

		if (!pe || !pe->configured || pe->fault_reported)
			continue;
		control = pe->memory + PE_PROBE_MAILBOX;
		if (!get_unaligned_le32(control + 36))
			continue;
		dma_rmb();
		pe->fault_reported = true;
		pr_err("rtl9617c-pe-radio: PE%u exception Cause=%08x EPC=%08x BadVAddr=%08x Status=%08x AXI_ctrl=%08x AXI_debug=%08x\n",
		       core, get_unaligned_le32(control + 20),
		       get_unaligned_le32(control + 24),
		       get_unaligned_le32(control + 28),
		       get_unaligned_le32(control + 32),
		       readl(pe->debug), readl(pe->debug + 4));
	}
	spin_unlock_irqrestore(&pe_fault_lock, flags);
}

void pe_probe_fault_notify(u32 address)
{
	unsigned int core;

	mutex_lock(&pe_engine_lock);
	pe_fault_notify_address = address;
	for (core = 0; core < 2; core++)
		if (pe_engines[core])
			put_unaligned_le32(address,
					   pe_engines[core]->memory +
					   PE_PROBE_MAILBOX + 40);
	dma_wmb();
	mutex_unlock(&pe_engine_lock);
}

int pe_probe_alloc(struct pe_probe *pe, unsigned int slot, unsigned int core)
{
	struct pe_probe *pe_engine;
	bool new_engine = false;
	size_t ctx_bytes;
	unsigned long flags;
	int ret;

	if (core >= 2 || slot >= 2)
		return -EINVAL;

	memset(pe, 0, sizeof(*pe));
	pe->core = core;
	ctx_bytes = core == 1 ? PE_PROBE_TX_BYTES : PE_PROBE_BYTES;

	mutex_lock(&pe_lifecycle_lock);
	if (pe_slot_used[core][slot]) {
		ret = -EBUSY;
		goto unlock_lifecycle;
	}
	pe_engine = pe_engines[core];
	if (!pe_engine) {
		pe_engine = kzalloc(sizeof(*pe_engine), GFP_KERNEL);
		if (!pe_engine) {
			ret = -ENOMEM;
			goto unlock_lifecycle;
		}
		pe_engine->core = core;
		ret = pe_probe_core_alloc(pe_engine);
		if (ret) {
			pe_probe_core_free(pe_engine);
			kfree(pe_engine);
			goto unlock_lifecycle;
		}
		new_engine = true;
	}

	pe->device = pe_engine->device;
	pe->glb = pe_engine->glb;
	pe->reset = pe_engine->reset;
	pe->atu = pe_engine->atu;
	pe->ram = pe_engine->ram;
	pe->slot = slot;
	pe->memory = dma_alloc_coherent(&pe->device->dev, ctx_bytes,
					&pe->dma, GFP_KERNEL);
	if (!pe->memory) {
		if (new_engine) {
			pe_probe_core_free(pe_engine);
			kfree(pe_engine);
		}
		pe->device = NULL;
		ret = -ENOMEM;
		goto unlock_lifecycle;
	}
	if ((u64)pe->dma + ctx_bytes > 0x20000000ULL) {
		pr_err("rtl9617c-pe-radio: PE%u slot %u DMA %pad exceeds 512M kseg1\n",
		       core, slot, &pe->dma);
		dma_free_coherent(&pe->device->dev, ctx_bytes, pe->memory, pe->dma);
		pe->memory = NULL;
		if (new_engine) {
			pe_probe_core_free(pe_engine);
			kfree(pe_engine);
		}
		pe->device = NULL;
		ret = -EINVAL;
		goto unlock_lifecycle;
	}
	memset(pe->memory, 0, ctx_bytes);

	mutex_lock(&pe_engine_lock);
	spin_lock_irqsave(&pe_fault_lock, flags);
	pe_engines[core] = pe_engine;
	spin_unlock_irqrestore(&pe_fault_lock, flags);
	pe_engine_users[core]++;
	pe_slot_used[core][slot] = true;
	mutex_unlock(&pe_engine_lock);

	ret = 0;
unlock_lifecycle:
	mutex_unlock(&pe_lifecycle_lock);
	return ret;
}

static int pe_probe_stop_locked(struct pe_probe *pe);

int pe_probe_start(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;
	const struct firmware *fw = NULL;
	const u32 *program;
	u8 *control;
	u32 address, status, generation;
	int ret;

	if (!pe || pe->core >= 2 || !pe->memory)
		return -EINVAL;

	mutex_lock(&pe_lifecycle_lock);
	pe_engine = pe_engines[pe->core];
	if (!pe_engine) {
		ret = -ENODEV;
		goto unlock;
	}

	if (!pe_engine->configured) {
		ret = request_firmware(&fw, RTL9617C_PE_RADIO_FW,
				       &pe_engine->device->dev);
		if (ret) {
			pr_err("rtl9617c-pe-radio: failed to load %s: %d\n",
			       RTL9617C_PE_RADIO_FW, ret);
			goto unlock;
		}
		if (fw->size < RTL9617C_PE_FW_MIN_BYTES || (fw->size & 3) ||
		    fw->size > RTL9617C_PE_FW_MAX_BYTES) {
			pr_err("rtl9617c-pe-radio: invalid firmware size %zu\n",
			       fw->size);
			release_firmware(fw);
			ret = -EINVAL;
			goto unlock;
		}

		mutex_lock(&pe_engine_lock);
		pe_engine->fault_reported = false;
		memset(pe_engine->memory, 0, PE_PROBE_BYTES);
		program = (const u32 *)fw->data;
		memcpy(pe_engine->memory, fw->data, fw->size);
		put_unaligned_le32(pe_fault_notify_address,
				   pe_engine->memory + PE_PROBE_MAILBOX + 40);
		address = (u32)(pe_engine->dma + PE_PROBE_MAILBOX) | 0xa0000000U;
		put_unaligned_le32(le32_to_cpu((__force __le32)program[0]) | (address >> 16),
				   pe_engine->memory);
		put_unaligned_le32(le32_to_cpu((__force __le32)program[1]) | (address & 0xffff),
				   pe_engine->memory + 4);
		put_unaligned_le32(le32_to_cpu((__force __le32)program[2]) |
				   (((u32)pe_engine->dma | 0x80000000U) >> 16),
				   pe_engine->memory + 8);
		put_unaligned_le32(le32_to_cpu((__force __le32)program[0x380 / 4]) |
				   (address >> 16),
				   pe_engine->memory + 0x380);
		put_unaligned_le32(le32_to_cpu((__force __le32)program[0x384 / 4]) |
				   (address & 0xffff),
				   pe_engine->memory + 0x384);
		release_firmware(fw);
		dma_wmb();

		ret = pe_probe_core_start(pe_engine);
		if (ret) {
			pe_probe_core_stop(pe_engine);
			pe_engine->configured = false;
			mutex_unlock(&pe_engine_lock);
			goto unlock;
		}
		mutex_unlock(&pe_engine_lock);
		ret = read_poll_timeout(get_unaligned_le32, status,
					status == PE_PROBE_MAGIC ||
					get_unaligned_le32(pe_engine->memory +
							   PE_PROBE_MAILBOX + 36),
					10, 100000, false,
					pe_engine->memory + PE_PROBE_MAILBOX);
		if (get_unaligned_le32(pe_engine->memory + PE_PROBE_MAILBOX + 36)) {
			pe_probe_report_faults();
			ret = -EIO;
		}
		if (ret) {
			pr_err("rtl9617c-pe-radio: PE%u boot timeout (status=%08x)\n",
			       pe->core, status);
			mutex_lock(&pe_engine_lock);
			pe_probe_core_stop(pe_engine);
			pe_engine->configured = false;
			mutex_unlock(&pe_engine_lock);
			goto unlock;
		}
		pr_info("rtl9617c-pe-radio: PE%u booted (%s, magic=%08x, dma=%pad)\n",
			pe->core, RTL9617C_PE_RADIO_FW, status, &pe_engine->dma);
	}

	control = pe_engine->memory + PE_PROBE_MAILBOX;
	generation = get_unaligned_le32(control + (142 + pe->slot) * 4) + 1;
	put_unaligned_le32((u32)(pe->dma + PE_PROBE_MAILBOX) | 0xa0000000U,
			   control + (140 + pe->slot) * 4);
	dma_wmb();
	put_unaligned_le32(generation, control + (142 + pe->slot) * 4);
	pe->attached = true;
	ret = read_poll_timeout(get_unaligned_le32, status,
				status == PE_PROBE_MAGIC, 10, 100000, false,
				pe->memory + PE_PROBE_MAILBOX);
	if (ret) {
		pe_probe_report_faults();
		pr_err("rtl9617c-pe-radio: PE%u slot %u attach timeout (status=%08x)\n",
		       pe->core, pe->slot, status);
		/*
		 * Symmetrically detach the slot on attach timeout; if stop also
		 * fails, pe->attached stays true so teardown retains DMA buffers.
		 */
		pe_probe_stop_locked(pe);
	}
unlock:
	mutex_unlock(&pe_lifecycle_lock);
	return ret;
}

static int pe_probe_stop_locked(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;
	u8 *control;
	u32 generation, status;
	int ret;

	if (!pe || !pe->attached)
		return 0;

	pe_engine = pe_engines[pe->core];
	if (!pe_engine) {
		pe->attached = false;
		return 0;
	}
	control = pe_engine->memory + PE_PROBE_MAILBOX;
	generation = get_unaligned_le32(control + (142 + pe->slot) * 4) + 1;
	put_unaligned_le32(0, control + (140 + pe->slot) * 4);
	dma_wmb();
	put_unaligned_le32(generation, control + (142 + pe->slot) * 4);
	ret = read_poll_timeout(get_unaligned_le32, status,
				status == generation ||
				get_unaligned_le32(control + 36),
				10, 100000, false,
				control + (144 + pe->slot) * 4);
	if (get_unaligned_le32(control + 36)) {
		pe_probe_report_faults();
		ret = -EIO;
	}
	if (!ret)
		pe->attached = false;
	return ret;
}

int pe_probe_stop(struct pe_probe *pe)
{
	int ret;

	if (!pe || !pe->attached)
		return 0;

	mutex_lock(&pe_lifecycle_lock);
	ret = pe_probe_stop_locked(pe);
	mutex_unlock(&pe_lifecycle_lock);
	return ret;
}

bool pe_probe_quiesce_for_free(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;
	bool last_user;
	int ret;

	if (!pe || pe->core >= 2 || !pe->memory)
		return true;

	mutex_lock(&pe_lifecycle_lock);
	ret = pe_probe_stop_locked(pe);

	mutex_lock(&pe_engine_lock);
	pe_engine = pe_engines[pe->core];
	last_user = (!pe_engine || pe_engine_users[pe->core] <= 1);
	if (pe_engine && last_user) {
		pe_probe_core_stop(pe_engine);
		pe_engine->configured = false;
		pe->attached = false;
	}
	mutex_unlock(&pe_engine_lock);
	mutex_unlock(&pe_lifecycle_lock);

	/*
	 * Note: when ret != 0 && !last_user, pe->attached intentionally stays
	 * true so pe_probe_free() retries stop and retains pe->memory + slot
	 * reservation if the PE core is still running for another radio.
	 */
	return (!ret || last_user);
}

void pe_probe_halt_all(void)
{
	unsigned int core;

	mutex_lock(&pe_lifecycle_lock);
	mutex_lock(&pe_engine_lock);
	for (core = 0; core < 2; core++) {
		if (pe_engines[core])
			pe_probe_core_stop(pe_engines[core]);
	}
	mutex_unlock(&pe_engine_lock);
	mutex_unlock(&pe_lifecycle_lock);
}

void pe_probe_free(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;
	struct pe_probe *detached_engine = NULL;
	size_t ctx_bytes;
	unsigned long flags;
	int ret;

	if (!pe || !pe->memory)
		return;

	mutex_lock(&pe_lifecycle_lock);
	ret = pe_probe_stop_locked(pe);
	if (ret) {
		pr_warn("rtl9617c-pe-radio: PE%u slot %u stop failed (%d); continuing teardown\n",
			pe->core, pe->slot, ret);
		pe->attached = false;
	}

	ctx_bytes = pe->core == 1 ? PE_PROBE_TX_BYTES : PE_PROBE_BYTES;
	mutex_lock(&pe_engine_lock);
	pe_engine = pe_engines[pe->core];
	if (pe_engine && pe_engine_users[pe->core] > 0 &&
	    !--pe_engine_users[pe->core]) {
		spin_lock_irqsave(&pe_fault_lock, flags);
		pe_engines[pe->core] = NULL;
		spin_unlock_irqrestore(&pe_fault_lock, flags);
		detached_engine = pe_engine;
	}
	/* Only release slot reservations if PE cleanly detached or core is halting. */
	if (pe->core < 2) {
		if (detached_engine) {
			pe_slot_used[pe->core][0] = false;
			pe_slot_used[pe->core][1] = false;
		} else if (pe->slot < 2 && !ret) {
			pe_slot_used[pe->core][pe->slot] = false;
		}
	}
	mutex_unlock(&pe_engine_lock);

	/* Hold PE core in reset before releasing coherent DMA buffers */
	if (detached_engine)
		pe_probe_core_stop(detached_engine);

	/*
	 * If slot stop failed/timed out while another radio still holds the PE
	 * core running (!detached_engine), do NOT free pe->memory while hardware
	 * may still DMA to it; leaking the coherent buffer prevents live DMA UAF.
	 */
	if (!ret || detached_engine) {
		dma_free_coherent(&pe->device->dev, ctx_bytes, pe->memory, pe->dma);
	} else {
		pr_err("rtl9617c-pe-radio: PE%u slot %u still active after stop failure (%d); retaining %zu-byte coherent DMA buffer to avoid live DMA UAF\n",
		       pe->core, pe->slot, ret, ctx_bytes);
	}
	pe->memory = NULL;
	pe->device = NULL;

	/* Free sysfs/platform device and core resources OUTSIDE pe_engine_lock */
	if (detached_engine) {
		pe_probe_core_free(detached_engine);
		kfree(detached_engine);
	}
	mutex_unlock(&pe_lifecycle_lock);
}

void *pe_probe_engine_memory(struct pe_probe *pe)
{
	struct pe_probe *pe_engine;

	if (!pe || pe->core >= 2)
		return NULL;
	pe_engine = READ_ONCE(pe_engines[pe->core]);
	return pe_engine ? pe_engine->memory : NULL;
}

