// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita ScePervasiveBaseClk (0xE3103000): the SoC's clock
 * multipliers and dividers: the ARM clock, the DSI links' PLLs and the GPU
 * clock.
 *
 * The ARM clock is the reference clock times the multiplier that BaseClk
 * +0x00 bits 3:0 select, less 1/16 per step of the divider at +0x04 (0 to 8;
 * 9 and up act as 0) [WIKI Pervasive, ARM Clocks]:
 *
 *   selector    1    3  4  5  6  7   8   9  10   12  13  14  15
 *   multiplier  1.5  3  4  6  8  12  16  18  12  4.5  9  16  18
 *
 * 0, 2 and 11 are undefined and act as 1. Selectors 8, 9 and 10 run the L2
 * cache at half the core clock; the others run it at the core clock. The
 * clock switches only between the eight of those that ScePower uses (1, 3 to
 * 7 and 14) or that the boot loader sets (15), always with divider 0, as
 * ScePower does.
 *
 * The Vita OS does not jump from one selector to another: SceLowio
 * (ScePervasiveForDriver_E9D95643, lowio.skprx 3.65 0x81000f4c) looks up a
 * route of up to four selector writes in a table at 0x810082b0 and writes
 * them with interrupts off on its own CPU while the other cores run on. The
 * routes here are that table's.
 */

#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <dt-bindings/clock/sony,cxd5315-baseclk.h>

#define BASECLK_ARM_SEL		0x00
#define BASECLK_ARM_DIV		0x04
#define ARM_SEL_MASK		0xf
#define ARM_DIV_MAX		8
#define BASECLK_GPU		0x10	/* core selector in 31:16, MP fabric in 15:0 */

/* Reference multiplier of each selector, doubled */
static const u8 vita_arm_mul2[16] = {
	3, 3, 3, 6, 8, 12, 16, 24, 32, 36, 24, 3, 9, 18, 32, 36,
};

/* The selectors this driver switches between, lowest rate first */
static const u8 vita_arm_sels[] = { 1, 3, 4, 5, 6, 7, 14, 15 };

/* Row and column of each defined selector in vita_arm_route */
static const s8 vita_arm_route_idx[16] = {
	-1, 0, -1, 1, 2, 3, 4, 5, 6, 7, 8, -1, 9, 10, 11, 12,
};

/*
 * vita_arm_route[from][to]: the selectors to write in turn, the first in the
 * low nibble; the last is the target. Used only when from != to. Rows and
 * columns run 1, 3 to 10, 12 to 15.
 */
static const u16 vita_arm_route[13][13] = {
	/* from 1 */
	{ 0x0000, 0x0003, 0x04c3, 0x0005, 0x06d5, 0x0007, 0x86d5,
	  0x009a, 0x000a, 0x00c3, 0x00d5, 0xe6d5, 0x00f7 },
	/* from 3 */
	{ 0x0001, 0x0000, 0x004c, 0x0005, 0x064c, 0x0007, 0x86d5,
	  0x009a, 0x000a, 0x000c, 0x00d5, 0xe6d5, 0x00f7 },
	/* from 4 */
	{ 0x013c, 0x003c, 0x0000, 0x053c, 0x0006, 0x073c, 0x0008,
	  0x0098, 0x0a3c, 0x000c, 0x00dc, 0x000e, 0x00fe },
	/* from 5 */
	{ 0x0001, 0x0003, 0x04c3, 0x0000, 0x006d, 0x0007, 0x086d,
	  0x009a, 0x000a, 0x00c3, 0x000d, 0x0e6d, 0x00f7 },
	/* from 6 */
	{ 0x015d, 0x035d, 0x0004, 0x005d, 0x0000, 0x075d, 0x0008,
	  0x0098, 0x0a5d, 0x00cd, 0x000d, 0x000e, 0x00fe },
	/* from 7 */
	{ 0x0001, 0x0003, 0x04c3, 0x0005, 0x06d5, 0x0000, 0x86d5,
	  0x009a, 0x000a, 0x0cd5, 0x00d5, 0xe6d5, 0x000f },
	/* from 8 */
	{ 0x15d6, 0x35d6, 0x0004, 0x05d6, 0x0006, 0x75d6, 0x0000,
	  0x0009, 0xa5d6, 0x0cd6, 0x00d6, 0x000e, 0x00f9 },
	/* from 9 */
	{ 0x001a, 0x003a, 0x004c, 0x005d, 0x006d, 0x007a, 0x0008,
	  0x0000, 0x000a, 0x000c, 0x000d, 0x00e8, 0x000f },
	/* from 10 */
	{ 0x0001, 0x0003, 0x0043, 0x0005, 0x06d5, 0x0007, 0x86d5,
	  0x0009, 0x0000, 0x0cd5, 0x00d5, 0xe6d5, 0x00f7 },
	/* from 12 */
	{ 0x0013, 0x0003, 0x0004, 0x0053, 0x0064, 0x0073, 0x086d,
	  0x0009, 0x00a3, 0x0000, 0x000d, 0x0e6d, 0x000f },
	/* from 13 */
	{ 0x0015, 0x0035, 0x004c, 0x0005, 0x0006, 0x0075, 0x0086,
	  0x0009, 0x00a5, 0x000c, 0x0000, 0x00e6, 0x000f },
	/* from 14 */
	{ 0x15d6, 0x35d6, 0x0004, 0x05d6, 0x0006, 0x75d6, 0x0008,
	  0x0098, 0xa5d6, 0x0cd6, 0x00d6, 0x000e, 0x000f },
	/* from 15 */
	{ 0x0017, 0x0037, 0x004c, 0x005d, 0x006d, 0x007a, 0x008e,
	  0x0009, 0x000a, 0x000c, 0x000d, 0x000e, 0x0000 },
};

/*
 * The DSI links' PLLs, one block each: +0x00, +0x04 and +0x08 hold the PLL
 * in power-down, reset and bypass while set, +0x30..+0x38 and +0x40..+0x48
 * configure its two stages, and +0x20 selects an output mode (2 on DSI0,
 * 0 on DSI1).  Only the configurations of the Vita's three heads are known,
 * so the rate is one of theirs: the link's HS clock, the mode's pixel clock
 * times its bits per pixel over its lanes, halved.
 */
#define DSI_PLL_POWERDOWN	0x00
#define DSI_PLL_RESET		0x04
#define DSI_PLL_BYPASS		0x08
#define DSI_PLL_MODE		0x20
#define DSI_PLL_UNK24		0x24
#define DSI_PLL_STAGE1		0x30
#define DSI_PLL_STAGE2		0x40

struct vita_dsi_pll_cfg {
	unsigned long rate;
	u32 stage[2][3];
};

static const struct vita_dsi_pll_cfg vita_dsi0_cfgs[] = {
	/* 960x544 OLED, 37.385 MHz on 2 lanes */
	{ 224310000, { { 0x1a, 0xc01, 0x08100301 }, { 0x1001f, 0, 0x04180301 } } },
	/* 960x544 LCD, 39.273 MHz on 2 lanes */
	{ 235640000, { { 0x20147, 0xa00, 0x10000301 }, { 0x9004f, 0, 0x08100301 } } },
};

static const struct vita_dsi_pll_cfg vita_dsi1_cfgs[] = {
	/* 1280x720 at 59.94 Hz, 74.176 MHz on 3 lanes */
	{ 296703000, { { 0x31, 0xc00, 0x04180301 }, { 0x6004f, 0, 0x08100301 } } },
};

struct vita_dsi_pll {
	struct clk_hw hw;
	void __iomem *base;
	const struct vita_dsi_pll_cfg *cfgs;
	unsigned int ncfgs;
	unsigned int cur;
	u32 mode;
};

#define to_vita_dsi_pll(_hw) container_of(_hw, struct vita_dsi_pll, hw)

/* Inferred: the boot firmware leaves a running link's PLL out of power-down. */
static int vita_dsi_pll_is_prepared(struct clk_hw *hw)
{
	struct vita_dsi_pll *pll = to_vita_dsi_pll(hw);

	return !(readl(pll->base + DSI_PLL_POWERDOWN) & 1);
}

/*
 * A PLL already running, as the boot firmware leaves a head's, is left as it
 * runs.  Powering one up waits for it to settle, so it is done in prepare.
 */
static int vita_dsi_pll_prepare(struct clk_hw *hw)
{
	struct vita_dsi_pll *pll = to_vita_dsi_pll(hw);
	const struct vita_dsi_pll_cfg *cfg = &pll->cfgs[pll->cur];
	int i;

	if (vita_dsi_pll_is_prepared(hw))
		return 0;

	writel(1, pll->base + DSI_PLL_BYPASS);
	writel(1, pll->base + DSI_PLL_RESET);
	writel(0x10, pll->base + DSI_PLL_UNK24);
	writel(1, pll->base + DSI_PLL_POWERDOWN);
	for (i = 0; i < 3; i++)
		writel(cfg->stage[0][i], pll->base + DSI_PLL_STAGE1 + 4 * i);
	writel(0, pll->base + DSI_PLL_POWERDOWN);
	usleep_range(1000, 1100);
	for (i = 0; i < 3; i++)
		writel(cfg->stage[1][i], pll->base + DSI_PLL_STAGE2 + 4 * i);
	writel(pll->mode, pll->base + DSI_PLL_MODE);
	writel(0, pll->base + DSI_PLL_RESET);
	usleep_range(1000, 1100);
	writel(0, pll->base + DSI_PLL_BYPASS);
	return 0;
}

static void vita_dsi_pll_unprepare(struct clk_hw *hw)
{
	struct vita_dsi_pll *pll = to_vita_dsi_pll(hw);

	writel(1, pll->base + DSI_PLL_BYPASS);
	writel(1, pll->base + DSI_PLL_RESET);
	writel(1, pll->base + DSI_PLL_POWERDOWN);
}

static unsigned long vita_dsi_pll_recalc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct vita_dsi_pll *pll = to_vita_dsi_pll(hw);

	return pll->cfgs[pll->cur].rate;
}

/* The configuration the second stage holds, or the first there is */
static unsigned int vita_dsi_pll_running_cfg(const struct vita_dsi_pll *pll)
{
	unsigned int i, j;

	for (i = 0; i < pll->ncfgs; i++) {
		for (j = 0; j < 3; j++)
			if (readl(pll->base + DSI_PLL_STAGE2 + 4 * j) != pll->cfgs[i].stage[1][j])
				break;
		if (j == 3)
			return i;
	}
	return 0;
}

static unsigned int vita_dsi_pll_nearest(const struct vita_dsi_pll *pll, unsigned long rate)
{
	unsigned int i, best = 0;

	for (i = 1; i < pll->ncfgs; i++)
		if (abs_diff(pll->cfgs[i].rate, rate) < abs_diff(pll->cfgs[best].rate, rate))
			best = i;
	return best;
}

static int vita_dsi_pll_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	struct vita_dsi_pll *pll = to_vita_dsi_pll(hw);

	req->rate = pll->cfgs[vita_dsi_pll_nearest(pll, req->rate)].rate;
	return 0;
}

/* Takes effect at the next enable: the PLL is not reprogrammed while running. */
static int vita_dsi_pll_set_rate(struct clk_hw *hw, unsigned long rate,
				 unsigned long parent_rate)
{
	struct vita_dsi_pll *pll = to_vita_dsi_pll(hw);

	pll->cur = vita_dsi_pll_nearest(pll, rate);
	return 0;
}

static const struct clk_ops vita_dsi_pll_ops = {
	.prepare = vita_dsi_pll_prepare,
	.unprepare = vita_dsi_pll_unprepare,
	.is_prepared = vita_dsi_pll_is_prepared,
	.recalc_rate = vita_dsi_pll_recalc_rate,
	.determine_rate = vita_dsi_pll_determine_rate,
	.set_rate = vita_dsi_pll_set_rate,
};

static struct clk_hw *vita_dsi_pll_register(struct device_node *np, void __iomem *base,
					    const char *name, u32 offset, u32 mode,
					    const struct vita_dsi_pll_cfg *cfgs,
					    unsigned int ncfgs)
{
	struct clk_init_data init = {
		.name = name,
		.ops = &vita_dsi_pll_ops,
		/* A running head's PLL stays up until its display driver takes it. */
		.flags = CLK_IGNORE_UNUSED | CLK_SET_RATE_GATE,
	};
	struct vita_dsi_pll *pll;
	int ret;

	pll = kzalloc(sizeof(*pll), GFP_KERNEL);
	if (!pll)
		return ERR_PTR(-ENOMEM);

	pll->base = base + offset;
	pll->cfgs = cfgs;
	pll->ncfgs = ncfgs;
	pll->mode = mode;
	pll->cur = vita_dsi_pll_running_cfg(pll);
	pll->hw.init = &init;

	ret = of_clk_hw_register(np, &pll->hw);
	if (ret) {
		kfree(pll);
		return ERR_PTR(ret);
	}
	return &pll->hw;
}

/*
 * The GPU core clock: selectors 0, 1, 2, 3, 5 and 7 are 42, 55, 83, 111, 166.5
 * and 222 MHz; 4 and 6 are not known and give 0. The MP fabric's selector,
 * in the low half, is kept with the core's, as the boot firmware leaves them.
 *
 * The clock is switched with interrupts off and the GPU's bus masters held
 * idle: secure monitor call 0x11B(0xF00, 0) holds them and returns once they
 * are, and (0xF00, 1) releases them, at least 3 us after the hold.
 */
static const u32 vita_gpu_rates[8] = {
	42000000, 55000000, 83000000, 111000000, 0, 166500000, 0, 222000000,
};

#define SMC_GPU_HOLD		0x11b
#define GPU_HOLD_MASTERS	0xf00

struct vita_gpu_clk {
	struct clk_hw hw;
	void __iomem *base;
};

#define to_vita_gpu_clk(_hw) container_of(_hw, struct vita_gpu_clk, hw)

static unsigned long vita_gpu_recalc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	u32 sel = readl(to_vita_gpu_clk(hw)->base + BASECLK_GPU) >> 16;

	return sel < ARRAY_SIZE(vita_gpu_rates) ? vita_gpu_rates[sel] : 0;
}

static u32 vita_smc(u32 service, u32 arg0, u32 arg1)
{
	register u32 r0 asm("r0") = arg0;
	register u32 r1 asm("r1") = arg1;
	register u32 r12 asm("r12") = service;

	asm volatile(".arch_extension sec\n\tsmc #0"
		     : "+r"(r0), "+r"(r1) : "r"(r12) : "r2", "r3", "memory");
	return r0;
}

/* The lowest rate at or above the request, the highest if none is */
static int vita_gpu_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	unsigned long best = 0;
	unsigned int sel;

	for (sel = 0; sel < ARRAY_SIZE(vita_gpu_rates); sel++) {
		if (!vita_gpu_rates[sel])
			continue;
		best = vita_gpu_rates[sel];
		if (best >= req->rate)
			break;
	}
	req->rate = best;
	return 0;
}

static int vita_gpu_set_rate(struct clk_hw *hw, unsigned long rate, unsigned long parent_rate)
{
	struct vita_gpu_clk *gpu = to_vita_gpu_clk(hw);
	unsigned long flags;
	unsigned int sel;
	u32 ret;

	for (sel = 0; sel < ARRAY_SIZE(vita_gpu_rates); sel++)
		if (vita_gpu_rates[sel] && vita_gpu_rates[sel] == rate)
			break;
	if (sel == ARRAY_SIZE(vita_gpu_rates))
		return -EINVAL;

	local_irq_save(flags);
	ret = vita_smc(SMC_GPU_HOLD, GPU_HOLD_MASTERS, 0);
	if (!ret) {
		udelay(3);
		writel(sel << 16 | sel, gpu->base + BASECLK_GPU);
		/* The write lands before the masters are released */
		readl(gpu->base + BASECLK_GPU);
		ret = vita_smc(SMC_GPU_HOLD, GPU_HOLD_MASTERS, 1);
	}
	local_irq_restore(flags);

	if (ret) {
		pr_err("GPU clock: secure monitor call 0x%x returned 0x%x\n", SMC_GPU_HOLD, ret);
		return -EIO;
	}
	return 0;
}

static const struct clk_ops vita_gpu_clk_ops = {
	.recalc_rate = vita_gpu_recalc_rate,
	.determine_rate = vita_gpu_determine_rate,
	.set_rate = vita_gpu_set_rate,
};

static struct clk_hw *vita_gpu_clk_register(struct device_node *np, void __iomem *base)
{
	struct clk_init_data init = {
		.name = "gpuclk",
		.ops = &vita_gpu_clk_ops,
		.flags = CLK_GET_RATE_NOCACHE,
	};
	struct vita_gpu_clk *gpu;
	int ret;

	gpu = kzalloc(sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return ERR_PTR(-ENOMEM);
	gpu->base = base;
	gpu->hw.init = &init;
	ret = of_clk_hw_register(np, &gpu->hw);
	if (ret) {
		kfree(gpu);
		return ERR_PTR(ret);
	}
	return &gpu->hw;
}

struct vita_arm_clk {
	struct clk_hw hw;
	void __iomem *base;
	spinlock_t lock;	/* serialises the selector route */
};

#define to_vita_arm_clk(_hw) container_of(_hw, struct vita_arm_clk, hw)

static unsigned long vita_arm_rate(unsigned long parent_rate, unsigned int sel,
				   unsigned int div)
{
	return div_u64((u64)parent_rate * vita_arm_mul2[sel] * (16 - div), 32);
}

static unsigned long vita_arm_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	struct vita_arm_clk *arm = to_vita_arm_clk(hw);
	u32 sel = readl(arm->base + BASECLK_ARM_SEL) & ARM_SEL_MASK;
	u32 div = readl(arm->base + BASECLK_ARM_DIV);

	return vita_arm_rate(parent_rate, sel, div > ARM_DIV_MAX ? 0 : div);
}

/* The highest rate not above the request, or the lowest rate there is */
static int vita_arm_determine_rate(struct clk_hw *hw,
				   struct clk_rate_request *req)
{
	unsigned long rate = vita_arm_rate(req->best_parent_rate,
					   vita_arm_sels[0], 0);
	int i;

	for (i = 1; i < ARRAY_SIZE(vita_arm_sels); i++) {
		unsigned long r = vita_arm_rate(req->best_parent_rate,
						vita_arm_sels[i], 0);

		if (r <= req->rate)
			rate = r;
	}
	req->rate = rate;
	return 0;
}

static int vita_arm_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct vita_arm_clk *arm = to_vita_arm_clk(hw);
	unsigned int to = 0, from, route, i;
	unsigned long flags;
	u32 val;

	for (i = 0; i < ARRAY_SIZE(vita_arm_sels); i++)
		if (vita_arm_rate(parent_rate, vita_arm_sels[i], 0) == rate)
			to = vita_arm_sels[i];
	if (!to)
		return -EINVAL;

	spin_lock_irqsave(&arm->lock, flags);

	val = readl(arm->base + BASECLK_ARM_SEL);
	from = val & ARM_SEL_MASK;
	if (from != to) {
		if (vita_arm_route_idx[from] < 0) {
			spin_unlock_irqrestore(&arm->lock, flags);
			pr_err("vita-baseclk: no route from ARM selector %u\n", from);
			return -EBUSY;
		}
		route = vita_arm_route[vita_arm_route_idx[from]][vita_arm_route_idx[to]];
		val &= ~ARM_SEL_MASK;
		for (; route; route >>= 4)
			writel(val | (route & ARM_SEL_MASK), arm->base + BASECLK_ARM_SEL);
	}
	writel(0, arm->base + BASECLK_ARM_DIV);

	spin_unlock_irqrestore(&arm->lock, flags);
	return 0;
}

static const struct clk_ops vita_arm_clk_ops = {
	.recalc_rate = vita_arm_recalc_rate,
	.determine_rate = vita_arm_determine_rate,
	.set_rate = vita_arm_set_rate,
};

/*
 * A CLK_OF_DECLARE provider: the Cortex-A9 private timers count PERIPHCLK,
 * the ARM clock divided by two, and need its rate at time_init().
 */
static void __init vita_baseclk_init(struct device_node *np)
{
	struct clk_parent_data parent = { .fw_name = "ref", .index = 0 };
	struct clk_init_data init = {
		.name = "armclk",
		.ops = &vita_arm_clk_ops,
		.parent_data = &parent,
		.num_parents = 1,
	};
	struct clk_hw_onecell_data *data;
	struct vita_arm_clk *arm;
	struct clk_hw *hw;
	int ret;

	data = kzalloc(struct_size(data, hws, CXD5315_CLK_GPU + 1), GFP_KERNEL);
	arm = kzalloc(sizeof(*arm), GFP_KERNEL);
	if (!data || !arm)
		goto err_free;

	arm->base = of_iomap(np, 0);
	if (!arm->base) {
		pr_err("%pOF: cannot map registers\n", np);
		goto err_free;
	}
	spin_lock_init(&arm->lock);
	arm->hw.init = &init;

	ret = of_clk_hw_register(np, &arm->hw);
	if (ret) {
		pr_err("%pOF: cannot register the ARM clock: %d\n", np, ret);
		goto err_unmap;
	}

	data->num = CXD5315_CLK_GPU + 1;
	data->hws[CXD5315_CLK_ARM] = &arm->hw;

	/* A head without its PLL keeps the one the boot firmware set up. */
	hw = vita_dsi_pll_register(np, arm->base, "dsi0_pll", 0x180, 2, vita_dsi0_cfgs,
				   ARRAY_SIZE(vita_dsi0_cfgs));
	if (IS_ERR(hw))
		pr_warn("%pOF: no DSI0 PLL: %ld\n", np, PTR_ERR(hw));
	data->hws[CXD5315_CLK_DSI0] = hw;
	hw = vita_dsi_pll_register(np, arm->base, "dsi1_pll", 0x100, 0, vita_dsi1_cfgs,
				   ARRAY_SIZE(vita_dsi1_cfgs));
	if (IS_ERR(hw))
		pr_warn("%pOF: no DSI1 PLL: %ld\n", np, PTR_ERR(hw));
	data->hws[CXD5315_CLK_DSI1] = hw;
	hw = vita_gpu_clk_register(np, arm->base);
	if (IS_ERR(hw))
		pr_warn("%pOF: no GPU clock: %ld\n", np, PTR_ERR(hw));
	data->hws[CXD5315_CLK_GPU] = hw;
	ret = of_clk_add_hw_provider(np, of_clk_hw_onecell_get, data);
	if (ret) {
		pr_err("%pOF: cannot add the clock provider: %d\n", np, ret);
		clk_hw_unregister(&arm->hw);
		goto err_unmap;
	}
	return;

err_unmap:
	iounmap(arm->base);
err_free:
	kfree(arm);
	kfree(data);
}
CLK_OF_DECLARE(vita_baseclk, "sony,cxd5315-baseclk", vita_baseclk_init);
