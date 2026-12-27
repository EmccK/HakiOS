/*
 * TI BQ27z561 fuel gauge over Qualcomm SM8850 QUP1 SE5 GPI DMA I2C (feature "battery-bq27z561").
 *
 * Hardware parameters verified against Xiaomi 17 Pro (pandora) device tree and gcc-canoe.c:
 *   - bq27z561_standlone@55: I2C 7-bit address 0x55, design capacity 0x189c (6300 mAh)
 *   - QUP1 SE5 (i2c@a94000, qcom,shared): GCC vote 0x00152008 bits 18..21 | 27
 *   - qcom,gpi-dma@a00000: size 0x60000, ee-offset 0x10000, gpii-mask 0x1f, SE 5, proto 3 (I2C)
 *   - apps-smmu@15000000: SID 0xb6 (gpi-dma) and SID 0xa3 (qupv3_1)
 *
 * Strictly read-only on the fuel gauge (never writes gauge registers or unseals). Clocks are voted
 * and a free GPII channel is opened only for the ~5 ms duration of each 5-second poll, then closed
 * and unvoted. Readings are handed to hakios_battery_report() (board/battery.c -> BoardBattery.cpp),
 * populating kern.hakios.battery_* and Darwin's IOPMPowerSource.
 *
 * Boot-arg: battery=1 enables polling; battery=0 (or omitted) leaves hardware untouched.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "kernel.h"
#include "board.h"
#include "cache.h"
#include "log.h"
#include "smmu.h"

#define BQ_GCC_VOTE_OFF     0x52008u
#define BQ_GCC_VOTE_BITS    ((0xfu << 18) | (1u << 27))
#define BQ_GPI_PA           0x00a00000u
#define BQ_GPI_LEN          0x60000u
#define BQ_GPI_EE           0x10000u
#define BQ_GPI_SEID         5u
#define BQ_GPI_PROTO_I2C    3u
#define BQ_SMMU_SID_UFS     0x60u
#define BQ_SMMU_SID_GPI     0xb6u
#define BQ_SMMU_SID_QUP1    0xa3u
#define BQ_GAUGE_ADDR       0x55u
#define BQ_DESIGN_MAH       6300
#define BQ_PERIOD_MS        5000u

/* ---- minimal polled Qualcomm GPI DMA engine (one GPII, I2C) ---- */

#define GPI_EL_SIZE         16u
#define GPI_TRE_CHAIN       (1u << 0)
#define GPI_TRE_IEOT        (1u << 9)
#define GPI_TRE_LINK        (1u << 11)
#define GPI_TRE_DMA         0x10u
#define GPI_TRE_IMM         0x11u
#define GPI_TRE_GO          0x20u
#define GPI_TRE_CONFIG0     0x22u
#define GPI_I2C_WRITE       1u
#define GPI_I2C_READ        2u
#define GPI_EV_XFER_DONE    0x22u
#define GPI_CODE_ERROR      16u

#define CH_CNTXT(n, k)      (0x20000u + 0x4000u * (n) + 0x80u * (k))
#define CH_QOS(n, k)        (0x2005cu + 0x4000u * (n) + 0x80u * (k))
#define CH_SCRATCH(n, k, i) (0x20060u + 0x4000u * (n) + 0x80u * (k) + 4u * (i))
#define EV_CNTXT(n)         (0x21000u + 0x4000u * (n))
#define CH_DB(n, k)         (0x22000u + 0x4000u * (n) + 0x8u * (k))
#define EV_DB(n)            (0x22100u + 0x4000u * (n))
#define CH_CMD(n)           (0x23008u + 0x4000u * (n))
#define EV_CMD(n)           (0x23010u + 0x4000u * (n))
#define TYPE_IRQ(n)         (0x23080u + 0x4000u * (n))
#define TYPE_IRQ_MSK(n)     (0x23088u + 0x4000u * (n))
#define SRC_CH_IRQ_MSK(n)   (0x23098u + 0x4000u * (n))
#define SRC_EV_IRQ_MSK(n)   (0x2309cu + 0x4000u * (n))
#define SRC_CH_IRQ_CLR(n)   (0x230a0u + 0x4000u * (n))
#define SRC_EV_IRQ_CLR(n)   (0x230a4u + 0x4000u * (n))
#define IEOB_IRQ_MSK(n)     (0x230b8u + 0x4000u * (n))
#define IEOB_IRQ_CLR(n)     (0x230c0u + 0x4000u * (n))
#define GLOB_IRQ_EN(n)      (0x23108u + 0x4000u * (n))
#define GPII_IRQ_EN(n)      (0x23120u + 0x4000u * (n))
#define INTSET(n)           (0x23180u + 0x4000u * (n))
#define MSI_LSB(n)          (0x23188u + 0x4000u * (n))
#define MSI_MSB(n)          (0x2318cu + 0x4000u * (n))
#define ERROR_LOG(n)        (0x23200u + 0x4000u * (n))
#define CNTXT_SCRATCH(n, i) (0x23400u + 0x4000u * (n) + 4u * (i))

#define CX_CONFIG           0x00u
#define CX_LENGTH           0x04u
#define CX_BASE_LSB         0x08u
#define CX_BASE_MSB         0x0cu
#define CX_RP_LSB           0x10u
#define CX_INT_MOD          0x20u
#define CX_MSI_LSB          0x28u
#define CX_MSI_MSB          0x2cu
#define CX_RPU_LSB          0x30u
#define CX_RPU_MSB          0x34u

#define OP_ALLOCATE         0u
#define OP_START            1u
#define OP_STOP             2u
#define OP_RESET            9u
#define OP_DEALLOC          10u
#define ST_ALLOCATED        1u
#define ST_STARTED          2u
#define ST_STOPPED          3u

#define RING_LEN            (64u * GPI_EL_SIZE)
#define EV_LEN              (128u * GPI_EL_SIZE)
#define TX_RING             0x0000u
#define RX_RING             0x0400u
#define EV_RING             0x0800u
#define TX_BUF              0x1000u
#define RX_BUF              0x1800u
#define BUF_MAX             0x800u
#define MEM_LEN             0x2000u
#define PROTO_GPI           2u
#define CMD_TIMEOUT_MS      250u
#define XFER_TIMEOUT_MS     100u

struct gpi_tre {
	uint32_t w[4];
};

struct gpi_i2c_clk {
	uint8_t clk_div, t_high, t_low, t_cycle;
};

struct gpi_ctx {
	vm_offset_t regs;
	vm_offset_t mem;
	uint64_t    mem_pa;
	uint32_t    gpii;
	uint32_t    tx_wp, rx_wp;
	uint32_t    ev_rp, ev_wp;
	bool        open;
	bool        owned;
	bool        quiet;
};

static vm_offset_t bq_gcc;
static struct gpi_ctx bq_gpi;
static volatile bool bq_stopping;
static volatile bool bq_poll_active;
static volatile uint32_t bq_gcc_before;
static int bq_wait_chan;
static uint32_t bq_gpi_logs;

static void
bq_udelay(uint32_t us)
{
	uint64_t ticks = 0, deadline;

	nanoseconds_to_absolutetime((uint64_t)us * 1000ULL, &ticks);
	deadline = mach_absolute_time() + ticks;
	while (mach_absolute_time() < deadline) {
		__asm__ volatile ("yield" ::: "memory");
	}
}

static inline uint32_t
mmio_rd(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);

	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static inline void
mmio_wr(vm_offset_t base, uint32_t off, uint32_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(base + off) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

static inline uint32_t
gpi_rd(const struct gpi_ctx *g, uint32_t off)
{
	return mmio_rd(g->regs, off - BQ_GPI_EE);
}

static inline void
gpi_wr(const struct gpi_ctx *g, uint32_t off, uint32_t v)
{
	mmio_wr(g->regs, off - BQ_GPI_EE, v);
}

static int
gpi_command(struct gpi_ctx *g, bool ev, uint32_t op, uint32_t chid, uint32_t state)
{
	const uint32_t n = g->gpii;
	const uint32_t cx = ev ? EV_CNTXT(n) : CH_CNTXT(n, chid);
	uint32_t now = 0;

	gpi_wr(g, ev ? EV_CMD(n) : CH_CMD(n), (op << 24) | (ev ? 0u : chid));
	for (unsigned t = 0; t < CMD_TIMEOUT_MS * 10u; t++) {
		now = (gpi_rd(g, cx + CX_CONFIG) >> 20) & 0xfu;
		if (now == state) {
			break;
		}
		bq_udelay(100);
	}
	gpi_wr(g, ev ? SRC_EV_IRQ_CLR(n) : SRC_CH_IRQ_CLR(n), ev ? 1u : (1u << chid));
	if (now != state) {
		if (bq_gpi_logs++ < 32u) {
			hakios_say("bq27z561: gpii %u %s %u op %u: st=%u want=%u irq=%#x err=%#x\n",
			    n, ev ? "ev" : "ch", chid, op, now, state, gpi_rd(g, TYPE_IRQ(n)), gpi_rd(g, ERROR_LOG(n)));
		}
		return ETIMEDOUT;
	}
	return 0;
}

static void
gpi_put_tre(struct gpi_ctx *g, bool rx, const struct gpi_tre *t)
{
	uint32_t *wp = rx ? &g->rx_wp : &g->tx_wp;

	memcpy((void *)(g->mem + (rx ? RX_RING : TX_RING) + *wp), t, sizeof(*t));
	*wp = (*wp + GPI_EL_SIZE) % RING_LEN;
}

static void
gpi_doorbell(struct gpi_ctx *g, bool rx)
{
	const uint32_t base = rx ? RX_RING : TX_RING;
	const uint32_t wp = rx ? g->rx_wp : g->tx_wp;

	hakios_cache_clean(g->mem + base, g->mem + base + RING_LEN);
	gpi_wr(g, CH_DB(g->gpii, rx ? 1u : 0u), (uint32_t)(g->mem_pa + base + wp));
}

static int
gpi_wait_done(struct gpi_ctx *g, uint32_t chid)
{
	const uint32_t n = g->gpii;

	for (unsigned t = 0; t < XFER_TIMEOUT_MS * 10u; t++) {
		const uint32_t hw = (uint32_t)(gpi_rd(g, EV_CNTXT(n) + CX_RP_LSB) - (uint32_t)(g->mem_pa + EV_RING));
		int result = -1;

		if (hw == g->ev_rp) {
			bq_udelay(100);
			continue;
		}
		hakios_cache_flush(g->mem + EV_RING, g->mem + EV_RING + EV_LEN);
		while (g->ev_rp != hw) {
			const uint32_t *w = (const uint32_t *)(g->mem + EV_RING + g->ev_rp);
			const uint32_t code = w[2] >> 24;
			const uint32_t status = w[3] & 0xffffu;
			const uint32_t type = (w[3] >> 16) & 0xffu;
			const uint32_t ev_ch = w[3] >> 24;

			if ((type != GPI_EV_XFER_DONE || code == GPI_CODE_ERROR) && bq_gpi_logs++ < 32u) {
				hakios_say("bq27z561: gpi ev type=%#x ch=%u code=%u st=%#x len=%u\n",
				    type, ev_ch, code, status, w[2] & 0xffffffu);
			}
			if (type == GPI_EV_XFER_DONE && ev_ch == chid && result < 0) {
				result = (code == GPI_CODE_ERROR) ? EIO : 0;
			}
			g->ev_rp = (g->ev_rp + GPI_EL_SIZE) % EV_LEN;
			g->ev_wp = (g->ev_wp + GPI_EL_SIZE) % EV_LEN;
		}
		gpi_wr(g, EV_DB(n), (uint32_t)(g->mem_pa + EV_RING + g->ev_wp));
		gpi_wr(g, IEOB_IRQ_CLR(n), 1u);
		if (result >= 0) {
			return result;
		}
	}
	if (bq_gpi_logs++ < 32u) {
		hakios_say("bq27z561: gpii %u ch %u timeout (irq=%#x err=%#x tx=%u rx=%u)\n",
		    n, chid, gpi_rd(g, TYPE_IRQ(n)), gpi_rd(g, ERROR_LOG(n)),
		    (gpi_rd(g, CH_CNTXT(n, 0)) >> 20) & 0xfu, (gpi_rd(g, CH_CNTXT(n, 1)) >> 20) & 0xfu);
	}
	return ETIMEDOUT;
}

static int
gpi_open(struct gpi_ctx *g, uint32_t gpii)
{
	const vm_offset_t regs = g->regs, mem = g->mem;
	const uint64_t mem_pa = g->mem_pa;
	const bool quiet = g->quiet;
	uint64_t ev;
	int e;

	bzero(g, sizeof(*g));
	g->gpii = gpii;
	g->quiet = quiet;
	g->regs = regs ? regs : ml_io_map(BQ_GPI_PA, BQ_GPI_LEN);
	if (!g->regs) {
		return ENOMEM;
	}
	g->mem = mem;
	g->mem_pa = mem_pa;
	if ((((gpi_rd(g, CH_CNTXT(gpii, 0)) | gpi_rd(g, CH_CNTXT(gpii, 1)) | gpi_rd(g, EV_CNTXT(gpii))) >> 20) & 0xfu) != 0) {
		return EBUSY;
	}
	g->owned = true;
	if (!g->mem) {
		if (kmem_alloc_contig(kernel_map, &g->mem, round_page(MEM_LEN), PAGE_MASK, 0, 0,
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS || !g->mem) {
			g->mem = 0;
			return ENOMEM;
		}
		g->mem_pa = kvtophys(g->mem);
		if (!g->mem_pa || g->mem_pa >= (1ULL << 36)) {
			hakios_say("bq27z561: DMA buffer out of 36-bit range (pa %#llx)\n", (unsigned long long)g->mem_pa);
			return ENOMEM;
		}
	}
	bzero((void *)g->mem, MEM_LEN);
	hakios_cache_clean(g->mem, g->mem + MEM_LEN);

	gpi_wr(g, TYPE_IRQ_MSK(gpii), 0x4fu);
	gpi_wr(g, IEOB_IRQ_MSK(gpii), 1u);
	gpi_wr(g, SRC_CH_IRQ_MSK(gpii), 3u);
	gpi_wr(g, SRC_EV_IRQ_MSK(gpii), 1u);
	gpi_wr(g, GLOB_IRQ_EN(gpii), 0xfu);
	gpi_wr(g, GPII_IRQ_EN(gpii), 0xfu);
	gpi_wr(g, MSI_LSB(gpii), 0u);
	gpi_wr(g, MSI_MSB(gpii), 0u);
	gpi_wr(g, CNTXT_SCRATCH(gpii, 0), 0u);
	gpi_wr(g, CNTXT_SCRATCH(gpii, 1), 0u);
	gpi_wr(g, INTSET(gpii), 1u);
	gpi_wr(g, ERROR_LOG(gpii), 0u);

	e = gpi_command(g, true, OP_ALLOCATE, 0, ST_ALLOCATED);
	if (e != 0) {
		return e;
	}
	ev = g->mem_pa + EV_RING;
	gpi_wr(g, EV_CNTXT(gpii) + CX_CONFIG, (GPI_EL_SIZE << 24) | (1u << 16) | 2u);
	gpi_wr(g, EV_CNTXT(gpii) + CX_LENGTH, EV_LEN);
	gpi_wr(g, EV_CNTXT(gpii) + CX_BASE_LSB, (uint32_t)ev);
	gpi_wr(g, EV_CNTXT(gpii) + CX_BASE_MSB, (uint32_t)(ev >> 32));
	gpi_wr(g, EV_DB(gpii) + 4, (uint32_t)(ev >> 32));
	gpi_wr(g, EV_CNTXT(gpii) + CX_INT_MOD, 0u);
	gpi_wr(g, EV_CNTXT(gpii) + CX_MSI_LSB, 0u);
	gpi_wr(g, EV_CNTXT(gpii) + CX_MSI_MSB, 0u);
	gpi_wr(g, EV_CNTXT(gpii) + CX_RPU_LSB, 0u);
	gpi_wr(g, EV_CNTXT(gpii) + CX_RPU_MSB, 0u);
	g->ev_wp = EV_LEN - GPI_EL_SIZE;
	gpi_wr(g, EV_DB(gpii), (uint32_t)(ev + g->ev_wp));

	for (uint32_t k = 0; k < 2 && e == 0; k++) {
		const uint64_t ring = g->mem_pa + (k ? RX_RING : TX_RING);

		e = gpi_command(g, false, OP_ALLOCATE, k, ST_ALLOCATED);
		if (e != 0) {
			break;
		}
		gpi_wr(g, CH_CNTXT(gpii, k) + CX_CONFIG, (GPI_EL_SIZE << 24) | ((k ? 0u : 1u) << 3) | PROTO_GPI);
		gpi_wr(g, CH_CNTXT(gpii, k) + CX_LENGTH, RING_LEN);
		gpi_wr(g, CH_CNTXT(gpii, k) + CX_BASE_LSB, (uint32_t)ring);
		gpi_wr(g, CH_CNTXT(gpii, k) + CX_BASE_MSB, (uint32_t)(ring >> 32));
		gpi_wr(g, CH_DB(gpii, k) + 4, (uint32_t)(ring >> 32));
		gpi_wr(g, CH_SCRATCH(gpii, k, 0), ((1u - k) << 16) | ((BQ_GPI_PROTO_I2C & 0xfu) << 4) | (BQ_GPI_SEID & 7u));
		gpi_wr(g, CH_SCRATCH(gpii, k, 1), 0u);
		gpi_wr(g, CH_SCRATCH(gpii, k, 2), 0u);
		gpi_wr(g, CH_SCRATCH(gpii, k, 3), 0u);
		gpi_wr(g, CH_QOS(gpii, k), 1u);
	}
	for (uint32_t k = 0; k < 2 && e == 0; k++) {
		e = gpi_command(g, false, OP_START, k, ST_STARTED);
	}
	if (!quiet || e != 0) {
		hakios_say("bq27z561: open gpii %u se %u dma %#llx: err %d\n",
		    gpii, BQ_GPI_SEID, (unsigned long long)g->mem_pa, e);
	}
	g->open = (e == 0);
	return e;
}

static void
gpi_close(struct gpi_ctx *g)
{
	const uint32_t n = g->gpii;

	if (!g->regs || !g->owned) {
		return;
	}
	if (g->open) {
		for (uint32_t k = 0; k < 2; k++) {
			(void)gpi_command(g, false, OP_STOP, k, ST_STOPPED);
			(void)gpi_command(g, false, OP_RESET, k, ST_ALLOCATED);
		}
	}
	for (uint32_t k = 0; k < 2; k++) {
		gpi_wr(g, CH_CMD(n), (OP_DEALLOC << 24) | k);
		bq_udelay(1000);
		gpi_wr(g, SRC_CH_IRQ_CLR(n), 1u << k);
	}
	(void)gpi_command(g, true, OP_RESET, 0, ST_ALLOCATED);
	gpi_wr(g, EV_CMD(n), OP_DEALLOC << 24);
	bq_udelay(1000);
	gpi_wr(g, SRC_EV_IRQ_CLR(n), 1u);
	gpi_wr(g, TYPE_IRQ_MSK(n), 0u);
	gpi_wr(g, IEOB_IRQ_MSK(n), 0u);
	gpi_wr(g, SRC_CH_IRQ_MSK(n), 0u);
	gpi_wr(g, SRC_EV_IRQ_MSK(n), 0u);
	gpi_wr(g, GLOB_IRQ_EN(n), 0u);
	gpi_wr(g, GPII_IRQ_EN(n), 0u);
	gpi_wr(g, INTSET(n), 0u);
	g->open = g->owned = false;
}

static int
gpi_i2c_read_reg(struct gpi_ctx *g, uint8_t cmd, uint16_t *out)
{
	static const struct gpi_i2c_clk clk = { 2, 5, 11, 22 };
	struct gpi_tre t;
	uint8_t v[2] = { 0, 0 };
	int e;

	if (!g->open) {
		return EINVAL;
	}
	/* 1. Write 1-byte register command with repeated-start (stretch) */
	t.w[0] = (uint32_t)clk.t_low | ((uint32_t)clk.t_high << 8) | ((uint32_t)clk.t_cycle << 16) | (3u << 24);
	t.w[1] = 0;
	t.w[2] = clk.clk_div & 0xfffu;
	t.w[3] = (GPI_TRE_CONFIG0 << 16) | GPI_TRE_CHAIN;
	gpi_put_tre(g, false, &t);

	t.w[0] = (GPI_I2C_WRITE & 0x1fu) | ((uint32_t)(BQ_GAUGE_ADDR & 0x7fu) << 8) | (1u << 26); /* stretch */
	t.w[1] = 0;
	t.w[2] = 0;
	t.w[3] = (GPI_TRE_GO << 16) | GPI_TRE_CHAIN;
	gpi_put_tre(g, false, &t);

	t.w[0] = cmd;
	t.w[1] = 0;
	t.w[2] = 1u;
	t.w[3] = (GPI_TRE_IMM << 16) | GPI_TRE_IEOT;
	gpi_put_tre(g, false, &t);

	gpi_doorbell(g, false);
	e = gpi_wait_done(g, 0);
	if (e != 0) {
		return e;
	}

	/* 2. Read 2-byte little-endian register value */
	hakios_cache_flush(g->mem + RX_BUF, g->mem + RX_BUF + 64);
	t.w[0] = (uint32_t)(g->mem_pa + RX_BUF);
	t.w[1] = (uint32_t)((g->mem_pa + RX_BUF) >> 32);
	t.w[2] = 2u;
	t.w[3] = (GPI_TRE_DMA << 16) | GPI_TRE_IEOT;
	gpi_put_tre(g, true, &t);

	t.w[0] = (GPI_I2C_READ & 0x1fu) | ((uint32_t)(BQ_GAUGE_ADDR & 0x7fu) << 8);
	t.w[1] = 0;
	t.w[2] = 2u;
	t.w[3] = (GPI_TRE_GO << 16) | GPI_TRE_LINK;
	gpi_put_tre(g, false, &t);

	gpi_doorbell(g, true);
	gpi_doorbell(g, false);
	e = gpi_wait_done(g, 1);
	if (e == 0) {
		hakios_cache_flush(g->mem + RX_BUF, g->mem + RX_BUF + 64);
		memcpy(v, (const void *)(g->mem + RX_BUF), 2);
		*out = (uint16_t)v[0] | ((uint16_t)v[1] << 8);
	}
	return e;
}

/* ---- SMMU passthrough check for QUP1 GPI DMA ---- */

static void
bq_smmu_setup(uint32_t smmu_pa)
{
	vm_offset_t smmu = ml_io_map(smmu_pa, 0x1000u);
	uint32_t nsmr, passthrough_s2cr = 0u;
	static const uint16_t sids[2] = { BQ_SMMU_SID_GPI, BQ_SMMU_SID_QUP1 };

	if (!smmu) {
		return;
	}
	nsmr = mmio_rd(smmu, SMMU_IDR0) & 0xffu;
	if (nsmr > 128u) {
		nsmr = 128u;
	}
	/* Reuse UFS's working passthrough S2CR if present (typically CB0 / 0x0). */
	for (uint32_t i = 0; i < nsmr; i++) {
		uint32_t smr = mmio_rd(smmu, SMMU_SMR(i));
		uint32_t mask = (smr >> 16) & 0x7fffu;

		if ((smr & 0x80000000u) && (((smr ^ BQ_SMMU_SID_UFS) & 0x7fffu & ~mask) == 0)) {
			uint32_t s2cr = mmio_rd(smmu, SMMU_S2CR(i));

			if (((s2cr >> 16) & 3u) != 2u) {
				passthrough_s2cr = s2cr;
			}
			break;
		}
	}
	for (unsigned s = 0; s < 2; s++) {
		uint16_t sid = sids[s];
		uint32_t free_slot = 0xffffffffu;
		bool matched = false;

		for (uint32_t i = 0; i < nsmr; i++) {
			uint32_t smr = mmio_rd(smmu, SMMU_SMR(i));

			if (!(smr & 0x80000000u)) {
				if (free_slot == 0xffffffffu) {
					free_slot = i;
				}
				continue;
			}
			uint32_t mask = (smr >> 16) & 0x7fffu;
			if (((smr ^ sid) & 0x7fffu & ~mask) == 0) {
				uint32_t s2cr = mmio_rd(smmu, SMMU_S2CR(i));

				matched = true;
				if (((s2cr >> 16) & 3u) == 2u) {
					mmio_wr(smmu, SMMU_S2CR(i), passthrough_s2cr);
					hakios_say("bq27z561: smmu sid %#x slot %u: s2cr %#x -> %#x\n", sid, i, s2cr, passthrough_s2cr);
				} else {
					hakios_say("bq27z561: smmu sid %#x slot %u: kept s2cr %#x\n", sid, i, s2cr);
				}
				break;
			}
		}
		if (!matched && free_slot != 0xffffffffu) {
			mmio_wr(smmu, SMMU_S2CR(free_slot), passthrough_s2cr);
			mmio_wr(smmu, SMMU_SMR(free_slot), 0x80000000u | (uint32_t)sid);
			hakios_say("bq27z561: smmu sid %#x -> new slot %u (s2cr %#x)\n", sid, free_slot, passthrough_s2cr);
		}
	}
}

/* ---- polling thread ---- */

static int
bq_poll_once(bool verbose, struct hakios_battery_state *out, uint16_t *flg_out)
{
	static const uint32_t order[] = { 1, 0, 2, 3, 4 };
	uint16_t v_mv = 0, i_raw = 0, t_dk = 0, soc = 0, rem = 0, full = 0, des = 0, cyc = 0, flg = 0;
	int e = EBUSY;

	if (!bq_gcc) {
		return ENOMEM;
	}
	bq_gcc_before = mmio_rd(bq_gcc, BQ_GCC_VOTE_OFF);
	bq_poll_active = true;
	mmio_wr(bq_gcc, BQ_GCC_VOTE_OFF, bq_gcc_before | BQ_GCC_VOTE_BITS);

	bq_gpi.quiet = !verbose;
	for (unsigned i = 0; i < sizeof(order) / sizeof(order[0]) && e == EBUSY; i++) {
		e = gpi_open(&bq_gpi, order[i]);
	}
	if (e == 0) {
		e = gpi_i2c_read_reg(&bq_gpi, 0x08u, &v_mv);
		if (e == 0) e = gpi_i2c_read_reg(&bq_gpi, 0x0cu, &i_raw);
		if (e == 0) e = gpi_i2c_read_reg(&bq_gpi, 0x06u, &t_dk);
		if (e == 0) e = gpi_i2c_read_reg(&bq_gpi, 0x2cu, &soc);
		if (e == 0) e = gpi_i2c_read_reg(&bq_gpi, 0x10u, &rem);
		if (e == 0) e = gpi_i2c_read_reg(&bq_gpi, 0x12u, &full);
		if (e == 0) (void)gpi_i2c_read_reg(&bq_gpi, 0x3cu, &des);
		if (e == 0) (void)gpi_i2c_read_reg(&bq_gpi, 0x2au, &cyc);
		if (e == 0) (void)gpi_i2c_read_reg(&bq_gpi, 0x0au, &flg);
	}
	gpi_close(&bq_gpi);
	mmio_wr(bq_gcc, BQ_GCC_VOTE_OFF, bq_gcc_before);
	bq_poll_active = false;

	if (e != 0) {
		return e;
	}
	if (v_mv < 2500u || v_mv > 5200u) {
		return EIO;
	}
	{
		int16_t cur = (int16_t)i_raw;
		int32_t pct = (int32_t)soc;
		bool fc = (flg & 0x20u) != 0;
		bool dsg = (flg & 0x40u) != 0;
		bool is_full = (pct >= 100 && fc);
		bool ext = (cur > 15) || (!dsg && cur >= 0) || is_full;

		if (pct < 0) pct = 0;
		if (pct > 100) pct = 100;
		bzero(out, sizeof(*out));
		out->size = sizeof(*out);
		out->percent_hundredths = pct * 100;
		out->voltage_uv = (int32_t)v_mv * 1000;
		out->current_ua = (int32_t)cur * 1000;
		out->temperature_hundredths = ((int32_t)t_dk - 2731) * 10;
		out->present = 1;
		out->external = ext ? 1 : 0;
		/* Linux POWER_SUPPLY_STATUS_*: 1 charging, 2 discharging, 3 not charging, 4 full */
		out->status = is_full ? 4 : (cur > 15) ? 1 : ext ? 3 : 2;
		out->charge_uah = (int32_t)rem * 1000;
		out->full_uah = (full ? (int32_t)full : BQ_DESIGN_MAH) * 1000;
		out->design_uah = (des ? (int32_t)des : BQ_DESIGN_MAH) * 1000;
		out->cycles = (int32_t)cyc;
		if (ext) {
			out->usb_type = 1;
			out->usb_voltage_uv = 5000000;
			out->usb_current_ua = cur > 0 ? (int32_t)cur * 1000 : 500000;
		}
		*flg_out = flg;
	}
	return 0;
}

extern void hakios_thermal_gauge(int32_t hundredths);

static void
bq_thread(__unused void *param, __unused wait_result_t result)
{
	const struct hakios_board *board = hakios_board();
	uint32_t polls = 0, failures = 0;
	int prev_ext = -1, prev_status = -1;

	bq_smmu_setup(board->smmu.apps);
	bq_gcc = ml_io_map(board->clocks.gcc, 0x80000u);
	if (!bq_gcc) {
		hakios_say("bq27z561: cannot map GCC at %#x\n", board->clocks.gcc);
		return;
	}
	for (uint32_t tick = 0; !bq_stopping; tick++) {
		struct hakios_battery_state st;
		uint16_t flg = 0;
		int e = bq_poll_once(tick == 0, &st, &flg);

		if (e == 0) {
			bool changed = (prev_ext != st.external || prev_status != st.status);

			polls++;
			hakios_thermal_gauge(st.temperature_hundredths);
			hakios_battery_report(&st);
			if (tick == 0 || (tick % 12u) == 0 || changed) {
				int t_dc = st.temperature_hundredths / 10;

				hakios_say("bq27z561: SOC=%d%%, V=%d mV, I=%d mA, T=%d.%d C, rem=%d/%d mAh (design %d), "
				    "cyc=%d, flg=%#x, ext=%d, st=%d (%u ok, %u err)\n",
				    st.percent_hundredths / 100, st.voltage_uv / 1000, st.current_ua / 1000,
				    t_dc / 10, (t_dc < 0 ? -t_dc : t_dc) % 10,
				    st.charge_uah / 1000, st.full_uah / 1000, st.design_uah / 1000,
				    st.cycles, flg, st.external, st.status, polls, failures);
			}
			prev_ext = st.external;
			prev_status = st.status;
		} else {
			failures++;
			if (failures <= 5 || (failures % 12u) == 0) {
				hakios_say("bq27z561: poll failed (err %d; %u ok, %u err)\n", e, polls, failures);
			}
		}
		assert_wait_timeout(&bq_wait_chan, THREAD_UNINT, BQ_PERIOD_MS, NSEC_PER_MSEC);
		thread_block(THREAD_CONTINUE_NULL);
	}
}

void
hakios_bq27z561_init(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t enabled = 0;
	thread_t thread;

	if (!hakios_board_has(HAKIOS_HAS_BATTERY_BQ27Z561)) {
		return;
	}
	if (!PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	if (board->clocks.gcc == 0 || board->smmu.apps == 0) {
		hakios_say("bq27z561: missing gcc or smmu address in soc.dtsi\n");
		return;
	}
	hakios_say("bq27z561: TI fuel gauge at 0x55 on QUP1 SE5 GPI DMA (design %d mAh); polling every 5 s\n",
	    BQ_DESIGN_MAH);
	if (kernel_thread_start(bq_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_set_thread_name(thread, "bq27z561");
		thread_deallocate(thread);
	}
}

/* At the run's end (loader_return.c; other cores stopped, interrupts off): leave GPII closed and clocks unvoted. */
void
hakios_bq27z561_quiesce(void)
{
	bq_stopping = true;
	if (!bq_poll_active) {
		return;
	}
	gpi_close(&bq_gpi);
	if (bq_gcc) {
		mmio_wr(bq_gcc, BQ_GCC_VOTE_OFF, bq_gcc_before);
	}
	bq_poll_active = false;
}
