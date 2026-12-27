/*
 * SM8850 Adreno 840v2 (gen8_2_1, 0x44050a31) GPU bring-up and runtime driver for HakiOS.
 *
 * Implements the hakios_gpu_* backend consumed by iokit/Kernel/BoardGPU.cpp (service HakiosGPU)
 * when the board lists feature "gpu-a840" (HAKIOS_HAS_GPU_A840).
 *
 * Hardware register layout, power/clock gating, GMU HFI perf/BW tables, ZAP PAS 13, UBWC 6.0,
 * non-context/protect tables, and direct RB0 submission framing are verified against SM8850
 * (pandora / pudding) DT & vendor KGSL.
 *
 * Firmware files loaded from /hakios/fw/ (in the payload ramdisk md1 via hakios_image_file):
 *   gen80200_gmu.bin   Cortex-M3 GMU firmware (112,570 B)
 *   gen80200_sqe.fw    CP SQE microcode (121,172 B, skip first 4-byte header word)
 *   gen80200_zap.mbn   TrustZone PAS 13 ZAP shader ELF (12,288 B, loaded at 0x9959a000)
 *
 * Boot-args:
 *   gpu=1              start Adreno 840v2, run CP_MEM_WRITE self-test, publish HakiosGPU
 *   gpu_speed=N        initial/fixed GX OPP index 1..18 (1=160 MHz .. 18=1200 MHz, default 10=578 MHz)
 *   gpu_thermal=1      opt in to runtime GX/BW votes with thermal=2; boot ceiling OPP gpu_max or lower
 *   gpu_max=N          the highest GX OPP the runtime votes use (needs gpu_thermal): 1..10, default 5 = 342 MHz, 10 = 578 MHz; up to 18 = 1200 MHz with gpu_dcvs
 *   gpu_dcvs=1         the clock follows the load (board/a840_dcvs.h), gpu_max at most, the thermal step's cap over it (needs gpu_thermal)
 *   gpu_dcvs_floor=N   the OPP the clock does not go under while frames come (default 10 = 578 MHz)
 *   gpu_bw=N           DDR BW index 1..11 (default matches gpu_opp_bw[gpu_speed-1])
 *   gpu_thread=N       force IB thread (0=auto: BOTH if first dword is CP_THREAD_CONTROL else BR, 1=BR, 3=BOTH)
 *   gpu_va=N           0: default, 1: expose VA_START/VA_SIZE, 2: +64 KiB unmapped guard per BO
 *   gpu_exact=1        insert CP_WAIT_FOR_IDLE before end timestamp
 *   gpu_log=1          enable verbose submission logging (shared with BoardGPU.cpp)
 */
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "kernel.h"
#include "cache.h"
#include "board.h"
#include "log.h"
#include "time.h"
#include "a840_thermal.h"
#include "a840_dcvs.h"

extern void HakiosGPUStart(void);
extern void HakiosGPUStop(void);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern boolean_t pmap_valid_page(ppnum_t pn);
extern uint32_t gpu_va;
extern uint32_t gpu_log;

HAKIOS_DEFINE_SAY(true)
#define printf say

/* ---- SM8850 (pandora) physical addresses -------------------------------------------------- */

#define A840_GCC_PA             0x00100000ULL
#define A840_GCC_GPU_CFG_AHB    0x71004u
#define A840_GCC_GEMNOC_GFX     0x71010u
#define A840_GCC_GPLL0_VOTE     0x52000u

#define A840_GPU_PA             0x03d00000ULL
#define A840_GPU_SIZE           0x40000u
#define A840_GMU_PA             0x03d37000ULL
#define A840_GMU_SIZE           0x68000u
#define A840_GMU_OFF(dw)        ((uint32_t)(A840_GPU_PA + 4ULL * (dw) - A840_GMU_PA))

#define A840_GPUCC_PA           0x03d90000ULL
#define A840_GPUCC_SIZE         0x9800u
#define A840_GPUCC_SMMU_VOTE    0x7000u
#define A840_GPUCC_CX_GDSCR     0x9080u
#define A840_GPUCC_CX_GDS_HW    0x9094u
#define A840_GPUCC_AHB          0x90bcu
#define A840_GPUCC_CX_GMU       0x90d4u
#define A840_GPUCC_CXO          0x90e4u
#define A840_GPUCC_HUB_CX_INT   0x90e8u
#define A840_GPUCC_GMU_RCG      0x9318u
#define A840_GPUCC_HUB_RCG      0x93f0u

#define A840_SMMU_PA            0x03da0000ULL
#define A840_SMMU_SIZE          0x40000u
#define A840_SMMU_SCR0          0x000u
#define A840_SMMU_ID0           0x020u
#define A840_SMMU_ID1           0x024u
#define A840_SMMU_ID2           0x028u
#define A840_SMMU_SGFSR         0x048u
#define A840_SMMU_SMR(n)        (0x800u + 4u * (n))
#define A840_SMMU_S2CR(n)       (0xc00u + 4u * (n))
#define A840_SMMU_ACTLR         0x32bu

#define A840_CMDDB_PA           0x81c60000ULL
#define A840_CMDDB_SIZE         0x20000u

#define A840_ZAP_PAS            13u
#define A840_ZAP_PA             0x9959a000ULL
#define A840_ZAP_SIZE           0x2000ULL

#define CBCR_CLK_OFF            (1u << 31)
#define CBCR_CLK_ENABLE         (1u << 0)
#define GDSCR_PWR_ON            (1u << 31)

/* ---- GMU / A8XX GPU registers (dword offsets from 0x03d00000) ----------------------------- */

#define GMU_CM3_ITCM_START      0x1b400u
#define GMU_CM3_DTCM_START      0x1c400u
#define GMU_CORE_FW_VERSION     0x1d3f8u
#define GMU_ICACHE_CONFIG       0x1f400u
#define GMU_DCACHE_CONFIG       0x1f401u
#define GMU_SYS_BUS_CONFIG      0x1f40fu
#define GMU_MRC_GBIF_QOS_CTRL   0x1f50bu
#define GMU_PWR_CLK_STATUS      0x1f7e8u
#define GMU_RPMH_POWER_STATE    0x1f7e9u
#define GMU_CX_FAL_INTF         0x1f7ecu
#define GMU_CX_FALNEXT_INTF     0x1f7edu
#define GMU_CM3_SYSRESET        0x1f800u
#define GMU_CM3_BOOT_CONFIG     0x1f801u
#define GMU_CM3_FW_INIT_RESULT  0x1f81cu
#define GMU_CM3_CFG             0x1f82du
#define GMU_HFI_CTRL_STATUS     0x1f980u
#define GMU_HFI_QTBL_INFO       0x1f984u
#define GMU_HFI_QTBL_ADDR       0x1f985u
#define GMU_HFI_CTRL_INIT       0x1f986u
#define GMU_GMU2HOST_INTR_CLR   0x1f991u
#define GMU_GMU2HOST_INTR_INFO  0x1f992u
#define GMU_GMU2HOST_INTR_MASK  0x1f993u
#define GMU_HOST2GMU_INTR_SET   0x1f994u
#define GMU_GENERAL_8           0x1f9c8u
#define GMU_GENERAL_9           0x1f9c9u
#define GMU_GENERAL_10          0x1f9cau
#define GMU_AO_HOST_INTR_STATUS 0x23b05u
#define GMU_AO_GPU_CX_BUSY_ST   0x23b0cu
#define GMU_AO_GPU_CX_BUSY_MASK 0x23b0eu
#define GMU_AHB_FENCE_RANGE_0   0x23b11u
#define GMU_AHB_FENCE_STATUS    0x23b13u
#define GMU_DTCM_BASE           0x10004000u
#define GMU_CHIPID              0x08020100u

#define A8_RBBM_GBIF_HALT       0x00au
#define A8_RBBM_STATUS          0x012u
#define A8_RBBM_INT_CLEAR_CMD   0x061u
#define A8_RBBM_INT_0_MASK      0x062u
#define A8_RBBM_INT_0_STATUS    0x06au
#define A8_RBBM_PERF_SRAM_ST    0x19fu
#define A8_RBBM_PERF_SRAM_CMD   0x449u
#define A8_RBBM_SLICE_SRAM_CMD  0x5e8u
#define A8_CP_RB_BASE           0x800u
#define A8_CP_RB_CNTL           0x802u
#define A8_CP_RB_RPTR_ADDR      0x804u
#define A8_CP_RB_RPTR           0x806u
#define A8_CP_RB_WPTR           0x807u
#define A8_CP_RB_RPTR_ADDR_BV   0x808u
#define A8_CP_RB_RPTR_BV        0x80au
#define A8_CP_SQE_CNTL          0x815u
#define A8_CP_SQE_INSTR_BASE    0x816u
#define A8_CP_APERTURE_CNTL     0x81cu
#define A8_CP_SCRATCH_GLOBAL2   0x82cu
#define A8_CP_APRIV_CNTL_PIPE   0x84du
#define A8_CP_PROTECT_CNTL_PIPE 0x84eu
#define A8_CP_PROTECT_GLOBAL    0x850u
#define A8_CP_PROTECT_PIPE_LAST 0x8afu
#define A8_CP_HW_FAULT_PIPE     0x8b3u
#define A8_CP_INT_STATUS_GLOBAL 0x8b5u
#define A8_CP_INT_STATUS_PIPE   0x8b7u
#define A8_CP_SQE_STATUS_PIPE   0x8bbu
#define A8_CP_ALWAYS_ON_LO      0x8e7u
#define A8_CP_ALWAYS_ON_HI      0x8e8u
#define A8_CP_IB1_BASE_PIPE     0x900u
#define A8_CP_IB1_REM_PIPE      0x902u
#define A8_CP_IB2_BASE_PIPE     0x904u
#define A8_CP_IB2_REM_PIPE      0x906u
#define A8_GBIF_CX_CONFIG       0x3c00u
#define A8_GBIF_QSB_SIDE0       0x3c03u
#define A8_GBIF_HALT            0x3c45u
#define A8_RBBM_SECVID_BASE     0xf800u
#define A8_RBBM_SECVID_SIZE     0xf802u
#define A8_RBBM_SECVID_CNTL     0xf803u

#define A8_RING_BYTES           0x8000u         /* 32 KiB = 8192 dwords, CP_RB_CNTL = 0x20c */
#define A8_RING_WORDS           (A8_RING_BYTES / 4u)
#define A8_RING_IOVA            0x00100000ULL
#define A8_SQE_IOVA             0x00200000ULL
#define A8_SQE_BYTES            0x20000u
#define A8_SCRATCH_IOVA         0x00300000ULL
#define A8_SCRATCH_BYTES        0x4000u         /* 16 KiB: +0x100 memptrs, +0x200 times, +0x800 pwrup */
#define A8_MEMPTRS_OFF          0x100u          /* +0 rptr, +4 fence, +8 bv_rptr, +12 bv_fence */
#define A8_TIMES_OFF            0x200u          /* 64 * 16 bytes = 0x400 (ends at 0x600) */
#define A8_TIMES_SLOTS          64u
#define A8_PWRUP_OFF            0x800u
#define A8_SELF_IB_IOVA         0x00400000ULL
#define A8_SELF_IB_BYTES        0x1000u

/* Dynamic GPU BO VA range inside 36-bit CB0 (avoids GMEM 0x04000000 and low 4 GiB). */
#define A8_VA_START             0x100000000ULL
#define A8_VA_SIZE              0x300000000ULL  /* 12 GiB */
#define A8_VA_GRANULE           0x10000ULL      /* 64 KiB */

#define HFI_QUEUE_DWORDS        1024u
#define HFI_H2F_MSG_BW_TABLE    3u
#define HFI_H2F_MSG_START       10u
#define HFI_H2F_MSG_CORE_START  14u
#define HFI_H2F_MSG_TABLE       15u
#define HFI_H2F_MSG_GX_VOTE     30u
#define HFI_F2H_MSG_ERROR       100u
#define HFI_TABLE_GPU_PERF      1u
#define BCM_CMD(c, v, x, y) \
	(((uint32_t)(c) << 30) | ((uint32_t)(v) << 29) | (((uint32_t)(x) & 0x3fffu) << 14) | ((uint32_t)(y) & 0x3fffu))

/* ---- MMIO & cache helpers ----------------------------------------------------------------- */

static vm_offset_t a8_gcc71, a8_gcc52, a8_gpucc, a8_smmu, a8_gmu, a8_gpu, a8_db;

static inline uint32_t
rd32(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static inline void
wr32(vm_offset_t base, uint32_t off, uint32_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(base + off) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

static inline void
wr64(vm_offset_t base, uint32_t off, uint64_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint64_t *)(base + off) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

static inline uint32_t gmu_rd(uint32_t dw) { return rd32(a8_gmu, A840_GMU_OFF(dw)); }
static inline void gmu_wr(uint32_t dw, uint32_t v) { wr32(a8_gmu, A840_GMU_OFF(dw), v); }
static inline uint32_t gpu_rd(uint32_t dw) { return rd32(a8_gpu, 4u * dw); }
static inline void gpu_wr(uint32_t dw, uint32_t v) { wr32(a8_gpu, 4u * dw, v); }
static inline void gpu_wr64(uint32_t dw, uint64_t v) { gpu_wr(dw, (uint32_t)v); gpu_wr(dw + 1u, (uint32_t)(v >> 32)); }

static inline void
gpu_wr_pipe(uint32_t pipe, uint32_t dw, uint32_t v)
{
	gpu_wr(A8_CP_APERTURE_CNTL, pipe << 12);
	gpu_wr(dw, v);
}

static inline uint32_t
gpu_rd_pipe(uint32_t pipe, uint32_t dw)
{
	gpu_wr(A8_CP_APERTURE_CNTL, pipe << 12);
	return gpu_rd(dw);
}

static uint32_t
poll32(vm_offset_t base, uint32_t off, uint32_t mask, uint32_t want, unsigned us, bool *ok)
{
	uint32_t v = rd32(base, off);
	for (unsigned t = 0; (v & mask) != want && t < us; t += 10) {
		spin_us(10);
		v = rd32(base, off);
	}
	*ok = (v & mask) == want;
	return v;
}

static inline void
to_mem(vm_offset_t va, vm_size_t len)
{
	hakios_cache_flush(va, va + len);
	hakios_barrier();
}

static inline void
clean_mem(vm_offset_t va, vm_size_t len)
{
	hakios_cache_clean(va, va + len);
	hakios_barrier();
}

/* ---- Serialized SM8850 TrustZone SIP SMC (with INTERRUPTED + WAITQ_SLEEP) ----------------- */

#define A8_SCM_FN(svc, cmd) ((1ULL << 30) | (2ULL << 24) | (((uint64_t)(svc) & 0xffu) << 8) | ((cmd) & 0xffu))
#define A8_SCM_ARGS(n)      ((uint64_t)(n) & 0xfu)
#define A8_SCM_RW           2u
#define A8_SCM_WAITQ_SLEEP  2u
#define A8_SCM_SVC_WAITQ    0x24u
#define A8_SCM_WAITQ_RESUME 0x02u
#define A8_SCM_WAITQ_CTX    0x03u
#define A8_SCM_WAKE_ONE     1u

struct a8_scm_res {
	uint64_t a0, a1, a2, a3;
};

static LCK_GRP_DECLARE(a8_scm_grp, "hakios_a840_scm");
static LCK_MTX_DECLARE(a8_scm_lock, &a8_scm_grp);

static void
a8_scm_raw(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, struct a8_scm_res *res)
{
	uint64_t a0 = fn, a6 = 0;

	for (uint32_t i = 0; i < (1u << 20); i++) {
		register uint64_t r0 __asm__("x0") = a0;
		register uint64_t r1 __asm__("x1") = arginfo;
		register uint64_t r2 __asm__("x2") = x2;
		register uint64_t r3 __asm__("x3") = x3;
		register uint64_t r4 __asm__("x4") = x4;
		register uint64_t r5 __asm__("x5") = x5;
		register uint64_t r6 __asm__("x6") = a6;
		register uint64_t r7 __asm__("x7") = 0;

		__asm__ volatile ("smc #0"
		    : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r7)
		    :
		    : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		res->a0 = r0;
		res->a1 = r1;
		res->a2 = r2;
		res->a3 = r3;
		if (r0 != 1) {
			return;
		}
		a0 = 1;
		a6 = r6;
	}
	res->a0 = (uint64_t)-1000LL;
}

static void
a8_scm(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, struct a8_scm_res *res)
{
	lck_mtx_lock(&a8_scm_lock);
	a8_scm_raw(fn, arginfo, x2, x3, x4, x5, res);
	for (unsigned n = 0; res->a0 == A8_SCM_WAITQ_SLEEP && n < 16; n++) {
		uint64_t call = res->a2;
		struct a8_scm_res w = { 0, 0, 0, 0 };

		for (unsigned ms = 0; ms < 5000; ms++) {
			a8_scm_raw(A8_SCM_FN(A8_SCM_SVC_WAITQ, A8_SCM_WAITQ_CTX), A8_SCM_ARGS(0), 0, 0, 0, 0, &w);
			if (w.a0 == 0 && w.a2 == A8_SCM_WAKE_ONE) {
				break;
			}
			sleep_us(1000);
		}
		a8_scm_raw(A8_SCM_FN(A8_SCM_SVC_WAITQ, A8_SCM_WAITQ_RESUME), A8_SCM_ARGS(1), call, 0, 0, 0, res);
	}
	lck_mtx_unlock(&a8_scm_lock);
}

void hakios_a840_scm(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5,
    uint64_t *a0, uint64_t *a1, uint64_t *a2, uint64_t *a3);
void
hakios_a840_scm(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5,
    uint64_t *a0, uint64_t *a1, uint64_t *a2, uint64_t *a3)
{
	struct a8_scm_res res = { 0, 0, 0, 0 };

	a8_scm(fn, arginfo, x2, x3, x4, x5, &res);
	if (a0) *a0 = res.a0;
	if (a1) *a1 = res.a1;
	if (a2) *a2 = res.a2;
	if (a3) *a3 = res.a3;
}

/* ---- cmd-db lookup ------------------------------------------------------------------------ */

static uint16_t
db16(uint32_t off)
{
	return (uint16_t)(rd32(a8_db, off & ~3u) >> (8u * (off & 3u)));
}

static bool
cmddb_find(const char *res, uint32_t *addr, uint32_t *aux, uint32_t *auxlen)
{
	uint32_t key[2] = { 0, 0 };

	if (!a8_db) {
		return false;
	}
	for (unsigned i = 0; i < 8 && res[i]; i++) {
		key[i / 4] |= (uint32_t)(uint8_t)res[i] << (8u * (i % 4));
	}
	for (unsigned i = 0; i < 8; i++) {
		uint32_t h = 8u + 16u * i;
		if (!db16(h)) {
			break;
		}
		uint32_t entries = 144u + db16(h + 2u), data = 144u + db16(h + 4u);
		unsigned count = db16(h + 6u);
		for (unsigned j = 0; j < count && entries + 24u * (j + 1u) <= A840_CMDDB_SIZE; j++) {
			uint32_t e = entries + 24u * j;
			if (rd32(a8_db, e) == key[0] && rd32(a8_db, e + 4u) == key[1]) {
				*addr = rd32(a8_db, e + 16u);
				*auxlen = db16(e + 20u);
				*aux = data + db16(e + 22u);
				return true;
			}
		}
	}
	return false;
}

static unsigned
cmddb_levels(const char *res, uint16_t *out, unsigned max)
{
	uint32_t addr, aux, len;

	if (!cmddb_find(res, &addr, &aux, &len)) {
		return 0;
	}
	unsigned n = MIN(len / 2u, max);
	for (unsigned k = 0; k < n; k++) {
		out[k] = db16(aux + 2u * k);
	}
	return n;
}

static bool
arc_vote(uint32_t level, const uint16_t *pri, unsigned np, const uint16_t *sec, unsigned ns, uint32_t *vote)
{
	unsigned p = 0, s = 0, j;

	for (j = 0; j < np; j++) {
		if (pri[j] >= level) {
			p = j;
			break;
		}
	}
	if (j == np) {
		return false;
	}
	for (j = 0; j < ns; j++) {
		if (sec[j] >= level) {
			s = j;
			break;
		} else if (sec[j]) {
			s = j;
		}
	}
	*vote = ((uint32_t)(pri[p] & 0xffffu) << 16) | (s << 8) | p;
	return true;
}

/* ---- 3-level 4 KiB QSMMU v500 Stage-1 Page Tables ----------------------------------------- */

#define A8_SMMU_PERM_R          (1u << 0)
#define A8_SMMU_PERM_W          (1u << 1)
#define A8_SMMU_PERM_X          (1u << 2)
#define A8_SMMU_PERM_PRIV       (1u << 3)

#define A8_SMMU_CB_SCTLR        0x000u
#define A8_SMMU_CB_ACTLR        0x004u
#define A8_SMMU_CB_TCR2         0x010u
#define A8_SMMU_CB_TTBR0        0x020u
#define A8_SMMU_CB_TTBR1        0x028u
#define A8_SMMU_CB_TCR          0x030u
#define A8_SMMU_CB_MAIR0        0x038u
#define A8_SMMU_CB_MAIR1        0x03cu
#define A8_SMMU_CB_FSR          0x058u
#define A8_SMMU_CB_FAR          0x060u
#define A8_SMMU_CB_FSYNR0       0x068u
#define A8_SMMU_CB_TLBIASID     0x610u
#define A8_SMMU_CB_TLBIVAL      0x620u
#define A8_SMMU_CB_TLBSYNC      0x7f0u
#define A8_SMMU_CB_TLBSTATUS    0x7f4u
#define A8_SMMU_TLBI_MAX_PAGES  512u

/*
 * Each 16 KiB kernel page gives 4 physically-valid 4 KiB SMMU table pages.
 * Keeping up to 4096 4 KiB tables covers up to 8 GiB of simultaneously mapped GPU buffers.
 */
#define A8_MAX_TABLES           4096u

struct a8_pt_page {
	uint64_t *va;
	uint64_t pa;
	bool dirty;
};

struct a8_smmu_ctx {
	const char *name;
	unsigned bank, asid, input_bits, oas, start_level;
	uint32_t cb_off, gr1_off;
	struct a8_pt_page *tables;
	unsigned max_tables, count;
	/* Spare 4K sub-pages from the last 16K kmem_alloc */
	vm_offset_t slab_va;
	unsigned slab_left;
	bool enabled;
};

static struct a8_smmu_ctx gmu_ctx, gpu_ctx;
static struct a8_pt_page gmu_tables[64];
static struct a8_pt_page gpu_tables[A8_MAX_TABLES];

static int
a8_pt_alloc(struct a8_smmu_ctx *c)
{
	if (c->count >= c->max_tables) {
		printf("adreno840: %s SMMU table pool full (%u)\n", c->name, c->max_tables);
		return -1;
	}
	if (c->slab_left == 0) {
		vm_offset_t va = 0;
		if (kmem_alloc(kernel_map, &va, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			return -1;
		}
		c->slab_va = va;
		c->slab_left = PAGE_SIZE / 4096u;
	}
	vm_offset_t pva = c->slab_va;
	c->slab_va += 4096u;
	c->slab_left--;
	uint64_t ppa = kvtophys(pva);
	if (!ppa || (ppa & 0xfffu) || (ppa >> c->oas) != 0) {
		printf("adreno840: %s SMMU table pa %#llx invalid for oas %u\n", c->name, ppa, c->oas);
		return -1;
	}
	unsigned idx = c->count++;
	c->tables[idx].va = (uint64_t *)pva;
	c->tables[idx].pa = ppa;
	c->tables[idx].dirty = true;
	return (int)idx;
}

static struct a8_pt_page *
a8_pt_find(struct a8_smmu_ctx *c, uint64_t pa)
{
	/* Binary-ish linear scan is tiny on miss, plus 1-entry cache for sequential 2 MiB runs. */
	for (unsigned i = 0; i < c->count; i++) {
		if (c->tables[i].pa == pa) {
			return &c->tables[i];
		}
	}
	return NULL;
}

static uint64_t
a8_pte_attr(unsigned perm)
{
	/* Normal non-cacheable (MAIR attr0=0x44), outer shareable (SH=2), AF=1, nG=1, page type 3. */
	uint64_t attr = (1ULL << 11) | (1ULL << 10) | (2ULL << 8) | 3ULL;

	if (!(perm & A8_SMMU_PERM_X)) {
		attr |= 3ULL << 53;             /* UXN | PXN */
	}
	if (!(perm & A8_SMMU_PERM_PRIV)) {
		attr |= 1ULL << 6;              /* AP[1]=1 unprivileged (GMU icache needs PRIV AP[1]=0!) */
	}
	if (!(perm & A8_SMMU_PERM_W)) {
		attr |= 1ULL << 7;              /* AP[2]=1 read-only */
	}
	return attr;
}

static bool
a8_smmu_map_one(struct a8_smmu_ctx *c, uint64_t iova, uint64_t pa, unsigned perm)
{
	if (((iova | pa) & 0xfffu) || (iova >> c->input_bits) != 0 || (pa >> c->oas) != 0) {
		return false;
	}
	struct a8_pt_page *cur = &c->tables[0];
	for (unsigned level = c->start_level; level < 3u; level++) {
		unsigned shift = 39u - 9u * level;
		unsigned width = (level == c->start_level) ? (c->input_bits - shift) : 9u;
		unsigned slot = (unsigned)((iova >> shift) & ((1u << width) - 1u));
		uint64_t e = cur->va[slot];
		if (!e) {
			int nidx = a8_pt_alloc(c);
			if (nidx < 0) {
				return false;
			}
			cur->va[slot] = c->tables[nidx].pa | 3ULL;
			cur->dirty = true;
			cur = &c->tables[nidx];
		} else {
			cur = a8_pt_find(c, e & 0x0000fffffffff000ULL);
			if (!cur) {
				return false;
			}
		}
	}
	unsigned lslot = (unsigned)((iova >> 12) & 511u);
	cur->va[lslot] = pa | a8_pte_attr(perm);
	cur->dirty = true;
	return true;
}

static void
a8_smmu_commit(struct a8_smmu_ctx *c)
{
	for (unsigned i = 0; i < c->count; i++) {
		if (c->tables[i].dirty) {
			clean_mem((vm_offset_t)c->tables[i].va, 4096u);
			c->tables[i].dirty = false;
		}
	}
	hakios_barrier();
}

static bool
a8_smmu_tlb_sync(struct a8_smmu_ctx *c)
{
	bool ok = false;

	wr32(a8_smmu, c->cb_off + A8_SMMU_CB_TLBSYNC, 0u);
	(void)poll32(a8_smmu, c->cb_off + A8_SMMU_CB_TLBSTATUS, 1u, 0u, 10000u, &ok);
	return ok;
}

static bool
a8_smmu_unmap_range(struct a8_smmu_ctx *c, uint64_t iova, uint64_t bytes)
{
	if (((iova | bytes) & 0xfffu) || bytes == 0 || !c->enabled) {
		return false;
	}
	uint64_t pages = bytes >> 12;
	for (uint64_t off = 0; off < bytes; off += 4096u) {
		uint64_t va = iova + off;
		struct a8_pt_page *cur = &c->tables[0];
		for (unsigned level = c->start_level; level < 3u && cur; level++) {
			unsigned shift = 39u - 9u * level;
			unsigned width = (level == c->start_level) ? (c->input_bits - shift) : 9u;
			uint64_t e = cur->va[(va >> shift) & ((1u << width) - 1u)];
			cur = e ? a8_pt_find(c, e & 0x0000fffffffff000ULL) : NULL;
		}
		if (cur) {
			cur->va[(va >> 12) & 511u] = 0;
			cur->dirty = true;
		}
	}
	a8_smmu_commit(c);
	if (pages > A8_SMMU_TLBI_MAX_PAGES) {
		wr32(a8_smmu, c->cb_off + A8_SMMU_CB_TLBIASID, c->asid);
	} else {
		uint64_t asid_hi = (uint64_t)c->asid << 48;
		for (uint64_t p = 0; p < pages; p++) {
			wr64(a8_smmu, c->cb_off + A8_SMMU_CB_TLBIVAL, asid_hi | ((iova >> 12) + p));
		}
	}
	return a8_smmu_tlb_sync(c);
}

static unsigned
a8_width_code(unsigned bits)
{
	switch (bits) {
	case 32: return 0;
	case 36: return 1;
	case 40: return 2;
	case 42: return 3;
	case 44: return 4;
	case 48: return 5;
	default: return 1;
	}
}

static bool
a8_smmu_ctx_init(struct a8_smmu_ctx *c, const char *name, struct a8_pt_page *pool, unsigned max_tables,
    unsigned bank, unsigned asid, unsigned input_bits)
{
	static const uint8_t oas_tbl[16] = { 32, 36, 40, 42, 44, 48 };
	uint32_t id1 = rd32(a8_smmu, A840_SMMU_ID1);
	uint32_t id2 = rd32(a8_smmu, A840_SMMU_ID2);
	unsigned oas = ((id2 >> 4) & 15u) < 6u ? oas_tbl[(id2 >> 4) & 15u] : 36u;
	if (oas > 40u) {
		oas = 40u;
	}
	uint32_t page_sz = (id1 & (1u << 31)) ? 0x10000u : 0x1000u;
	uint32_t numpage = 1u << (((id1 >> 28) & 7u) + 1u);
	uint32_t cb_off = numpage * page_sz + bank * page_sz;
	if (cb_off + 0x1000u > A840_SMMU_SIZE) {
		printf("adreno840: SMMU bank %u at %#x out of window\n", bank, cb_off);
		return false;
	}

	bzero(c, sizeof(*c));
	c->name = name;
	c->bank = bank;
	c->asid = asid;
	c->input_bits = input_bits;
	c->oas = oas;
	c->start_level = 4u - ((input_bits - 12u + 8u) / 9u);
	c->cb_off = cb_off;
	c->gr1_off = page_sz;
	c->tables = pool;
	c->max_tables = max_tables;
	if (a8_pt_alloc(c) < 0) {
		return false;
	}
	return true;
}

static bool
a8_smmu_ctx_enable(struct a8_smmu_ctx *c)
{
	a8_smmu_commit(c);
	/* If a previous hot-run left this context enabled, cleanly disable it first. */
	if (rd32(a8_smmu, c->cb_off + A8_SMMU_CB_SCTLR) & 1u) {
		wr32(a8_smmu, c->cb_off + A8_SMMU_CB_SCTLR, 0u);
		(void)a8_smmu_tlb_sync(c);
	}
	uint32_t tcr = (2u << 30) | (1u << 23) | 0x2000u | (64u - c->input_bits);
	uint32_t tcr2 = (7u << 15) | (1u << 4) | a8_width_code(c->oas);
	uint64_t ttbr0 = ((uint64_t)c->asid << 48) | c->tables[0].pa;
	uint64_t ttbr1 = ((uint64_t)c->asid << 48);

	wr32(a8_smmu, c->gr1_off + 4u * c->bank, 0x1f300u);              /* CBAR: S1 translation */
	wr32(a8_smmu, c->gr1_off + 0x800u + 4u * c->bank, 1u);           /* CBA2R: AArch64 */
	wr32(a8_smmu, c->cb_off + A8_SMMU_CB_ACTLR, A840_SMMU_ACTLR);
	wr32(a8_smmu, c->cb_off + A8_SMMU_CB_TCR2, tcr2);
	wr64(a8_smmu, c->cb_off + A8_SMMU_CB_TTBR0, ttbr0);
	wr64(a8_smmu, c->cb_off + A8_SMMU_CB_TTBR1, ttbr1);
	wr32(a8_smmu, c->cb_off + A8_SMMU_CB_TCR, tcr);
	wr32(a8_smmu, c->cb_off + A8_SMMU_CB_MAIR0, 0xff44u);
	wr32(a8_smmu, c->cb_off + A8_SMMU_CB_MAIR1, 0u);
	wr32(a8_smmu, c->cb_off + A8_SMMU_CB_FSR, 0xffffffffu);
	wr32(a8_smmu, c->cb_off + A8_SMMU_CB_TLBIASID, c->asid);
	(void)a8_smmu_tlb_sync(c);
	/* SCTLR: M|TRE|AFE|CFRE|CFIE|HUPCF(bit 8)|ASIDPNE(bit 12) = 0x1167 */
	wr32(a8_smmu, c->cb_off + A8_SMMU_CB_SCTLR, 0x1167u);

	uint32_t sctlr = rd32(a8_smmu, c->cb_off + A8_SMMU_CB_SCTLR);
	c->enabled = (sctlr & 1u) != 0;
	printf("adreno840: SMMU %s bank %u (cb %#x, in %u, oas %u, root %#llx, tables %u): sctlr %#x tcr %#x actlr %#x\n",
	    c->name, c->bank, c->cb_off, c->input_bits, c->oas, c->tables[0].pa, c->count, sctlr,
	    rd32(a8_smmu, c->cb_off + A8_SMMU_CB_TCR), rd32(a8_smmu, c->cb_off + A8_SMMU_CB_ACTLR));
	return c->enabled;
}

static void
a8_smmu_route_sid(unsigned slot, uint16_t sid, unsigned bank)
{
	wr32(a8_smmu, A840_SMMU_S2CR(slot), bank & 0xffu);              /* TYPE=0 (Translation), CBNDX=bank */
	wr32(a8_smmu, A840_SMMU_SMR(slot), (1u << 31) | (sid & 0x7fffu));
	printf("adreno840: SMMU slot %u: SID %u -> bank %u (smr %#x s2cr %#x)\n", slot, sid, bank,
	    rd32(a8_smmu, A840_SMMU_SMR(slot)), rd32(a8_smmu, A840_SMMU_S2CR(slot)));
}

/* ---- Kernel-allocated SMMU-mapped buffers ------------------------------------------------- */

struct a8_buf {
	const char *name;
	uint64_t iova, bytes;
	unsigned perm;
	vm_offset_t va;
};

static struct a8_buf gmu_bufs[] = {
	{ "icache", 0x00004000ULL, 0xffc000ULL, A8_SMMU_PERM_R | A8_SMMU_PERM_W | A8_SMMU_PERM_X | A8_SMMU_PERM_PRIV, 0 },
	{ "dummy",  0x60000000ULL, 0x004000ULL, A8_SMMU_PERM_R | A8_SMMU_PERM_W, 0 },
	{ "log",    0x60004000ULL, 0x004000ULL, A8_SMMU_PERM_R | A8_SMMU_PERM_W, 0 },
	{ "hfi",    0x60008000ULL, 0x004000ULL, A8_SMMU_PERM_R | A8_SMMU_PERM_W, 0 },
	{ "debug",  0x60400000ULL, 0x007000ULL, A8_SMMU_PERM_R | A8_SMMU_PERM_W, 0 },
};
#define A8_GMU_NBUFS (sizeof(gmu_bufs) / sizeof(gmu_bufs[0]))

static struct a8_buf gpu_bufs[] = {
	{ "ring",    A8_RING_IOVA,    A8_RING_BYTES,    A8_SMMU_PERM_R | A8_SMMU_PERM_W, 0 },
	{ "sqe",     A8_SQE_IOVA,     A8_SQE_BYTES,     A8_SMMU_PERM_R | A8_SMMU_PERM_X, 0 },
	{ "scratch", A8_SCRATCH_IOVA, A8_SCRATCH_BYTES, A8_SMMU_PERM_R | A8_SMMU_PERM_W, 0 },
	{ "self_ib", A8_SELF_IB_IOVA, A8_SELF_IB_BYTES, A8_SMMU_PERM_R | A8_SMMU_PERM_W, 0 },
};
#define A8_GPU_NBUFS (sizeof(gpu_bufs) / sizeof(gpu_bufs[0]))

static bool
a8_alloc_map_bufs(struct a8_smmu_ctx *c, struct a8_buf *bufs, unsigned n)
{
	for (unsigned i = 0; i < n; i++) {
		struct a8_buf *b = &bufs[i];
		if (!b->va) {
			if (kmem_alloc(kernel_map, &b->va, round_page((vm_size_t)b->bytes),
			    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
				printf("adreno840: %s %s: kmem_alloc(%#llx) failed\n", c->name, b->name, b->bytes);
				return false;
			}
		} else {
			bzero((void *)b->va, (size_t)b->bytes);
		}
		for (uint64_t off = 0; off < b->bytes; off += 4096u) {
			uint64_t pa = kvtophys(b->va + (vm_offset_t)off);
			if (!pa || !a8_smmu_map_one(c, b->iova + off, pa, b->perm)) {
				printf("adreno840: %s %s: map failed at +%#llx (pa %#llx)\n", c->name, b->name, off, pa);
				return false;
			}
		}
		to_mem(b->va, (vm_size_t)b->bytes);
	}
	return true;
}

/* ---- SM8850 OPP / BW tables & HFI transport ----------------------------------------------- */

static const struct { uint32_t hz, level; } a8_gpu_opps[] = {
	{ 160000000, 0x32 }, { 191000000, 0x33 }, { 222000000, 0x34 }, { 282000000, 0x36 },
	{ 342000000, 0x38 }, { 382000000, 0x3c }, { 422000000, 0x40 }, { 461000000, 0x4c },
	{ 500000000, 0x50 }, { 578000000, 0x80 }, { 646000000, 0x90 }, { 726000000, 0xc0 },
	{ 826000000, 0xe0 }, { 902000000, 0x100 }, { 1000000000, 0x180 }, { 1050000000, 0x1a0 },
	{ 1100000000, 0x1b0 }, { 1200000000, 0x1c0 },
};
static const struct { uint32_t hz, level; } a8_gmu_opps[] = {
	{ 475000000, 0x38 }, { 575000000, 0x40 }, { 700000000, 0x80 }, { 750000000, 0x100 },
};
static const uint32_t a8_ddr_kbps[] = {
	0, 2136718, 5285156, 6074218, 6672899, 8171875, 10687500, 12449218, 14398437, 16500000, 18671875, 20832031,
};
static const uint8_t a8_opp_bw[] = { 1, 1, 1, 2, 2, 2, 3, 3, 3, 3, 5, 5, 7, 7, 9, 9, 11, 11 };
static const struct { const char *name; uint32_t buswidth; bool fixed; uint32_t perfmode; } a8_bcms[] = {
	{ "SH0", 16, false, 0 }, { "MC0", 4, false, 0 }, { "ACV", 0, true, 1u << 2 },
};

#define A8_NGPU (1u + (unsigned)(sizeof(a8_gpu_opps) / sizeof(a8_gpu_opps[0])))
#define A8_NGMU (1u + (unsigned)(sizeof(a8_gmu_opps) / sizeof(a8_gmu_opps[0])))
#define A8_NBW  ((unsigned)(sizeof(a8_ddr_kbps) / sizeof(a8_ddr_kbps[0])))
#define A8_NBCM ((unsigned)(sizeof(a8_bcms) / sizeof(a8_bcms[0])))

static uint32_t a8_hfi_seq;
static uint32_t a8_chip_id = 0x44050a31u;
static uint32_t a8_perf_idx = 10u;              /* default 578 MHz (balanced speed/thermals) */
static uint32_t a8_gpu_exact, a8_gpu_thread;
static bool a8_zap_ok, a8_oob_held, a8_gmu_runs, a8_gx_lost;
static _Atomic bool a8_ready, a8_draining;
static LCK_GRP_DECLARE(a8_vote_grp, "hakios_a840_vote");
static LCK_MTX_DECLARE(a8_vote_lock, &a8_vote_grp);
static struct a8_thermal a8_th;
static uint32_t a8_bw_ceiling;
static bool a8_dynamic;                 /* initialized before the thermal thread starts */
/*
 * With gpu_dcvs on, the DCVS thread (a8_dcvs_thread) votes the clock by load; the thermal thread only gives it a cap
 * (a8_dcvs_cap), until a vote goes unconfirmed: then the thermal thread's retries at the minimum own the clock, as
 * without it. a8_times_lock: the ring timestamps (a8_collect_times), read by submissions, the statistics and it.
 */
static bool a8_dcvs_on;
static uint32_t a8_dcvs_floor_opp = A8_DCVS_FLOOR_OPP;
static uint32_t a8_dcvs_cap;            /* 0: no cap yet (__atomic loads and stores) */
static uint64_t a8_dcvs_ticks, a8_dcvs_longest; /* submissions finished since it looked: their time, the longest (a8_times_lock) */
static uint64_t a8_dcvs_gap_abs, a8_last_submit;
static int a8_dcvs_chan;
static LCK_MTX_DECLARE(a8_times_lock, &a8_vote_grp);
/*
 * Runtime HFI exchanges (the votes, under a8_vote_lock): why the last one failed and after how long, for the
 * "unconfirmed" lines; the slowest answered one and how many, printed by the DCVS thread every 10 s and reset.
 * a8_votes_put_off: votes not sent because GX was not on (nothing sent, the clock is still the confirmed one).
 * a8_th_busy*: the thermal thread's looks that found a8_vote_lock taken (thermal thread only; the total read by
 * the DCVS thread).
 */
static const char *a8_hfi_why = "";
static uint32_t a8_hfi_us, a8_hfi_slowest_us, a8_hfi_answered, a8_votes_put_off;
static uint32_t a8_th_busy, a8_th_busy_total;
static bool a8_th_healthy = true;
#define A8_TH_BUSY_LOOKS 8u             /* in a row (2 s at th_period_ms=250): the DCVS thread is stuck, not just voting */

static uint32_t *
hfi_q(unsigned q)
{
	return (uint32_t *)gmu_bufs[3].va + 6u + 12u * q;
}

/* Until v107 2 ms, and a reply already in the queue was dropped once 2 ms had passed: under load (12-25: locationd's
 * fsyncs, the CPUs by load) one came at 2777 us, its vote "unconfirmed" and the GPU kept at its minimum; answered
 * ones took up to 1 ms. The callers are the DCVS thread (a vote every 16 ms at most) and the thermal thread (250 ms). */
#define A8_HFI_RUNTIME_US 10000u

static bool
hfi_failed(const char *why, uint64_t start)
{
	a8_hfi_why = why;
	a8_hfi_us = (uint32_t)MIN(now_us() - start, (uint64_t)UINT32_MAX);
	return false;
}

static bool
hfi_exchange(uint32_t id, uint32_t *msg, uint32_t dwords, bool runtime)
{
	/* A boot handshake can wait for firmware. Never spend seconds spinning in th_thread. At runtime the wait for the
	 * GMU's interrupt is A8_HFI_RUNTIME_US; what has come by then is read whatever the time (the queue bounds it). */
	uint64_t start = now_us(), deadline = runtime ? start + A8_HFI_RUNTIME_US : 0;
	bool strict_vote = a8_dynamic && id == HFI_H2F_MSG_GX_VOTE;
	uint32_t *cq = hfi_q(0), *rq = hfi_q(1);
	uint32_t *cdata = (uint32_t *)(gmu_bufs[3].va + 0x1000u);
	uint32_t *rdata = (uint32_t *)(gmu_bufs[3].va + 0x2000u);
	uint32_t seq = (++a8_hfi_seq) % 0xfffu;

	msg[0] = (seq << 20) | (dwords << 8) | id;
	to_mem((vm_offset_t)cq, 48u);
	uint32_t w = cq[11], r = cq[10];
	uint32_t space = (r - w - 1u) & (HFI_QUEUE_DWORDS - 1u);
	if (w >= HFI_QUEUE_DWORDS || r >= HFI_QUEUE_DWORDS || space < ((dwords + 3u) & ~3u)) {
		printf("adreno840: HFI cmd queue full (r %u w %u)\n", r, w);
		return hfi_failed("command queue full", start);
	}
	for (uint32_t i = 0; i < dwords; i++) {
		cdata[w] = msg[i];
		w = (w + 1u) % HFI_QUEUE_DWORDS;
	}
	for (; w % 4u; w = (w + 1u) % HFI_QUEUE_DWORDS) {
		cdata[w] = 0xfafafafau;
	}
	clean_mem((vm_offset_t)cdata, 0x1000u);
	cq[11] = w;
	clean_mem((vm_offset_t)cq, 48u);
	gmu_wr(GMU_HOST2GMU_INTR_SET, 1u);

	for (unsigned tries = 0; tries < 8u; tries++) {
		bool ok = false;
		uint64_t now = now_us();
		if (runtime && now >= deadline) {
			return hfi_failed("10 ms passed before an interrupt", start);
		}
		unsigned wait = runtime ? (unsigned)(deadline - now) : 1000000u;
		uint32_t info = poll32(a8_gmu, A840_GMU_OFF(GMU_GMU2HOST_INTR_INFO), 1u, 1u, wait, &ok);
		if (!ok) {
			to_mem((vm_offset_t)cq, 48u);
			printf("adreno840: HFI id %u seq %u timeout (intr %#x cmd r %u w %u)\n", id, seq, info, cq[10], cq[11]);
			return hfi_failed("no interrupt", start);
		}
		gmu_wr(GMU_GMU2HOST_INTR_CLR, 1u);
		for (;;) {
			to_mem((vm_offset_t)rq, 48u);
			to_mem((vm_offset_t)rdata, 0x1000u);
			uint32_t ri = rq[10];
			if (ri >= HFI_QUEUE_DWORDS || rq[11] >= HFI_QUEUE_DWORDS) {
				return hfi_failed("reply queue indices out of range", start);
			}
			if (ri == rq[11]) {
				rq[8] = 1u;
				clean_mem((vm_offset_t)rq, 48u);
				break;
			}
			uint32_t resp[19] = { 0 }, hdr = rdata[ri], size = (hdr >> 8) & 0xffu;
			if (!size || size > 19u || size > ((rq[11] - ri) & (HFI_QUEUE_DWORDS - 1u))) {
				printf("adreno840: HFI resp size %u invalid (hdr %#x)\n", size, hdr);
				return hfi_failed("reply size invalid", start);
			}
			for (uint32_t i = 0; i < size; i++) {
				resp[i] = rdata[ri];
				ri = (ri + 1u) % HFI_QUEUE_DWORDS;
			}
			ri = ((ri + 3u) & ~3u) % HFI_QUEUE_DWORDS;
			rq[10] = ri;
			clean_mem((vm_offset_t)rq, 48u);
			if ((resp[0] & 0xffu) == HFI_F2H_MSG_ERROR) {
				printf("adreno840: HFI fw error code %u (%#x %#x)\n", resp[1], resp[2], resp[3]);
				if (strict_vote) {
					return hfi_failed("firmware error", start);
				}
				continue;
			}
			uint32_t rseq = (resp[1] >> 20) & 0xfffu;
			if (rseq != seq || (strict_vote && !a8_vote_ack_matches(hdr, resp[1], msg[0]))) {
				continue;
			}
			if (resp[2] != 0) {
				printf("adreno840: HFI id %u rejected: err %u (hdr %#x)\n", id, resp[2], resp[0]);
				return hfi_failed("rejected", start);
			}
			if (runtime) {
				uint32_t us = (uint32_t)MIN(now_us() - start, (uint64_t)UINT32_MAX);
				a8_hfi_answered++;
				a8_hfi_slowest_us = MAX(a8_hfi_slowest_us, us);
			}
			return true;
		}
	}
	return hfi_failed("8 interrupts, no reply of ours", start);
}

static bool
hfi_send(uint32_t id, uint32_t *msg, uint32_t dwords)
{
	return hfi_exchange(id, msg, dwords, false);
}

/* A vote not sent: GX was not on (GMU_PWR_CLK_STATUS bits 0-1). Until v106 that counted as an unconfirmed vote, the
 * clock "unknown", though nothing had been sent. Now the vote waits for the next look; GX staying off is
 * a8_gx_is_on's to find (on the next submission). Under a8_vote_lock. */
static void
a8_vote_put_off(uint32_t opp, uint32_t gx)
{
	uint32_t n = ++a8_votes_put_off;

	if (n <= 5u || n % 100u == 0) {
		printf("adreno840: GX not on (pwr_clk_status %#x): vote for OPP %u put off (%u so far)\n", gx, opp, n);
	}
}

/* After bring-up only the thermal thread and the DCVS thread send HFI messages, both under a8_vote_lock. Normal
 * stop drains this critical section before touching the GMU. Panic quiesce runs with other CPUs parked. */
bool
hakios_a840_thermal_step(uint32_t step, uint32_t most, bool valid, bool cool)
{
	if (!a8_dynamic) {
		return false;
	}
	if (!lck_mtx_try_lock(&a8_vote_lock)) {
		/* The DCVS thread is voting (it holds the lock across an HFI exchange): this look is skipped and the
		 * last answer stands. Until v106 a taken lock answered "unhealthy" and the thermal guard ended the run
		 * ("GPU unavailable or votes failed" with no vote failed, 12-25). A8_TH_BUSY_LOOKS in a row: stuck. */
		__atomic_store_n(&a8_th_busy_total, a8_th_busy_total + 1u, __ATOMIC_RELAXED);
		return a8_th_healthy && ++a8_th_busy < A8_TH_BUSY_LOOKS;
	}
	a8_th_busy = 0;
	bool online = !a8_draining && a8_ready && a8_gmu_runs && a8_oob_held && !__atomic_load_n(&a8_gx_lost, __ATOMIC_RELAXED);
	if (online && a8_dcvs_on && !a8_th.failures) {
		/* by load: only the cap, the DCVS thread takes it within a tick (no sensor reading: the lowest) */
		uint32_t top = MAX(a8_th.ceiling, A8_THERMAL_MAX_OPP);
		uint32_t cap = valid ? MIN(a8_thermal_cap(step, most, top), a8_th.ceiling) : 1u;
		__atomic_store_n(&a8_dcvs_cap, cap, __ATOMIC_RELAXED);
	} else if (online) {
		uint32_t perf = a8_thermal_request(&a8_th, step, most, valid, cool, now_us());
		uint32_t gx = perf ? gmu_rd(GMU_PWR_CLK_STATUS) : 0;
		if (perf && (gx & 3u) != 0) {
			a8_vote_put_off(perf, gx);
		} else if (perf) {
			uint32_t bw = MIN(a8_bw_ceiling, (uint32_t)a8_opp_bw[perf - 1u]);
			uint32_t vote[4] = { 0, 1u, perf, bw };
			bool ack = hfi_exchange(HFI_H2F_MSG_GX_VOTE, vote, 4u, true);
			a8_thermal_result(&a8_th, perf, ack, now_us());
			__atomic_store_n(&a8_perf_idx, a8_th.confirmed, __ATOMIC_RELAXED);
			if (ack) {
				printf("adreno840: thermal GX vote acknowledged: OPP %u (%u MHz), bw %u, step %u/%u\n",
				    perf, a8_gpu_opps[perf - 1u].hz / 1000000u, bw, step, most);
			} else {
				printf("adreno840: thermal OPP %u unconfirmed, GPU clock unknown (%u/%u); %s; HFI: %s after %u us\n",
				    perf, a8_th.failures, A8_THERMAL_FAILURES,
				    a8_th.failures == A8_THERMAL_FAILURES ? "votes disabled" : "retry at minimum only", a8_hfi_why, a8_hfi_us);
			}
		}
	}
	bool healthy = online && a8_th.failures < A8_THERMAL_FAILURES;
	a8_th_healthy = healthy;
	lck_mtx_unlock(&a8_vote_lock);
	return healthy;
}

/* ---- PM4 ringbuffer & fence/timing state -------------------------------------------------- */

static uint32_t a8_wptr, a8_fence, a8_timed_fence;
static uint64_t a8_ticks;
static uint32_t a8_timed_count, a8_timed_by[7];
static bool a8_need_ctx_reset = true;
static struct {
	uint32_t seq, count, dw0, dwn;
	uint64_t ib0, ibn;
} a8_hist[8];

static inline uint32_t
pm4_parity(uint32_t v)
{
	return (0x9669u >> (0xfu & (v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^ (v >> 16) ^ (v >> 20) ^ (v >> 24) ^ (v >> 28)))) & 1u;
}

static inline uint32_t
pkt7(uint32_t op, uint32_t cnt)
{
	return 0x70000000u | cnt | (pm4_parity(cnt) << 15) | ((op & 0x7fu) << 16) | (pm4_parity(op) << 23);
}

static inline uint32_t
pkt4(uint32_t reg, uint32_t cnt)
{
	return 0x40000000u | cnt | (pm4_parity(cnt) << 7) | ((reg & 0x3ffffu) << 8) | (pm4_parity(reg) << 27);
}

static inline void
ring_put(uint32_t v)
{
	((uint32_t *)gpu_bufs[0].va)[a8_wptr] = v;
	a8_wptr = (a8_wptr + 1u) % A8_RING_WORDS;
}

static inline void
ring_put_n(uint32_t op, const uint32_t *p, uint32_t n)
{
	ring_put(pkt7(op, n));
	for (uint32_t i = 0; i < n; i++) {
		ring_put(p[i]);
	}
}

static void
ring_kick(void)
{
	clean_mem(gpu_bufs[0].va, A8_RING_BYTES);
	for (unsigned tries = 0; tries < 200u; tries++) {
		gpu_wr(A8_CP_RB_WPTR, a8_wptr);
		if (!(gmu_rd(GMU_AHB_FENCE_STATUS) & 1u)) {
			return;
		}
		spin_us(10);
	}
	printf("adreno840: WPTR %u fenced after 200 retries (fence status %#x)\n", a8_wptr, gmu_rd(GMU_AHB_FENCE_STATUS));
}

static bool
ring_idle(unsigned ms)
{
	uint32_t rptr = 0, st = 0;

	for (unsigned t = 0; t < ms * 10u; t++) {
		rptr = gpu_rd(A8_CP_RB_RPTR);
		st = gpu_rd(A8_RBBM_STATUS);
		if (rptr == a8_wptr && !(st & ~1u)) {
			return true;
		}
		spin_us(100);
	}
	printf("adreno840: ring not idle: rptr %u bv %u wptr %u rbbm %#x int %#x sqe %#x cp_int %#x\n",
	    rptr, gpu_rd(A8_CP_RB_RPTR_BV), a8_wptr, st, gpu_rd(A8_RBBM_INT_0_STATUS),
	    gpu_rd(A8_CP_SQE_STATUS_PIPE), gpu_rd(A8_CP_INT_STATUS_GLOBAL));
	return false;
}

static bool
a8_gx_is_on(void)
{
	if (__atomic_load_n(&a8_gx_lost, __ATOMIC_RELAXED)) {
		return false;
	}
	uint32_t st = gmu_rd(GMU_PWR_CLK_STATUS);
	if ((st & 3u) == 0) {
		return true;
	}
	for (unsigned i = 0; i < 5000u; i++) {
		spin_us(10);
		if ((gmu_rd(GMU_PWR_CLK_STATUS) & 3u) == 0) {
			return true;
		}
	}
	__atomic_store_n(&a8_gx_lost, true, __ATOMIC_RELAXED);
	printf("adreno840: GX LOST POWER/CLK (pwr_clk_status %#x rpmh %#x cx_busy %#x gmu2host %#x)\n",
	    gmu_rd(GMU_PWR_CLK_STATUS), gmu_rd(GMU_RPMH_POWER_STATE), gmu_rd(GMU_AO_GPU_CX_BUSY_ST),
	    gmu_rd(GMU_GMU2HOST_INTR_INFO));
	return false;
}

static bool
a8_oob_set(void)
{
	bool ok = false;

	gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 30);
	(void)poll32(a8_gmu, A840_GMU_OFF(GMU_GMU2HOST_INTR_INFO), 1u << 31, 1u << 31, 100000u, &ok);
	gmu_wr(GMU_GMU2HOST_INTR_CLR, 1u << 31);
	if (ok) {
		a8_oob_held = true;
	}
	return ok;
}

static void
a8_oob_clear(void)
{
	if (a8_oob_held) {
		gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 31);
		a8_oob_held = false;
	}
}

/* ---- A840 non-context, protect, and bicubic tables (verified from SM8850 KGSL/Mesa) ------- */

struct a8_pipe_reg {
	uint32_t off, val, pipes;
};

static const struct a8_pipe_reg a840_nonctxt[] = {
	{ 0x00814, 0x00000101, 0x1 }, { 0x08702, 0x00000800, 0x6 }, { 0x08600, 0x00200000, 0x6 },
	{ 0x09e0a, 0x00000001, 0x6 }, { 0x09e0d, 0x10010000, 0x6 }, { 0x09e64, 0x00000002, 0x6 },
	{ 0x09e50, 0x00000003, 0x6 }, { 0x09f20, 0x00000200, 0x6 }, { 0x09e22, 0x00500000, 0x6 },
	{ 0x09e23, 0x00500050, 0x6 }, { 0x08e01, 0x00000020, 0x6 }, { 0x08e07, 0x00000068, 0x2 },
	{ 0x08e06, 0x00002200, 0x2 }, { 0x08e09, 0x12000000, 0x2 }, { 0x08f01, 0x00000007, 0x2 },
	{ 0x08f02, 0x00004000, 0x2 }, { 0x00440, 0x00000001, 0x1 }, { 0x005ec, 0x00000001, 0x1 },
	{ 0x0007d, 0x70809060, 0x1 }, { 0x0007e, 0x30000000, 0x1 }, { 0x00010, 0x00000030, 0x1 },
	{ 0x00011, 0x00000030, 0x1 }, { 0x0002f, 0x0fffffff, 0x1 }, { 0x00008, 0x22122212, 0x1 },
	{ 0x0009d, 0x00000040, 0x1 }, { 0x0ae03, 0x05000000, 0x1 }, { 0x0ae05, 0x00000008, 0x1 },
	{ 0x0ae09, 0x00c21800, 0x1 }, { 0x0ae0a, 0x00300000, 0x1 }, { 0x0ae0b, 0x00000002, 0x1 },
	{ 0x0ae0f, 0x0000003f, 0x1 }, { 0x0ae6c, 0x00004000, 0x1 }, { 0x0ae73, 0x00020000, 0x1 },
	{ 0x0ae74, 0x01000000, 0x1 }, { 0x0ae76, 0x00000080, 0x1 }, { 0x0ae6b, 0x00000080, 0x1 },
	{ 0x0ae6d, 0x0001ff00, 0x1 }, { 0x0b600, 0x10100000, 0x1 }, { 0x0b602, 0x04000720, 0x1 },
	{ 0x00e01, 0x80080000, 0x1 }, { 0x00f01, 0x00001000, 0x1 }, { 0x00f02, 0x00000800, 0x1 },
	{ 0x00e12, 0x010240e0, 0x1 }, { 0x00e10, 0x00000020, 0x1 }, { 0x0a600, 0x00008000, 0x6 },
	{ 0x0a639, 0x00500050, 0x6 }, { 0x0a63a, 0x00600060, 0x6 }, { 0x0a63b, 0x00200020, 0x6 },
	{ 0x0a63c, 0x00000020, 0x6 }, { 0x09741, 0x00000001, 0x6 },
};

#define A8_PROT_RO(r, l) ((((uint32_t)(l) & 0x3fffu) << 18) | ((uint32_t)(r) & 0x3ffffu))
#define A8_PROT_NA(r, l) ((1u << 31) | A8_PROT_RO(r, l))
static const uint32_t a840_protect[] = {
	A8_PROT_RO(0x00008, 0x039b), A8_PROT_RO(0x003b4, 0x008b), A8_PROT_NA(0x00440, 0x001f),
	A8_PROT_RO(0x00580, 0x005f), A8_PROT_NA(0x005e0, 0x011f), A8_PROT_RO(0x0074a, 0x0005),
	A8_PROT_RO(0x00759, 0x001b), A8_PROT_NA(0x00775, 0x000a), A8_PROT_RO(0x00789, 0x0000),
	A8_PROT_RO(0x0078c, 0x0013), A8_PROT_NA(0x00800, 0x0029), A8_PROT_NA(0x00837, 0x00af),
	A8_PROT_RO(0x008e7, 0x00c9), A8_PROT_NA(0x008ec, 0x00c3), A8_PROT_NA(0x009b1, 0x0250),
	A8_PROT_NA(0x00c07, 0x0008), A8_PROT_RO(0x00ce0, 0x0001), A8_PROT_RO(0x00df0, 0x0000),
	A8_PROT_NA(0x00df1, 0x0000), A8_PROT_NA(0x00e01, 0x0000), A8_PROT_NA(0x00e03, 0x1fff),
	A8_PROT_NA(0x03c00, 0x00c5), A8_PROT_RO(0x03cc6, 0x0039), A8_PROT_NA(0x03d00, 0x1fff),
	A8_PROT_NA(0x08600, 0x01ff), A8_PROT_NA(0x08e00, 0x00ff), A8_PROT_RO(0x08f00, 0x0000),
	A8_PROT_NA(0x08f01, 0x01be), A8_PROT_NA(0x09600, 0x01ff), A8_PROT_RO(0x0981a, 0x02e5),
	A8_PROT_NA(0x09e00, 0x01ff), A8_PROT_NA(0x0a600, 0x01ff), A8_PROT_NA(0x0a82e, 0x0000),
	A8_PROT_NA(0x0ae00, 0x0000), A8_PROT_NA(0x0ae02, 0x0004), A8_PROT_NA(0x0ae08, 0x0006),
	A8_PROT_NA(0x0ae10, 0x00bf), A8_PROT_RO(0x0aed0, 0x002f), A8_PROT_NA(0x0af00, 0x027f),
	A8_PROT_NA(0x0b600, 0x1fff), A8_PROT_NA(0x0dc00, 0x1fff), A8_PROT_RO(0x0fc00, 0x1fff),
	A8_PROT_NA(0x18400, 0x003f), A8_PROT_RO(0x18440, 0x013f), A8_PROT_NA(0x18580, 0x1fff),
	A8_PROT_NA(0x1b400, 0x1fff), A8_PROT_NA(0x1f400, 0x0477), A8_PROT_RO(0x1f878, 0x0507),
	A8_PROT_NA(0x1f930, 0x0329), A8_PROT_NA(0x1fd80, 0x1fff), A8_PROT_NA(0x27800, 0x007f),
	A8_PROT_RO(0x27880, 0x0385), A8_PROT_NA(0x27882, 0x0009), A8_PROT_NA(0x27c06, 0x0000),
};

static const uint32_t a840_bicubic[20] = {
	0x00000000, 0x3fe05ff4, 0x3fa0ebee, 0x3f5193ed, 0x3f0243f0, 0x00000000, 0x3fd093e8, 0x3f4133dc,
	0x3ea1dfdb, 0x3e0283e0, 0x0000ac2b, 0x0000f01d, 0x00114412, 0x0021980a, 0x0051ec05, 0x0000380e,
	0x3ff09001, 0x3fc10bfa, 0x3f9193f7, 0x3f7227f7,
};

/* ---- GPU BO VA free-list allocator -------------------------------------------------------- */

static struct { uint64_t start, size; } a8_va_free[1024];
static unsigned a8_va_free_count, a8_va_holes;
static uint64_t a8_va_used, a8_va_lost;
static uint32_t a8_va_live, a8_va_refused;

static uint64_t
a8_va_span(uint64_t size)
{
	uint64_t span = (size + (A8_VA_GRANULE - 1ULL)) & ~(A8_VA_GRANULE - 1ULL);
	return gpu_va >= 2 ? span + A8_VA_GRANULE : span;
}

/* ---- Bring-up helpers --------------------------------------------------------------------- */

static bool
a8_branch_on(uint32_t cbcr, const char *name)
{
	bool ok = false;
	uint32_t v = rd32(a8_gpucc, cbcr);

	if (!(v & CBCR_CLK_OFF)) {
		return true;
	}
	wr32(a8_gpucc, cbcr, v | CBCR_CLK_ENABLE);
	v = poll32(a8_gpucc, cbcr, CBCR_CLK_OFF, 0u, 500u, &ok);
	if (!ok) {
		printf("adreno840: clock %s stayed off (%#x)\n", name, v);
	}
	return ok;
}

static bool
a8_set_rcg(uint32_t cmd_off, uint32_t cfg_val)
{
	bool ok = false;

	wr32(a8_gpucc, cmd_off + 4u, cfg_val);
	wr32(a8_gpucc, cmd_off, rd32(a8_gpucc, cmd_off) | 1u);
	(void)poll32(a8_gpucc, cmd_off, 1u, 0u, 1000u, &ok);
	return ok;
}

static bool
a8_power_and_clocks(void)
{
	bool ok = false;

	a8_gcc71 = ml_io_map(A840_GCC_PA + A840_GCC_GPU_CFG_AHB - 4u, 0x1000);
	a8_gcc52 = ml_io_map(A840_GCC_PA + A840_GCC_GPLL0_VOTE, 0x1000);
	a8_gpucc = ml_io_map(A840_GPUCC_PA, A840_GPUCC_SIZE);
	a8_smmu = ml_io_map(A840_SMMU_PA, A840_SMMU_SIZE);
	a8_gmu = ml_io_map(A840_GMU_PA, A840_GMU_SIZE);
	a8_gpu = ml_io_map(A840_GPU_PA, A840_GPU_SIZE);
	a8_db = ml_io_map(A840_CMDDB_PA, A840_CMDDB_SIZE);
	if (!a8_gcc71 || !a8_gcc52 || !a8_gpucc || !a8_smmu || !a8_gmu || !a8_gpu || !a8_db) {
		printf("adreno840: MMIO map failed\n");
		return false;
	}

	uint32_t cfg_ahb = rd32(a8_gcc71, 4u);
	if (!(cfg_ahb & CBCR_CLK_ENABLE)) {
		wr32(a8_gcc71, 4u, cfg_ahb | CBCR_CLK_ENABLE);
		spin_us(50);
	}

	uint32_t g = rd32(a8_gpucc, A840_GPUCC_CX_GDSCR);
	if (!(g & GDSCR_PWR_ON)) {
		wr32(a8_gpucc, A840_GPUCC_CX_GDSCR, g & ~1u);
		uint32_t hw = poll32(a8_gpucc, A840_GPUCC_CX_GDS_HW, GDSCR_PWR_ON, GDSCR_PWR_ON, 1000u, &ok);
		if (!ok) {
			printf("adreno840: CX GDSC did not power on (gdscr %#x hw %#x)\n",
			    rd32(a8_gpucc, A840_GPUCC_CX_GDSCR), hw);
			return false;
		}
	}
	(void)a8_branch_on(A840_GPUCC_CXO, "cxo");
	(void)a8_branch_on(A840_GPUCC_HUB_CX_INT, "hub_cx_int");
	(void)a8_branch_on(A840_GPUCC_CX_GMU, "cx_gmu");
	if (!a8_branch_on(A840_GPUCC_AHB, "ahb") || !a8_branch_on(A840_GPUCC_SMMU_VOTE, "smmu_vote")) {
		return false;
	}

	/* Vote GPLL0 bits 15/16 and raise GMU (200 MHz) + HUB (150 MHz) RCGs. */
	uint32_t gpll = rd32(a8_gcc52, 0u);
	wr32(a8_gcc52, 0u, gpll | (1u << 15) | (1u << 16));
	spin_us(50);
	bool gmu_rcg = a8_set_rcg(A840_GPUCC_GMU_RCG, 0x505u);
	bool hub_rcg = a8_set_rcg(A840_GPUCC_HUB_RCG, 0x603u);

	/* Unlock GPU slices/TSENS via TrustZone SCM GPU_INIT_REGS (svc 0x28 cmd 1, arg 0x9). */
	struct a8_scm_res r;
	a8_scm(A8_SCM_FN(0x28, 0x01), A8_SCM_ARGS(1), (1u << 0) | (1u << 3), 0, 0, 0, &r);
	printf("adreno840: CX+clocks up (gmu_rcg %u hub_rcg %u), SCM GPU_INIT_REGS -> a0=%#llx a1=%#llx\n",
	    gmu_rcg, hub_rcg, r.a0, r.a1);
	return r.a0 == 0;
}

static bool
a8_gmu_fw_load(const uint8_t *fw, uint64_t len)
{
	unsigned itcm = 0, dtcm = 0, mem = 0, bad = 0;

	for (uint64_t off = 0; off + 16u <= len;) {
		uint32_t h[4];
		memcpy(h, fw + off, 16u);
		uint32_t addr = h[0], size = h[1];
		const uint8_t *data = fw + off + 16u;
		if (size > len - off - 16u) {
			printf("adreno840: GMU fw truncated at %#llx\n", off);
			return false;
		}
		off += 16u + (uint64_t)size;
		if (size == 0) {
			continue;
		}
		bool tcm = addr < 0x4000u || (addr >= GMU_DTCM_BASE && addr - GMU_DTCM_BASE < 0x4000u);
		if (tcm) {
			if (size < 4u) {
				continue;
			}
			if ((size & 3u) || (addr & 3u)) {
				return false;
			}
			uint32_t reg = (addr < 0x4000u) ? (GMU_CM3_ITCM_START + (addr >> 2)) :
			    (GMU_CM3_DTCM_START + ((addr - GMU_DTCM_BASE) >> 2));
			for (uint32_t k = 0; k < size / 4u; k++) {
				uint32_t w;
				memcpy(&w, data + 4u * k, 4u);
				gmu_wr(reg + k, w);
			}
			for (uint32_t k = 0; k < size / 4u; k++) {
				uint32_t w;
				memcpy(&w, data + 4u * k, 4u);
				if (gmu_rd(reg + k) != w) {
					bad++;
				}
			}
			if (addr < 0x4000u) {
				itcm += size;
			} else {
				dtcm += size;
			}
			continue;
		}
		struct a8_buf *dst = NULL;
		for (unsigned i = 0; i < A8_GMU_NBUFS; i++) {
			if (addr >= gmu_bufs[i].iova && size <= gmu_bufs[i].bytes &&
			    addr - gmu_bufs[i].iova <= gmu_bufs[i].bytes - size) {
				dst = &gmu_bufs[i];
				break;
			}
		}
		if (!dst) {
			printf("adreno840: GMU fw block %#x+%#x matches no buffer\n", addr, size);
			return false;
		}
		vm_offset_t dst_va = dst->va + (vm_offset_t)(addr - dst->iova);
		memcpy((void *)dst_va, data, size);
		clean_mem(dst_va, size);
		mem += size;
	}
	printf("adreno840: GMU fw loaded (ITCM %#x DTCM %#x mem %#x bad %u ver %#x)\n",
	    itcm, dtcm, mem, bad, gmu_rd(GMU_CORE_FW_VERSION));
	return bad == 0;
}

static void
a8_hfi_init_table(void)
{
	struct a8_buf *h = &gmu_bufs[3];
	uint32_t *t = (uint32_t *)h->va;

	bzero(t, (size_t)h->bytes);
	t[0] = 0u;
	t[1] = 24u + 3u * 48u;
	t[2] = 24u >> 2;
	t[3] = 48u >> 2;
	t[4] = 3u;
	t[5] = 3u;
	for (uint32_t q = 0; q < 3u; q++) {
		uint32_t *qh = t + 6u + 12u * q;
		qh[0] = 1u;
		qh[1] = (uint32_t)h->iova + 0x1000u * (q + 1u);
		qh[2] = (10u << 8) | q;
		qh[3] = 0x1000u >> 2;
		qh[6] = 1u;
		qh[7] = 1u;
		qh[8] = 1u;
	}
	clean_mem(h->va, (vm_size_t)h->bytes);
}

static bool
a8_gmu_start_and_hfi(const uint8_t *gmu_fw, uint64_t gmu_len)
{
	bool ok = false;

	/* Hold CM3 in reset if a previous run left it active. */
	if (gmu_rd(GMU_CM3_SYSRESET) != 1u) {
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		spin_us(100);
	}
	gmu_wr(GMU_CX_FALNEXT_INTF, 1u);
	gmu_wr(GMU_CX_FAL_INTF, 1u);
	if (!a8_gmu_fw_load(gmu_fw, gmu_len)) {
		return false;
	}
	a8_hfi_init_table();
	gmu_wr(GMU_CM3_FW_INIT_RESULT, 0u);
	gmu_wr(GMU_CM3_BOOT_CONFIG, 0x02u);
	gmu_wr(GMU_HFI_QTBL_ADDR, (uint32_t)gmu_bufs[3].iova);
	gmu_wr(GMU_HFI_QTBL_INFO, 1u);
	gmu_wr(GMU_AHB_FENCE_RANGE_0, (1u << 31) | (0x32u << 18) | 0x8c0u);
	gmu_wr(GMU_CM3_CFG, 0x4052u);
	gmu_wr(GMU_GENERAL_10, GMU_CHIPID);
	gmu_wr(GMU_GENERAL_8, ((uint32_t)gmu_bufs[2].iova & 0xfffff000u) |
	    ((uint32_t)(gmu_bufs[2].bytes / 0x1000u - 1u) & 0xffu));

	/* A840 GBIF setup (GBIF_CX_CONFIG written twice per Linux a8xx). */
	for (uint32_t i = 0; i < 4u; i++) {
		gpu_wr(A8_GBIF_QSB_SIDE0 + i, 0x00071e20u);
	}
	gpu_wr(A8_GBIF_CX_CONFIG, 0x20023000u);
	gpu_wr(A8_GBIF_CX_CONFIG, 0x20023000u);
	gmu_wr(GMU_MRC_GBIF_QOS_CTRL, 0x33u);
	gmu_wr(GMU_SYS_BUS_CONFIG, 1u);
	gmu_wr(GMU_ICACHE_CONFIG, 1u);
	gmu_wr(GMU_DCACHE_CONFIG, 1u);

	uint32_t ver = gmu_rd(GMU_CORE_FW_VERSION);
	uint32_t mask = (ver <= 0x20010004u) ? 0xffffffffu : 0x1ffu;
	uint32_t want = (ver <= 0x20010004u) ? 0xbabefaceu : 0x100u;
	gmu_wr(GMU_CM3_SYSRESET, 1u);
	gmu_wr(GMU_GENERAL_9, 0u);
	gmu_wr(GMU_CM3_SYSRESET, 0u);
	a8_gmu_runs = true;

	uint32_t r = poll32(a8_gmu, A840_GMU_OFF(GMU_CM3_FW_INIT_RESULT), mask, want, 100000u, &ok);
	if (!ok) {
		printf("adreno840: GMU boot timed out (init_result %#x, ao_irq %#x)\n", r, gmu_rd(GMU_AO_HOST_INTR_STATUS));
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		a8_gmu_runs = false;
		return false;
	}
	gmu_wr(GMU_HFI_CTRL_INIT, 1u);
	r = poll32(a8_gmu, A840_GMU_OFF(GMU_HFI_CTRL_STATUS), 1u, 1u, 10000u, &ok);
	if (!ok) {
		printf("adreno840: GMU HFI ctrl not ready (%#x)\n", r);
		return false;
	}

	/* Send HFI_H2F_MSG_TABLE (GPU perf + GMU CX perf tables). */
	static uint16_t gfx[32], gmxc[32], mx[32], cx[32];
	unsigned ngfx = cmddb_levels("gfx.lvl", gfx, 32u);
	unsigned ngmxc = cmddb_levels("gmxc.lvl", gmxc, 32u);
	unsigned nmx = cmddb_levels("mx.lvl", mx, 32u);
	unsigned ncx = cmddb_levels("cx.lvl", cx, 32u);
	const uint16_t *sec = ngmxc ? gmxc : mx;
	unsigned nsec = ngmxc ? ngmxc : nmx;
	if (!ngfx || !nmx || !ncx || !nsec) {
		printf("adreno840: cmd-db levels missing (gfx %u gmxc %u mx %u cx %u)\n", ngfx, ngmxc, nmx, ncx);
		return false;
	}
	static uint32_t pmsg[7 + 3 * A8_NGPU + 2 * A8_NGMU];
	bzero(pmsg, sizeof(pmsg));
	pmsg[1] = 0u;
	pmsg[2] = HFI_TABLE_GPU_PERF;
	pmsg[3] = A8_NGPU;
	pmsg[4] = 3u;
	uint32_t *g = pmsg + 5;
	for (unsigned i = 0; i < A8_NGPU; i++) {
		uint32_t level = i ? a8_gpu_opps[i - 1u].level : 0u, gxv = 0, dep = 0xffffffffu;
		if (!arc_vote(level, gfx, ngfx, sec, nsec, &gxv)) {
			return false;
		}
		if (i) {
			unsigned j;
			for (j = 0; j < nmx && mx[j] < level; j++) {
			}
			if (j == nmx) {
				return false;
			}
			dep = (0x3fffu << 14) | (j << 8) | 0xffu;
		}
		g[3u * i] = gxv;
		g[3u * i + 1u] = dep;
		g[3u * i + 2u] = i ? a8_gpu_opps[i - 1u].hz / 1000u : 0u;
	}
	uint32_t *c = g + 3u * A8_NGPU;
	c[0] = A8_NGMU;
	c[1] = 2u;
	for (unsigned i = 0; i < A8_NGMU; i++) {
		uint32_t level = i ? a8_gmu_opps[i - 1u].level : 0u, cxv = 0;
		if (!arc_vote(level, cx, ncx, mx, nmx, &cxv)) {
			return false;
		}
		c[2u + 2u * i] = cxv;
		c[3u + 2u * i] = i ? a8_gmu_opps[i - 1u].hz / 1000u : 0u;
	}
	if (!hfi_send(HFI_H2F_MSG_TABLE, pmsg, (uint32_t)(sizeof(pmsg) / 4u))) {
		printf("adreno840: HFI perf table failed\n");
		return false;
	}

	/* Send HFI_H2F_MSG_BW_TABLE (DDR + CNOC BCM votes). */
	static uint32_t bw[160];
	uint32_t *cnoc_addrs = bw + 6, *cnoc_data = bw + 12, *ddr_addrs = bw + 24, *ddr_data = bw + 32;
	uint32_t unit[A8_NBCM], width[A8_NBCM], vcd[A8_NBCM];
	bzero(bw, sizeof(bw));
	for (unsigned j = 0; j < A8_NBCM; j++) {
		uint32_t addr, aux, len;
		if (!cmddb_find(a8_bcms[j].name, &addr, &aux, &len) || len < 8u) {
			printf("adreno840: cmd-db BCM %s missing\n", a8_bcms[j].name);
			return false;
		}
		unit[j] = db16(aux) | ((uint32_t)db16(aux + 2u) << 16);
		width[j] = db16(aux + 4u);
		vcd[j] = db16(aux + 6u) & 0xffu;
		ddr_addrs[j] = addr;
	}
	for (unsigned i = 0; i < A8_NBW; i++) {
		for (unsigned j = 0; j < A8_NBCM; j++) {
			bool commit = (j == A8_NBCM - 1u) || (vcd[j] != vcd[j + 1u]);
			uint32_t v;
			if (!a8_ddr_kbps[i]) {
				v = BCM_CMD(commit, 0, 0, 0);
			} else if (a8_bcms[j].fixed) {
				v = BCM_CMD(commit, 1, 0, a8_bcms[j].perfmode);
			} else {
				uint64_t peak = (uint64_t)a8_ddr_kbps[i] * width[j] / a8_bcms[j].buswidth;
				peak = peak * 1000ULL / unit[j];
				uint32_t vote = (uint32_t)MAX(1ULL, MIN(peak, 0x3fffULL));
				v = BCM_CMD(commit, 1, vote, vote);
			}
			ddr_data[8u * i + j] = v;
		}
	}
	bw[1] = A8_NBW;
	bw[3] = A8_NBCM;
	for (unsigned j = 0; j < A8_NBCM; j++) {
		if (ddr_data[j] & (1u << 30)) {
			bw[5] |= 1u << j;
		}
	}
	uint32_t cn0, aux, len;
	if (!cmddb_find("CN0", &cn0, &aux, &len)) {
		printf("adreno840: cmd-db CN0 missing\n");
		return false;
	}
	cnoc_addrs[0] = cn0;
	bw[2] = 1u;
	cnoc_data[0] = BCM_CMD(1, 0, 0, 0);
	cnoc_data[6] = BCM_CMD(1, 1, 0, 1);
	bw[4] = 1u;
	if (!hfi_send(HFI_H2F_MSG_BW_TABLE, bw, 160u)) {
		printf("adreno840: HFI bw table failed\n");
		return false;
	}

	uint32_t fw_start[2] = { 0, 0 }, start[1] = { 0 };
	if (!hfi_send(HFI_H2F_MSG_CORE_START, fw_start, 2u) || !hfi_send(HFI_H2F_MSG_START, start, 1u)) {
		printf("adreno840: HFI CORE_FW_START/START failed\n");
		return false;
	}

	/* Vote GX OPP + DDR BW BEFORE OOB GPU_SET (Linux a6xx_gmu_resume order!). */
	gmu_wr(GMU_GMU2HOST_INTR_CLR, ~0u);
	gmu_wr(GMU_GMU2HOST_INTR_MASK, ~(1u << 23));
	uint32_t perf = a8_perf_idx, bwi = 0;
	(void)PE_parse_boot_argn("gpu_speed", &perf, sizeof(perf));
	perf = MAX(1u, MIN(perf, A8_NGPU - 1u));
	uint32_t dynamic = 0;
	(void)PE_parse_boot_argn("gpu_thermal", &dynamic, sizeof(dynamic));
	a8_dynamic = dynamic == 1;
	uint32_t top = perf;
	if (a8_dynamic) {
		uint32_t ceiling = A8_THERMAL_MAX_OPP, dcvs = 0;
		(void)PE_parse_boot_argn("gpu_dcvs", &dcvs, sizeof(dcvs));
		(void)PE_parse_boot_argn("gpu_dcvs_floor", &a8_dcvs_floor_opp, sizeof(a8_dcvs_floor_opp));
		(void)PE_parse_boot_argn("gpu_max", &ceiling, sizeof(ceiling));
		a8_dcvs_on = dcvs == 1;
		/* fixed: the boot OPP is the ceiling, as before; by load: gpu_max is, and the boot OPP only where it starts */
		top = MAX(1u, MIN(ceiling, a8_dcvs_on ? A8_DCVS_TOP_OPP : A8_THERMAL_TOP_OPP));
		perf = MIN(perf, top);
		top = a8_dcvs_on ? top : perf;
		a8_dcvs_floor_opp = MAX(1u, MIN(a8_dcvs_floor_opp, top));
	}
	bwi = a8_opp_bw[perf - 1u];
	(void)PE_parse_boot_argn("gpu_bw", &bwi, sizeof(bwi));
	bwi = MAX(1u, MIN(bwi, A8_NBW - 1u));
	if (a8_dynamic) {
		bwi = MIN(bwi, (uint32_t)a8_opp_bw[perf - 1u]);
		a8_bw_ceiling = a8_dcvs_on ? a8_opp_bw[top - 1u] : bwi;
	}
	uint32_t vote[4] = { 0, 1u, perf, bwi };
	if (!hfi_send(HFI_H2F_MSG_GX_VOTE, vote, 4u)) {
		printf("adreno840: HFI GX vote (%u MHz, bw %u) failed\n", a8_gpu_opps[perf - 1u].hz / 1000000u, bwi);
		return false;
	}
	a8_perf_idx = perf;
	if (a8_dynamic) {
		a8_th = (struct a8_thermal){ .ceiling = top, .confirmed = perf };
		printf("adreno840: thermal votes enabled, ceiling OPP %u, bw %u\n", top, a8_bw_ceiling);
		if (a8_dcvs_on) {
			printf("adreno840: clock by load (gpu_dcvs): %u..%u MHz, no less than %u MHz while frames come, %u at rest; "
			    "from %u MHz\n", a8_gpu_opps[0].hz / 1000000u, a8_gpu_opps[top - 1u].hz / 1000000u,
			    a8_gpu_opps[a8_dcvs_floor_opp - 1u].hz / 1000000u, a8_gpu_opps[A8_DCVS_REST_OPP - 1u].hz / 1000000u,
			    a8_gpu_opps[perf - 1u].hz / 1000000u);
		}
	}
	if (!a8_oob_set()) {
		printf("adreno840: OOB GPU_SET not acked\n");
		return false;
	}
	uint32_t pwr = poll32(a8_gmu, A840_GMU_OFF(GMU_PWR_CLK_STATUS), 3u, 0u, 100000u, &ok);
	if (!ok) {
		printf("adreno840: GX did not power on (pwr_clk_status %#x)\n", pwr);
		return false;
	}
	printf("adreno840: GMU+HFI ready, GX ON at %u MHz (bw %u, RBBM_STATUS %#x)\n",
	    a8_gpu_opps[perf - 1u].hz / 1000000u, bwi, gpu_rd(A8_RBBM_STATUS));
	return true;
}

struct a8_elf32_phdr {
	uint32_t p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align;
};

static bool
a8_mdt_loadable(const struct a8_elf32_phdr *ph)
{
	return ph->p_type == 1u && (((ph->p_flags >> 24) & 7u) != 2u) && ph->p_memsz != 0;
}

static bool
a8_zap_load(const uint8_t *blob, uint64_t fsize)
{
	struct a8_scm_res r;

	/* Release any ZAP left loaded by a previous hot-run in the same xnuloader session. */
	a8_scm(A8_SCM_FN(2, 6), A8_SCM_ARGS(1), A840_ZAP_PAS, 0, 0, 0, &r);

	if (fsize < 52u || memcmp(blob, "\177ELF", 4) != 0 || blob[4] != 1u) {
		printf("adreno840: invalid ZAP ELF\n");
		return false;
	}
	uint32_t phoff = 0;
	memcpy(&phoff, blob + 28, 4u);
	uint32_t phnum = (uint32_t)blob[44] | ((uint32_t)blob[45] << 8);
	if (phnum < 2u || phnum > 128u || phoff + phnum * sizeof(struct a8_elf32_phdr) > fsize) {
		return false;
	}
	const struct a8_elf32_phdr *ph = (const struct a8_elf32_phdr *)(const void *)(blob + phoff);
	unsigned hash = 0;
	uint64_t min = ~0ULL, max = 0;
	bool reloc = false;
	for (unsigned i = 0; i < phnum; i++) {
		if (!hash && i && (((ph[i].p_flags >> 24) & 7u) == 2u)) {
			hash = i;
		}
		if (!a8_mdt_loadable(&ph[i])) {
			continue;
		}
		reloc |= (ph[i].p_flags & (1u << 27)) != 0;
		min = MIN(min, (uint64_t)ph[i].p_paddr);
		max = MAX(max, ((uint64_t)ph[i].p_paddr + ph[i].p_memsz + 0xfffu) & ~0xfffULL);
	}
	if (!hash || ph[0].p_type == 1u || min == ~0ULL || max - min > A840_ZAP_SIZE) {
		return false;
	}
	uint32_t ehdr_sz = ph[0].p_filesz, hash_sz = ph[hash].p_filesz;
	if ((uint64_t)ehdr_sz + hash_sz > PAGE_SIZE || (uint64_t)ph[hash].p_offset + hash_sz > fsize) {
		return false;
	}

	/* One 16 KiB kernel page is physically contiguous and easily holds the ~4 KiB metadata. */
	vm_offset_t md = 0;
	if (kmem_alloc(kernel_map, &md, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return false;
	}
	memcpy((void *)md, blob, ehdr_sz);
	memcpy((void *)(md + ehdr_sz), blob + ph[hash].p_offset, hash_sz);
	to_mem(md, PAGE_SIZE);
	uint64_t md_pa = kvtophys(md);

	a8_scm(A8_SCM_FN(2, 1), A8_SCM_ARGS(2) | (A8_SCM_RW << 6), A840_ZAP_PAS, md_pa, 0, 0, &r);
	if (r.a0 || r.a1) {
		printf("adreno840: ZAP PAS init_image failed (a0=%#llx a1=%#llx); assuming prior ZAP active\n", r.a0, r.a1);
		return true;
	}
	if (reloc) {
		a8_scm(A8_SCM_FN(2, 2), A8_SCM_ARGS(3), A840_ZAP_PAS, A840_ZAP_PA, max - min, 0, &r);
		if (r.a0 || r.a1) {
			printf("adreno840: ZAP PAS mem_setup failed (a0=%#llx a1=%#llx)\n", r.a0, r.a1);
			return false;
		}
	}
	static vm_offset_t a8_zmem;
	if (!a8_zmem) {
		a8_zmem = ml_io_map_wcomb(A840_ZAP_PA, A840_ZAP_SIZE);
	}
	if (!a8_zmem) {
		return false;
	}
	uint64_t reloc_base = reloc ? min : A840_ZAP_PA;
	for (unsigned i = 0; i < phnum; i++) {
		if (!a8_mdt_loadable(&ph[i])) {
			continue;
		}
		uint64_t off = (uint64_t)ph[i].p_paddr - reloc_base;
		if (off + ph[i].p_memsz > A840_ZAP_SIZE || ph[i].p_filesz > ph[i].p_memsz ||
		    (uint64_t)ph[i].p_offset + ph[i].p_filesz > fsize) {
			return false;
		}
		/* Device/WCOMB memory on ARM64 faults on unaligned STP/LDP from memcpy/bzero; write bytewise. */
		volatile uint8_t *dst = (volatile uint8_t *)(a8_zmem + (vm_offset_t)off);
		const uint8_t *src = blob + ph[i].p_offset;
		for (uint32_t k = 0; k < ph[i].p_filesz; k++) {
			dst[k] = src[k];
		}
		for (uint32_t k = ph[i].p_filesz; k < ph[i].p_memsz; k++) {
			dst[k] = 0;
		}
	}
	hakios_barrier();
	a8_scm(A8_SCM_FN(2, 5), A8_SCM_ARGS(1), A840_ZAP_PAS, 0, 0, 0, &r);
	printf("adreno840: ZAP PAS 13 auth_and_reset -> a0=%#llx a1=%#llx\n", r.a0, r.a1);
	return r.a0 == 0 && r.a1 == 0;
}

static bool
a8_cp_and_hw_init(const uint8_t *zap_fw, uint64_t zap_len)
{
	/* CP register setup (under held OOB GPU_SET). */
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);
	gpu_wr(A8_GBIF_HALT, 0u);
	(void)gpu_rd(A8_GBIF_HALT);
	gpu_wr(A8_RBBM_GBIF_HALT, 0u);
	(void)gpu_rd(A8_RBBM_GBIF_HALT);
	gpu_wr(A8_RBBM_SECVID_CNTL, 0u);
	gpu_wr64(A8_RBBM_SECVID_BASE, 0ULL);
	gpu_wr(A8_RBBM_SECVID_SIZE, 0u);

	static const uint32_t pipes[] = { 1, 2, 4, 5, 6, 7 };
	for (unsigned i = 0; i < sizeof(pipes) / sizeof(pipes[0]); i++) {
		gpu_wr_pipe(pipes[i], A8_CP_APRIV_CNTL_PIPE, pipes[i] == 1u ? 0x6fu : 0x0fu);
	}
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);

	/* CP_SQE_INSTR_BASE MUST be written before CP_SQE_CNTL = 1. */
	gpu_wr64(A8_CP_SQE_INSTR_BASE, A8_SQE_IOVA);
	gpu_wr64(A8_CP_RB_BASE, A8_RING_IOVA);
	gpu_wr(A8_CP_RB_CNTL, 0x20cu);                          /* 32 KiB ring (8192 dwords), BLKSZ=2 */
	gpu_wr64(A8_CP_RB_RPTR_ADDR, A8_SCRATCH_IOVA + A8_MEMPTRS_OFF);
	gpu_wr64(A8_CP_RB_RPTR_ADDR_BV, A8_SCRATCH_IOVA + A8_MEMPTRS_OFF + 8u);
	gpu_wr(A8_CP_SQE_CNTL, 1u);
	spin_us(1000);

	/* CP_THREAD_CONTROL + CP_ME_INIT */
	a8_wptr = 0;
	ring_put(pkt7(0x17, 1));
	ring_put(0x08000000u);                                  /* concurrent binning off */
	ring_put(pkt7(0x48, 7));                                /* CP_ME_INIT */
	ring_put(0x0000014bu);
	ring_put(0x00000003u);
	ring_put(0x20000000u);
	ring_put(0x00000002u);
	ring_put((uint32_t)(A8_SCRATCH_IOVA + A8_PWRUP_OFF));
	ring_put(0u);
	ring_put(0x80000000u);
	ring_kick();
	if (!ring_idle(1000u)) {
		printf("adreno840: CP_ME_INIT failed\n");
		return false;
	}

	/* ZAP PAS 13 + leave secure mode */
	if (!a8_zap_load(zap_fw, zap_len)) {
		printf("adreno840: ZAP load failed\n");
		return false;
	}
	ring_put(pkt7(0x66, 1));                                /* CP_SET_SECURE_MODE = 0 */
	ring_put(0u);
	ring_kick();
	if (!ring_idle(1000u)) {
		printf("adreno840: CP_SET_SECURE_MODE 0 failed\n");
		return false;
	}
	a8_zap_ok = true;

	/* Full a840_hw_init (GMEM 64 MiB, UCHE trap, UBWC 6.0, bicubic, nonctxt, protect, masks). */
	const uint64_t gmem_min = 0x04000000ULL, trap = 0x1fffffffff000ULL;
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);
	gpu_wr(0x19eu, 0xffffffffu);
	gpu_wr64(0xf08u, gmem_min);
	gpu_wr64(0xae10u, gmem_min);
	gpu_wr64(0xe08u, trap);
	gpu_wr64(0xe06u, trap);
	gpu_wr64(0xf06u, trap);
	gpu_wr64(0xf04u, trap);
	gpu_wr(0x460u, 1u);
	gpu_wr(0x500u, 1u);
	gpu_wr(0x8d0u, 1u);

	/* UBWC 6.0 (hbb 16, swizzle levels 2+3) */
	gpu_wr_pipe(2u, 0x8700u, 0x60u);
	gpu_wr_pipe(1u, 0x8700u, 0x60u);
	gpu_wr_pipe(1u, 0x8e08u, 0x46u);
	gpu_wr_pipe(1u, 0x8f00u, 0x28046u);
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);
	gpu_wr(0xae02u, 0x26u);
	gpu_wr(0xb604u, 0x06u);

	for (unsigned i = 0; i < 20u; i++) {
		gpu_wr(0xb606u + i, a840_bicubic[i]);
	}
	gpu_wr(0xe11u, (1u << 7) | 1u);                         /* UCHE_CLIENT_PF */

	for (uint32_t pipe = 0; pipe <= 2u; pipe++) {
		gpu_wr(A8_CP_APERTURE_CNTL, pipe << 12);
		for (unsigned i = 0; i < sizeof(a840_nonctxt) / sizeof(a840_nonctxt[0]); i++) {
			if (a840_nonctxt[i].pipes & (1u << pipe)) {
				gpu_wr(a840_nonctxt[i].off, a840_nonctxt[i].val);
			}
		}
	}
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);
	gpu_wr(0x2fu, (1u << 30) | 0xcfffffu);
	gpu_wr(0x58fu, 1u << 30);

	const uint32_t pcntl = 0xffff000bu;
	const unsigned nprot = (unsigned)(sizeof(a840_protect) / sizeof(a840_protect[0]));
	gpu_wr_pipe(1u, A8_CP_PROTECT_CNTL_PIPE, pcntl);
	gpu_wr_pipe(2u, A8_CP_PROTECT_CNTL_PIPE, pcntl);
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);
	for (unsigned i = 0; i < nprot; i++) {
		gpu_wr(A8_CP_PROTECT_GLOBAL + i, a840_protect[i]);
	}
	gpu_wr_pipe(1u, A8_CP_PROTECT_PIPE_LAST, a840_protect[nprot - 1u]);
	gpu_wr_pipe(2u, A8_CP_PROTECT_PIPE_LAST, a840_protect[nprot - 1u]);
	gpu_wr_pipe(1u, 0x8e50u, 1u);                           /* GMEM save/restore */

	for (unsigned i = 0; i < sizeof(pipes) / sizeof(pipes[0]); i++) {
		gpu_wr_pipe(pipes[i], 0x8b8u, 0x7e83f7fu);
		gpu_wr_pipe(pipes[i], 0x8b4u, 0x77fu);
	}
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);
	gpu_wr(0x8b6u, 0x7f007fu);
	gpu_wr(A8_RBBM_INT_0_MASK, 0x33d283c2u);
	gpu_wr_pipe(1u, 0x8e09u, 0x12000000u);                  /* RB_GC_GMEM_PROTECT */
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);
	gpu_wr(A8_GBIF_CX_CONFIG, gpu_rd(A8_GBIF_CX_CONFIG) & ~1u);

	/* Compute slice-qualified chip ID (0x44050a31 with 3 slices). */
	uint32_t slices = rd32(a8_gmu, (uint32_t)(0x03d9e000ULL + 0x87u * 4u - A840_GMU_PA)) & 7u;
	a8_chip_id = 0x44050a01u | ((uint32_t)__builtin_popcount(slices) << 4);
	printf("adreno840: CP+ZAP+hw_init OK (slices %#x -> chip_id %#x, protect %u, RBBM %#x)\n",
	    slices, a8_chip_id, nprot, gpu_rd(A8_RBBM_STATUS));
	return true;
}

/* ---- Timing accounting (from CP_ALWAYS_ON_COUNTER 0x8e7/0x8e8, 19.2 MHz) ------------------ */

/* With a8_times_lock held: submissions, the statistics and the DCVS thread all collect. */
static void
a8_collect_times(void)
{
	static const uint64_t under[6] = { 1920, 4800, 9600, 19200, 38400, 76800 };
	const volatile uint32_t *mem = (const volatile uint32_t *)(gpu_bufs[2].va + A8_MEMPTRS_OFF);
	const volatile uint64_t *times = (const volatile uint64_t *)(gpu_bufs[2].va + A8_TIMES_OFF);

	to_mem(gpu_bufs[2].va + A8_MEMPTRS_OFF, 16u);
	uint32_t done = mem[1];
	if ((int32_t)(done - a8_timed_fence) <= 0) {
		return;
	}
	to_mem(gpu_bufs[2].va + A8_TIMES_OFF, A8_TIMES_SLOTS * 16u);
	if (done - a8_timed_fence > A8_TIMES_SLOTS) {
		a8_timed_fence = done - A8_TIMES_SLOTS;
	}
	while (a8_timed_fence != done) {
		a8_timed_fence++;
		uint32_t slot = a8_timed_fence % A8_TIMES_SLOTS;
		uint64_t t0 = times[2u * slot], t1 = times[2u * slot + 1u];
		if (t1 >= t0) {
			uint64_t ticks = t1 - t0;
			unsigned by = 0;
			while (by < 6u && ticks >= under[by]) {
				by++;
			}
			a8_timed_by[by]++;
			a8_ticks += ticks;
			a8_timed_count++;
			a8_dcvs_ticks += ticks;
			a8_dcvs_longest = MAX(a8_dcvs_longest, ticks);
		}
	}
}

static void
a8_ring_time(uint32_t fence, uint32_t end)
{
	uint64_t dst = A8_SCRATCH_IOVA + A8_TIMES_OFF + 16ULL * (fence % A8_TIMES_SLOTS) + 8ULL * end;
	const uint32_t rtm[3] = {
		A8_CP_ALWAYS_ON_LO | (2u << 18) | (1u << 30),   /* 2 words, 64-bit register */
		(uint32_t)dst, (uint32_t)(dst >> 32)
	};
	ring_put_n(0x3e, rtm, 3u);                              /* CP_REG_TO_MEM */
}

/* ---- Public hakios_a840_* API (dispatched from drivers/board/adreno.c) -------------------- */

bool hakios_a840_ready(void);
bool hakios_a840_parameter(uint32_t which, uint64_t *value);
uint64_t hakios_a840_address(uint64_t size);
void hakios_a840_address_free(uint64_t address, uint64_t size);
void hakios_a840_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most,
    uint64_t *lost, uint32_t *refused);
bool hakios_a840_map(uint64_t address, uint64_t phys, bool read_only);
void hakios_a840_mapped(void);
bool hakios_a840_unmap(uint64_t address, uint64_t size);
void hakios_a840_to_memory(void *start, uint64_t size);
uint32_t hakios_a840_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count);
bool hakios_a840_done(uint32_t fence);
uint32_t hakios_a840_last(void);
void hakios_a840_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7]);
void hakios_a840_report(const char *why);
void hakios_a840_ib(uint64_t ib[2]);
bool hakios_a840_recover(void);
void hakios_a840_stop(void);
void hakios_a840_quiesce(void);
uint32_t hakios_a840_core_mhz(void);
void hakios_a840_init(void);

bool
hakios_a840_ready(void)
{
	return a8_ready && !__atomic_load_n(&a8_gx_lost, __ATOMIC_RELAXED);
}

uint32_t
hakios_a840_core_mhz(void)
{
	/* Last acknowledged OPP, not a frequency-counter measurement. */
	uint32_t perf = __atomic_load_n(&a8_perf_idx, __ATOMIC_RELAXED);
	return hakios_a840_ready() && perf ? a8_gpu_opps[perf - 1u].hz / 1000000u : 0u;
}

bool
hakios_a840_parameter(uint32_t which, uint64_t *value)
{
	if (!a8_ready || !value) {
		return false;
	}
	switch (which) {
	case 0x01: *value = 0; return true;                     /* GPU_ID: 0 -> Mesa uses CHIP_ID */
	case 0x02: *value = 0x1200000ULL; return true;          /* GMEM_SIZE: 18 MiB on Adreno 840v2 */
	case 0x03: *value = a8_chip_id; return true;            /* CHIP_ID: 0x44050a31 (3 slices) */
	case 0x04: *value = 1200000000ULL; return true;         /* MAX_FREQ: 1.2 GHz */
	case 0x05: {                                            /* TIMESTAMP: 19.2 MHz CP_ALWAYS_ON_COUNTER */
		uint32_t hi = gpu_rd(A8_CP_ALWAYS_ON_HI), lo = gpu_rd(A8_CP_ALWAYS_ON_LO);
		uint32_t hi2 = gpu_rd(A8_CP_ALWAYS_ON_HI);
		if (hi2 != hi) {
			lo = gpu_rd(A8_CP_ALWAYS_ON_LO);
		}
		*value = ((uint64_t)hi2 << 32) | lo;
		return true;
	}
	case 0x06: *value = 0x04000000ULL; return true;         /* GMEM_BASE: 64 MiB (Gen8) */
	case 0x07: *value = 1; return true;                     /* PRIORITIES */
	case 0x08:                                              /* PP_PGTABLE */
	case 0x09:                                              /* FAULTS */
	case 0x0a:                                              /* SUSPENDS */
	case 0x11: *value = 0; return true;                     /* RAYTRACING */
	case 0x10: *value = 16; return true;                    /* HIGHEST_BANK_BIT */
	case 0x12: *value = 6; return true;                     /* UBWC_SWIZZLE (UBWC 6.0) */
	case 0x13: *value = 1; return true;                     /* MACROTILE_MODE */
	case 0x14: *value = 0x1fffffffff000ULL; return true;    /* UCHE_TRAP_BASE (Gen8) */
	case 0x0e:                                              /* VA_START */
	case 0x0f:                                              /* VA_SIZE */
		if (gpu_va == 0) {
			return false;
		}
		*value = (which == 0x0e) ? A8_VA_START : A8_VA_SIZE;
		return true;
	default:
		return false;
	}
}

uint64_t
hakios_a840_address(uint64_t size)
{
	if (size == 0 || size > UINT64_MAX - 2ULL * A8_VA_GRANULE) {
		a8_va_refused++;
		return 0;
	}
	size = a8_va_span(size);
	for (unsigned i = 0; i < a8_va_free_count; i++) {
		if (a8_va_free[i].size >= size) {
			uint64_t addr = a8_va_free[i].start;
			a8_va_free[i].start += size;
			a8_va_free[i].size -= size;
			if (a8_va_free[i].size == 0) {
				memmove(&a8_va_free[i], &a8_va_free[i + 1],
				    (--a8_va_free_count - i) * sizeof(a8_va_free[0]));
			}
			a8_va_used += size;
			a8_va_live++;
			return addr;
		}
	}
	a8_va_refused++;
	return 0;
}

void
hakios_a840_address_free(uint64_t address, uint64_t size)
{
	unsigned at;

	size = a8_va_span(size);
	for (at = 0; at < a8_va_free_count && a8_va_free[at].start < address; at++) {
	}
	if ((at > 0 && a8_va_free[at - 1].start + a8_va_free[at - 1].size > address) ||
	    (at < a8_va_free_count && address + size > a8_va_free[at].start)) {
		printf("adreno840: double-free VA %#llx (%#llx bytes)\n", address, size);
		return;
	}
	a8_va_used -= size;
	a8_va_live--;
	if (at > 0 && a8_va_free[at - 1].start + a8_va_free[at - 1].size == address) {
		a8_va_free[at - 1].size += size;
		if (at < a8_va_free_count && address + size == a8_va_free[at].start) {
			a8_va_free[at - 1].size += a8_va_free[at].size;
			memmove(&a8_va_free[at], &a8_va_free[at + 1],
			    (--a8_va_free_count - at) * sizeof(a8_va_free[0]));
		}
	} else if (at < a8_va_free_count && address + size == a8_va_free[at].start) {
		a8_va_free[at].start = address;
		a8_va_free[at].size += size;
	} else if (a8_va_free_count < sizeof(a8_va_free) / sizeof(a8_va_free[0])) {
		memmove(&a8_va_free[at + 1], &a8_va_free[at],
		    (a8_va_free_count++ - at) * sizeof(a8_va_free[0]));
		a8_va_free[at].start = address;
		a8_va_free[at].size = size;
	} else {
		a8_va_lost += size;
	}
	if (a8_va_free_count > a8_va_holes) {
		a8_va_holes = a8_va_free_count;
	}
}

void
hakios_a840_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most,
    uint64_t *lost, uint32_t *refused)
{
	*largest = 0;
	for (unsigned i = 0; i < a8_va_free_count; i++) {
		if (a8_va_free[i].size > *largest) {
			*largest = a8_va_free[i].size;
		}
	}
	*used = a8_va_used;
	*live = a8_va_live;
	*holes = a8_va_free_count;
	*most = a8_va_holes;
	*lost = a8_va_lost;
	*refused = a8_va_refused;
}

bool
hakios_a840_map(uint64_t address, uint64_t phys, bool read_only)
{
	static unsigned unmanaged_said;

	if (unmanaged_said < 8u && !pmap_valid_page((ppnum_t)(phys >> PAGE_SHIFT))) {
		unmanaged_said++;
		printf("adreno840: %#llx -> %#llx%s (unmanaged page)\n", address, phys, read_only ? " RO" : "");
	}
	unsigned perm = A8_SMMU_PERM_R | (read_only ? 0u : A8_SMMU_PERM_W);
	return a8_smmu_map_one(&gpu_ctx, address, phys, perm);
}

void
hakios_a840_mapped(void)
{
	a8_smmu_commit(&gpu_ctx);
}

bool
hakios_a840_unmap(uint64_t address, uint64_t size)
{
	return a8_smmu_unmap_range(&gpu_ctx, address, (size + 4095ULL) & ~4095ULL);
}

void
hakios_a840_to_memory(void *start, uint64_t size)
{
	to_mem((vm_offset_t)start, (vm_size_t)size);
}

/* Close admission before the APFS sync. Leave ready set so normal stop still drains
 * outstanding fences and tears down the GMU under the GPU service lock. */
void
hakios_a840_block_submissions(void)
{
	a8_draining = true;
}

bool
hakios_a840_submissions_blocked(void)
{
	return a8_draining;
}

uint32_t
hakios_a840_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	if (a8_draining || !a8_ready || !a8_gx_is_on() || count == 0 || count > 256u) {
		return 0;
	}
	uint32_t wanted = 80u + 4u * count, room = 0;
	for (unsigned i = 0; i < 20000u && !a8_draining; i++) {
		room = (gpu_rd(A8_CP_RB_RPTR) + A8_RING_WORDS - a8_wptr - 1u) % A8_RING_WORDS;
		if (room >= wanted) {
			break;
		}
		sleep_us(100);
	}
	if (a8_draining || room < wanted) {
		return 0;
	}
	lck_mtx_lock(&a8_times_lock);
	a8_collect_times();
	lck_mtx_unlock(&a8_times_lock);
	if (++a8_fence == 0) {
		a8_fence = 1u;
	}
	const uint32_t seq = a8_fence;
	const uint64_t mem = A8_SCRATCH_IOVA + A8_MEMPTRS_OFF;
	const uint64_t fence_pa = mem + 4u, bv_pa = mem + 12u;
	uint32_t v;

	v = 0x80000001u; ring_put_n(0x17, &v, 1u);              /* CP_THREAD_CONTROL SYNC|BR */
	if (a8_need_ctx_reset) {
		a8_need_ctx_reset = false;
		const uint32_t wait[4] = { 0u, (uint32_t)fence_pa, (uint32_t)(fence_pa >> 32), seq - 1u };
		ring_put_n(0x14, wait, 4u);                     /* CP_WAIT_TIMESTAMP */
		v = 0x80000003u; ring_put_n(0x17, &v, 1u);
		v = 0xfu; ring_put_n(0x1f, &v, 1u);             /* CP_RESET_CONTEXT_STATE */
		v = 0x80000003u; ring_put_n(0x17, &v, 1u);
		v = 0x26u; ring_put_n(0x46, &v, 1u);            /* LRZ_FLUSH_INVALIDATE */
		v = 0x80000001u; ring_put_n(0x17, &v, 1u);
		ring_put(pkt4(A8_RBBM_PERF_SRAM_CMD, 1u));
		ring_put(1u);
		ring_put(pkt4(A8_RBBM_SLICE_SRAM_CMD, 1u));
		ring_put(1u);
		v = 0x31u; ring_put_n(0x46, &v, 1u);            /* CACHE_INVALIDATE */
		const uint32_t sram[6] = { 3u, A8_RBBM_PERF_SRAM_ST, 0u, 1u, 1u, 0u };
		ring_put_n(0x3c, sram, 6u);                     /* CP_WAIT_REG_MEM */
	}
	a8_ring_time(seq, 0u);
	v = 0x32u; ring_put_n(0x46, &v, 1u);                    /* CACHE_FLUSH7 */
	v = 0x33u; ring_put_n(0x46, &v, 1u);                    /* CACHE_INVALIDATE7 */
	ring_put_n(0x26, NULL, 0u);                             /* CP_WAIT_FOR_IDLE */

	/*
	 * Run user IBs on BOTH (3), matching Linux a7xx_submit().
	 * Gallium fd6 IBs start with CP_SET_MODE(0) + CP_THREAD_CONTROL(BR|CONCURRENT_BIN_DISABLE);
	 * because ring framing clears CONCURRENT_BIN_DISABLE, both BR and BV MUST enter IB[0]
	 * together to execute the 0x117/0x8217 @0x25e/@0x25f handshake before BV skips the rest.
	 * Use gpu_thread=1 only as a debug override for raw single-pipe IBs.
	 */
	uint32_t thread = (a8_gpu_thread == 1u) ? 1u : 3u;
	ring_put_n(0x17, &thread, 1u);
	v = 0x101u; ring_put_n(0x65, &v, 1u);                   /* CP_SET_MARKER: IFPC off */
	for (uint32_t i = 0; i < count; i++) {
		const uint32_t ibp[3] = { (uint32_t)addresses[i], (uint32_t)(addresses[i] >> 32), words[i] };
		ring_put_n(0x3f, ibp, 3u);                      /* CP_INDIRECT_BUFFER */
	}
	v = 1u; ring_put_n(0x17, &v, 1u);                       /* BR (re-syncs CONCURRENT_BIN_DISABLE=0 with BV) */
	if (a8_gpu_exact) {
		ring_put_n(0x26, NULL, 0u);
	}
	ring_put(pkt4(A8_CP_SCRATCH_GLOBAL2, 1u));
	ring_put(seq);
	a8_ring_time(seq, 1u);
	v = 0x18u; ring_put_n(0x46, &v, 1u);                    /* CCU_INVALIDATE_DEPTH */
	v = 0x19u; ring_put_n(0x46, &v, 1u);                    /* CCU_INVALIDATE_COLOR */
	v = 2u; ring_put_n(0x17, &v, 1u);                       /* BV */
	const uint32_t bvw[4] = { 0x31u | (1u << 27), (uint32_t)bv_pa, (uint32_t)(bv_pa >> 32), seq };
	ring_put_n(0x46, bvw, 4u);                              /* BV timestamp */
	v = 1u; ring_put_n(0x17, &v, 1u);                       /* BR */
	const uint32_t bvwait[4] = { 0u, (uint32_t)bv_pa, (uint32_t)(bv_pa >> 32), seq };
	ring_put_n(0x14, bvwait, 4u);                           /* CP_WAIT_TIMESTAMP */
	const uint32_t fw[4] = { 0x31u | (1u << 27) | (1u << 31), (uint32_t)fence_pa, (uint32_t)(fence_pa >> 32), seq };
	ring_put_n(0x46, fw, 4u);                               /* ring timestamp */
	v = 3u; ring_put_n(0x17, &v, 1u);
	v = 0x100u; ring_put_n(0x65, &v, 1u);                   /* IFPC on */
	ring_kick();
	if (a8_dcvs_on) {
		/* work after a gap: the DCVS thread looks now, not at its next tick (it may be resting low) */
		uint64_t t = mach_absolute_time();
		if (t - a8_last_submit >= a8_dcvs_gap_abs) {
			thread_wakeup(&a8_dcvs_chan);
		}
		a8_last_submit = t;
	}
	a8_hist[seq & 7u].seq = seq;
	a8_hist[seq & 7u].count = count;
	a8_hist[seq & 7u].ib0 = addresses[0];
	a8_hist[seq & 7u].dw0 = words[0];
	a8_hist[seq & 7u].ibn = addresses[count - 1u];
	a8_hist[seq & 7u].dwn = words[count - 1u];
	return seq;
}

bool
hakios_a840_done(uint32_t fence)
{
	const volatile uint32_t *mem = (const volatile uint32_t *)(gpu_bufs[2].va + A8_MEMPTRS_OFF);

	to_mem(gpu_bufs[2].va + A8_MEMPTRS_OFF, 16u);
	return (int32_t)(mem[1] - fence) >= 0;
}

uint32_t
hakios_a840_last(void)
{
	return a8_fence;
}

void
hakios_a840_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	lck_mtx_lock(&a8_times_lock);
	a8_collect_times();
	*microseconds = a8_ticks * 10ULL / 192ULL;
	*submissions = a8_timed_count;
	memcpy(by, a8_timed_by, sizeof(a8_timed_by));
	bzero(a8_timed_by, sizeof(a8_timed_by));
	a8_ticks = 0;
	a8_timed_count = 0;
	lck_mtx_unlock(&a8_times_lock);
}

void
hakios_a840_ib(uint64_t ib[2])
{
	if (!a8_ready || !a8_gx_is_on()) {
		ib[0] = ib[1] = 0;
		return;
	}
	gpu_wr(A8_CP_APERTURE_CNTL, 1u << 12);                  /* PIPE_BR */
	ib[0] = gpu_rd(A8_CP_IB1_REM_PIPE) ? (((uint64_t)gpu_rd(A8_CP_IB1_BASE_PIPE + 1u) << 32) | gpu_rd(A8_CP_IB1_BASE_PIPE)) : 0;
	ib[1] = gpu_rd(A8_CP_IB2_REM_PIPE) ? (((uint64_t)gpu_rd(A8_CP_IB2_BASE_PIPE + 1u) << 32) | gpu_rd(A8_CP_IB2_BASE_PIPE)) : 0;
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);
}

void
hakios_a840_report(const char *why)
{
	if (!a8_ready) {
		printf("adreno840: %s: GPU not active\n", why);
		return;
	}
	const volatile uint32_t *mem = (const volatile uint32_t *)(gpu_bufs[2].va + A8_MEMPTRS_OFF);
	to_mem(gpu_bufs[2].va + A8_MEMPTRS_OFF, 16u);
	uint32_t fsr = rd32(a8_smmu, gpu_ctx.cb_off + A8_SMMU_CB_FSR);
	uint64_t far = ((uint64_t)rd32(a8_smmu, gpu_ctx.cb_off + A8_SMMU_CB_FAR + 4u) << 32) |
	    rd32(a8_smmu, gpu_ctx.cb_off + A8_SMMU_CB_FAR);
	uint32_t fsynr0 = rd32(a8_smmu, gpu_ctx.cb_off + A8_SMMU_CB_FSYNR0);

	printf("adreno840: %s: issued %u done %u bv %u scratch2 %u; rptr %u wptr %u rbbm %#x/%#x gfx %#x/%#x br %#x bv %#x misc %#x int %#x cp_int %#x; "
	    "smmu fsr %#x far %#llx fsynr0 %#x\n",
	    why, a8_fence, mem[1], mem[3], gpu_rd(A8_CP_SCRATCH_GLOBAL2),
	    gpu_rd(A8_CP_RB_RPTR), a8_wptr, gpu_rd(A8_RBBM_STATUS), gpu_rd(0x13u),
	    gpu_rd(0x15u), gpu_rd(0x16u), gpu_rd(0x1au), gpu_rd(0x1cu), gpu_rd(0x1eu),
	    gpu_rd(A8_RBBM_INT_0_STATUS),
	    gpu_rd(A8_CP_INT_STATUS_GLOBAL), fsr, far, fsynr0);
	for (uint32_t pipe = 1u; pipe <= 2u; pipe++) {
		gpu_wr(A8_CP_APERTURE_CNTL, pipe << 12);
		gpu_wr(0x8f0u, 0u);
		uint32_t sqe_pc = gpu_rd(0x8f1u);
		printf("adreno840:   %s IB1 %#llx init %#x rem %#x IB2 %#llx rem %#x hw_fault %#x pipe_int %#x sqe %#x pc %#x\n",
		    pipe == 1u ? "BR" : "BV",
		    ((uint64_t)gpu_rd(A8_CP_IB1_BASE_PIPE + 1u) << 32) | gpu_rd(A8_CP_IB1_BASE_PIPE),
		    gpu_rd(A8_CP_IB1_BASE_PIPE + 3u),
		    gpu_rd(A8_CP_IB1_REM_PIPE),
		    ((uint64_t)gpu_rd(A8_CP_IB2_BASE_PIPE + 1u) << 32) | gpu_rd(A8_CP_IB2_BASE_PIPE),
		    gpu_rd(A8_CP_IB2_REM_PIPE),
		    gpu_rd(A8_CP_HW_FAULT_PIPE), gpu_rd(A8_CP_INT_STATUS_PIPE), gpu_rd(A8_CP_SQE_STATUS_PIPE), sqe_pc);
	}
	gpu_wr(A8_CP_APERTURE_CNTL, 0u);
	for (uint32_t k = 0; k < 8u; k++) {
		if (a8_hist[k].seq) {
			printf("adreno840:   hist[%u]: seq %u n=%u ib0=%#llx(%#x dw) ibn=%#llx(%#x dw)\n",
			    k, a8_hist[k].seq, a8_hist[k].count, a8_hist[k].ib0, a8_hist[k].dw0, a8_hist[k].ibn, a8_hist[k].dwn);
		}
	}
	if (fsr & ~0x400u) {
		wr32(a8_smmu, gpu_ctx.cb_off + A8_SMMU_CB_FSR, fsr);
	}
}

bool
hakios_a840_recover(void)
{
	return false;
}

static void
a8_shutdown_hw(void)
{
	if (a8_gpu && a8_gmu && (gmu_rd(GMU_PWR_CLK_STATUS) & 3u) == 0) {
		gpu_wr(A8_CP_SQE_CNTL, 3u);
		gpu_wr(A8_GBIF_HALT, 3u);
		spin_us(500);
	}
	a8_oob_clear();
	if (a8_gmu && a8_gmu_runs) {
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		a8_gmu_runs = false;
	}
	if (a8_smmu) {
		if (gpu_ctx.enabled) {
			wr32(a8_smmu, A840_SMMU_SMR(3), 0u);
			wr32(a8_smmu, A840_SMMU_SMR(4), 0u);
			wr32(a8_smmu, gpu_ctx.cb_off + A8_SMMU_CB_SCTLR, 0u);
			gpu_ctx.enabled = false;
		}
		if (gmu_ctx.enabled) {
			wr32(a8_smmu, A840_SMMU_SMR(2), 0u);
			wr32(a8_smmu, gmu_ctx.cb_off + A8_SMMU_CB_SCTLR, 0u);
			gmu_ctx.enabled = false;
		}
	}
	if (a8_zap_ok) {
		struct a8_scm_res r;
		a8_scm(A8_SCM_FN(2, 6), A8_SCM_ARGS(1), A840_ZAP_PAS, 0, 0, 0, &r);
		a8_zap_ok = false;
	}
}

void
hakios_a840_stop(void)
{
	lck_mtx_lock(&a8_vote_lock);
	if (!a8_ready) {
		lck_mtx_unlock(&a8_vote_lock);
		return;
	}
	a8_ready = false;
	lck_mtx_unlock(&a8_vote_lock);
	uint32_t waited = 0;
	while (!hakios_a840_done(a8_fence) && waited < 5000u) {
		sleep_us(100);
		waited++;
	}
	printf("adreno840: stopping GPU (%s after %u us)\n",
	    hakios_a840_done(a8_fence) ? "idle" : "busy", 100u * waited);
	a8_shutdown_hw();
}

void
hakios_a840_quiesce(void)
{
	if (a8_ready || a8_gmu_runs || gpu_ctx.enabled || gmu_ctx.enabled) {
		a8_ready = false;
		a8_shutdown_hw();
	}
}

/*
 * gpu_dcvs: the clock by load (board/a840_dcvs.h), every A8_DCVS_TICK_MS and at once on work after a gap. What
 * it goes by is the ring's own timestamps of each submission (a8_collect_times), as HakiosGPU's statistics; the
 * thermal step's cap goes over everything. Under a8_vote_lock as the thermal thread's votes; ends with the GPU.
 */
static void
a8_dcvs_thread(__unused void *arg, __unused wait_result_t wr)
{
	uint32_t mhz[A8_NGPU - 1u];
	for (unsigned i = 0; i < A8_NGPU - 1u; i++) {
		mhz[i] = a8_gpu_opps[i].hz / 1000000u;
	}
	struct a8_dcvs d = {
		.cur = __atomic_load_n(&a8_perf_idx, __ATOMIC_RELAXED), .top = a8_th.ceiling, .floor = a8_dcvs_floor_opp,
		.rest = A8_DCVS_REST_OPP,
	};
	uint64_t last = mach_absolute_time(), log_ns = 0, log_busy = 0, at[A8_NGPU] = { 0 };
	uint32_t changes = 0, capped = 0;

	for (;;) {
		uint64_t deadline;
		clock_interval_to_deadline(A8_DCVS_TICK_MS, NSEC_PER_MSEC, &deadline);
		(void)assert_wait_deadline(&a8_dcvs_chan, THREAD_UNINT, deadline);
		(void)thread_block(THREAD_CONTINUE_NULL);

		lck_mtx_lock(&a8_vote_lock);
		if (!a8_ready) {
			lck_mtx_unlock(&a8_vote_lock);
			printf("adreno840: dcvs: the GPU stopped, %u MHz last\n", d.cur ? mhz[d.cur - 1u] : 0u);
			return;
		}
		bool online = !a8_draining && a8_gmu_runs && a8_oob_held && !__atomic_load_n(&a8_gx_lost, __ATOMIC_RELAXED);
		if (!online || a8_th.failures) {
			/* (an unconfirmed vote: the thermal thread's retries at the minimum own the clock from now on) */
			lck_mtx_unlock(&a8_vote_lock);
			continue;
		}
		uint64_t now = mach_absolute_time(), ns;
		absolutetime_to_nanoseconds(now - last, &ns);
		uint32_t want;
		if (ns < A8_DCVS_TICK_MS * NSEC_PER_MSEC / 2u) {
			want = a8_dcvs_woken(&d);       /* (the window goes on: nothing collected, `last` kept) */
		} else {
			lck_mtx_lock(&a8_times_lock);
			a8_collect_times();
			uint64_t busy_ns = a8_dcvs_ticks * 625u / 12u, longest_ns = a8_dcvs_longest * 625u / 12u;
			a8_dcvs_ticks = a8_dcvs_longest = 0;
			lck_mtx_unlock(&a8_times_lock);
			bool pending = !hakios_a840_done(a8_fence);
			last = now;
			at[d.cur] += ns;
			log_ns += ns;
			log_busy += MIN(busy_ns, ns);
			want = a8_dcvs_window(&d, mhz, ns, busy_ns, longest_ns, pending);
		}
		uint32_t cap = __atomic_load_n(&a8_dcvs_cap, __ATOMIC_RELAXED);
		if (cap && want > cap) {
			want = cap;
			capped++;
		}
		if (want != d.cur) {
			uint32_t bw = MIN(a8_bw_ceiling, (uint32_t)a8_opp_bw[want - 1u]);
			uint32_t vote[4] = { 0, 1u, want, bw };
			uint32_t gx = gmu_rd(GMU_PWR_CLK_STATUS);
			bool ack = (gx & 3u) == 0 && hfi_exchange(HFI_H2F_MSG_GX_VOTE, vote, 4u, true);
			if ((gx & 3u) != 0) {
				a8_vote_put_off(want, gx);
			} else if (ack) {
				a8_dcvs_moved(&d, want);
				a8_th.confirmed = want;
				changes++;
			} else {
				a8_thermal_result(&a8_th, want, false, now_us());
				printf("adreno840: dcvs OPP %u unconfirmed, GPU clock unknown (%u/%u); retry at minimum only; HFI: %s after %u us\n",
				    want, a8_th.failures, A8_THERMAL_FAILURES, a8_hfi_why, a8_hfi_us);
			}
			__atomic_store_n(&a8_perf_idx, a8_th.confirmed, __ATOMIC_RELAXED);
		}
		lck_mtx_unlock(&a8_vote_lock);

		if (log_ns >= 10ull * NSEC_PER_SEC) {
			char used[256];
			int n = 0;
			used[0] = 0;
			for (unsigned l = 1; l < A8_NGPU; l++) {
				if (at[l] * 100u / log_ns >= 1u && n >= 0 && n < (int)sizeof(used)) {
					n += snprintf(used + n, sizeof(used) - (size_t)n, " %u:%llu%%", mhz[l - 1u], at[l] * 100u / log_ns);
				}
				at[l] = 0;
			}
			printf("adreno840: dcvs: busy %llu%%, MHz:time%s; %u changes (up: %u by busy, %u by a long submission, "
			    "%u to the top; %u to rest), %u held by the thermal cap (%u MHz), now %u MHz\n", log_busy * 100u / log_ns,
			    used, changes, d.ups_busy, d.ups_frame, d.ups_full, d.rests, capped, cap ? mhz[cap - 1u] : 0u,
			    mhz[d.cur - 1u]);
			lck_mtx_lock(&a8_vote_lock);
			uint32_t slowest = a8_hfi_slowest_us, answered = a8_hfi_answered, put_off = a8_votes_put_off;
			a8_hfi_slowest_us = a8_hfi_answered = 0;
			lck_mtx_unlock(&a8_vote_lock);
			printf("adreno840: votes: %u answered, the slowest in %u us; thermal looks that found the lock taken %u in all; "
			    "put off (GX not on) %u in all\n", answered, slowest, __atomic_load_n(&a8_th_busy_total, __ATOMIC_RELAXED),
			    put_off);
			log_ns = log_busy = 0;
			changes = capped = 0;
			d.ups_busy = d.ups_frame = d.ups_full = d.rests = 0;
		}
	}
}

void
hakios_a840_init(void)
{
	uint32_t enabled = 0;

	if (!hakios_board_has(HAKIOS_HAS_GPU_A840)) {
		return;
	}
	if (!PE_parse_boot_argn("gpu", &enabled, sizeof(enabled)) || enabled == 0) {
		return;
	}
	PE_parse_boot_argn("gpu_exact", &a8_gpu_exact, sizeof(a8_gpu_exact));
	PE_parse_boot_argn("gpu_thread", &a8_gpu_thread, sizeof(a8_gpu_thread));
	PE_parse_boot_argn("gpu_va", &gpu_va, sizeof(gpu_va));
	PE_parse_boot_argn("gpu_log", &gpu_log, sizeof(gpu_log));

	uint64_t gmu_len = 0, sqe_len = 0, zap_len = 0;
	int disk = -1;
	const uint8_t *gmu_fw = hakios_image_file("fw", "gen80200_gmu.bin", &gmu_len, &disk);
	const uint8_t *sqe_fw = hakios_image_file("fw", "gen80200_sqe.fw", &sqe_len, &disk);
	const uint8_t *zap_fw = hakios_image_file("fw", "gen80200_zap.mbn", &zap_len, &disk);
	if (!gmu_fw || !sqe_fw || !zap_fw || sqe_len <= 4u || sqe_len - 4u > A8_SQE_BYTES) {
		printf("adreno840: missing firmware in /hakios/fw/ (gmu=%llu sqe=%llu zap=%llu)\n",
		    gmu_len, sqe_len, zap_len);
		return;
	}
	printf("adreno840: starting Adreno 840v2 (gmu %llu B, sqe %llu B, zap %llu B from md%d)\n",
	    gmu_len, sqe_len, zap_len, disk);

	if (!a8_power_and_clocks()) {
		goto fail;
	}
	if (!a8_smmu_ctx_init(&gmu_ctx, "GMU", gmu_tables, 64u, 1u, 1u, 32u) ||
	    !a8_alloc_map_bufs(&gmu_ctx, gmu_bufs, A8_GMU_NBUFS) ||
	    !a8_smmu_ctx_enable(&gmu_ctx)) {
		goto fail;
	}
	a8_smmu_route_sid(2u, 5u, 1u);                          /* SID 5 (gmu) -> bank 1 */

	if (!a8_gmu_start_and_hfi(gmu_fw, gmu_len)) {
		goto fail;
	}

	if (!a8_smmu_ctx_init(&gpu_ctx, "GPU", gpu_tables, A8_MAX_TABLES, 0u, 2u, 36u) ||
	    !a8_alloc_map_bufs(&gpu_ctx, gpu_bufs, A8_GPU_NBUFS)) {
		goto fail;
	}
	memcpy((void *)gpu_bufs[1].va, sqe_fw + 4, (size_t)(sqe_len - 4u));
	to_mem(gpu_bufs[1].va, A8_SQE_BYTES);
	if (!a8_smmu_ctx_enable(&gpu_ctx)) {
		goto fail;
	}
	a8_smmu_route_sid(3u, 0u, 0u);                          /* SID 0 (gfx3d_user) -> bank 0 */
	a8_smmu_route_sid(4u, 1u, 0u);                          /* SID 1 (gfx3d_lpac) -> bank 0 */

	if (!a8_cp_and_hw_init(zap_fw, zap_len)) {
		goto fail;
	}

	/* Initialize dynamic 12 GiB BO VA free-list. */
	a8_va_free[0].start = A8_VA_START;
	a8_va_free[0].size = A8_VA_SIZE;
	a8_va_free_count = 1u;
	a8_fence = 0;
	a8_timed_fence = 0;
	a8_need_ctx_reset = true;
	a8_ready = true;

	/*
	 * Kernel self-test: submit an IB framed like Gallium fd6 (CP_SET_MODE + CP_THREAD_CONTROL
	 * BR|CONCURRENT_BIN_DISABLE + CP_MEM_WRITE) via hakios_a840_submit() and verify readback.
	 */
	uint32_t *ib = (uint32_t *)gpu_bufs[3].va;
	const uint64_t target = A8_SCRATCH_IOVA + 0x10u;
	ib[0] = pkt7(0x63, 1);                                  /* CP_SET_MODE(0) */
	ib[1] = 0u;
	ib[2] = pkt7(0x17, 1);                                  /* CP_THREAD_CONTROL(BR|CONCURRENT_BIN_DISABLE) */
	ib[3] = 0x08000001u;
	ib[4] = pkt7(0x3d, 3);                                  /* CP_MEM_WRITE */
	ib[5] = (uint32_t)target;
	ib[6] = (uint32_t)(target >> 32);
	ib[7] = 0x84008400u;
	clean_mem(gpu_bufs[3].va, 64u);
	const uint64_t ib_va = A8_SELF_IB_IOVA;
	const uint32_t ib_dw = 8u;
	uint32_t seq = hakios_a840_submit(&ib_va, &ib_dw, 1u);
	bool done = false;
	for (unsigned i = 0; i < 10000u && !(done = hakios_a840_done(seq)); i++) {
		spin_us(100);
	}
	to_mem(gpu_bufs[2].va, 0x200u);
	uint32_t got = ((const volatile uint32_t *)gpu_bufs[2].va)[4];
	if (!seq || !done || got != 0x84008400u) {
		printf("adreno840: self-test FAILED (seq %u done %u got %#x want 0x84008400)\n", seq, done, got);
		hakios_a840_report("self-test");
		goto fail;
	}
	printf("adreno840: SELF-TEST PASSED (fence %u, word %#x, chip %#x, %u MHz): publishing HakiosGPU\n",
	    seq, got, a8_chip_id, hakios_a840_core_mhz());
	if (a8_dcvs_on) {
		thread_t th;
		nanoseconds_to_absolutetime(50ull * NSEC_PER_MSEC, &a8_dcvs_gap_abs);
		if (kernel_thread_start(a8_dcvs_thread, NULL, &th) == KERN_SUCCESS) {
			thread_deallocate(th);
		} else {
			/* the clock stays where it booted: the thermal thread votes as without gpu_dcvs, under that ceiling */
			lck_mtx_lock(&a8_vote_lock);
			a8_th.ceiling = a8_th.confirmed;
			a8_dcvs_on = false;
			lck_mtx_unlock(&a8_vote_lock);
			printf("adreno840: no DCVS thread: the clock stays at %u MHz\n", hakios_a840_core_mhz());
		}
	}
	HakiosGPUStart();
	return;

fail:
	printf("adreno840: GPU bring-up failed; shutting down GPU block cleanly\n");
	a8_ready = false;
	a8_shutdown_hw();
}
