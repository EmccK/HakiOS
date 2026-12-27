/*
 * SM8850 (pandora / Xiaomi 17 Pro) WCN7860 Peach v2 (PCI 17cb:110e) Wi-Fi driver for HakiOS.
 *
 * 硬件序列经 pandora.dts 逐项核实（pcie@1c00000 199/199 PHY、13/13 SM、7/7 branch、
 * qcom,cnss-peach@b0000000 7 路 PMIC + C1A_E0 + lmx.lvl + SMMU SID 0x1401 + GPIO 16/18/19/102/103/104/204/205）。
 * 协议核心在 drivers/board/wcn7860/（MHI/WLFW/CE/HTC/HTT/WMI/SRNG/RX/TX/Station/RSN + ArmSmmu4K），
 * 上层直接桥接 HakiOS 原生 hakios_net（en0 + BoardWLAN）与 hakios_sta（apple80211 -> wifid）。
 *
 * Boot-arg:
 *   wifi=0  关闭（不碰硬件）
 *   wifi=1  完整启动：供电 -> PCIe0 -> SMMU -> 固件/冷校准 -> Mission -> 扫描 -> 发布 en0 + sta
 *   wifi=2  仅做 Phase 1-4 硬件探测（供电 + CESTA v3 + PCIe0 Gen3 + 17cb:110e + SMMU SID 0x1401）
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/random.h>
#include <sys/kpi_mbuf.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <vm/pmap.h>
#include <sys/board/net.h>
#include <sys/board/sta.h>

#include "board.h"
#include "cache.h"
#include "kernel.h"
#include "log.h"

#include "wcn7860/ArmSmmu4KStreams.h"
#include "wcn7860/NezhaPcieData.h"
#include "wcn7860/PeachMhiFirmware.h"
#include "wcn7860/PeachMhiHost.h"
#include "wcn7860/PeachWlfw.h"
#include "wcn7860/PeachCe.h"
#include "wcn7860/PeachHtc.h"
#include "wcn7860/PeachHtt.h"
#include "wcn7860/PeachWmi.h"
#include "wcn7860/PeachSrng.h"
#include "wcn7860/PeachRx.h"
#include "wcn7860/PeachTx.h"
#include "wcn7860/PeachStation.h"
#include "wcn7860/PeachRsn.h"

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern kern_return_t thread_terminate(thread_t);
extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
extern void pmap_set_cache_attributes(ppnum_t phys, unsigned int cacheattr);

HAKIOS_DEFINE_SAY(true)
#define printf say

void hakios_wcn7860_init(void);
void hakios_wcn7860_stop(void);
void hakios_wcn7860_quiesce(void);
unsigned hakios_wcn7860_smmu_bank(void);

static int wifi_boot_mode;
static volatile bool wifi_stopping;
static volatile bool wifi_thread_done;
static bool wifi_started_thread;

static LCK_GRP_DECLARE(wcn_lck_grp, "hakios-wcn7860");
static LCK_MTX_DECLARE(wcn_smmu_mtx, &wcn_lck_grp);
static LCK_MTX_DECLARE(wcn_rpmh_mtx, &wcn_lck_grp);
static LCK_MTX_DECLARE(wcn_bridge_mtx, &wcn_lck_grp);
static LCK_MTX_DECLARE(wcn_txq_mtx, &wcn_lck_grp);

/* ---- 有序 MMIO 访问 ---- */
static unsigned
wcn_mmio_access(uintptr_t va, uint64_t *value, unsigned write, unsigned wide)
{
	if (!va || !value) {
		return 1u;
	}
	if (write) {
		__asm__ volatile ("dsb st" ::: "memory");
		if (wide) {
			*(volatile uint64_t *)va = *value;
		} else {
			*(volatile uint32_t *)va = (uint32_t)*value;
		}
		__asm__ volatile ("dsb sy" ::: "memory");
	} else {
		if (wide) {
			*value = *(volatile uint64_t *)va;
		} else {
			*value = *(volatile uint32_t *)va;
		}
		__asm__ volatile ("dsb ld" ::: "memory");
	}
	return 0u;
}

/* ---- SM8850 RPMh VRM & ARC 投票（apps RSC DRV2 @ 0x18920000 + cmd-db @ 0x81c60000） ---- */
#define WCN_RSC_PA      0x18920000ULL
#define WCN_RSC_SIZE    0x10000u
#define WCN_CMDDB_PA    0x81c60000ULL
#define WCN_CMDDB_SIZE  0x20000u
#define WCN_CMDDB_MAGIC 0x0c0330dbu
#define WCN_TCS_OFF     0xd00u
#define WCN_TCS_STRIDE  0x2a0u
#define WCN_ACTIVE_N    3u

static vm_offset_t wcn_rsc_va, wcn_db_va;
static int wcn_rpmh_state;

static inline uint32_t
wcn_rd32(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile ("dsb ld" ::: "memory");
	return v;
}

static inline void
wcn_wr32(vm_offset_t base, uint32_t off, uint32_t v)
{
	__asm__ volatile ("dsb st" ::: "memory");
	*(volatile uint32_t *)(base + off) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint16_t
wcn_db16(uint32_t off)
{
	return (uint16_t)(wcn_rd32(wcn_db_va, off & ~3u) >> (8u * (off & 3u)));
}

static int
wcn_rpmh_init_locked(void)
{
	if (wcn_rpmh_state != 0) {
		return wcn_rpmh_state > 0 ? 0 : ENODEV;
	}
	wcn_rsc_va = ml_io_map_unmappable((vm_offset_t)WCN_RSC_PA, WCN_RSC_SIZE, VM_WIMG_IO);
	wcn_db_va = ml_io_map_unmappable((vm_offset_t)WCN_CMDDB_PA, WCN_CMDDB_SIZE, VM_WIMG_IO);
	if (!wcn_rsc_va || !wcn_db_va) {
		wcn_rpmh_state = -1;
		return ENOMEM;
	}
	uint32_t magic = wcn_rd32(wcn_db_va, 4);
	uint32_t id = wcn_rd32(wcn_rsc_va, 0);
	unsigned major = (id >> 16) & 0xffu;
	if (magic != WCN_CMDDB_MAGIC || major < 3u) {
		printf("wcn7860: RPMh init mismatch id=%#x magic=%#x\n", id, magic);
		wcn_rpmh_state = -1;
		return ENODEV;
	}
	wcn_rpmh_state = 1;
	return 0;
}

static int
wcn_cmddb_find(const char *res, uint32_t *addr, uint32_t *aux, uint32_t *auxlen, unsigned *slave_out)
{
	uint32_t key[2] = { 0, 0 };
	for (unsigned i = 0; i < 8u && res[i]; i++) {
		key[i / 4u] |= (uint32_t)(uint8_t)res[i] << (8u * (i % 4u));
	}
	for (unsigned i = 0; i < 8u; i++) {
		uint32_t h = 8u + 16u * i;
		unsigned slave = wcn_db16(h);
		if (!slave) {
			break;
		}
		uint32_t entries = 144u + wcn_db16(h + 2u);
		uint32_t data = 144u + wcn_db16(h + 4u);
		unsigned count = wcn_db16(h + 6u);
		for (unsigned j = 0; j < count && entries + 24u * (j + 1u) <= WCN_CMDDB_SIZE; j++) {
			uint32_t e = entries + 24u * j;
			if (wcn_rd32(wcn_db_va, e) == key[0] && wcn_rd32(wcn_db_va, e + 4u) == key[1]) {
				*addr = wcn_rd32(wcn_db_va, e + 16u);
				if (auxlen) *auxlen = wcn_db16(e + 20u);
				if (aux) *aux = data + wcn_db16(e + 22u);
				if (slave_out) *slave_out = slave;
				return 0;
			}
		}
	}
	return ENOENT;
}

static int
wcn_rpmh_write1_locked(uint32_t addr, uint32_t data)
{
	int chosen = -1;
	for (unsigned t = 0; t < WCN_ACTIVE_N && chosen < 0; t++) {
		uint32_t b = WCN_TCS_OFF + t * WCN_TCS_STRIDE;
		if (wcn_rd32(wcn_rsc_va, b + 0x28u) != 0u &&
		    wcn_rd32(wcn_rsc_va, b + 0x24u) == 0u &&
		    wcn_rd32(wcn_rsc_va, b + 0x2cu) == 0u &&
		    wcn_rd32(wcn_rsc_va, b + 0x20u) == 0u) {
			chosen = (int)t;
		}
	}
	if (chosen < 0) {
		return EBUSY;
	}
	uint32_t b = WCN_TCS_OFF + (uint32_t)chosen * WCN_TCS_STRIDE;
	uint32_t bit = 1u << (uint32_t)chosen;
	uint32_t irq_en = wcn_rd32(wcn_rsc_va, WCN_TCS_OFF + 0u);
	wcn_wr32(wcn_rsc_va, WCN_TCS_OFF + 0u, irq_en & ~bit);
	wcn_wr32(wcn_rsc_va, b + 0x34u, 8u | (1u << 8) | (1u << 16));
	wcn_wr32(wcn_rsc_va, b + 0x38u, addr);
	wcn_wr32(wcn_rsc_va, b + 0x3cu, data);
	wcn_wr32(wcn_rsc_va, b + 0x20u, 1u);
	wcn_wr32(wcn_rsc_va, b + 0x2cu, 1u);
	wcn_wr32(wcn_rsc_va, b + 0x24u, 0u);
	wcn_wr32(wcn_rsc_va, b + 0x24u, 1u << 16);
	wcn_wr32(wcn_rsc_va, b + 0x24u, (1u << 16) | (1u << 24));
	bool done = false;
	for (int us = 0; us < 100000 && !done; us++) {
		uint32_t cs = wcn_rd32(wcn_rsc_va, b + 0x40u);
		done = (cs & 0x10100u) == 0x10100u && wcn_rd32(wcn_rsc_va, b + 0x28u) != 0u;
		if (!done) {
			delay(1);
		}
	}
	wcn_wr32(wcn_rsc_va, b + 0x24u, 1u << 16);
	wcn_wr32(wcn_rsc_va, b + 0x24u, 0u);
	wcn_wr32(wcn_rsc_va, b + 0x2cu, 0u);
	wcn_wr32(wcn_rsc_va, b + 0x20u, 0u);
	wcn_wr32(wcn_rsc_va, WCN_TCS_OFF + 8u, bit);
	wcn_wr32(wcn_rsc_va, WCN_TCS_OFF + 0u, irq_en);
	return done ? 0 : ETIMEDOUT;
}

static int
wcn_rpmh_resource(const char *name, uint32_t off, uint32_t val)
{
	lck_mtx_lock(&wcn_rpmh_mtx);
	int err = wcn_rpmh_init_locked();
	uint32_t addr = 0;
	unsigned slave = 0;
	if (!err) err = wcn_cmddb_find(name, &addr, NULL, NULL, &slave);
	if (!err && slave != 4u) err = EINVAL;
	if (!err) err = wcn_rpmh_write1_locked(addr + off, val);
	lck_mtx_unlock(&wcn_rpmh_mtx);
	if (err) {
		printf("wcn7860: RPMh VRM %s+%#x=%u failed: %d\n", name, off, val, err);
	}
	return err;
}

static int
wcn_rpmh_arc(const char *name, uint32_t vlvl)
{
	lck_mtx_lock(&wcn_rpmh_mtx);
	int err = wcn_rpmh_init_locked();
	uint32_t addr = 0, aux = 0, len = 0;
	unsigned slave = 0;
	if (!err) err = wcn_cmddb_find(name, &addr, &aux, &len, &slave);
	if (!err && (slave != 3u || len < 2u)) err = EINVAL;
	if (!err) {
		uint32_t hlvl = 0, n = len / 2u;
		for (; hlvl < n; hlvl++) {
			if (wcn_db16(aux + 2u * hlvl) >= vlvl) {
				break;
			}
		}
		if (hlvl == n) hlvl = n - 1u;
		err = wcn_rpmh_write1_locked(addr, hlvl);
	}
	lck_mtx_unlock(&wcn_rpmh_mtx);
	if (err) {
		printf("wcn7860: RPMh ARC %s=%u failed: %d\n", name, vlvl, err);
	}
	return err;
}

/* ---- 从内存盘 /hakios/fw/ 零拷贝读取固件 ---- */
static int
wcn_firmware_pread(const char *name, uint64_t off, void *buf, size_t len, uint64_t *size_out)
{
	uint64_t fsize = 0;
	if (!name || !name[0] || name[0] == '/') {
		return EINVAL;
	}
	const uint8_t *data = hakios_image_file("fw", name, &fsize, NULL);
	if (!data || fsize == 0) {
		return ENOENT;
	}
	if (size_out) {
		*size_out = fsize;
	}
	if (len > 0) {
		if (!buf || off > fsize || len > fsize - off) {
			return EINVAL;
		}
		memcpy(buf, data + off, len);
	}
	return 0;
}

static void
wcn_get_mac(unsigned char out[6])
{
	DTEntry chosen;
	const void *mac = NULL;
	unsigned mac_bytes = 0;
	if (SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess) {
		if (SecureDTGetProperty(chosen, "mac-address-wifi0", &mac, &mac_bytes) == kSuccess &&
		    mac && mac_bytes == 6u) {
			memcpy(out, mac, 6);
			return;
		}
	}
	/* 固定本地单播 MAC（pandora WCN7860） */
	static const unsigned char fallback[6] = { 0x02, 0x50, 0x41, 0x4e, 0x78, 0x60 };
	memcpy(out, fallback, 6);
}

/* ---- 硬件窗口与全局状态 ---- */
enum {
	W_GCC, W_PARF, W_PHY, W_SM, W_CRM, W_COMMON, W_CRMC, W_DBI,
	W_ATU, W_CFG, W_BAR, W_SMMU, W_EN, W_SW, W_PERST, W_SOL, W_NWIN
};

struct wifi_window {
	uint64_t pa;
	size_t bytes;
	vm_offset_t va;
};

static struct wifi_window wifi_windows[W_NWIN] = {
	{ 0x00100000ULL, 0xb0000, 0 },
	{ 0x01c00000ULL, 0x3000,  0 },
	{ 0x01c06000ULL, 0x2000,  0 },
	{ 0x01d07000ULL, 0x7000,  0 },
	{ 0x01d01000ULL, 0x2000,  0 },
	{ NEZHA_PCIE_CRM_COMMON_PA, NEZHA_PCIE_CRM_COMMON_BYTES, 0 },
	{ 0x01d03800ULL, 0x2000,  0 },
	{ 0x400000000ULL, 0x10000, 0 },
	{ 0x410000000ULL, 0x1000,  0 },
	{ 0x400100000ULL, 0x4000,  0 },
	{ 0x40400000ULL,  0x200000, 0 },
	{ 0x15000000ULL,  0x100000, 0 },
	{ 0x0f110000ULL,  0x1000,  0 },
	{ 0x0f112000ULL,  0x2000,  0 },
	{ 0x0f166000ULL,  0x3000,  0 },
	{ 0x0f1cc000ULL,  0x2000,  0 },
};

static int wifi_fault, wifi_wait;
static unsigned wifi_phase, wifi_bank, wifi_slot, wifi_msi_cap;
static const char *wifi_step = "init";
static uint64_t wifi_arena_pa, wifi_tables_pa;
static vm_offset_t wifi_arena, wifi_tables;
static ArmSmmu4KIo wifi_smmu_io;
static ArmSmmu4KConfig wifi_table_config;
static ArmSmmu4KResult wifi_table_result;
static ArmSmmu4KContextConfig wifi_context;
static ArmSmmu4KStreamState wifi_stream;
static ArmSmmu4KStreamResult wifi_stream_result;
static PeachMhiFirmware wifi_firmware;
static PeachMhiDma wifi_rddm;
static uint32_t wifi_rddm_session;
static PeachMhiHost wifi_host;
static PeachWlfw wifi_wlfw;
static PeachCe wifi_ce;
static PeachHtc wifi_htc;
static PeachHtt wifi_htt;
static PeachWmi wifi_wmi;
static PeachSrng wifi_srng[PeachSrngKinds];
static PeachHttRing wifi_rxmac[2];
static unsigned wifi_rxmac_count;
static PeachRx wifi_rx;
static PeachTx wifi_tx;
static PeachStation wifi_station;
static PeachRsn wifi_rsn;
static uint32_t wifi_target_window = 0xffffffffu;
static uint64_t wifi_context_offset, wifi_dma_next, wifi_check_at;
static uint32_t wifi_context_control;
static unsigned wifi_table_next, wifi_allocations;
static unsigned wifi_recoveries;

#define WIFI_RECOVERIES      3u
#define WIFI_DMA_ALLOCATIONS ((PEACH_WLFW_SEGMENTS + PEACH_WMI_MEMORY_REQUESTS + 12) * (WIFI_RECOVERIES + 1))
static vm_offset_t wifi_owned_dma[WIFI_DMA_ALLOCATIONS];

#define WIFI_IOVA       0x20000000ULL
#define WIFI_DMA_BYTES  0x920000u
#define WIFI_DMA_LIMIT  0x30000000ULL
#define WIFI_IOVA_LIMIT 0xb0010000ULL
#define WIFI_TABLE_BYTES 0x90000u
#define WIFI_MSI_OFFSET 0x808000u
static uint64_t wifi_arena_iova = WIFI_IOVA;

#define WIFI_TRY(expr) do { int err_ = (expr); if (err_) return err_; } while (0)

static int wifi_dma_health(void);
static void wifi_smmu_release(void);

static void
wifi_sleep(void *unused, unsigned us)
{
	(void)unused;
	uint64_t deadline;
	clock_interval_to_deadline(us, NSEC_PER_USEC, &deadline);
	(void)assert_wait_deadline(&wifi_wait, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static uint64_t
wifi_now(void *unused)
{
	(void)unused;
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

static int
wifi_map(unsigned index)
{
	struct wifi_window *w = &wifi_windows[index];
	uint64_t pa = w->pa & ~(uint64_t)PAGE_MASK;
	vm_size_t bytes = round_page(w->bytes + (w->pa - pa));
	if (w->va) return 0;
	vm_offset_t va = ml_io_map_unmappable((vm_offset_t)pa, bytes, VM_WIMG_IO);
	if (!va) {
		return ENOMEM;
	}
	w->va = va + (w->pa - pa);
	return 0;
}

static int
wifi_access(unsigned window, size_t off, uint64_t *value, unsigned write, unsigned wide)
{
	struct wifi_window *w = &wifi_windows[window];
	size_t bytes = wide ? 8 : 4;
	if (wifi_fault) return EIO;
	if (!w->va || (off & (bytes - 1)) || off > w->bytes - bytes) return EINVAL;
	if (wcn_mmio_access(w->va + off, value, write, wide)) {
		wifi_fault = 1;
		printf("wcn7860: MMIO fault in %s at %#llx (%s); stopping\n",
		    wifi_step, (unsigned long long)(w->pa + off), write ? "write" : "read");
		return EIO;
	}
	return 0;
}

static int
wifi_rd(unsigned w, size_t o, uint32_t *v)
{
	uint64_t value = 0;
	int err = wifi_access(w, o, &value, 0, 0);
	*v = (uint32_t)value;
	return err;
}

static int
wifi_wr(unsigned w, size_t o, uint32_t v)
{
	uint64_t value = v;
	return wifi_access(w, o, &value, 1, 0);
}

static int
wifi_modify(unsigned w, size_t o, uint32_t clear, uint32_t set)
{
	uint32_t value;
	WIFI_TRY(wifi_rd(w, o, &value));
	return wifi_wr(w, o, (value & ~clear) | set);
}

static int
wifi_poll(unsigned w, size_t o, uint32_t mask, uint32_t want, unsigned ms)
{
	uint64_t end = wifi_now(NULL) + ms * 1000ULL;
	do {
		uint32_t value;
		if (w == W_BAR) WIFI_TRY(wifi_dma_health());
		WIFI_TRY(wifi_rd(w, o, &value));
		if (value != 0xffffffffu && (value & mask) == want) return 0;
		wifi_sleep(NULL, 1000);
	} while (wifi_now(NULL) < end);
	return ETIMEDOUT;
}

static int
wifi_pin(unsigned w, size_t off, unsigned mux, unsigned pull, unsigned drive, int output)
{
	if (output >= 0) WIFI_TRY(wifi_modify(w, off + 4, 2, output ? 2 : 0));
	return wifi_modify(w, off, 0x3ff, pull | mux << 2 | drive << 6 | (output >= 0 ? 1u << 9 : 0));
}

/* ---- Phase 1: WCN7860 7 路 PMIC 供电 + C1A_E0 + GPIO ---- */
static int
wifi_power(void)
{
	static const struct { const char *name; uint16_t mv; uint8_t mode; } rails[] = {
		{ "L3G_E0", 1200, 5 }, { "L3K_E1", 1200, 7 }, { "L2G_E0", 1800, 5 },
		{ "S2J_E1", 892,  0 }, { "S8F_E0", 1876, 0 }, { "S7F_E0", 1328, 7 },
		{ "S1J_E1", 892,  0 },
	};
	wifi_step = "board power";
	WIFI_TRY(wifi_pin(W_PERST, 0, 0, 1, 0, 0));
	WIFI_TRY(wifi_pin(W_EN, 0, 0, 1, 0, 0));
	wifi_sleep(NULL, 5000);
	for (unsigned i = 0; i < sizeof(rails) / sizeof(rails[0]); i++) {
		WIFI_TRY(wcn_rpmh_resource(rails[i].name, 0, rails[i].mv));
		if (rails[i].mode) WIFI_TRY(wcn_rpmh_resource(rails[i].name, 8, rails[i].mode));
		WIFI_TRY(wcn_rpmh_resource(rails[i].name, 4, 1));
	}
	WIFI_TRY(wcn_rpmh_resource("C1A_E0", 4, 1));
	WIFI_TRY(wifi_modify(W_SW, 0, 0x3c, 1u << 2));
	WIFI_TRY(wifi_modify(W_SW, 0x1000, 0x3c, 1u << 2));
	WIFI_TRY(wifi_pin(W_SOL, 0, 0, 1, 1, 0));
	WIFI_TRY(wifi_pin(W_SOL, 0x1000, 0, 0, 0, -1));
	WIFI_TRY(wifi_pin(W_PERST, 0x1000, 1, 3, 0, -1));
	WIFI_TRY(wifi_pin(W_PERST, 0x2000, 0, 3, 0, -1));
	WIFI_TRY(wifi_pin(W_EN, 0, 0, 3, 7, 1));
	wifi_sleep(NULL, 1000);
	wifi_phase = 1;
	return 0;
}

/* ---- Phase 2: CESTA v3 + PCIe0 State Manager + PHY GDSC ---- */
static int
wifi_cesta(unsigned perf)
{
	uint32_t cfg, enabled, update, busy;
	wifi_step = "CESTA v3";
	WIFI_TRY(wifi_rd(W_COMMON, 0x0c, &enabled));
	WIFI_TRY(wifi_rd(W_COMMON, 4, &cfg));
	printf("wcn7860: CESTA enabled %#x config %#x\n", enabled, cfg);
	unsigned resources = (cfg >> 6) & 15, nodes = (cfg >> 26) & 31;
	unsigned states = cfg & 15, channels = (cfg >> 4) & 3;
	if (!enabled || enabled == 0xffffffffu || channels != 2 || states < 2 || states > 5 ||
	    resources < 1 || resources > 2 || nodes > 16 || perf > 5 ||
	    (nodes && 0xb0 + (nodes - 1) * 0x2c + 0x14 + states * 4 > 0x370)) {
		return ENOTSUP;
	}
	WIFI_TRY(wifi_rd(W_CRM, 0x374, &update));
	WIFI_TRY(wifi_rd(W_CRM, 0x370, &busy));
	if ((update & ~3u) || update == 3 || (busy & ~3u)) return EBUSY;
	unsigned old = update == 2 ? 1 : 0, target = update ? old ^ 1 : 0;
	for (unsigned type = 0; type < 2; type++) {
		unsigned n = type ? nodes : resources, base = type ? 0xb0 : 0;
		for (unsigned r = 0; r < n; r++) {
			for (unsigned s = 0; s < states; s++) {
				uint32_t value;
				size_t off = base + r * 0x2c + s * 4;
				WIFI_TRY(wifi_rd(W_CRM, off + old * 0x14, &value));
				if (!type && !r && s < 2) value = perf;
				WIFI_TRY(wifi_wr(W_CRM, off + target * 0x14, value));
			}
		}
	}
	WIFI_TRY(wifi_wr(W_CRM, 0x374, 1u << target));
	return wifi_poll(W_CRM, 0x370, 1u << target, 1u << target, 10);
}

static int
wifi_pcie_resources(void)
{
	wifi_step = "PCIe state manager";
	WIFI_TRY(wifi_wr(W_SM, 0x1040, 0));
	WIFI_TRY(wifi_wr(W_SM, 0x1048, 0));
	for (unsigned i = 0; i < sizeof(wifi_sm_seq) / 4; i++) {
		WIFI_TRY(wifi_wr(W_SM, 4 * i, wifi_sm_seq[i]));
	}
	for (unsigned i = 0; i < sizeof(wifi_sm_branch) / 4; i++) {
		WIFI_TRY(wifi_wr(W_SM, 0x1000 + 4 * i, wifi_sm_branch[i]));
	}
	WIFI_TRY(wifi_modify(W_SM, 0x1090, 0, 1));
	WIFI_TRY(wcn_rpmh_arc("lmx.lvl", 384));
	wifi_step = "PCIe PHY GDSC";
	WIFI_TRY(wifi_modify(W_GCC, 0x6c000, 0xfff002, 0x222000));
	WIFI_TRY(wifi_modify(W_GCC, 0x5214c, 4, 0));
	WIFI_TRY(wifi_poll(W_GCC, 0x6c004, 1u << 16, 1u << 16, 10));
	WIFI_TRY(wifi_modify(W_GCC, 0x6c000, 0, 1u << 11));
	WIFI_TRY(wifi_cesta(4));
	wifi_phase = 2;
	return 0;
}

/* ---- Phase 3: PCIe0 Gen3 链路训练与 WCN7860 17cb:110e 枚举 ---- */
static int
wifi_atu(unsigned region, uint32_t type, uint64_t base, uint64_t end, uint64_t target)
{
	unsigned off = region * 0x200;
	WIFI_TRY(wifi_wr(W_ATU, off, type));
	WIFI_TRY(wifi_wr(W_ATU, off + 8, (uint32_t)base));
	WIFI_TRY(wifi_wr(W_ATU, off + 12, (uint32_t)(base >> 32)));
	WIFI_TRY(wifi_wr(W_ATU, off + 16, (uint32_t)end));
	WIFI_TRY(wifi_wr(W_ATU, off + 20, (uint32_t)target));
	WIFI_TRY(wifi_wr(W_ATU, off + 24, (uint32_t)(target >> 32)));
	WIFI_TRY(wifi_wr(W_ATU, off + 4, 1u << 31));
	return wifi_poll(W_ATU, off + 4, 1u << 31, 1u << 31, 10);
}

static unsigned
wifi_sid_hash(unsigned bdf)
{
	unsigned crc = 0;
	for (int shift = 8; shift >= 0; shift -= 8) {
		crc ^= (bdf >> shift) & 255;
		for (unsigned i = 0; i < 8; i++) crc = (crc << 1) ^ ((crc & 128) ? 7 : 0);
		crc &= 255;
	}
	return crc;
}

static int
wifi_core_preset(uint32_t capability)
{
	unsigned offset = 0x100, gen = capability & 15, lanes = (capability >> 4) & 63;
	WIFI_TRY(wifi_modify(W_DBI, 0x8bc, 0, 1));
	for (unsigned visited = 0; offset && visited < 64; visited++) {
		uint32_t header;
		if ((offset & 3) || offset < 0x100 || offset > 0xfc0) return EINVAL;
		WIFI_TRY(wifi_rd(W_DBI, offset, &header));
		if (!header || header == 0xffffffffu) break;
		unsigned id = header & 65535;
		if ((id == 0x19 && gen >= 3) || (id == 0x26 && gen >= 4)) {
			unsigned first = id == 0x19 ? 12 : 32, step = id == 0x19 ? 2 : 4;
			for (unsigned i = 0; i < lanes; i += step) {
				WIFI_TRY(wifi_wr(W_DBI, offset + first + i / step * 4, 0x55555555));
			}
		}
		unsigned next = header >> 20;
		if (next && next <= offset) return EINVAL;
		offset = next;
	}
	return wifi_modify(W_DBI, 0x8bc, 1, 0);
}

static int
wifi_mask_interrupts(void)
{
	uint32_t value, next;
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	WIFI_TRY(wifi_wr(W_CFG, 4, (value & 0xfffbu) | 0x400));
	wifi_msi_cap = 0;
	if (value & 0x100000) {
		WIFI_TRY(wifi_rd(W_CFG, 0x34, &next));
		next &= 255;
		uint64_t visited = 0;
		for (unsigned n = 0; next && n < 48; n++) {
			if ((next & 3) || next < 0x40 || next > 0xfc || (visited & (1ULL << (next / 4)))) {
				return EINVAL;
			}
			visited |= 1ULL << (next / 4);
			WIFI_TRY(wifi_rd(W_CFG, next, &value));
			uint32_t masked = value;
			if ((value & 255) == 5) {
				if (wifi_msi_cap) return EINVAL;
				wifi_msi_cap = next;
				masked &= ~(1u << 16);
			}
			if ((value & 255) == 0x11) masked = (masked & ~(1u << 31)) | (1u << 30);
			if (masked != value) {
				WIFI_TRY(wifi_wr(W_CFG, next, masked));
				uint32_t check;
				WIFI_TRY(wifi_rd(W_CFG, next, &check));
				if (check != masked) return EIO;
			}
			next = (value >> 8) & 255;
		}
		if (next) return EINVAL;
	}
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	return (value & 0x404) == 0x400 ? 0 : EIO;
}

static int
wifi_pcie_link(void)
{
	uint32_t value;
	wifi_step = "PCIe core reset";
	WIFI_TRY(wifi_modify(W_GCC, 0x6b000, 0, 1));
	WIFI_TRY(wifi_modify(W_GCC, 0x6c01c, 0, 1));
	wifi_sleep(NULL, 1000);
	WIFI_TRY(wifi_modify(W_GCC, 0x6c01c, 1, 0));
	WIFI_TRY(wifi_modify(W_GCC, 0x6b000, 1, 0));
	wifi_sleep(NULL, 1000);
	wifi_step = "PCIe PARF";
	WIFI_TRY(wifi_wr(W_PARF, 0x1000, 4));
	WIFI_TRY(wifi_modify(W_PARF, 0x40, 1, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0, 0x365e));
	WIFI_TRY(wifi_modify(W_PARF, 0x174, 0, 1u << 4));
	WIFI_TRY(wifi_wr(W_PARF, 0x22c, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0x508, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0x350, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0x354, 4));
	WIFI_TRY(wifi_wr(W_PARF, 0x634, 0x10000000));
	WIFI_TRY(wifi_wr(W_PARF, 0x638, 4));
	WIFI_TRY(wifi_wr(W_PARF, 0x358, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0x35c, 0x80000000));
	WIFI_TRY(wifi_modify(W_PARF, 0x1a8, 1u << 31, 0));
	WIFI_TRY(wifi_modify(W_PARF, 0x1a4, 1, 0));
	WIFI_TRY(wifi_modify(W_PARF, 0x4a0, 1, 0));
	wifi_step = "PCIe PHY sequence";
	WIFI_TRY(wifi_wr(W_PHY, 0x440, 3));
	for (unsigned i = 0; i < sizeof(wifi_phy_seq) / sizeof(wifi_phy_seq[0]); i++) {
		WIFI_TRY(wifi_wr(W_PHY, wifi_phy_seq[i][0], wifi_phy_seq[i][1]));
		if (wifi_phy_seq[i][2]) wifi_sleep(NULL, wifi_phy_seq[i][2]);
	}
	wifi_sleep(NULL, 1000);
	WIFI_TRY(wifi_poll(W_PHY, 0x414, 1u << 7, 0, 100));
	wifi_sleep(NULL, 10000);
	WIFI_TRY(wifi_modify(W_DBI, 0x714, 0, 1u << 5));
	WIFI_TRY(wifi_modify(W_DBI, 0x80c, 0x1f00, 1u << 8));
	WIFI_TRY(wifi_rd(W_DBI, 0x7c, &value));
	for (unsigned gen = 3; gen <= (value & 15) && gen <= 4; gen++) {
		WIFI_TRY(wifi_modify(W_DBI, 0x890, 3u << 24, (gen - 3) << 24));
		WIFI_TRY(wifi_modify(W_DBI, 0x8a8, 0xffff00, 0));
		WIFI_TRY(wifi_modify(W_DBI, 0x890, 1, 0));
		WIFI_TRY(wifi_modify(W_DBI, 0x8ac, 31, 0));
	}
	WIFI_TRY(wifi_core_preset(value));
	WIFI_TRY(wifi_modify(W_DBI, 0x9c, 15, 3));
	WIFI_TRY(wifi_rd(W_DBI, 0x78, &value));
	WIFI_TRY(wifi_wr(W_DBI, 0x78, (value & 0x8fff) | 0x5000));
	WIFI_TRY(wifi_modify(W_PARF, 0x2c4, 1, 0));
	WIFI_TRY(wifi_pin(W_PERST, 0, 0, 1, 0, 1));
	wifi_sleep(NULL, 1000);
	wifi_step = "PCIe link training";
	WIFI_TRY(wifi_modify(W_PARF, 0x1b0, 0, 1u << 8));
	WIFI_TRY(wifi_poll(W_DBI, 0xf28, 0x400, 0x400, 100));
	WIFI_TRY(wifi_poll(W_DBI, 0x80, 1u << 29, 1u << 29, 100));
	WIFI_TRY(wifi_rd(W_DBI, 0x80, &value));
	printf("wcn7860: PCIe Gen%u x%u\n", (value >> 16) & 15, (value >> 20) & 63);
	WIFI_TRY(wifi_modify(W_DBI, 0x80, 0xffff0003u, 0));
	WIFI_TRY(wifi_wr(W_DBI, 0xb40, 20));
	WIFI_TRY(wifi_modify(W_PARF, 0x2c48, 0, 9));
	for (unsigned i = 0; i < 256; i++) WIFI_TRY(wifi_wr(W_PARF, 0x2000 + 4 * i, 0));
	WIFI_TRY(wifi_wr(W_PARF, 0x2000 + 4 * wifi_sid_hash(0x100), 0x01000100));
	WIFI_TRY(wifi_modify(W_PARF, 0x2c00, 1, 0));
	WIFI_TRY(wifi_atu(0, 4, 0x400100000ULL, 0x40010ffffULL, 0x01000000ULL));
	WIFI_TRY(wifi_atu(2, 0, 0x40300000ULL, 0x43ffffffULL, 0x40300000ULL));
	wifi_step = "Peach endpoint";
	WIFI_TRY(wifi_rd(W_CFG, 0, &value));
	if (value != 0x110e17cb) return ENODEV;
	WIFI_TRY(wifi_mask_interrupts());
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	WIFI_TRY(wifi_wr(W_CFG, 4, value & 0xfff8));
	uint32_t bar, size;
	WIFI_TRY(wifi_rd(W_CFG, 0x10, &bar));
	if ((bar & 7) != 4) return ENOTSUP;
	WIFI_TRY(wifi_wr(W_CFG, 0x10, 0xffffffffu));
	WIFI_TRY(wifi_rd(W_CFG, 0x10, &size));
	WIFI_TRY(wifi_wr(W_CFG, 0x10, bar));
	if ((size & ~15u) != 0xffe00000u) return ENOTSUP;
	WIFI_TRY(wifi_wr(W_CFG, 0x10, 0x40400000 | (bar & 15)));
	WIFI_TRY(wifi_wr(W_CFG, 0x14, 0));
	WIFI_TRY(wifi_rd(W_CFG, 0x18, &bar));
	if (bar & 1) return ENOTSUP;
	WIFI_TRY(wifi_wr(W_CFG, 0x18, 0x40300000 | (bar & 15)));
	if ((bar & 6) == 4) WIFI_TRY(wifi_wr(W_CFG, 0x1c, 0));
	WIFI_TRY(wifi_wr(W_DBI, 0x18, 0x00010100));
	WIFI_TRY(wifi_wr(W_DBI, 0x20, 0x43f04030));
	WIFI_TRY(wifi_wr(W_DBI, 0x24, 0x0000fff0));
	WIFI_TRY(wifi_rd(W_DBI, 4, &value));
	WIFI_TRY(wifi_wr(W_DBI, 4, (value & 0xffff) | 6));
	WIFI_TRY(wifi_rd(W_CFG, 4, &value));
	WIFI_TRY(wifi_wr(W_CFG, 4, (value & 0xfffb) | 2));
	wifi_phase = 3;
	return 0;
}

/* ---- Phase 4: apps_smmu SID 0x1401 独立 4K Stage-1 DMA 隔离 ---- */
static int wifi_smmu_read32(void *c, size_t o, uint32_t *v) { (void)c; return wifi_rd(W_SMMU, o, v); }
static int wifi_smmu_write32(void *c, size_t o, uint32_t v) { (void)c; return wifi_wr(W_SMMU, o, v); }
static int wifi_smmu_read64(void *c, size_t o, uint64_t *v) { (void)c; return wifi_access(W_SMMU, o, v, 0, 1); }
static int wifi_smmu_write64(void *c, size_t o, uint64_t v) { (void)c; return wifi_access(W_SMMU, o, &v, 1, 1); }
static int wifi_smmu_barrier(void *c) { (void)c; __asm__ volatile ("dsb sy" ::: "memory"); return wifi_fault ? EIO : 0; }

static vm_offset_t
wifi_contig(size_t bytes, uint64_t *pa)
{
	vm_offset_t va = 0;
	if (kmem_alloc_contig(kernel_map, &va, bytes, PAGE_MASK, 0, 0,
	    KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	*pa = ptoa_64(pmap_find_phys(kernel_pmap, va));
	return va;
}

static void
wifi_nocache(vm_offset_t va, size_t bytes)
{
	for (size_t off = 0; off < bytes; off += PAGE_SIZE) {
		pmap_set_cache_attributes(pmap_find_phys(kernel_pmap, va + off), VM_WIMG_WCOMB);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static int
wifi_dma_locked(void)
{
	uint32_t id0, id1, id2;
	WIFI_TRY(wifi_rd(W_SMMU, 0x20, &id0));
	WIFI_TRY(wifi_rd(W_SMMU, 0x24, &id1));
	WIFI_TRY(wifi_rd(W_SMMU, 0x28, &id2));
	unsigned slots = id0 & 255, banks = id1 & 255, s2banks = (id1 >> 16) & 255;
	uint64_t page = (id1 & (1u << 31)) ? 0x10000 : 0x1000;
	uint64_t cbbase = page << (((id1 >> 28) & 7) + 1);
	if (!(id0 & (1u << 27)) || !slots || !banks || banks > 128 || s2banks >= banks ||
	    cbbase + banks * page > wifi_windows[W_SMMU].bytes || (id0 & (1u << 8))) {
		return ENOTSUP;
	}
	bool used[128] = { false }, asid_used[256] = { false };
	wifi_slot = ~0u;
	for (unsigned s = 0; s < slots; s++) {
		uint32_t smr, route;
		WIFI_TRY(wifi_rd(W_SMMU, 0x800 + s * 4, &smr));
		WIFI_TRY(wifi_rd(W_SMMU, 0xc00 + s * 4, &route));
		if (!(smr & (1u << 31))) {
			if (wifi_slot == ~0u) wifi_slot = s;
			continue;
		}
		if (((0x1401u ^ smr) & ~(smr >> 16) & 0x7fff) == 0) return EBUSY;
		if (((route >> 16) & 3) == 0 && (route & 255) < banks) used[route & 255] = true;
	}
	/* 只检查已被有效 S2CR 引用的非安全 bank，绝不碰 TZ/QHEE 低号 bank */
	for (unsigned b = s2banks; b < banks; b++) {
		if (!used[b]) continue;
		uint32_t ctl;
		WIFI_TRY(wifi_rd(W_SMMU, cbbase + b * page, &ctl));
		if (ctl & 1) {
			uint64_t ttbr;
			WIFI_TRY(wifi_access(W_SMMU, cbbase + b * page + 0x20, &ttbr, 0, 1));
			if ((ttbr >> 48) < 256) asid_used[ttbr >> 48] = true;
		}
	}
	/* 从高位向下扫描空闲 bank，避开顶号 UFS bank、USB bank 与低号 GPI bank */
	wifi_bank = ~0u;
	if (banks > s2banks + 1u) {
		for (unsigned b = banks - 1u; b-- > s2banks;) {
			if (b == 0u || used[b]) continue;
			uint32_t ctl;
			WIFI_TRY(wifi_rd(W_SMMU, cbbase + b * page, &ctl));
			if (!(ctl & 1)) {
				wifi_bank = b;
				break;
			}
		}
	}
	unsigned asid = 1;
	while (asid < 256 && asid_used[asid]) asid++;
	if (wifi_slot == ~0u || wifi_bank == ~0u || asid == 256) return EBUSY;
	wifi_smmu_io = (ArmSmmu4KIo){
		NULL, wifi_windows[W_SMMU].bytes,
		wifi_smmu_read32, wifi_smmu_read64, wifi_smmu_write32, wifi_smmu_write64, wifi_smmu_barrier
	};
	WIFI_TRY(wifi_wr(W_SMMU, 0xc00 + wifi_slot * 4, 2u << 16));
	ArmSmmu4KStream route = { wifi_slot, 0x1401 };
	if (ArmSmmu4KCheckFaultedStreams(&wifi_smmu_io, &route, 1, wifi_bank,
	    &wifi_stream_result) != ArmSmmu4KSuccess) {
		return EBUSY;
	}
	wifi_arena = wifi_contig(WIFI_DMA_BYTES, &wifi_arena_pa);
	wifi_tables = wifi_contig(WIFI_TABLE_BYTES, &wifi_tables_pa);
	if (!wifi_arena || !wifi_tables) return ENOMEM;
	wifi_nocache(wifi_arena, WIFI_DMA_BYTES);
	static const uint8_t widths[] = { 32, 36, 40, 42, 44, 48 };
	unsigned encoding = (id2 >> 4) & 15;
	if (encoding >= sizeof(widths) || (wifi_arena_pa + WIFI_DMA_BYTES) >> widths[encoding] ||
	    (wifi_tables_pa + WIFI_TABLE_BYTES) >> widths[encoding]) {
		return ENOTSUP;
	}
	wifi_table_config = (ArmSmmu4KConfig){
		32, widths[encoding], wifi_tables_pa, (WIFI_DMA_LIMIT - WIFI_IOVA) / 0x1000
	};
	ArmSmmu4KRange range = {
		WIFI_IOVA, wifi_arena_pa, WIFI_DMA_BYTES, ArmSmmu4KRead | ArmSmmu4KWrite, 0, 2
	};
	if (ArmSmmu4KBuild(&wifi_table_config, &range, 1, (uint64_t *)wifi_tables,
	    WIFI_TABLE_BYTES / 0x1000, &wifi_table_result) != ArmSmmu4KSuccess) {
		return ENOTSUP;
	}
	hakios_cache_clean(wifi_tables, wifi_tables + WIFI_TABLE_BYTES);
	wifi_context = (ArmSmmu4KContextConfig){
		&wifi_table_config, NULL, &wifi_table_result, NULL, id0, id2, asid, 0, 0, 0
	};
	WIFI_TRY(wifi_wr(W_SMMU, cbbase + wifi_bank * page + 4, 0));
	uint32_t actlr;
	WIFI_TRY(wifi_rd(W_SMMU, cbbase + wifi_bank * page + 4, &actlr));
	if (actlr) return EIO;
	ArmSmmu4KProgramResult result;
	if (ArmSmmu4KProgramDisabledContext(&wifi_smmu_io, wifi_bank, &wifi_context,
	    1000, &result) != ArmSmmu4KSuccess) {
		return EIO;
	}
	if (ArmSmmu4KAttachStreams(&wifi_smmu_io, &wifi_stream, &route, 1, wifi_bank,
	    &wifi_context, &wifi_stream_result) != ArmSmmu4KSuccess) {
		return EIO;
	}
	wifi_context_offset = cbbase + wifi_bank * page;
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset, &wifi_context_control));
	wifi_context_control &= ~(1u << 6);
	WIFI_TRY(wifi_wr(W_SMMU, wifi_context_offset, wifi_context_control));
	uint32_t control;
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset, &control));
	if (control != wifi_context_control) return EIO;
	wifi_table_next = (unsigned)wifi_table_result.table_pages;
	wifi_dma_next = WIFI_IOVA + WIFI_DMA_BYTES;
	printf("wcn7860: SID 0x1401 -> bank %u slot %u ASID %u, IOVA %#llx/%#x\n",
	    wifi_bank, wifi_slot, asid, (unsigned long long)WIFI_IOVA, WIFI_DMA_BYTES);
	wifi_phase = 4;
	return 0;
}

static int
wifi_dma_health(void)
{
	if (!wifi_context_offset) return 0;
	uint64_t now = wifi_now(NULL);
	if (now < wifi_check_at) return wifi_fault ? EIO : 0;
	wifi_check_at = now + 1000;
	uint32_t fsr, control, smr, s2cr;
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset + 0x58, &fsr));
	WIFI_TRY(wifi_rd(W_SMMU, wifi_context_offset, &control));
	WIFI_TRY(wifi_rd(W_SMMU, 0x800 + wifi_slot * 4, &smr));
	WIFI_TRY(wifi_rd(W_SMMU, 0xc00 + wifi_slot * 4, &s2cr));
	if ((fsr & 0xc00001feu) || control != wifi_context_control ||
	    smr != 0x80001401u || s2cr != wifi_bank) {
		uint64_t far = 0;
		if (fsr & 0xc00001feu) (void)wifi_access(W_SMMU, wifi_context_offset + 0x60, &far, 0, 1);
		printf("wcn7860: DMA fault/change FSR=%#x FAR=%#llx SCTLR=%#x SMR=%#x S2CR=%#x\n",
		    fsr, (unsigned long long)far, control, smr, s2cr);
		wifi_fault = 1;
		return EIO;
	}
	return 0;
}

static int
wifi_allocate_dma(void *unused, size_t bytes, PeachMhiDma *out)
{
	(void)unused;
	size_t rounded = round_page(bytes);
	if (!out || !bytes || rounded < bytes || wifi_allocations >= WIFI_DMA_ALLOCATIONS ||
	    wifi_dma_next >= WIFI_DMA_LIMIT || rounded > WIFI_DMA_LIMIT - wifi_dma_next) {
		return ENOMEM;
	}
	uint64_t alignment = PAGE_SIZE;
	while (alignment < rounded) alignment <<= 1;
	uint64_t iova = (wifi_dma_next + alignment - 1) & ~(alignment - 1);
	if (iova >= WIFI_DMA_LIMIT || rounded > WIFI_DMA_LIMIT - iova) return ENOMEM;
	vm_offset_t va = 0;
	if (kmem_alloc(kernel_map, &va, rounded, KMA_DATA | KMA_ZERO | KMA_PERMANENT,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return ENOMEM;
	}
	wifi_owned_dma[wifi_allocations++] = va;
	wifi_nocache(va, rounded);
	lck_mtx_lock(&wcn_smmu_mtx);
	int err = wifi_dma_health();
	for (size_t off = 0; !err && off < rounded; off += 0x1000) {
		uint64_t address = iova + off;
		uint64_t pa = ptoa_64(pmap_find_phys(kernel_pmap, va + off)) + ((va + off) & PAGE_MASK);
		if (!pa || (pa & 0xfff) || (pa >> wifi_table_config.output_bits)) {
			err = EIO;
			break;
		}
		uint64_t *table = (uint64_t *)wifi_tables;
		for (unsigned level = wifi_table_result.start_level; level < 3; level++) {
			unsigned shift = 39 - 9 * level;
			unsigned width = level == wifi_table_result.start_level ? 32 - shift : 9;
			uint64_t *entry = &table[(address >> shift) & ((1u << width) - 1)];
			if (!*entry) {
				if (wifi_table_next >= WIFI_TABLE_BYTES / 0x1000) {
					err = ENOMEM;
					break;
				}
				*entry = (wifi_tables_pa + 0x1000ULL * wifi_table_next++) | 3;
			}
			uint64_t page = *entry & 0xfffffffff000ULL;
			if ((*entry & 3) != 3 || page < wifi_tables_pa || page - wifi_tables_pa >= WIFI_TABLE_BYTES) {
				err = EIO;
				break;
			}
			table = (uint64_t *)(wifi_tables + page - wifi_tables_pa);
		}
		if (err) break;
		uint64_t *leaf = &table[(address >> 12) & 511];
		if (*leaf) {
			err = EBUSY;
			break;
		}
		*leaf = pa | (3ULL << 53) | (1u << 11) | (1u << 10) | (2u << 8) | (1u << 6) | 3;
	}
	hakios_cache_clean(wifi_tables, wifi_tables + WIFI_TABLE_BYTES);
	if (!err) {
		*out = (PeachMhiDma){ (void *)va, iova, bytes };
		wifi_dma_next = iova + rounded;
	}
	lck_mtx_unlock(&wcn_smmu_mtx);
	return err;
}

static int
wifi_dma(void)
{
	wifi_step = "isolated WLAN DMA";
	lck_mtx_lock(&wcn_smmu_mtx);
	int err = wifi_dma_locked();
	lck_mtx_unlock(&wcn_smmu_mtx);
	return err;
}

static PeachMhiDma
wifi_dma_part(size_t offset, size_t bytes)
{
	return (PeachMhiDma){ (void *)(wifi_arena + offset), wifi_arena_iova + offset, bytes };
}

/* ---- HakiOS TX 队列与 STA/NET 桥接状态 ---- */
#define WCN_TXQ_CAP 512u
struct wcn_tx_slot {
	uint16_t len;
	uint8_t data[HAKIOS_NET_FRAME_MAX + 16];
};
static struct wcn_tx_slot wcn_txq[WCN_TXQ_CAP];
static unsigned wcn_txq_head, wcn_txq_tail;
static unsigned wcn_txq_enq, wcn_txq_ovf, wcn_tx_sent, wcn_tx_full, wcn_rx_data;
static uint64_t wcn_stats_last_us;
static unsigned wcn_stats_said;
static bool wcn_link_up;

static void
wcn_txq_clear(void)
{
	lck_mtx_lock(&wcn_txq_mtx);
	wcn_txq_head = wcn_txq_tail = 0;
	lck_mtx_unlock(&wcn_txq_mtx);
}

static unsigned
wcn_ring_hw(const PeachSrng *r)
{
	/* 目的环读 HW 写指针，源环读 HW 读指针（DMA 里的 dword 偏移），换算成条目号 */
	if (!r->started || !r->dwords || r->kind == PeachSrngIdleLink) return 9999u;
	const volatile uint32_t *p = (const volatile uint32_t *)(r->source ? r->tail.bytes : r->head.bytes);
	return p ? *p / r->dwords : 9999u;
}

static void
wcn_data_stats_log(bool force)
{
	uint64_t now_us = wifi_now(NULL);
	if (!force && (!wcn_link_up || wcn_stats_said >= 60u || now_us - wcn_stats_last_us < 5000000ULL)) {
		return;
	}
	wcn_stats_last_us = now_us;
	wcn_stats_said++;
	hakios_say("wcn7860: data stats enq=%u ovf=%u sent=%u full=%u ack=%llu drop=%llu inflight=%u rx=%u scan=%u tx_err=%d\n",
	    wcn_txq_enq, wcn_txq_ovf, wcn_tx_sent, wcn_tx_full,
	    (unsigned long long)wifi_tx.acked, (unsigned long long)wifi_tx.dropped,
	    wifi_tx.in_flight, wcn_rx_data, wifi_wmi.scan_active, wifi_tx.error);
	/* RX 诊断：buffer 在途数、各环 软件指针/硬件指针、loop 未就绪次数 */
	const PeachSrng *s = wifi_srng;
	hakios_say("wcn7860: rx diag fly=%u rep=%u got=%llu disc=%llu rel=%llu err=%d reo=%u/%u/%u exc=%u/%u/%u rxe=%u/%u/%u wbm=%u/%u/%u buf=%u/%u txc=%u/%u mgmt_drop=%u\n",
	    wifi_rx.in_flight, wifi_rx.repost,
	    (unsigned long long)wifi_rx.received, (unsigned long long)wifi_rx.discarded,
	    (unsigned long long)wifi_rx.released, wifi_rx.error,
	    s[PeachSrngReoRx].rp, wcn_ring_hw(&s[PeachSrngReoRx]), s[PeachSrngReoRx].stale,
	    s[PeachSrngReoException].rp, wcn_ring_hw(&s[PeachSrngReoException]), s[PeachSrngReoException].stale,
	    s[PeachSrngRxException].rp, wcn_ring_hw(&s[PeachSrngRxException]), s[PeachSrngRxException].stale,
	    s[PeachSrngWbmCompletion].rp, wcn_ring_hw(&s[PeachSrngWbmCompletion]), s[PeachSrngWbmCompletion].stale,
	    s[PeachSrngRxBuffer].wp, wcn_ring_hw(&s[PeachSrngRxBuffer]),
	    s[PeachSrngTxCompletion].rp, wcn_ring_hw(&s[PeachSrngTxCompletion]),
	    wifi_wmi.mgmt_dropped);
}

static bool
wcn_net_transmit_cb(mbuf_t packet, size_t length)
{
	if (length < 14 || length > HAKIOS_NET_FRAME_MAX) {
		return false;
	}
	lck_mtx_lock(&wcn_txq_mtx);
	unsigned next = (wcn_txq_tail + 1u) % WCN_TXQ_CAP;
	if (next == wcn_txq_head) {
		wcn_txq_ovf++;
		lck_mtx_unlock(&wcn_txq_mtx);
		return false;
	}
	if (mbuf_copydata(packet, 0, length, wcn_txq[wcn_txq_tail].data) != 0) {
		lck_mtx_unlock(&wcn_txq_mtx);
		return false;
	}
	wcn_txq[wcn_txq_tail].len = (uint16_t)length;
	wcn_txq_tail = next;
	wcn_txq_enq++;
	lck_mtx_unlock(&wcn_txq_mtx);
	return true;
}

static int
wcn_txq_drain(void)
{
	/* 仅在 wcn_worker_thread 单线程调用，放 static 避免占用内核栈 */
	static uint8_t frame[HAKIOS_NET_FRAME_MAX + 16];
	/* 扫描离信道期间暂缓下发数据帧，避免把 64 个硬件 TX 槽位堆满 */
	if (wifi_wmi.scan_active) {
		return 0;
	}
	for (unsigned burst = 0; burst < 64u; burst++) {
		uint16_t len = 0;

		lck_mtx_lock(&wcn_txq_mtx);
		if (wcn_txq_head == wcn_txq_tail) {
			lck_mtx_unlock(&wcn_txq_mtx);
			return 0;
		}
		len = wcn_txq[wcn_txq_head].len;
		memcpy(frame, wcn_txq[wcn_txq_head].data, len);
		lck_mtx_unlock(&wcn_txq_mtx);

		int err = peach_tx_send(&wifi_tx, frame, len, 0);
		if (err == PeachCeFull) {
			/* 硬件 TX 槽位/环暂满是正常背压：保留队头等待下轮重试，不要丢包或报错复位固件 */
			wcn_tx_full++;
			return 0;
		}
		lck_mtx_lock(&wcn_txq_mtx);
		wcn_txq_head = (wcn_txq_head + 1u) % WCN_TXQ_CAP;
		lck_mtx_unlock(&wcn_txq_mtx);
		if (err != 0) {
			hakios_say("wcn7860: tx send err=%d inflight=%u ack=%llu drop=%llu\n",
			    err, wifi_tx.in_flight, (unsigned long long)wifi_tx.acked, (unsigned long long)wifi_tx.dropped);
			return err;
		}
		wcn_tx_sent++;
	}
	return 0;
}

enum wcn_req_kind {
	WCN_REQ_NONE = 0,
	WCN_REQ_POWER,
	WCN_REQ_SCAN,
	WCN_REQ_JOIN,
	WCN_REQ_LEAVE,
};

static struct {
	enum wcn_req_kind kind;
	bool power_on;
	struct hakios_sta_scan scan;
	struct hakios_sta_join join;
	bool done;
	int err;
} wcn_req;

static bool wcn_net_attached;
static bool wcn_sta_attached;
static bool wcn_link_up;
static bool wcn_powered = true;
static uint64_t wcn_last_scan_us;
static struct hakios_sta_state wcn_snap_state;
static struct hakios_sta_bss wcn_snap_bss[PEACH_WMI_BSS_ENTRIES];
static unsigned wcn_snap_bss_count;
static struct hakios_sta_channel wcn_snap_channels[PEACH_WMI_SCAN_CHANNELS];
static unsigned wcn_snap_channel_count;
static struct hakios_sta_ops wcn_sta_ops;
static struct hakios_net_link wcn_net_link;

static void
wcn_bss_convert(const PeachWmiBss *src, struct hakios_sta_bss *dst, uint64_t now_us)
{
	memset(dst, 0, sizeof(*dst));
	memcpy(dst->bssid, src->bssid, 6);
	dst->ssid_length = (uint8_t)(src->ssid_bytes > 32u ? 32u : src->ssid_bytes);
	memcpy(dst->ssid, src->ssid, dst->ssid_length);
	dst->frequency = (uint16_t)src->frequency;
	dst->rssi = (int16_t)src->rssi;
	dst->beacon_interval = src->beacon_interval ? src->beacon_interval : 100u;
	dst->capability = src->capability;
	dst->age_ms = (now_us > src->seen_us) ? (uint32_t)((now_us - src->seen_us) / 1000ULL) : 0u;
	uint16_t ielen = (uint16_t)(src->ie_bytes > HAKIOS_STA_ELEMENTS_MOST ? HAKIOS_STA_ELEMENTS_MOST : src->ie_bytes);
	dst->elements_length = ielen;
	if (ielen) {
		memcpy(dst->elements, src->ies, ielen);
	}
}

static void
wcn_update_snapshot(enum hakios_sta_phase phase, int last_error, const PeachWmiBss *cur_bss)
{
	uint64_t now_us = wifi_now(NULL);
	lck_mtx_lock(&wcn_bridge_mtx);
	wcn_snap_state.phase = phase;
	wcn_snap_state.last_error = last_error;
	/* 从 WMI regulatory 提取 ISO 国家码，未拿到则回退 "CN" */
	char c0 = 'C', c1 = 'N';
	for (unsigned r = 0; r < 3u; r++) {
		if (wifi_wmi.regulatory[r].valid && wifi_wmi.regulatory[r].alpha2 != 0) {
			char a = (char)(wifi_wmi.regulatory[r].alpha2 & 0xffu);
			char b = (char)((wifi_wmi.regulatory[r].alpha2 >> 8) & 0xffu);
			if (a >= 'A' && a <= 'Z' && b >= 'A' && b <= 'Z') {
				c0 = a;
				c1 = b;
				break;
			}
		}
	}
	wcn_snap_state.country[0] = c0;
	wcn_snap_state.country[1] = c1;
	if (cur_bss) {
		wcn_bss_convert(cur_bss, &wcn_snap_state.bss, now_us);
	} else if (phase == HAKIOS_STA_IDLE || phase == HAKIOS_STA_OFF) {
		memset(&wcn_snap_state.bss, 0, sizeof(wcn_snap_state.bss));
	}
	wcn_snap_bss_count = wifi_wmi.bss_count > PEACH_WMI_BSS_ENTRIES ? PEACH_WMI_BSS_ENTRIES : wifi_wmi.bss_count;
	for (unsigned i = 0; i < wcn_snap_bss_count; i++) {
		wcn_bss_convert(&wifi_wmi.bss[i], &wcn_snap_bss[i], now_us);
	}
	wcn_snap_channel_count = wifi_wmi.channel_count > PEACH_WMI_SCAN_CHANNELS ? PEACH_WMI_SCAN_CHANNELS : wifi_wmi.channel_count;
	for (unsigned i = 0; i < wcn_snap_channel_count; i++) {
		wcn_snap_channels[i].frequency = (uint16_t)wifi_wmi.channels[i].frequency;
		wcn_snap_channels[i].flags = 0;
		if (wifi_wmi.channels[i].flags & 1u) wcn_snap_channels[i].flags |= HAKIOS_STA_CHANNEL_PASSIVE;
		if (wifi_wmi.channels[i].flags & 2u) wcn_snap_channels[i].flags |= HAKIOS_STA_CHANNEL_RADAR;
	}
	lck_mtx_unlock(&wcn_bridge_mtx);
}

/* ---- MHI / WLFW / CE / HTC / WMI / SRNG 底层回调 ---- */
static int wifi_firmware_read(void *c, uint64_t o, void *p, size_t n) { (void)c; return wcn_firmware_pread("peach/amss20.bin", o, p, n, NULL); }
static int wifi_bar_read(void *c, uint32_t o, uint32_t *v) { (void)c; WIFI_TRY(wifi_dma_health()); return wifi_rd(W_BAR, o, v); }
static int wifi_bar_write(void *c, uint32_t o, uint32_t v) { (void)c; WIFI_TRY(wifi_dma_health()); return wifi_wr(W_BAR, o, v); }
static void wifi_dma_sync(void *c, const PeachMhiDma *dma, size_t bytes) { (void)c; (void)dma; (void)bytes; __asm__ volatile ("dsb sy" ::: "memory"); }
static void wifi_barrier(void *c) { (void)c; __asm__ volatile ("dsb sy" ::: "memory"); }
static int wifi_wlfw_file(void *c, const char *name, uint64_t o, void *p, size_t n, uint64_t *size) { (void)c; return wcn_firmware_pread(name, o, p, n, size); }
static void wifi_wlfw_log(void *c, const char *s, uint32_t a, uint32_t b) { (void)c; printf("wcn7860: %s %#x %#x\n", s, a, b); }

static PeachMhiIo wifi_mhi_io = {
	NULL, wifi_bar_read, wifi_bar_write, wifi_dma_sync,
	wifi_now, wifi_sleep, 0x200000, WIFI_IOVA, WIFI_DMA_LIMIT - WIFI_IOVA
};

static const PeachWlfwOps wifi_wlfw_ops = {
	NULL, wifi_allocate_dma, wifi_wlfw_file, wifi_wlfw_log, WIFI_IOVA, WIFI_IOVA_LIMIT - WIFI_IOVA
};

static int
wifi_enable_poll_msi(void)
{
	uint32_t cap, data, check;
	if (!wifi_msi_cap || !wifi_arena) return ENOTSUP;
	WIFI_TRY(wifi_rd(W_CFG, wifi_msi_cap, &cap));
	if ((cap & 255) != 5 || (cap & (1u << 16)) || ((cap >> 17) & 7) != 5) return ENOTSUP;
	unsigned wide = !!(cap & (1u << 23)), mask = !!(cap & (1u << 24));
	unsigned data_off = wifi_msi_cap + (wide ? 12 : 8);
	unsigned mask_off = wifi_msi_cap + (wide ? 16 : 12);
	uint32_t address = (uint32_t)(wifi_arena_iova + WIFI_MSI_OFFSET);
	*(volatile uint32_t *)(wifi_arena + WIFI_MSI_OFFSET) = 0;
	wifi_barrier(NULL);
	if (mask) WIFI_TRY(wifi_wr(W_CFG, mask_off, 0xffffffffu));
	WIFI_TRY(wifi_wr(W_CFG, wifi_msi_cap + 4, address));
	if (wide) WIFI_TRY(wifi_wr(W_CFG, wifi_msi_cap + 8, 0));
	WIFI_TRY(wifi_rd(W_CFG, data_off, &data));
	WIFI_TRY(wifi_wr(W_CFG, data_off, data & 0xffff0000u));
	cap = (cap & ~((7u << 20) | (1u << 26))) | (5u << 20) | (1u << 16);
	WIFI_TRY(wifi_wr(W_CFG, wifi_msi_cap, cap));
	WIFI_TRY(wifi_rd(W_CFG, wifi_msi_cap, &check));
	if (check != cap) return EIO;
	WIFI_TRY(wifi_rd(W_CFG, wifi_msi_cap + 4, &check));
	if (check != address) return EIO;
	if (mask) {
		WIFI_TRY(wifi_wr(W_CFG, mask_off, 0));
		WIFI_TRY(wifi_rd(W_CFG, mask_off, &check));
		if (check) return EIO;
	}
	return 0;
}

static int
wifi_target_offset(uint32_t target, uint32_t *bar)
{
	if ((target & 3) || target >= 0x2000000) return EINVAL;
	WIFI_TRY(wifi_dma_health());
	if (target < 0x80000) {
		*bar = target;
		return 0;
	}
	uint32_t window = 0x40000000u | ((target >> 19) & 0x3f);
	if (window != wifi_target_window) {
		uint32_t check;
		WIFI_TRY(wifi_wr(W_BAR, 0x3278, window));
		WIFI_TRY(wifi_rd(W_BAR, 0x3278, &check));
		if (check != window) return EIO;
		wifi_target_window = window;
	}
	*bar = 0x80000 + (target & 0x7ffff);
	return 0;
}

static int wifi_target_read(void *c, uint32_t target, uint32_t *value) { (void)c; uint32_t bar; WIFI_TRY(wifi_target_offset(target, &bar)); return wifi_rd(W_BAR, bar, value); }
static int wifi_target_write(void *c, uint32_t target, uint32_t value) { (void)c; uint32_t bar; WIFI_TRY(wifi_target_offset(target, &bar)); WIFI_TRY(wifi_wr(W_BAR, bar, value)); wifi_barrier(NULL); return 0; }

static int
wifi_packet_receive(void *c, const void *packet, size_t bytes, const PeachRxInfo *info)
{
	(void)c;
	if (wifi_station.security == PeachStationWpa2Psk) {
		if (peach_rsn_receive(&wifi_rsn, packet, bytes, info)) {
			wcn_rx_data++;
			hakios_net_input((const uint8_t *)packet, bytes);
		}
	} else if (wifi_station.phase == PeachStationOpenAssociated && wifi_tx.authorized &&
	    !info->encrypted && !memcmp(info->transmitter, wifi_station.bssid, 6)) {
		const PeachHttPeer *p = peach_htt_peer(&wifi_htt, 0, wifi_station.bssid);
		if (p && p->generation == wifi_station.peer_generation && p->peer == info->peer) {
			wcn_rx_data++;
			hakios_net_input((const uint8_t *)packet, bytes);
		}
	}
	return 0;
}

static int
wifi_protocol_progress(void *c)
{
	(void)c;
	int err = peach_wlfw_poll(&wifi_wlfw);
	if (!err) err = peach_wmi_poll_management(&wifi_wmi);
	if (!err) err = peach_rx_poll(&wifi_rx, wifi_packet_receive, NULL);
	if (!err) err = peach_tx_poll(&wifi_tx);
	if (!err) (void)peach_station_poll(&wifi_station);
	if (!err && !wifi_station.error && wifi_tx.authorized) {
		err = wcn_txq_drain();
	}
	return err;
}

static int
wifi_service_receive(void *c, unsigned service, const void *p, size_t n)
{
	(void)c;
	if (service == 0x100) {
		peach_wmi_receive(&wifi_wmi, p, n);
		return wifi_wmi.error;
	} else if (service == 0x300) {
		peach_htt_receive(&wifi_htt, p, n);
		return wifi_htt.error;
	}
	return PeachCeProtocol;
}

static const PeachCeOps wifi_ce_ops = {
	NULL, wifi_target_read, wifi_target_write, wifi_barrier, peach_htc_receive, &wifi_htc
};
static const PeachHtcOps wifi_htc_ops = {
	NULL, wifi_protocol_progress, wifi_now, wifi_sleep, wifi_wlfw_log, wifi_service_receive
};
static const PeachWmiOps wifi_wmi_ops = {
	NULL, wifi_allocate_dma, wifi_barrier, wifi_wlfw_log, WIFI_IOVA, WIFI_DMA_LIMIT - WIFI_IOVA
};
static int wifi_srng_health(void *c) { (void)c; return wifi_dma_health(); }
static const PeachSrngOps wifi_srng_ops = {
	NULL, wifi_target_read, wifi_target_write, wifi_srng_health, wifi_barrier
};

static int
wifi_prepare_srng(void)
{
	const unsigned entries[PeachSrngKinds] = { 512, 128, 128, 512, 512, 128, 1024, 512, 128 };
	size_t total = 0;
	for (unsigned i = 0; i < PeachSrngKinds; i++) total += peach_srng_bytes(i, entries[i]);
	PeachMhiDma memory;
	WIFI_TRY(wifi_allocate_dma(NULL, total, &memory));
	size_t offset = 0;
	for (unsigned i = 0; i < PeachSrngKinds; i++) {
		size_t bytes = peach_srng_bytes(i, entries[i]);
		PeachMhiDma part = { (unsigned char *)memory.bytes + offset, memory.iova + offset, bytes };
		WIFI_TRY(peach_srng_prepare(&wifi_srng[i], i, entries[i], part, &wifi_srng_ops));
		offset += bytes;
	}
	PeachMhiDma rx_memory;
	WIFI_TRY(wifi_allocate_dma(NULL, PEACH_RX_DMA_BYTES, &rx_memory));
	if (peach_rx_prepare(&wifi_rx, wifi_srng, rx_memory)) return EIO;
	PeachMhiDma tx_memory;
	WIFI_TRY(wifi_allocate_dma(NULL, PEACH_TX_DMA_BYTES, &tx_memory));
	WIFI_TRY(peach_tx_prepare(&wifi_tx, wifi_srng, &wifi_htt, tx_memory,
	    wifi_wmi.radio.lmac, wifi_wmi.radio.pdev));
	for (unsigned i = 0; i < PeachSrngKinds; i++) {
		if (wifi_srng[i].lmac) continue;
		WIFI_TRY(peach_srng_start_host(&wifi_srng[i]));
	}
	WIFI_TRY(peach_srng_seed_idle(&wifi_srng[PeachSrngIdleLink], wifi_rx.links, PEACH_RX_LINKS));
	return 0;
}

static int
wifi_setup_rxmac(void)
{
	enum { entries = 4096, bytes = entries * 8 + 128 };
	wifi_rxmac_count = 1;
	PeachMhiDma memory;
	WIFI_TRY(wifi_allocate_dma(NULL, bytes * wifi_rxmac_count, &memory));
	memset(memory.bytes, 0, bytes * wifi_rxmac_count);
	for (unsigned i = 0; i < wifi_rxmac_count; i++) {
		unsigned char *p = (unsigned char *)memory.bytes + i * bytes;
		uint64_t base = memory.iova + i * bytes;
		wifi_rxmac[i] = (PeachHttRing){
			{ p, base, entries * 8 }, { p + entries * 8, base + entries * 8, 4 },
			{ p + entries * 8 + 64, base + entries * 8 + 64, 4 },
			i + 1, 0, PeachHttSwToHw, entries, 2
		};
		WIFI_TRY(peach_htt_setup_ring(&wifi_htt, &wifi_rxmac[i]));
	}
	return 0;
}

static int
wifi_setup_srng(void)
{
	if (peach_tx_start(&wifi_tx)) return EIO;
	int err = peach_srng_start_lmac(&wifi_srng[PeachSrngRxBuffer], &wifi_htt, 0, 5, PeachHttSwToSw);
	if (!err) err = wifi_setup_rxmac();
	if (!err) err = peach_srng_start_lmac(&wifi_srng[PeachSrngRxException], &wifi_htt, wifi_wmi.radio.pdev, 7, PeachHttHwToSw);
	if (err) return EIO;
	if (peach_rx_start(&wifi_rx, &wifi_htt, wifi_wmi.radio.pdev, wifi_wmi.peer_metadata_version)) return EIO;
	return 0;
}

static int
wifi_stage_firmware(void)
{
	uint64_t bytes = 0;
	wifi_step = "stage Peach firmware";
	WIFI_TRY(wcn_firmware_pread("peach/amss20.bin", 0, NULL, 0, &bytes));
	if (bytes <= PEACH_MHI_SEGMENT_BYTES) return EINVAL;
	uint64_t amss = bytes - PEACH_MHI_SEGMENT_BYTES;
	unsigned count = (unsigned)((amss + PEACH_MHI_SEGMENT_BYTES - 1) / PEACH_MHI_SEGMENT_BYTES);
	if (count > PEACH_MHI_MAX_SEGMENTS || (count + 1ULL) * PEACH_MHI_SEGMENT_BYTES > 0x800000) return EFBIG;
	wifi_firmware.sbl = wifi_dma_part(0, PEACH_MHI_SEGMENT_BYTES);
	for (unsigned i = 0; i < count; i++) {
		wifi_firmware.amss[i] = wifi_dma_part((i + 1) * PEACH_MHI_SEGMENT_BYTES, PEACH_MHI_SEGMENT_BYTES);
	}
	wifi_firmware.vectors = wifi_dma_part(0x800000, 0x1000);
	int err = peach_mhi_firmware_stage(&wifi_firmware, wifi_firmware_read, NULL, bytes);
	if (err) return EINVAL;
	wifi_phase = 5;
	return 0;
}

static int
wifi_boot_firmware(PeachMhiDma calibration)
{
	wifi_firmware.phase = 0;
	WIFI_TRY(wifi_stage_firmware());
	wifi_step = "configure polled MSI";
	WIFI_TRY(wifi_enable_poll_msi());
	wifi_step = "BHI SBL download";
	uint32_t command, session;
	read_random(&session, sizeof(session));
	session = (session & 0x3fffffffu) | 1;
	WIFI_TRY(wifi_rd(W_CFG, 4, &command));
	WIFI_TRY(wifi_wr(W_CFG, 4, (command & 0xffff) | 6));
	int err = peach_mhi_download_sbl(&wifi_firmware, &wifi_mhi_io, session);
	if (err) {
		printf("wcn7860: BHI SBL failed %d status %#x\n", err, wifi_firmware.last_status);
		return EIO;
	}
	wifi_phase = 6;
	wifi_step = "MHI READY/M0";
	if (peach_mhi_host_start(&wifi_host, &wifi_mhi_io,
	    wifi_dma_part(0x810000, PEACH_MHI_HOST_BYTES), wifi_barrier)) {
		return EIO;
	}
	WIFI_TRY(wifi_poll(W_BAR, wifi_firmware.bhi + 0x28, 0xffffffffu, 1, 10000));
	wifi_step = "RDDM arm";
	if (!wifi_rddm.bytes) WIFI_TRY(wifi_allocate_dma(NULL, 0x601000, &wifi_rddm));
	PeachMhiDma dump = { wifi_rddm.bytes, wifi_rddm.iova, 0x600000 };
	PeachMhiDma vectors = { (unsigned char *)wifi_rddm.bytes + 0x600000, wifi_rddm.iova + 0x600000, 0x1000 };
	read_random(&wifi_rddm_session, sizeof(wifi_rddm_session));
	wifi_rddm_session = (wifi_rddm_session & 0x3fffffffu) | 1;
	if (peach_mhi_prepare_rddm(&wifi_firmware, &wifi_mhi_io, dump, vectors, wifi_rddm_session)) return EIO;
	wifi_phase = 7;
	wifi_step = "BHIe AMSS download";
	read_random(&session, sizeof(session));
	session = (session & 0x3fffffffu) | 1;
	err = peach_mhi_download_amss(&wifi_firmware, &wifi_mhi_io, session);
	if (err) {
		printf("wcn7860: BHIe AMSS failed %d status %#x\n", err, wifi_firmware.last_status);
		return EIO;
	}
	WIFI_TRY(wifi_poll(W_BAR, wifi_firmware.bhi + 0x28, 0xffffffffu, 2, 10000));
	wifi_step = "MHI IPCR open";
	if (peach_wlfw_init(&wifi_wlfw, &wifi_host, &wifi_wlfw_ops)) return EIO;
	wifi_wlfw.calibration = calibration;
	wifi_wlfw.calibration_done = calibration.bytes != NULL;
	if (peach_mhi_host_open_ipcr(&wifi_host)) return EIO;
	wifi_phase = 8;
	wifi_step = "QRTR/WLFW bootstrap";
	err = peach_wlfw_bootstrap(&wifi_wlfw);
	if (err) {
		printf("wcn7860: WLFW phase %u failed: %d\n", wifi_wlfw.phase, err);
		return EIO;
	}
	wifi_phase = 9;
	return 0;
}

static int
wifi_reset_endpoint(void)
{
	uint32_t command, check;
	WIFI_TRY(wifi_rd(W_CFG, 4, &command));
	WIFI_TRY(wifi_wr(W_CFG, 4, command & 0xfffbu));
	WIFI_TRY(wifi_rd(W_CFG, 4, &check));
	if (check & 4) return EBUSY;
	WIFI_TRY(wifi_pin(W_PERST, 0, 0, 1, 0, 0));
	WIFI_TRY(wifi_rd(W_PERST, 4, &check));
	if (check & 2) return EBUSY;
	wifi_sleep(NULL, 100000);
	WIFI_TRY(wifi_power());
	WIFI_TRY(wifi_pcie_resources());
	WIFI_TRY(wifi_pcie_link());
	WIFI_TRY(wifi_dma_health());
	wifi_target_window = 0xffffffffu;
	return 0;
}

static int
wifi_mission_start(PeachMhiDma calibration)
{
	int err;
	WIFI_TRY(wifi_boot_firmware(calibration));
	wifi_step = "prepare CE DMA";
	PeachMhiDma ce_dma;
	WIFI_TRY(wifi_allocate_dma(NULL, PEACH_CE_DMA_BYTES, &ce_dma));
	if (peach_ce_prepare(&wifi_ce, ce_dma, &wifi_ce_ops) ||
	    peach_htc_init(&wifi_htc, &wifi_ce, &wifi_htc_ops) ||
	    peach_htt_init(&wifi_htt, &wifi_htc) ||
	    peach_wmi_init(&wifi_wmi, &wifi_htc, &wifi_wmi_ops)) {
		return EIO;
	}
	wifi_step = "WLFW WLAN_CFG/MISSION";
	unsigned char mac[6];
	wcn_get_mac(mac);
	if (peach_wlfw_wlan_enable(&wifi_wlfw, mac)) return EIO;
	wifi_phase = 10;
	wifi_step = "Peach CE rings";
	if (peach_ce_start(&wifi_ce)) return EIO;
	wifi_phase = 11;
	wifi_step = "HTC bootstrap";
	if (peach_htc_bootstrap(&wifi_htc)) return EIO;
	wifi_phase = 12;
	wifi_step = "WMI services";
	if (peach_wmi_wait_services(&wifi_wmi)) return EIO;
	wifi_step = "host REO/SRNG";
	WIFI_TRY(wifi_prepare_srng());
	wifi_step = "WMI INIT/READY";
	if (peach_wmi_bootstrap(&wifi_wmi)) return EIO;
	wifi_phase = 13;
	wifi_step = "HTT negotiate";
	if (peach_htt_negotiate(&wifi_htt)) return EIO;
	wifi_phase = 14;
	wifi_step = "mgmt RX refill";
	WIFI_TRY(peach_wmi_start_management(&wifi_wmi, &wifi_htt));
	wifi_step = "LMAC SRNG setup";
	WIFI_TRY(wifi_setup_srng());
	if (peach_station_init(&wifi_station, &wifi_wmi, &wifi_htt, &wifi_rx, &wifi_tx)) return EIO;
	wifi_phase = 15;
	wifi_step = "initial passive scan";
	err = peach_wmi_passive_scan(&wifi_wmi);
	if (err && err != PeachWmiScanFailed) return EIO;
	wifi_phase = 16;
	printf("wcn7860: ready, mac %02x:%02x:%02x:%02x:%02x:%02x, initial scan %u BSS\n",
	    wifi_wmi.mac[0], wifi_wmi.mac[1], wifi_wmi.mac[2],
	    wifi_wmi.mac[3], wifi_wmi.mac[4], wifi_wmi.mac[5], wifi_wmi.bss_count);
	for (unsigned i = 0; i < wifi_wmi.bss_count && i < 8u; i++) {
		const PeachWmiBss *b = &wifi_wmi.bss[i];
		printf("wcn7860:   BSS#%u %02x:%02x:%02x:%02x:%02x:%02x %uMHz rssi=%d %.*s\n",
		    i, b->bssid[0], b->bssid[1], b->bssid[2], b->bssid[3], b->bssid[4], b->bssid[5],
		    b->frequency, b->rssi, (int)(b->ssid_bytes > 32u ? 32u : b->ssid_bytes), (const char *)b->ssid);
	}
	return 0;
}

static int
wifi_restart_mission(PeachMhiDma calibration)
{
	wifi_step = "firmware recovery reset";
	WIFI_TRY(wifi_reset_endpoint());
	PeachMhiDma arena;
	WIFI_TRY(wifi_allocate_dma(NULL, WIFI_DMA_BYTES, &arena));
	wifi_arena = (vm_offset_t)arena.bytes;
	wifi_arena_iova = arena.iova;
	memset(&wifi_firmware, 0, sizeof(wifi_firmware));
	memset(&wifi_rddm, 0, sizeof(wifi_rddm));
	wifi_rddm_session = 0;
	memset(&wifi_host, 0, sizeof(wifi_host));
	memset(&wifi_wlfw, 0, sizeof(wifi_wlfw));
	memset(&wifi_ce, 0, sizeof(wifi_ce));
	memset(&wifi_htc, 0, sizeof(wifi_htc));
	memset(&wifi_htt, 0, sizeof(wifi_htt));
	memset(&wifi_wmi, 0, sizeof(wifi_wmi));
	memset(wifi_srng, 0, sizeof(wifi_srng));
	memset(wifi_rxmac, 0, sizeof(wifi_rxmac));
	wifi_rxmac_count = 0;
	memset(&wifi_rx, 0, sizeof(wifi_rx));
	memset(&wifi_tx, 0, sizeof(wifi_tx));
	memset(&wifi_station, 0, sizeof(wifi_station));
	return wifi_mission_start(calibration);
}

static void
wifi_contain(void)
{
	if (wifi_windows[W_CFG].va) {
		uint64_t cmd = 0;
		if (!wcn_mmio_access(wifi_windows[W_CFG].va + 4, &cmd, 0, 0)) {
			cmd &= ~4ULL;
			(void)wcn_mmio_access(wifi_windows[W_CFG].va + 4, &cmd, 1, 0);
		}
	}
	if (wifi_windows[W_PERST].va) {
		uint64_t val = 0;
		uintptr_t va = wifi_windows[W_PERST].va + 4;
		if (!wcn_mmio_access(va, &val, 0, 0)) {
			val &= ~2ULL;
			(void)wcn_mmio_access(va, &val, 1, 0);
		}
	}
}

/* ---- HakiOS STA 同步请求桥 ---- */
static int
wcn_send_req(enum wcn_req_kind kind, bool power_on, const struct hakios_sta_scan *scan, const struct hakios_sta_join *join)
{
	lck_mtx_lock(&wcn_bridge_mtx);
	if (wifi_stopping || !wcn_sta_attached) {
		lck_mtx_unlock(&wcn_bridge_mtx);
		return ENXIO;
	}
	wcn_req.kind = kind;
	wcn_req.power_on = power_on;
	if (scan) wcn_req.scan = *scan;
	if (join) wcn_req.join = *join;
	wcn_req.done = false;
	wcn_req.err = 0;
	thread_wakeup(&wifi_wait);
	while (!wcn_req.done && !wifi_stopping) {
		lck_mtx_sleep(&wcn_bridge_mtx, LCK_SLEEP_DEFAULT, &wcn_req, THREAD_UNINT);
	}
	int err = wifi_stopping ? ECANCELED : wcn_req.err;
	/* 清理请求中的密码/PMK */
	memset(&wcn_req.join, 0, sizeof(wcn_req.join));
	wcn_req.kind = WCN_REQ_NONE;
	lck_mtx_unlock(&wcn_bridge_mtx);
	return err;
}

static int wcn_sta_power(bool on) { return wcn_send_req(WCN_REQ_POWER, on, NULL, NULL); }
static int wcn_sta_scan(const struct hakios_sta_scan *what) { return wcn_send_req(WCN_REQ_SCAN, false, what, NULL); }
static int wcn_sta_join(const struct hakios_sta_join *what) { return wcn_send_req(WCN_REQ_JOIN, false, NULL, what); }
static int wcn_sta_leave(void) { return wcn_send_req(WCN_REQ_LEAVE, false, NULL, NULL); }

static void
wcn_sta_heard(void (*each)(const struct hakios_sta_bss *bss, void *context), void *context)
{
	/* struct hakios_sta_bss 约 1KB，32 条约 34KB，不能放 16KB XNU 内核栈上 */
	struct hakios_sta_bss *copy = kalloc_data(PEACH_WMI_BSS_ENTRIES * sizeof(*copy), Z_WAITOK);
	if (!copy) {
		return;
	}
	unsigned n;
	lck_mtx_lock(&wcn_bridge_mtx);
	n = wcn_snap_bss_count;
	if (n > PEACH_WMI_BSS_ENTRIES) n = PEACH_WMI_BSS_ENTRIES;
	if (n) memcpy(copy, wcn_snap_bss, n * sizeof(copy[0]));
	lck_mtx_unlock(&wcn_bridge_mtx);
	for (unsigned i = 0; i < n; i++) {
		each(&copy[i], context);
	}
	kfree_data(copy, PEACH_WMI_BSS_ENTRIES * sizeof(*copy));
}

static bool
wcn_sta_quality(void)
{
	return wcn_link_up;
}

static void
wcn_sta_state(struct hakios_sta_state *out)
{
	lck_mtx_lock(&wcn_bridge_mtx);
	*out = wcn_snap_state;
	lck_mtx_unlock(&wcn_bridge_mtx);
}

static unsigned
wcn_sta_channels(struct hakios_sta_channel *out, unsigned most)
{
	lck_mtx_lock(&wcn_bridge_mtx);
	unsigned n = wcn_snap_channel_count < most ? wcn_snap_channel_count : most;
	if (n) memcpy(out, wcn_snap_channels, n * sizeof(out[0]));
	lck_mtx_unlock(&wcn_bridge_mtx);
	return n;
}

static unsigned
wcn_select_bss(const struct hakios_sta_join *j, unsigned sec)
{
	bool bssid_valid = false;
	for (unsigned i = 0; i < 6u; i++) {
		if (j->bssid[i] != 0) bssid_valid = true;
	}
	unsigned selected = PEACH_WMI_BSS_ENTRIES;
	for (unsigned i = 0; i < wifi_wmi.bss_count; i++) {
		const PeachWmiBss *b = &wifi_wmi.bss[i];
		if (b->ssid_bytes != j->ssid_length || memcmp(b->ssid, j->ssid, j->ssid_length) != 0) {
			continue;
		}
		if (bssid_valid && memcmp(b->bssid, j->bssid, 6) != 0) {
			hakios_say("wcn7860: join skip BSS#%u %02x:%02x:%02x:%02x:%02x:%02x (bssid mismatch)\n",
			    i, b->bssid[0], b->bssid[1], b->bssid[2], b->bssid[3], b->bssid[4], b->bssid[5]);
			continue;
		}
		int cand_err = peach_station_candidate(b, sec);
		if (cand_err != 0) {
			hakios_say("wcn7860: join reject BSS#%u %uMHz rssi=%d cand_err=%d cap=%#x ie=%u trunc=%u bi=%u dtim=%u sec=%u\n",
			    i, b->frequency, b->rssi, cand_err, b->capability, b->ie_bytes,
			    b->ies_truncated, b->beacon_interval, b->dtim_period, sec);
			continue;
		}
		if (selected == PEACH_WMI_BSS_ENTRIES || b->rssi > wifi_wmi.bss[selected].rssi) {
			selected = i;
		}
	}
	return selected;
}

static int
wcn_disconnect_bound(void)
{
	wcn_txq_clear();
	if (wcn_link_up) {
		wcn_link_up = false;
		hakios_net_link_state(false);
	}
	peach_rsn_clear(&wifi_rsn);
	if (!wifi_tx.bound) {
		return 0;
	}
	if (wifi_recoveries >= WIFI_RECOVERIES) {
		return EBUSY;
	}
	printf("wcn7860: resetting endpoint for leave/switch (%u/%u)\n", ++wifi_recoveries, WIFI_RECOVERIES);
	return wifi_restart_mission(wifi_wlfw.calibration);
}

static int
wcn_handle_request(void)
{
	enum wcn_req_kind kind;
	bool power_on;
	struct hakios_sta_scan scan_req;
	struct hakios_sta_join join_req;

	lck_mtx_lock(&wcn_bridge_mtx);
	if (wcn_req.kind == WCN_REQ_NONE || wcn_req.done) {
		lck_mtx_unlock(&wcn_bridge_mtx);
		return 0;
	}
	kind = wcn_req.kind;
	power_on = wcn_req.power_on;
	scan_req = wcn_req.scan;
	join_req = wcn_req.join;
	lck_mtx_unlock(&wcn_bridge_mtx);

	int err = 0;
	int fatal = 0;

	if (kind == WCN_REQ_POWER) {
		wcn_powered = power_on;
		if (!power_on) {
			err = wcn_disconnect_bound();
			if (err) fatal = err;
			wcn_update_snapshot(HAKIOS_STA_OFF, err, NULL);
		} else {
			wcn_update_snapshot(wcn_link_up ? HAKIOS_STA_JOINED : HAKIOS_STA_IDLE, 0, NULL);
		}
	} else if (kind == WCN_REQ_SCAN) {
		/* 已关联时扫描期间保持 JOINED：否则 wifid 查 CURRENT_NETWORK 得到 ENXIO，误判断网。
		 * 另外已关联时抑制高频全信道离信道扫描（60s 内直接复用缓存结果），避免打断数据收发。 */
		static unsigned scan_log_count;
		uint64_t now_us = wifi_now(NULL);
		if (wcn_link_up && scan_req.ssid_length == 0 && wcn_last_scan_us != 0 &&
		    now_us - wcn_last_scan_us < 60000000ULL && wifi_wmi.bss_count > 0) {
			wcn_update_snapshot(HAKIOS_STA_JOINED, 0, NULL);
			goto finish_req;
		}
		unsigned freqs[64];
		unsigned fcnt = scan_req.frequency_count > 64u ? 64u : scan_req.frequency_count;
		for (unsigned i = 0; i < fcnt; i++) {
			freqs[i] = scan_req.frequencies[i];
		}
		if (!wcn_link_up) wcn_update_snapshot(HAKIOS_STA_SCANNING, 0, NULL);
		if (scan_req.ssid_length > 0) {
			err = peach_wmi_passive_scan_target_freqs(&wifi_wmi, scan_req.ssid, scan_req.ssid_length, NULL,
			    fcnt ? freqs : NULL, fcnt);
		} else {
			err = peach_wmi_passive_scan_freqs(&wifi_wmi, fcnt ? freqs : NULL, fcnt);
		}
		uint64_t end_us = wifi_now(NULL);
		if (!err) wcn_last_scan_us = end_us;
		if (err == PeachWmiScanFailed || err == PeachMhiInvalid || err == PeachCeFull) err = EAGAIN;
		else if (err) fatal = err;
		if (scan_log_count < 30u || err != 0) {
			scan_log_count++;
			hakios_say("wcn7860: sta scan done freq_cnt=%u dt=%llu ms err=%d bss=%u\n",
			    fcnt, (unsigned long long)((end_us - now_us) / 1000ULL), err, wifi_wmi.bss_count);
		}
		wcn_data_stats_log(false);
		wcn_update_snapshot(wcn_link_up ? HAKIOS_STA_JOINED : HAKIOS_STA_IDLE, err, NULL);
	} else if (kind == WCN_REQ_LEAVE) {
		err = wcn_disconnect_bound();
		if (err) fatal = err;
		wcn_update_snapshot(wcn_powered ? HAKIOS_STA_IDLE : HAKIOS_STA_OFF, err, NULL);
	} else if (kind == WCN_REQ_JOIN) {
		unsigned sec = (join_req.security == HAKIOS_STA_WPA2_PSK) ? PeachStationWpa2Psk : PeachStationOpen;
		hakios_say("wcn7860: join start \"%.*s\" sec=%u pass_len=%u bss_cached=%u\n",
		    (int)join_req.ssid_length, (const char *)join_req.ssid, sec,
		    join_req.passphrase_length, wifi_wmi.bss_count);
		err = wcn_disconnect_bound();
		if (err) {
			hakios_say("wcn7860: join disconnect_bound failed err=%d\n", err);
			fatal = err;
			goto finish_req;
		}
		wcn_update_snapshot(HAKIOS_STA_JOINING, 0, NULL);
		unsigned selected = wcn_select_bss(&join_req, sec);
		if (selected == PEACH_WMI_BSS_ENTRIES) {
			hakios_say("wcn7860: join target not in cache, rescanning\n");
			int serr = peach_wmi_passive_scan_target(&wifi_wmi, join_req.ssid, join_req.ssid_length, NULL);
			hakios_say("wcn7860: join rescan serr=%d bss=%u\n", serr, wifi_wmi.bss_count);
			if (serr && serr != PeachWmiScanFailed) {
				err = fatal = serr;
				goto finish_req;
			}
			selected = wcn_select_bss(&join_req, sec);
		}
		if (selected == PEACH_WMI_BSS_ENTRIES) {
			err = ENOENT;
			hakios_say("wcn7860: join no matching/supported BSS -> ENOENT\n");
			wcn_update_snapshot(HAKIOS_STA_IDLE, err, NULL);
			goto finish_req;
		}
		static PeachWmiBss chosen;
		chosen = wifi_wmi.bss[selected];
		hakios_say("wcn7860: join selected BSS#%u %02x:%02x:%02x:%02x:%02x:%02x %uMHz rssi=%d cap=%#x\n",
		    selected, chosen.bssid[0], chosen.bssid[1], chosen.bssid[2], chosen.bssid[3],
		    chosen.bssid[4], chosen.bssid[5], chosen.frequency, chosen.rssi, chosen.capability);
		uint8_t pmk[32];
		memcpy(pmk, join_req.pmk, sizeof(pmk));
		if (sec == PeachStationWpa2Psk) {
			if (join_req.passphrase_length > 0) {
				err = peach_rsn_pmk(join_req.passphrase, join_req.passphrase_length,
				    join_req.ssid, join_req.ssid_length, pmk);
				if (err) hakios_say("wcn7860: join rsn_pmk err=%d\n", err);
			}
			if (!err) {
				err = peach_rsn_prepare(&wifi_rsn, &wifi_station, selected, pmk);
				if (err) hakios_say("wcn7860: join rsn_prepare err=%d\n", err);
			}
		}
		memset(pmk, 0, sizeof(pmk));
		if (!err) {
			err = peach_station_associate(&wifi_station, selected, sec);
			hakios_say("wcn7860: join associate err=%d st_phase=%u on_air=%#x wmi_err=%d htt_err=%d\n",
			    err, wifi_station.phase, wifi_station.on_air_status, wifi_wmi.error, wifi_htt.error);
		}
		if (!err && sec == PeachStationWpa2Psk) {
			err = peach_rsn_start(&wifi_rsn);
			hakios_say("wcn7860: join rsn_start err=%d\n", err);
			/* 同步等待 RSN 4 次握手完成（最长 10 秒） */
			uint64_t deadline = wifi_now(NULL) + 10000000ULL;
			while (!err && !wifi_tx.authorized && !wifi_stopping && wifi_now(NULL) < deadline) {
				err = peach_htc_poll(&wifi_htc);
				if (!err) err = wifi_station.error;
				if (!err) err = peach_rsn_poll(&wifi_rsn);
				if (!err && !wifi_tx.authorized) wifi_sleep(NULL, 2000);
			}
			if (!err && !wifi_tx.authorized) err = ETIMEDOUT;
			hakios_say("wcn7860: join 4way err=%d auth=%u rsn_phase=%u rsn_err=%d st_phase=%u st_err=%d on_air=%#x\n",
			    err, wifi_tx.authorized, wifi_rsn.phase, wifi_rsn.error,
			    wifi_station.phase, wifi_station.error, wifi_station.on_air_status);
		} else if (!err) {
			err = peach_wmi_authorize(&wifi_wmi, &wifi_htt);
			if (!err) err = wifi_station.error;
			if (!err) err = peach_tx_authorize(&wifi_tx, 1);
			hakios_say("wcn7860: join open authorize err=%d auth=%u\n", err, wifi_tx.authorized);
		}
		if (!err && wifi_tx.authorized) {
			wcn_link_up = true;
			wcn_last_scan_us = wifi_now(NULL);
			wcn_update_snapshot(HAKIOS_STA_JOINED, 0, &chosen);
			hakios_net_link_state(true);
			hakios_say("wcn7860: joined \"%.*s\" (%u MHz, rssi %d), en0 link up\n",
			    (int)chosen.ssid_bytes, (const char *)chosen.ssid, chosen.frequency, chosen.rssi);
		} else {
			hakios_say("wcn7860: join failed err=%d st=%u rsn=%u on_air=%#x\n",
			    err, wifi_station.phase, wifi_rsn.phase, wifi_station.on_air_status);
			peach_rsn_clear(&wifi_rsn);
			if (peach_station_recover_unkeyed(&wifi_station) != 0) {
				fatal = err ? err : EIO;
			}
			wcn_update_snapshot(HAKIOS_STA_IDLE, err, NULL);
		}
	}

finish_req:
	memset(&join_req, 0, sizeof(join_req));
	lck_mtx_lock(&wcn_bridge_mtx);
	wcn_req.err = err;
	wcn_req.done = true;
	thread_wakeup(&wcn_req);
	lck_mtx_unlock(&wcn_bridge_mtx);
	return fatal;
}

static int
wifi_start(void)
{
	uint64_t fw_bytes = 0;
	for (unsigned i = 0; i < W_NWIN; i++) WIFI_TRY(wifi_map(i));
	WIFI_TRY(wifi_power());
	WIFI_TRY(wifi_pcie_resources());
	WIFI_TRY(wifi_pcie_link());
	WIFI_TRY(wifi_dma());
	if (wifi_boot_mode == 2) {
		printf("wcn7860: Phase 1-4 hardware probe PASS (PCIe0 Gen3 + 17cb:110e + SMMU bank %u slot %u)\n",
		    wifi_bank, wifi_slot);
		return ECANCELED;
	}
	if (wcn_firmware_pread("peach/amss20.bin", 0, NULL, 0, &fw_bytes) != 0 || fw_bytes == 0) {
		printf("wcn7860: Phase 1-4 hardware PASS; fw/peach/amss20.bin not in ramdisk (stopping cleanly)\n");
		return ENOENT;
	}
	printf("wcn7860: fw/peach/amss20.bin ready (%llu B)\n", (unsigned long long)fw_bytes);
	WIFI_TRY(wifi_boot_firmware((PeachMhiDma){ 0 }));
	wifi_step = "cold boot calibration";
	int err = peach_wlfw_calibrate(&wifi_wlfw);
	if (err) {
		printf("wcn7860: calibration failed %d QMI %#x remote %u\n", err, wifi_wlfw.message, wifi_wlfw.remote_error);
		return EIO;
	}
	PeachMhiDma calibration = wifi_wlfw.calibration;
	WIFI_TRY(wifi_reset_endpoint());
	printf("wcn7860: endpoint reset after calibration; starting mission mode\n");
	return wifi_mission_start(calibration);
}

static void
wcn_worker_thread(void *unused, wait_result_t result)
{
	(void)unused;
	(void)result;

	/* 延迟 3 秒启动，避开 bq27z561 初始化阶段对 apps_smmu 的 slot 分配 */
	wifi_sleep(NULL, 3000000);
	if (wifi_stopping) {
		wifi_thread_done = true;
		thread_terminate(current_thread());
		return;
	}

	int err = wifi_start();
	if (!err && !wifi_stopping) {
		wcn_update_snapshot(HAKIOS_STA_IDLE, 0, NULL);

		memset(&wcn_net_link, 0, sizeof(wcn_net_link));
		wcn_net_link.name = "wcn7860";
		wcn_net_link.unit = 0;
		memcpy(wcn_net_link.address, wifi_wmi.mac, 6);
		wcn_net_link.wireless = true;
		wcn_net_link.up = false;
		wcn_net_link.transmit = wcn_net_transmit_cb;
		wcn_net_link.poll = NULL;
		wcn_net_attached = hakios_net_attach(&wcn_net_link);

		memset(&wcn_sta_ops, 0, sizeof(wcn_sta_ops));
		wcn_sta_ops.power = wcn_sta_power;
		wcn_sta_ops.scan = wcn_sta_scan;
		wcn_sta_ops.heard = wcn_sta_heard;
		wcn_sta_ops.join = wcn_sta_join;
		wcn_sta_ops.leave = wcn_sta_leave;
		wcn_sta_ops.state = wcn_sta_state;
		wcn_sta_ops.channels = wcn_sta_channels;
		wcn_sta_ops.quality = wcn_sta_quality;
		memcpy(wcn_sta_ops.address, wifi_wmi.mac, 6);
		wcn_sta_attached = true;
		hakios_sta_attach(&wcn_sta_ops);
		printf("wcn7860: en0 attached=%d, sta attached (wifid ready)\n", wcn_net_attached ? 1 : 0);
	}

	while (!err && !wifi_stopping) {
		err = peach_htc_poll(&wifi_htc);
		if (!err) err = wifi_station.error;
		if (!err) err = peach_rsn_poll(&wifi_rsn);
		if (!err) err = wcn_handle_request();
		if (!err && wifi_tx.authorized) {
			err = wcn_txq_drain();
			wcn_data_stats_log(false);
		} else if (!err && wcn_link_up && !wifi_tx.authorized) {
			wcn_link_up = false;
			hakios_net_link_state(false);
			wcn_update_snapshot(HAKIOS_STA_IDLE, ECONNRESET, NULL);
			hakios_sta_lost(ECONNRESET);
		}
		if (err && wcn_net_attached && !wifi_stopping && wifi_recoveries < WIFI_RECOVERIES &&
		    !wifi_fault && wifi_wlfw.calibration_done && wifi_wlfw.calibration.bytes) {
			wcn_data_stats_log(true);
			printf("wcn7860: link/fw error %d, attempting recovery %u/%u\n",
			    err, wifi_recoveries + 1u, WIFI_RECOVERIES);
			if (wcn_link_up) {
				wcn_link_up = false;
				hakios_net_link_state(false);
				hakios_sta_lost(err);
			}
			wcn_txq_clear();
			peach_rsn_clear(&wifi_rsn);
			wifi_recoveries++;
			err = wifi_restart_mission(wifi_wlfw.calibration);
			if (!err) {
				wcn_update_snapshot(HAKIOS_STA_IDLE, 0, NULL);
				printf("wcn7860: firmware recovered\n");
			}
		}
		if (!err) {
			bool tx_more = (wcn_txq_head != wcn_txq_tail) && !wifi_wmi.scan_active;
			wifi_sleep(NULL, tx_more ? 250 : (wifi_tx.bound ? 1000 : 5000));
		}
	}

	if (wcn_link_up) {
		wcn_link_up = false;
		hakios_net_link_state(false);
	}
	if (wcn_sta_attached) {
		lck_mtx_lock(&wcn_bridge_mtx);
		wcn_sta_attached = false;
		wcn_req.done = true;
		wcn_req.err = ECANCELED;
		thread_wakeup(&wcn_req);
		lck_mtx_unlock(&wcn_bridge_mtx);
		hakios_sta_attach(NULL);
	}
	if (wifi_boot_mode == 2 && err == ECANCELED) {
		wifi_contain();
		wifi_smmu_release();
		wifi_thread_done = true;
		thread_terminate(current_thread());
		return;
	}
	if (err && !wifi_stopping) {
		printf("wcn7860: phase %u stopped in %s: err=%d (CE=%d HTC=%d WMI=%d HTT=%d RX=%d TX=%d)\n",
		    wifi_phase, wifi_step, err,
		    wifi_ce.error, wifi_htc.error, wifi_wmi.error, wifi_htt.error, wifi_rx.error, wifi_tx.error);
	}
	peach_rsn_clear(&wifi_rsn);
	wifi_contain();
	wifi_thread_done = true;
	thread_terminate(current_thread());
}

void
hakios_wcn7860_init(void)
{
	int on = 0;
	if (!hakios_board_has(HAKIOS_HAS_WIFI_WCN7860)) {
		return;
	}
	if (!PE_parse_boot_argn("wifi", &on, sizeof(on)) || on <= 0) {
		return;
	}
	wifi_boot_mode = on;
	wifi_stopping = false;
	wifi_thread_done = false;
	printf("wcn7860: scheduling WCN7860 Peach v2 bring-up (wifi=%d)\n", on);
	thread_t th = THREAD_NULL;
	if (kernel_thread_start(wcn_worker_thread, NULL, &th) == KERN_SUCCESS) {
		wifi_started_thread = true;
		thread_deallocate(th);
	}
}

static void
wifi_smmu_release(void)
{
	/* 仅在 wifi_contain() 已关掉 PCIe Bus Master 并拉低 PERST 后调用，方便同会话热启复用 SID 0x1401 */
	if (!wifi_windows[W_SMMU].va || wifi_slot == ~0u || wifi_bank == ~0u || !wifi_context_offset) {
		return;
	}
	uint64_t zero = 0;
	(void)wcn_mmio_access(wifi_windows[W_SMMU].va + 0x800 + wifi_slot * 4, &zero, 1, 0);
	uint64_t fault = 2ULL << 16;
	(void)wcn_mmio_access(wifi_windows[W_SMMU].va + 0xc00 + wifi_slot * 4, &fault, 1, 0);
	(void)wcn_mmio_access(wifi_windows[W_SMMU].va + wifi_context_offset, &zero, 1, 0);
	__asm__ volatile ("dsb sy" ::: "memory");
}

void
hakios_wcn7860_stop(void)
{
	if (!wifi_started_thread) {
		return;
	}
	wifi_stopping = true;
	thread_wakeup(&wifi_wait);
	lck_mtx_lock(&wcn_bridge_mtx);
	thread_wakeup(&wcn_req);
	lck_mtx_unlock(&wcn_bridge_mtx);
	for (unsigned i = 0; i < 200u && !wifi_thread_done; i++) {
		wifi_sleep(NULL, 5000);
	}
	wifi_contain();
	wifi_smmu_release();
}

unsigned
hakios_wcn7860_smmu_bank(void)
{
	return wifi_bank;
}

void
hakios_wcn7860_quiesce(void)
{
	if (!wifi_started_thread) {
		return;
	}
	wifi_stopping = true;
	wifi_contain();
}
