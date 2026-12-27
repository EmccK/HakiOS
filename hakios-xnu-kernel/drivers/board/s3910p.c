/*
 * A Synaptics S3910P touch screen (TouchComm v1 or v2 over SPI), wired as the board file's
 * touch { } says; the first phone is the Xiaomi 17 Pro (pandora).
 *
 * The controller is on QUPv3 wrapper 4 SE0, whose firmware has the FIFO interface disabled
 * (GENI_IF_DISABLE): Android moves the bytes through the wrapper's GPI DMA engine. This driver
 * bitbangs the bus on the pins instead -- no clocks, engine or DMA to set up, at the price of
 * speed (about 250 kHz as written: a touch report of a hundred bytes is milliseconds, still
 * ahead of a finger). The TouchComm protocol (Synaptics' tcm/*.c) is as data-a-live's
 * pandora_touch.c has it, where it ran on this phone; the delivery is this project's
 * (as board/fts.c).
 *
 * Only with touchscreen=1 on a board that lists "touch-s3910p"; touchscreen=-1 only looks: the
 * pins' state as the firmware left them, in the log, and nothing powered, configured or sent.
 *
 * Boot arguments:
 *   s3910_thp=1      also keep the firmware's THP raw frames and find fingers in them here, for a
 *                    firmware that leaves touch positions to the host (its own touch reports win
 *                    when they come); default 0, the frames are disabled on the IC
 *   s3910_thp_thr=N  the finger threshold for those (default 200)
 *   s3910_thp_swap=1 read the deltas as rows x columns swapped; s3910_thp_flip bit 0 / 1 mirror x / y
 *   s3910_trace=1    each finger's first position as the controller gives it, in the log
 *   touch_flip=N     bit 0 mirrors the touches left to right, bit 1 top to bottom (as board/fts.c)
 *
 * Polling replaces interrupt delivery, as in the other touch drivers here.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>
#include <machine/machine_routines.h>
#include <stdarg.h>

static vm_offset_t tlmm, rsc, cmd_db;

#define HAKIOS_MMIO_SYNC
#include "kernel.h"
#include "board.h"
#include "mmio.h"
#include "time.h"

#include "log.h"
#define printf hakios_say

/* ---- the board's wiring ------------------------------------------------------------------ */

#define WIRED                   (&hakios_board()->touch)
#define PIN_MISO                ((unsigned)WIRED->data_in)      /* bus-pins: data in, data out, clock, chip select */
#define PIN_MOSI                ((unsigned)WIRED->data_out)
#define PIN_CLK                 ((unsigned)WIRED->clock)
#define PIN_CS                  ((unsigned)WIRED->chip_select)
#define PIN_INT                 ((unsigned)WIRED->interrupt)    /* low = the chip has a report */
#define PIN_RESET               ((unsigned)WIRED->reset)        /* low = in reset */
#define PIN_AVDD                ((unsigned)WIRED->analog_enable) /* high = the analog supply on */

#define HAKIOS_TLMM             tlmm
#include "tlmm.h"

/* TLMM CTL: pull [1:0], func [5:2], drive [8:6] = mA/2-1, OE [9], EGPIO_PRESENT [11],
 * EGPIO_ENABLE [12] (set: the pin stays with the TLMM). The serial engine's pins have EGPIO:
 * configured without bit 12 the pad does not follow the TLMM at all (data-a-live's pandora_touch.c,
 * which bitbangs nothing but found this the hard way for the engine's own use of the pins). The
 * shared tlmm.h writes the whole register and would drop those bits, so the pins are configured
 * here instead. `out' < 0: an input. */
static void
pt_gpio(unsigned n, unsigned func, unsigned pull, unsigned ma, int out)
{
	if (out >= 0) {
		wr(GPIO_IO(n), out ? 2u : 0u);
	}
	uint32_t ctl = rd(GPIO_CFG(n)) & ~0x3ffu;
	ctl |= pull | (func << 2) | ((ma / 2 - 1) << 6) | (out >= 0 ? 0x200u : 0u);
	if (ctl & (1u << 11)) {
		ctl |= 1u << 12;
	}
	wr(GPIO_CFG(n), ctl);
}

static void
pt_gpio_out(unsigned n, bool high)
{
	pt_gpio(n, 0, 0, 2, high ? 1 : 0);
}

static void
pt_gpio_in(unsigned n)
{
	pt_gpio(n, 0, 0, 2, -1);
}

/* ---- the I/O supply (RPMh) ------------------------------------------------------------------ */

#define RSC_SIZE                0x10000UL
#include "rpmh.h"
#include "cmd_db.h"

#define VRM_VOLTAGE             0               /* a regulator's registers, from its address: millivolts */
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

/* The RPMh address of a resource by its name in the command database the boot loader left; 0 = none. */
static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;

	if (db == NULL || !hakios_cmd_db_valid(db)) {
		printf("s3910p: no command database\n");
		return 0;
	}
	return hakios_cmd_db_address(db, hakios_board()->rpmh.cmd_db_size, name);
}

/* this driver's vote for the I/O supply (pandora: L4I_E0, 1.8 V) */
static bool
supply_on(const char *name, uint32_t millivolts)
{
	uint32_t base = rpmh_address(name);
	uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
	uint32_t data[3] = { millivolts, 1, VRM_MODE_LDO_HPM };
	const char *problem;

	if (base == 0 || (base >> 16 & 0xf) != 4) {
		printf("s3910p: no RPMh regulator %s (address %#x)\n", name, base);
		return false;
	}
	hakios_rpmh_lock();
	problem = hakios_rpmh_send_rsc(rsc, hakios_board()->rpmh.tcs_offset, address, data, 3);
	hakios_rpmh_unlock();
	if (problem != NULL) {
		printf("s3910p: RPMh: %s\n", problem);
		return false;
	}
	printf("s3910p: regulator %s at %#x: %u mV voted on\n", name, base, millivolts);
	return true;
}

/* ---- the controller's constants and state ---------------------------------------------------- */

#define PT_MAX        10u
#define PT_XFER_MAX   4096u
#define PT_MSG_MAX    4000u

/* TouchComm */
#define TC_MARKER        0xa5u
#define TC_PAD           0x5au
#define TC_CONTINUED     0x03u
#define TC_OK            0x01u
#define TC_NO_REPORT     0x04u
#define TC_ACK           0x07u
#define TC_IDENTIFY      0x10u
#define TC_TOUCH         0x11u
#define CMD_IDENTIFY     0x02u
#define CMD_ENABLE_REPORT 0x05u
#define CMD_DISABLE_REPORT 0x06u
#define TC_THP_FRAME     0xc0u        /* Xiaomi THP raw frame, streamed after reset */
#define CMD_V2_ACK       0x07u
#define CMD_V2_RETRY     0x08u
#define CMD_V2_GET_REPORT 0x0au
#define CMD_APP_INFO     0x20u
#define CMD_GET_TOUCH_CONFIG 0x25u

/* the panel the controller covers, in pixels: the coordinates its reports are scaled to */
#define PANEL_X        1220u
#define PANEL_Y        2656u

static struct {
	vm_offset_t tlmm;
	bool started, dead;
	unsigned steps_ms, level, version;     /* version: TouchComm 1 or 2 */
	bool crc;                              /* v1: CRC-16 after the payload */
	unsigned seq;                          /* v2: header sequence bit */
	unsigned max_rd, max_wr;
	unsigned max_x, max_y, max_objects;
	bool fill;
	bool thp;                              /* bit 3: fingers from THP frames too */
	unsigned rows, cols;                   /* THP image: 16 x 35 */
	unsigned thp_thr, thp_swap, thp_flip, thp_logs;
	uint64_t last_ic_touch;                /* last 0x11 report with a finger */
	uint8_t msg[PT_MSG_MAX];
	unsigned msg_len;
	uint8_t config[256];
	unsigned config_len;
	uint32_t active;
	int x[PT_MAX], y[PT_MAX];               /* last delivered, presented display */
	int px[PT_MAX], py[PT_MAX];             /* the same in panel pixels */
	uint32_t codes_seen[8];                /* bitmap of report codes already logged */
	unsigned reports, touch_reports;
} pt;

/* ---- SPI, bitbang on the bus's pins ----------------------------------------------------------
 * Mode 0, most significant bit first, the chip select for one transfer. A half period of
 * spin_us(1) puts the clock at 500 kHz at most (the IC allows 15 MHz); a thread's sleep
 * is nowhere near a microsecond. Clocks out 0xff on a
 * read, as the DMA version did.
 */
static void
bitbang_init(void)
{
	pt_gpio(PIN_CS, 0, 1, 6, 1);
	pt_gpio(PIN_CLK, 0, 1, 6, 0);
	pt_gpio(PIN_MOSI, 0, 1, 6, 0);
	pt_gpio(PIN_MISO, 0, 1, 6, -1);
}

static int
pt_spi(const uint8_t *tx, uint8_t *rx, unsigned n)
{
	if (pt.dead || n == 0) {
		return EIO;
	}
	gpio_set(PIN_CS, false);
	spin_us(2);
	for (unsigned i = 0; i < n; i++) {
		uint8_t out = tx ? tx[i] : 0xff, in = 0;
		for (int bit = 7; bit >= 0; bit--) {
			gpio_set(PIN_MOSI, (out >> bit) & 1);
			spin_us(1);
			gpio_set(PIN_CLK, true);
			spin_us(1);
			in = (uint8_t)((in << 1) | gpio_get(PIN_MISO));
			gpio_set(PIN_CLK, false);
		}
		if (rx) {
			rx[i] = in;
		}
	}
	spin_us(2);
	gpio_set(PIN_CS, true);
	spin_us(50);
	return 0;
}


static uint8_t pt_buf[PT_XFER_MAX + 8];
static int pt_chan;
static uint32_t flip, trace;
static struct { bool down; uint32_t x, y; } contact[PT_MAX];

static void
pt_sleep(unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	(void)assert_wait_deadline(&pt_chan, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

static void
pt_sleep_until(uint64_t deadline)
{
	(void)assert_wait_deadline_with_leeway(&pt_chan, THREAD_UNINT,
	    TIMEOUT_URGENCY_SYS_CRITICAL, deadline, 0);
	thread_block(THREAD_CONTINUE_NULL);
}

static void
pt_pins_dump(const char *when)
{
	static const uint8_t pins[] = {48, 49, 50, 51, 66, 117, 158};

	char line[220];
	unsigned at = 0;

	at += snprintf(line + at, sizeof(line) - at, "s3910p: pins %s:", when);
	for (unsigned i = 0; i < sizeof(pins) && at < sizeof(line) - 20; i++) {
		at += snprintf(line + at, sizeof(line) - at, " %u=%#x/%u", pins[i],
		    rd(GPIO_CFG(pins[i])), rd(GPIO_IO(pins[i])) & 3u);
	}
	printf("%s\n", line);
}

/* ---- delivery: panel pixels to /dev/hakios-touch (normalized, as board/fts.c) -----------------
 * pt.px/py keep the last positions in panel pixels for the THP frames' finger tracking. */
static void
pt_deliver(uint32_t mask, const int *px, const int *py)
{
	for (unsigned id = 0; id < PT_MAX; id++) {
		if (!(mask & (1u << id))) {
			if (contact[id].down) {
				hakios_touch_post(HAKIOS_TOUCH_UP, id, contact[id].x, contact[id].y);
				contact[id].down = false;
			}
			continue;
		}
		if (mask) {
			pt.px[id] = px[id];
			pt.py[id] = py[id];
		}
		int cx = px[id] < 0 ? 0 : (px[id] >= (int)PANEL_X ? (int)PANEL_X - 1 : px[id]);
		int cy = py[id] < 0 ? 0 : (py[id] >= (int)PANEL_Y ? (int)PANEL_Y - 1 : py[id]);
		uint32_t x = (uint32_t)cx * 65535 / PANEL_X;
		uint32_t y = (uint32_t)cy * 65535 / PANEL_Y;
		if (flip & 1) { x = 65535 - x; }
		if (flip & 2) { y = 65535 - y; }
		if (!contact[id].down) {
			if (trace) {
				printf("s3910p: finger %u DOWN at %d,%d\n", id, px[id], py[id]);
			}
			hakios_touch_post(HAKIOS_TOUCH_DOWN, id, x, y);
		} else if (contact[id].x != x || contact[id].y != y) {
			hakios_touch_post(HAKIOS_TOUCH_MOVE, id, x, y);
		}
		contact[id].down = true;
		contact[id].x = x;
		contact[id].y = y;
	}
	pt.active = mask;
}

/* ---- TouchComm (as data-a-live's pandora_touch.c, which ran on this phone) -------------------- */

static uint8_t
tc_crc6(const uint8_t *p, unsigned bits)
{
	static const uint16_t table[16] = {
		0, 268, 536, 788, 1072, 1340, 1576, 1828,
		2144, 2412, 2680, 2932, 3152, 3420, 3656, 3908
	};
	uint16_t r = 0x3f << 2;
	for (; bits > 8; bits -= 8) {
		r ^= *p++;
		r = (uint16_t)((r << 4) ^ table[(r >> 4) & 0xf]);
		r = (uint16_t)((r << 4) ^ table[(r >> 4) & 0xf]);
	}
	if (bits > 0) {
		uint16_t x = *p;
		while (bits--) {
			if (x & 0x80) {
				r ^= 0x80;
			}
			x <<= 1;
			r <<= 1;
			if (r & 0x100) {
				r ^= 0x03 << 2;
			}
		}
	}
	return (uint8_t)((r >> 2) & 0x3f);
}

/* CRC-16/CCITT, MSB first: Synaptics' table version computes the same. */
static uint16_t
tc_crc16(const uint8_t *p, unsigned n, uint16_t r)
{
	while (n--) {
		r ^= (uint16_t)(*p++ << 8);
		for (int i = 0; i < 8; i++) {
			r = (r & 0x8000) ? (uint16_t)((r << 1) ^ 0x1021) : (uint16_t)(r << 1);
		}
	}
	return r;
}

static void
tc_hex(const char *what, const uint8_t *p, unsigned n)
{
	char line[260];
	unsigned at = 0;

	at += snprintf(line + at, sizeof(line) - at, "s3910p: %s (%u):", what, n);
	for (unsigned i = 0; i < n && i < 64 && at < sizeof(line) - 8; i++) {
		at += snprintf(line + at, sizeof(line) - at, " %02x", p[i]);
	}
	printf("%s%s\n", line, n > 64 ? " ..." : "");
}

/* v1: one message (header, then a continued read for the payload). */
static int
tc1_read(uint8_t *code)
{
	uint8_t h[4];
	int err = pt_spi(NULL, h, 4);
	if (err) {
		return err;
	}
	if (h[0] != TC_MARKER) {
		tc_hex("v1 bad header", h, 4);
		return EIO;
	}
	unsigned len = h[2] | (h[3] << 8);
	*code = h[1];
	pt.msg_len = 0;
	if (len == 0) {
		return 0;
	}
	if (len > PT_MSG_MAX || len + 6 > PT_XFER_MAX) {
		printf("s3910p: v1 code %#x length %u too long\n", h[1], len);
		return EIO;
	}
	unsigned n = 2 + len + 1 + (pt.crc ? 2 : 0);
	if ((err = pt_spi(NULL, pt_buf, n))) {
		return err;
	}
	if (pt_buf[0] != TC_MARKER || pt_buf[1] != TC_CONTINUED) {
		printf("s3910p: v1 hdr %02x %02x %02x %02x -> bad continued read\n",
		    h[0], h[1], h[2], h[3]);
		tc_hex("v1 bad continued read", pt_buf, n);
		return EIO;
	}
	memcpy(pt.msg, pt_buf + 2, len);
	pt.msg_len = len;
	return 0;
}

static int
tc1_write(uint8_t cmd, const uint8_t *pl, unsigned n)
{
	uint8_t b[64];
	if (n + 5 > sizeof(b)) {
		return EINVAL;
	}
	b[0] = cmd;
	b[1] = (uint8_t)n;
	b[2] = (uint8_t)(n >> 8);
	if (n) {
		memcpy(b + 3, pl, n);
	}
	unsigned size = n + 3;
	if (pt.crc) {
		uint16_t c = tc_crc16(b, size, 0xffff);
		b[size++] = (uint8_t)c;
		b[size++] = (uint8_t)(c >> 8);
	}
	return pt_spi(b, NULL, size);
}

static int
tc2_write(uint8_t cmd, const uint8_t *pl, unsigned n, bool resend)
{
	uint8_t b[64];
	if (n + 6 > sizeof(b)) {
		return EINVAL;
	}
	if (resend) {
		pt.seq--;
	}
	b[0] = cmd;
	b[1] = (uint8_t)n;
	b[2] = (uint8_t)(n >> 8);
	b[3] = (uint8_t)((pt.seq++ & 1u) << 6);
	b[3] |= tc_crc6(b, 26);
	unsigned size = 4;
	if (n) {
		memcpy(b + 4, pl, n);
		size += n;
		uint16_t c = tc_crc16(b, size, 0xffff);
		b[size++] = (uint8_t)(c >> 8);
		b[size++] = (uint8_t)c;
	}
	return pt_spi(b, NULL, size);
}

/* v2: the response to the command just written: header, then ACK + read per chunk. */
static int
tc2_response(uint8_t *code)
{
	uint8_t h[4];
	int err = pt_spi(NULL, h, 4);
	if (err) {
		return err;
	}
	if (tc_crc6(h, 32) != 0) {
		tc_hex("v2 header CRC bad", h, 4);
		return EIO;
	}
	unsigned len = h[1] | (h[2] << 8), off = 0, retries = 0;
	*code = h[0];
	pt.msg_len = 0;
	if (len > PT_MSG_MAX) {
		printf("s3910p: v2 code %#x length %u too long\n", h[0], len);
		return EIO;
	}
	bool retry = false;
	while (off < len) {
		unsigned room = (pt.max_rd ? pt.max_rd : 256) - 6, chunk = len - off;
		chunk = chunk > room ? room : chunk;
		if ((err = tc2_write(retry ? CMD_V2_RETRY : CMD_V2_ACK, NULL, 0, false)) ||
		    (err = pt_spi(NULL, pt_buf, chunk + 6))) {
			return err;
		}
		if (tc_crc6(pt_buf, 32) != 0 || tc_crc16(pt_buf, chunk + 6, 0xffff) != 0) {
			if (++retries > 5) {
				tc_hex("v2 continued read CRC bad", pt_buf, chunk + 6);
				return EIO;
			}
			retry = true;
			continue;
		}
		retry = false;
		retries = 0;
		memcpy(pt.msg + off, pt_buf + 4, chunk);
		off += chunk;
	}
	pt.msg_len = len;
	return 0;
}

static int
tc2_exchange(uint8_t cmd, const uint8_t *pl, unsigned n, uint8_t *code)
{
	int err;
	for (unsigned tries = 0; tries < 5; tries++) {
		if ((err = tc2_write(cmd, pl, n, tries > 0))) {
			return err;
		}
		delay(200);
		err = tc2_response(code);
		if (err == 0 && *code != 0x08 && *code != 0xfe) {   /* retry requested, corrupted */
			return 0;
		}
		delay(1000);
	}
	return err ? err : EIO;
}

/* Next message from the IC: v1 reads one, v2 asks for one (GET_REPORT). */
static int
tc_read(uint8_t *code)
{
	return pt.version == 1 ? tc1_read(code) : tc2_exchange(CMD_V2_GET_REPORT, NULL, 0, code);
}

static void tc_touch_report(const uint8_t *r, unsigned n);
static void tc_thp_frame(const uint8_t *f, unsigned n);

static void
tc_report(uint8_t code)
{
	pt.reports++;
	if (code == TC_TOUCH) {
		pt.touch_reports++;
		tc_touch_report(pt.msg, pt.msg_len);
		return;
	}
	if (code == TC_THP_FRAME && pt.thp) {
		tc_thp_frame(pt.msg, pt.msg_len);
	}
	if (!(pt.codes_seen[code >> 5] & (1u << (code & 31)))) {
		pt.codes_seen[code >> 5] |= 1u << (code & 31);
		printf("s3910p: first report %#x\n", code);
		/* The whole first THP frame, for its layout; other reports: the start. */
		if (!pt.msg_len) {
			tc_hex("report", pt.msg, 0);
		}
		for (unsigned o = 0; o < pt.msg_len; o += 64) {
			tc_hex("report", pt.msg + o, pt.msg_len - o < 64 ? pt.msg_len - o : 64);
			if (code != TC_THP_FRAME) {
				break;
			}
		}
	}
}

/* Write a command and wait (ATTN or 10 ms polls, 3 s) for its response; reports that
 * arrive meanwhile are handled. The response payload is left in pt.msg. */
static int
tc_command(uint8_t cmd, const uint8_t *pl, unsigned n, uint8_t *resp)
{
	uint8_t code = 0;
	int err;
	if (pt.version == 1) {
		err = tc1_write(cmd, pl, n);
	} else {
		err = tc2_exchange(cmd, pl, n, &code);
		if (!err && code != TC_ACK && code < TC_IDENTIFY) {
			*resp = code;
			return code == TC_OK ? 0 : EIO;
		}
		if (!err && code == TC_IDENTIFY && cmd == CMD_IDENTIFY) {
			*resp = code;
			return 0;
		}
		if (!err && code >= TC_IDENTIFY) {
			tc_report(code);
		}
	}
	if (err) {
		return err;
	}
	for (unsigned t = 0; t < 300; t++) {
		pt_sleep(10);
		if ((err = tc_read(&code))) {
			continue;
		}
		if (code == 0 || code == TC_NO_REPORT || code == TC_ACK) {
			continue;
		}
		if (code >= TC_IDENTIFY) {
			if (code == TC_IDENTIFY && cmd == CMD_IDENTIFY) {
				*resp = code;
				return 0;
			}
			tc_report(code);
			continue;
		}
		*resp = code;
		return code == TC_OK ? 0 : EIO;
	}
	printf("s3910p: command %#x: no response\n", cmd);
	return ETIMEDOUT;
}

static unsigned
le16(const uint8_t *p)
{
	return p[0] | (p[1] << 8);
}

static int
tc_identify_parse(void)
{
	if (pt.msg_len < 24) {
		tc_hex("identify too short", pt.msg, pt.msg_len);
		return EIO;
	}
	char part[17];
	memcpy(part, pt.msg + 2, 16);
	part[16] = 0;
	for (unsigned i = 0; i < 16; i++) {
		if (part[i] && (part[i] < 0x20 || part[i] > 0x7e)) {
			part[i] = '?';
		}
	}
	pt.max_wr = le16(pt.msg + 22);
	pt.max_rd = pt.msg_len >= 26 ? le16(pt.msg + 24) : 0;
	if (pt.max_rd && pt.max_rd < 16) {
		pt.max_rd = 0;
	}
	if (pt.max_rd > PT_XFER_MAX) {
		pt.max_rd = PT_XFER_MAX;
	}
	printf("s3910p: identify: TouchComm v%u version %u mode %#x part \"%s\" build %u "
	    "max write %u read %u\n", pt.version, pt.msg[0], pt.msg[1], part,
	    pt.msg[18] | (pt.msg[19] << 8) | (pt.msg[20] << 16) | ((uint32_t)pt.msg[21] << 24),
	    pt.max_wr, pt.max_rd);
	if (pt.msg[1] != 0x01) {
		printf("s3910p: not in application firmware (mode %#x); stopping\n", pt.msg[1]);
		return ENODEV;
	}
	return 0;
}

/* After reset: find the protocol from the first header and get the identify info. */
static int
tc_detect(void)
{
	uint8_t h[4], code = 0;
	int err = pt_spi(NULL, h, 4);
	if (err) {
		return err;
	}
	tc_hex("first header after reset", h, 4);
	if (h[0] == TC_MARKER) {
		pt.version = 1;
		pt.crc = true;              /* found out from the identify packet's tail */
		if (h[1] == TC_IDENTIFY) {
			unsigned len = le16(h + 2);
			unsigned n = 2 + len + 3;
			if (len < 24 || len > 64) {
				tc_hex("identify header", h, 4);
				return EIO;
			}
			if ((err = pt_spi(NULL, pt_buf, n))) {
				return err;
			}
			tc_hex("identify continued read", pt_buf, n);
			if (pt_buf[0] != TC_MARKER || pt_buf[1] != TC_CONTINUED) {
				return EIO;
			}
			memcpy(pt.msg, pt_buf + 2, len);
			pt.msg_len = len;
			pt.crc = !(pt_buf[2 + len + 1] == TC_PAD && pt_buf[2 + len + 2] == TC_PAD);
		} else {
			pt.crc = false;
			if ((err = tc_command(CMD_IDENTIFY, NULL, 0, &code))) {
				return err;
			}
		}
		printf("s3910p: TouchComm v1, CRC %s\n", pt.crc ? "on" : "off");
	} else if (tc_crc6(h, 32) == 0 && !(h[0] == 0 && h[1] == 0 && h[2] == 0)) {
		pt.version = 2;
		if ((err = tc_command(CMD_IDENTIFY, NULL, 0, &code))) {
			return err;
		}
		printf("s3910p: TouchComm v2 (identify answered %#x)\n", code);
	} else {
		printf("s3910p: no TouchComm header (IC unpowered or SPI wrong)\n");
		return ENODEV;
	}
	return tc_identify_parse();
}

static int
tc_setup(void)
{
	uint8_t code = 0;
	int err;
	if ((err = tc_command(CMD_APP_INFO, NULL, 0, &code))) {
		printf("s3910p: application info failed %d (code %#x)\n", err, code);
		return err;
	}
	if (pt.msg_len < 38) {
		tc_hex("application info too short", pt.msg, pt.msg_len);
		return EIO;
	}
	pt.max_x = le16(pt.msg + 32);
	pt.max_y = le16(pt.msg + 34);
	pt.max_objects = le16(pt.msg + 36);
	printf("s3910p: app info: version %u status %u max %u x %u objects %u image %u x %u\n",
	    le16(pt.msg), le16(pt.msg + 2), pt.max_x, pt.max_y, pt.max_objects,
	    pt.msg_len >= 44 ? le16(pt.msg + 40) : 0, pt.msg_len >= 44 ? le16(pt.msg + 42) : 0);
	pt.rows = pt.msg_len >= 44 ? le16(pt.msg + 40) : 16;
	pt.cols = pt.msg_len >= 44 ? le16(pt.msg + 42) : 35;
	if (pt.max_objects == 0 || pt.max_objects > PT_MAX) {
		pt.max_objects = PT_MAX;
	}
	if (pt.max_x == 0 || pt.max_y == 0) {
		return EIO;
	}
	if ((err = tc_command(CMD_GET_TOUCH_CONFIG, NULL, 0, &code))) {
		printf("s3910p: touch report config failed %d (code %#x)\n", err, code);
		return err;
	}
	pt.config_len = pt.msg_len < sizeof(pt.config) ? pt.msg_len : sizeof(pt.config);
	memcpy(pt.config, pt.msg, pt.config_len);
	tc_hex("touch report config", pt.config, pt.config_len);
	if (!pt.config_len) {
		return EIO;
	}
	/* After reset the firmware streams Xiaomi THP frames (report 0xc0, about 1.5 KB each)
	 * for the host's touch algorithm. Stop those and ask for its own touch reports. */
	uint8_t r = TC_THP_FRAME;
	if (pt.thp) {
		printf("s3910p: keeping THP frames (fingers found here too)\n");
	} else {
		err = tc_command(CMD_DISABLE_REPORT, &r, 1, &code);
		printf("s3910p: disable report %#x -> %d (code %#x)\n", r, err, code);
	}
	r = TC_TOUCH;
	err = tc_command(CMD_ENABLE_REPORT, &r, 1, &code);
	printf("s3910p: enable report %#x -> %d (code %#x)\n", r, err, code);
	return 0;
}

/* syna_tcm_get_touch_data: little-endian bit field at a bit offset. */
static unsigned
tc_bits(const uint8_t *r, unsigned n, unsigned off, unsigned bits)
{
	if (bits == 0 || bits > 32 || off + bits > n * 8) {
		return 0;
	}
	unsigned out = 0, done = 0;
	while (done < bits) {
		unsigned bo = off % 8, take = 8 - bo;
		take = take < bits - done ? take : bits - done;
		out |= ((unsigned)(r[off / 8] >> bo) & (0xffu >> (8 - take))) << done;
		off += take;
		done += take;
	}
	return out;
}

/* Touch report, decoded with the IC's own report config (syna_tcm_parse_touch_report). */
static void
tc_touch_report(const uint8_t *r, unsigned n)
{
	unsigned status[PT_MAX] = {0}, xs[PT_MAX] = {0}, ys[PT_MAX] = {0};
	unsigned idx = 0, off = 0, obj = 0, next = 0, objects = 0, active_objects = 0;
	bool active_only = false, have_count = false;
	static unsigned end_of_foreach;
	while (idx < pt.config_len) {
		uint8_t c = pt.config[idx++];
		unsigned bits, v;
		switch (c) {
		case 0x00:
			goto done;
		case 0x01:          /* for each active object */
			obj = 0;
			next = idx;
			active_only = true;
			break;
		case 0x02:          /* for each object */
			obj = 0;
			next = idx;
			active_only = false;
			break;
		case 0x03:          /* end for each */
			end_of_foreach = idx;
			if (active_only) {
				if (have_count) {
					objects++;
					obj++;
					if (objects < active_objects) {
						idx = next;
					}
				} else if (off < n * 8) {
					obj++;
					idx = next;
				}
			} else {
				obj++;
				if (obj < pt.max_objects) {
					idx = next;
				}
			}
			break;
		case 0x04:          /* pad to next byte */
			off = (off + 7) / 8 * 8;
			break;
		default:
			if (idx >= pt.config_len) {
				goto done;
			}
			bits = pt.config[idx++];
			v = tc_bits(r, n, off, bits);
			off += bits;
			if (c == 0x06) {
				obj = v;
			} else if (obj < PT_MAX && c == 0x07) {
				status[obj] = v;
			} else if (obj < PT_MAX && c == 0x08) {
				xs[obj] = v;
			} else if (obj < PT_MAX && c == 0x09) {
				ys[obj] = v;
			} else if (c == 0x18) {
				active_objects = v;
				have_count = true;
				if (v == 0) {
					if (end_of_foreach == 0) {
						goto done;
					}
					idx = end_of_foreach;
				}
			}
			break;
		}
		if (obj > 64) {
			break;
		}
	}
done:
	;
	uint32_t mask = 0;
	int px[PT_MAX], py[PT_MAX];
	for (unsigned id = 0; id < PT_MAX; id++) {
		/* finger, glove, stylus, eraser, small object */
		if (status[id] < 1 || status[id] > 5) {
			continue;
		}
		mask |= 1u << id;
		/* IC units (0..max) -> panel pixels, 1220 x 2656 */
		px[id] = (int)((uint64_t)xs[id] * 1220 / (pt.max_x + 1));
		py[id] = (int)((uint64_t)ys[id] * 2656 / (pt.max_y + 1));
	}
	if (mask) {
		pt.last_ic_touch = mach_absolute_time();
	}
	if (mask != pt.active && pt.touch_reports <= 20) {
		printf("s3910p: report %u: fingers %#x (first %u,%u raw)\n", pt.touch_reports,
		    mask, xs[0], ys[0]);
	}
	pt_deliver(mask, px, py);
}

/*
 * Fingers from a THP frame: cells at or above pandora_thp_thr that are the largest in
 * their 3 x 3 neighbourhood, position = weighted centroid of that neighbourhood, ids kept
 * by nearest previous position. Panel pixels as tc_touch_report.
 */
static void
tc_thp_frame(const uint8_t *f, unsigned n)
{
	unsigned rows = pt.rows, cols = pt.cols, cells = rows * cols;
	if (rows == 0 || cols == 0 || n < 64 + 2 * cells) {
		return;
	}
	const uint8_t *d = f + 64;
#define THP(r, c) ((int)(int16_t)(d[2 * ((r) * cols + (c))] | (d[2 * ((r) * cols + (c)) + 1] << 8)))
	int thr = (int)pt.thp_thr, found = 0, fx[PT_MAX], fy[PT_MAX], fv[PT_MAX];
	for (unsigned r = 0; r < rows && found < (int)PT_MAX; r++) {
		for (unsigned c = 0; c < cols && found < (int)PT_MAX; c++) {
			int v = THP(r, c);
			if (v < thr) {
				continue;
			}
			bool peak = true;
			long sw = 0, sr = 0, sc = 0;
			for (int dr = -1; dr <= 1; dr++) {
				for (int dc = -1; dc <= 1; dc++) {
					int rr = (int)r + dr, cc = (int)c + dc;
					if (rr < 0 || cc < 0 || rr >= (int)rows || cc >= (int)cols) {
						continue;
					}
					int w = THP(rr, cc);
					/* ties: the first cell in scan order is the peak */
					if (w > v || (w == v && (dr < 0 || (dr == 0 && dc < 0)))) {
						peak = false;
					}
					w -= thr / 2;
					if (w > 0) {
						sw += w;
						sr += (long)w * (2 * rr + 1);
						sc += (long)w * (2 * cc + 1);
					}
				}
			}
			if (!peak || sw == 0) {
				continue;
			}
			/* centre of the cell, in units of 1/16 cell: (2i+1)/2 */
			long rpos = sr * 8 / sw, cpos = sc * 8 / sw;     /* 1/16 cell */
			long xc = pt.thp_swap ? cpos : rpos, yc = pt.thp_swap ? rpos : cpos;
			unsigned xn = pt.thp_swap ? cols : rows, yn = pt.thp_swap ? rows : cols;
			if (pt.thp_flip & 1u) {
				xc = (long)xn * 16 - xc;
			}
			if (pt.thp_flip & 2u) {
				yc = (long)yn * 16 - yc;
			}
			fx[found] = (int)(xc * 1220 / ((long)xn * 16));
			fy[found] = (int)(yc * 2656 / ((long)yn * 16));
			fv[found] = v;
			if (pt.thp_logs < 40) {
				printf("s3910p: THP peak cell %u,%u value %d -> panel %d,%d\n", r, c, v,
				    fx[found], fy[found]);
			}
			found++;
		}
	}
#undef THP
	if (pt.thp_logs < 40 && (found || pt.active)) {
		pt.thp_logs++;
	}
	/* The firmware's own reports win while they come. */
	uint64_t recent;
	nanoseconds_to_absolutetime(300 * NSEC_PER_MSEC, &recent);
	if (pt.last_ic_touch && mach_absolute_time() - pt.last_ic_touch < recent) {
		return;
	}
	/* Keep ids: each previous finger takes its nearest peak (within 200 px). */
	uint32_t mask = 0, used = 0;
	int px[PT_MAX], py[PT_MAX];
	for (unsigned id = 0; id < PT_MAX; id++) {
		if (!(pt.active & (1u << id))) {
			continue;
		}
		int best = -1;
		long bd = 200L * 200L;
		for (int k = 0; k < found; k++) {
			if (used & (1u << k)) {
				continue;
			}
			long dx = fx[k] - pt.px[id], dy = fy[k] - pt.py[id], dd = dx * dx + dy * dy;
			if (dd < bd) {
				bd = dd;
				best = k;
			}
		}
		if (best >= 0) {
			used |= 1u << best;
			mask |= 1u << id;
			px[id] = fx[best];
			py[id] = fy[best];
		}
	}
	for (int k = 0; k < found; k++) {
		if (used & (1u << k)) {
			continue;
		}
		for (unsigned id = 0; id < PT_MAX; id++) {
			if (!(mask & (1u << id)) && !(pt.active & (1u << id))) {
				mask |= 1u << id;
				px[id] = fx[k];
				py[id] = fy[k];
				break;
			}
		}
	}
	(void)fv;
	pt_deliver(mask, px, py);
}

/* ---- thread -------------------------------------------------------------------- */

/* Hardware reset (reset low 10 ms, 200 ms before the first read), identify, set-up. */
static int
pt_ic_start(void)
{
	pt_gpio_out(PIN_RESET, false);
	sleep_ms(10);
	gpio_set(PIN_RESET, true);
	sleep_ms(200);
	pt.active = 0;
	int err = tc_detect();
	return err ? err : tc_setup();
}

static void
pt_thread(__unused void *arg, __unused wait_result_t result)
{
	if (!tlmm) {
		goto out;
	}
	pt_pins_dump("as found");
	if (!supply_on(WIRED->io_supply, 1800)) {
		goto out;
	}
	/* Pins, then power and reset (syna_spi_power_on / hw_reset: 50 ms power delay,
	 * reset low 10 ms, 200 ms before the first read). */
	bitbang_init();
	pt_gpio_in(PIN_INT);
	pt_gpio_out(PIN_RESET, false);
	pt_gpio_out(PIN_AVDD, true);
	sleep_ms(50);
	int err;
	if ((err = pt_ic_start())) {
		printf("s3910p: TouchComm set-up failed %d\n", err);
		goto out;
	}
	pt_pins_dump("after reset");
	printf("s3910p: running, polling GPIO %u\n", PIN_INT);
	uint64_t active_abs, idle_abs, next = mach_absolute_time(), last_irq = 0, recent_abs;
	nanoseconds_to_absolutetime(4 * NSEC_PER_MSEC, &active_abs);
	nanoseconds_to_absolutetime(8 * NSEC_PER_MSEC, &idle_abs);
	nanoseconds_to_absolutetime(150 * NSEC_PER_MSEC, &recent_abs);
	unsigned errors = 0, polls = 0, bad = 0;
	for (;;) {
		uint64_t now = mach_absolute_time();
		if (++polls % 15000u == 0) {
			printf("s3910p: %u reports (%u touch), %u errors\n", pt.reports,
			    pt.touch_reports, errors);
		}
		for (unsigned k = 0; k < 4 && !gpio_get(PIN_INT); k++) {
			uint8_t code = 0;
			last_irq = now;
			if ((err = tc_read(&code))) {
				if ((++errors % 100u) == 1) {
					printf("s3910p: read error %d (%u)\n", err, errors);
				}
				if (pt.active) {
					pt_deliver(0, NULL, NULL);
				}
				/* Out of step with the IC (a message read half): start it again. */
				if (++bad >= 20) {
					bad = 0;
					err = pt_ic_start();
					printf("s3910p: IC reset after read errors -> %d\n", err);
				}
				break;
			}
			bad = 0;
			if (code >= TC_IDENTIFY) {
				tc_report(code);
			} else if (code == 0 || code == TC_NO_REPORT) {
				break;
			}
		}
		if (pt.dead) {
			break;
		}
		uint64_t period = (pt.active || now - last_irq < recent_abs) ? active_abs : idle_abs;
		next += period;
		now = mach_absolute_time();
		if (next <= now) {
			next = now + period;
		}
		pt_sleep_until(next);
	}
out:
	printf("s3910p: stopped\n");
	thread_terminate(current_thread());
}

void
hakios_s3910p_init(void)
{
	int32_t enabled = 0;
	thread_t thread;

	/* boot-arg touchscreen=1: the controller started; -1: only looked at (as the other touch drivers') */
	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	if (hakios_board()->pins.tlmm == 0 || hakios_board()->rpmh.cmd_db == 0) {
		printf("s3910p: disabled: the SoC file does not say where the pins and RPMh are (pins { }, rpmh { })\n");
		return;
	}
	if (WIRED->io_supply == NULL || WIRED->analog_enable < 0) {
		printf("s3910p: disabled: the board file does not say how the controller is wired (touch { }, with analog-enable)\n");
		return;
	}
	PE_parse_boot_argn("touch_flip", &flip, sizeof(flip));
	PE_parse_boot_argn("s3910_trace", &trace, sizeof(trace));
	uint32_t thp = 0;
	PE_parse_boot_argn("s3910_thp", &thp, sizeof(thp));
	pt.thp = thp != 0;
	pt.thp_thr = 200;
	PE_parse_boot_argn("s3910_thp_thr", &pt.thp_thr, sizeof(pt.thp_thr));
	PE_parse_boot_argn("s3910_thp_swap", &pt.thp_swap, sizeof(pt.thp_swap));
	PE_parse_boot_argn("s3910_thp_flip", &pt.thp_flip, sizeof(pt.thp_flip));
	tlmm = ml_io_map(hakios_board()->pins.tlmm, TLMM_SIZE);
	rsc = ml_io_map(hakios_board()->rpmh.rsc, RSC_SIZE);
	cmd_db = ml_io_map_wcomb(hakios_board()->rpmh.cmd_db, hakios_board()->rpmh.cmd_db_size);
	if (enabled == -1) {
		if (tlmm) {
			pt_pins_dump("as found (touchscreen=-1: looking only)");
		}
		return;
	}
	if (kernel_thread_start(pt_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		printf("s3910p: cannot start touchscreen thread\n");
	}
}
