/* Part of the loader (included by loader.c, not compiled alone): one-shot restoration of stock boot_b. */
/*
 * When pandora-v61-autoboot-darwin.img is flashed to boot_b for a one-shot switch into iOS:
 *   - Android app backs up the first N blocks of stock boot_b (plus GPT identity & SHA-256)
 *     into darwin blocks DARWIN_BOOTBK_BLOCK..DARWIN_BOOTBK_BLOCK + N (still inside SYSTEM_END).
 *   - On boot, after the full XNUP payload is loaded from darwin into RAM, this helper verifies:
 *       1. boot_b currently holds our XNUP autoboot image (not stock ANDROID! -- so `fastboot boot`
 *          from RAM never writes a single byte).
 *       2. The BOOTBK01 backup in darwin matches boot_b's GPT start/end LBAs and block count.
 *       3. The backup's SHA-256 matches the header and begins with "ANDROID!".
 *   - Only when every check passes does it write those N blocks back to boot_b, flush_blocks(),
 *     and read back + verify SHA-256. Any failure prints a clear message and writes nothing (or
 *     stops without touching other partitions). Thus rebooting/forcing off in iOS always returns
 *     to untouched stock Android (+ Magisk in init_boot_b).
 */

#define BOOTBK_MAGIC "BOOTBK01"
#define BOOTBK_VERSION 1u
#define BOOTBK_XNUP_OFFSET (4096u + 176u + 3145728u)

struct bootbk_header {
	char magic[8];              /* "BOOTBK01" */
	uint32_t version;           /* 1 */
	uint32_t restore_blocks;    /* number of 4096-byte blocks backed up from boot_b LBA 0 */
	uint64_t boot_start_lba;    /* expected GPT start_lba of boot_b */
	uint64_t boot_end_lba;      /* expected GPT end_lba of boot_b */
	uint64_t boot_blocks;       /* expected block count of boot_b */
	uint8_t sha256[32];         /* SHA-256 of the restore_blocks backup bytes */
};

/* Minimal freestanding SHA-256 (FIPS 180-4) */
static const uint32_t rb_k[64] = {
	0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
	0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
	0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
	0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
	0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
	0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
	0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
	0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

static inline uint32_t rb_rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); }

struct rb_sha_ctx {
	uint32_t h[8];
	uint8_t buf[64];
	uint32_t buflen;
	uint64_t total;
};

static void
rb_sha_transform(struct rb_sha_ctx *c, const uint8_t *p)
{
	uint32_t w[64], a, b, cc, d, e, f, g, h;
	for (unsigned i = 0; i < 16; i++) {
		w[i] = ((uint32_t)p[i * 4] << 24) | ((uint32_t)p[i * 4 + 1] << 16) |
		    ((uint32_t)p[i * 4 + 2] << 8) | (uint32_t)p[i * 4 + 3];
	}
	for (unsigned i = 16; i < 64; i++) {
		uint32_t s0 = rb_rotr(w[i - 15], 7) ^ rb_rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
		uint32_t s1 = rb_rotr(w[i - 2], 17) ^ rb_rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
		w[i] = w[i - 16] + s0 + w[i - 7] + s1;
	}
	a = c->h[0]; b = c->h[1]; cc = c->h[2]; d = c->h[3];
	e = c->h[4]; f = c->h[5]; g = c->h[6]; h = c->h[7];
	for (unsigned i = 0; i < 64; i++) {
		uint32_t S1 = rb_rotr(e, 6) ^ rb_rotr(e, 11) ^ rb_rotr(e, 25);
		uint32_t ch = (e & f) ^ ((~e) & g);
		uint32_t t1 = h + S1 + ch + rb_k[i] + w[i];
		uint32_t S0 = rb_rotr(a, 2) ^ rb_rotr(a, 13) ^ rb_rotr(a, 22);
		uint32_t maj = (a & b) ^ (a & cc) ^ (b & cc);
		uint32_t t2 = S0 + maj;
		h = g; g = f; f = e; e = d + t1; d = cc; cc = b; b = a; a = t1 + t2;
	}
	c->h[0] += a; c->h[1] += b; c->h[2] += cc; c->h[3] += d;
	c->h[4] += e; c->h[5] += f; c->h[6] += g; c->h[7] += h;
}

static void
rb_sha256(const uint8_t *data, uint64_t len, uint8_t out[32])
{
	struct rb_sha_ctx c;
	c.h[0] = 0x6a09e667u; c.h[1] = 0xbb67ae85u; c.h[2] = 0x3c6ef372u; c.h[3] = 0xa54ff53au;
	c.h[4] = 0x510e527fu; c.h[5] = 0x9b05688cu; c.h[6] = 0x1f83d9abu; c.h[7] = 0x5be0cd19u;
	c.buflen = 0;
	c.total = len;
	while (len >= 64) {
		rb_sha_transform(&c, data);
		data += 64;
		len -= 64;
	}
	if (len > 0) {
		memcpy(c.buf, data, len);
		c.buflen = (uint32_t)len;
	}
	c.buf[c.buflen++] = 0x80;
	if (c.buflen > 56) {
		while (c.buflen < 64) c.buf[c.buflen++] = 0;
		rb_sha_transform(&c, c.buf);
		c.buflen = 0;
	}
	while (c.buflen < 56) c.buf[c.buflen++] = 0;
	uint64_t bits = c.total * 8;
	for (int i = 7; i >= 0; i--) {
		c.buf[c.buflen++] = (uint8_t)(bits >> (i * 8));
	}
	rb_sha_transform(&c, c.buf);
	for (unsigned i = 0; i < 8; i++) {
		out[i * 4] = (uint8_t)(c.h[i] >> 24);
		out[i * 4 + 1] = (uint8_t)(c.h[i] >> 16);
		out[i * 4 + 2] = (uint8_t)(c.h[i] >> 8);
		out[i * 4 + 3] = (uint8_t)(c.h[i]);
	}
}

static int
rb_find_partition(const char *want, efi_block_io **out_bio, efi_partition_info **out_info)
{
	static const efi_guid part_guid = EFI_PARTITION_INFO_GUID;
	static const efi_guid blk_guid = EFI_BLOCK_IO_GUID;
	efi_handle *handles;
	uint64_t count;

	if (EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &part_guid, NULL, &count, &handles))) {
		return 0;
	}
	for (uint64_t i = 0; i < count; i++) {
		efi_partition_info *info;
		efi_block_io *bio;
		char name[40];
		unsigned k = 0;

		if (EFI_ERROR(BS->handle_protocol(handles[i], &part_guid, (void **)&info)) || info->type != 2 ||
		    EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio))) {
			continue;
		}
		ufs_name(info, name, sizeof(name));
		while (want[k] != 0 && name[k] == want[k]) {
			k++;
		}
		if (want[k] == 0 && name[k] == 0) {
			*out_bio = bio;
			*out_info = info;
			BS->free_pool(handles);
			return 1;
		}
	}
	BS->free_pool(handles);
	return 0;
}

static void
restore_stock_boot_b(void)
{
	static uint8_t rb_hdr[4096] __attribute__((aligned(4096)));
	static uint8_t rb_probe[4096] __attribute__((aligned(4096)));
	static uint8_t rb_data[DARWIN_BOOTBK_MAX_BLOCKS * 4096ULL] __attribute__((aligned(4096)));
	static uint8_t rb_check[512 * 1024] __attribute__((aligned(4096)));
	efi_block_io *boot_bio = NULL, *darwin_bio = NULL;
	efi_partition_info *boot_info = NULL, *darwin_info = NULL;

	if (!rb_find_partition("boot_b", &boot_bio, &boot_info) || boot_bio->media == NULL) {
		print("bootbk: partition 'boot_b' not found; skipped\n");
		return;
	}
	if (boot_bio->media->block_size != 4096 || boot_bio->media->read_only) {
		print("bootbk: boot_b unexpected media (bs=%d ro=%d); skipped\n",
		    (uint64_t)boot_bio->media->block_size, (uint64_t)boot_bio->media->read_only);
		return;
	}
	/* 1. Check whether boot_b currently holds our XNUP autoboot image (if not, e.g. fastboot boot, do nothing). */
	uint64_t xnup_lba = BOOTBK_XNUP_OFFSET / 4096;
	uint64_t xnup_off = BOOTBK_XNUP_OFFSET % 4096;
	if (xnup_lba > boot_bio->media->last_block) {
		return;
	}
	wdt_pet();
	if (EFI_ERROR(boot_bio->read_blocks(boot_bio, boot_bio->media->media_id, xnup_lba, 4096, rb_probe))) {
		print("bootbk: failed to probe boot_b; skipped\n");
		return;
	}
	uint32_t magic = 0;
	memcpy(&magic, rb_probe + xnup_off, 4);
	if (magic != PAYLOAD_MAGIC) {
		print("bootbk: boot_b is not an XNUP image (magic %x); nothing to restore\n", (uint64_t)magic);
		return;
	}

	/* 2. Locate darwin and read BOOTBK01 header. */
	if (!rb_find_partition("darwin", &darwin_bio, &darwin_info) || darwin_bio->media == NULL) {
		print("bootbk: partition 'darwin' not found; cannot restore boot_b\n");
		return;
	}
	if (darwin_bio->media->block_size != 4096 || darwin_bio->media->last_block + 1 <= DARWIN_BOOTBK_BLOCK) {
		print("bootbk: darwin unexpected media; cannot restore boot_b\n");
		return;
	}
	wdt_pet();
	if (EFI_ERROR(darwin_bio->read_blocks(darwin_bio, darwin_bio->media->media_id, DARWIN_BOOTBK_BLOCK, 4096, rb_hdr))) {
		print("bootbk: failed to read BOOTBK01 header\n");
		return;
	}
	const struct bootbk_header *bh = (const struct bootbk_header *)rb_hdr;
	if (memcmp(bh->magic, BOOTBK_MAGIC, 8) != 0 || bh->version != BOOTBK_VERSION) {
		print("bootbk: no valid BOOTBK01 backup at darwin block %d; cannot restore boot_b\n", DARWIN_BOOTBK_BLOCK);
		return;
	}
	uint64_t blocks = bh->restore_blocks;
	if (blocks == 0 || blocks > DARWIN_BOOTBK_MAX_BLOCKS ||
	    DARWIN_BOOTBK_BLOCK + 1 + blocks > DARWIN_PAYLOAD_END ||
	    DARWIN_BOOTBK_BLOCK + 1 + blocks > darwin_bio->media->last_block + 1) {
		print("bootbk: invalid backup block count %d\n", blocks);
		return;
	}
	uint64_t boot_blocks = boot_bio->media->last_block + 1;
	if (boot_info->start_lba != bh->boot_start_lba || boot_info->end_lba != bh->boot_end_lba ||
	    boot_blocks != bh->boot_blocks || blocks > boot_blocks) {
		print("bootbk: boot_b identity mismatch (LBA %d..%d vs %d..%d); refusing write\n",
		    boot_info->start_lba, boot_info->end_lba, bh->boot_start_lba, bh->boot_end_lba);
		return;
	}

	/* 3. Read backup into RAM and verify SHA-256 + ANDROID! magic before touching boot_b. */
	uint64_t total = blocks * 4096ULL;
	uint64_t done = 0;
	while (done < total) {
		uint64_t step = total - done;
		if (step > sizeof(rb_check)) step = sizeof(rb_check);
		wdt_pet();
		if (EFI_ERROR(darwin_bio->read_blocks(darwin_bio, darwin_bio->media->media_id,
		    DARWIN_BOOTBK_BLOCK + 1 + done / 4096, step, rb_data + done))) {
			print("bootbk: read error from darwin backup at %x\n", done);
			return;
		}
		done += step;
	}
	if (memcmp(rb_data, "ANDROID!", 8) != 0) {
		print("bootbk: backup does not start with ANDROID!; refusing write\n");
		return;
	}
	uint8_t digest[32];
	rb_sha256(rb_data, total, digest);
	if (memcmp(digest, bh->sha256, 32) != 0) {
		print("bootbk: backup SHA-256 mismatch; refusing write\n");
		return;
	}

	/* 4. Write stock boot_b head back, flush, and read back byte-for-byte. */
	print("bootbk: restoring %d blocks of stock boot_b...\n", blocks);
	done = 0;
	while (done < total) {
		uint64_t step = total - done;
		if (step > sizeof(rb_check)) step = sizeof(rb_check);
		wdt_pet();
		efi_status ws = boot_bio->write_blocks(boot_bio, boot_bio->media->media_id,
		    done / 4096, step, rb_data + done);
		if (EFI_ERROR(ws)) {
			print("bootbk: WRITE ERROR at %x (%x)\n", done, ws);
			return;
		}
		done += step;
	}
	efi_status fs = boot_bio->flush_blocks(boot_bio);
	if (EFI_ERROR(fs)) {
		print("bootbk: flush_blocks failed (%x)\n", fs);
		return;
	}
	done = 0;
	while (done < total) {
		uint64_t step = total - done;
		if (step > sizeof(rb_check)) step = sizeof(rb_check);
		wdt_pet();
		if (EFI_ERROR(boot_bio->read_blocks(boot_bio, boot_bio->media->media_id,
		    done / 4096, step, rb_check)) ||
		    memcmp(rb_check, rb_data + done, step) != 0) {
			print("bootbk: READBACK VERIFY FAILED at %x\n", done);
			return;
		}
		done += step;
	}
	print("bootbk: stock boot_b restored and verified (next reboot boots Android)\n");
}
