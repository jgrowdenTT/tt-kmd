// SPDX-FileCopyrightText: © 2026 Tenstorrent Inc.
// SPDX-License-Identifier: GPL-2.0-only
//
// Keraunos out-of-band gcov dump reader. Does not use the VUART.
//
// Firmware contract (tt-system-firmware include/tenstorrent/coverage_handoff.h, mirrored here):
//   - SCRATCH[15] (0xC0010178) holds the local SRAM address of a gcov batch, or 0 when idle.
//   - The host reads the batch over PCIe, then writes 0 to SCRATCH[15] to release it.
//
// Output is the Zephyr console gcov dump format ("GCOV_COVERAGE_DUMP_START [tag]", "*<file><hex>",
// "GCOV_COVERAGE_DUMP_END"), so existing consumers (coverage.py, gcovr flows) work unchanged.
//
// Build:  gcc -O2 -Wall -Wextra -o keraunos_cov_dump keraunos_cov_dump.c
// Run:    ./keraunos_cov_dump <mode> <device_id> [-o file] [-i idle_ms]
//         ./keraunos_cov_dump --parse <batch.bin>      (decode a saved batch, for debugging)
// Runs until SIGINT, or until no batch arrives for idle_ms (default: run forever).

#include <errno.h>
#include <fcntl.h>
#include <linux/types.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#define TENSTORRENT_IOCTL_MAGIC 0xFA
#define TENSTORRENT_IOCTL_GET_DEVICE_INFO _IO(TENSTORRENT_IOCTL_MAGIC, 0)
#define TENSTORRENT_IOCTL_NOC_READ        _IO(TENSTORRENT_IOCTL_MAGIC, 18)
#define TENSTORRENT_IOCTL_NOC_WRITE       _IO(TENSTORRENT_IOCTL_MAGIC, 19)
#define TENSTORRENT_IOCTL_DEV_NOC_READ_BLOCK _IO(TENSTORRENT_IOCTL_MAGIC, 0x81)
#define TENSTORRENT_PCI_VENDOR_ID 0x1e52
#define KERAUNOS_PCI_DEVICE_ID    0xfeed

#define KER_SMC_CORE_LOCAL_BASE 0xC0000000ULL
#define KER_SPA_BASE_K  0x1202000000ULL
#define KER_SPA_BASE_M0 0x1300000000ULL
#define KER_SPA_BASE_M1 0x1308000000ULL
#define KER_SPA_BASE_M2 0x1310000000ULL
#define KER_SPA_BASE_M3 0x1318000000ULL
#define KER_SPA_BASE_Q0 0x19D8000000ULL
/* QSR3.A2 only */
#define KER_SPA_BASE_K1 0x1222000000ULL
#define KER_SPA_BASE_M4 0x1320000000ULL
#define KER_SPA_BASE_M5 0x1328000000ULL
#define KER_SPA_BASE_Q1 0x1BD8000000ULL
#define KER_SPA_BASE_Q2 0x1DD8000000ULL
#define KER_SCRATCH_DEBUG_OFFSET 0x10178ULL /* SCRATCH[15] */

#define TT_COV_MAGIC        0x56434f47U
#define TT_COV_VERSION      1U
#define TT_COV_TAG_MAX      32U
#define TT_COV_FLAG_LAST    (1U << 0)
#define TT_COV_FLAG_HAS_TAG (1U << 1)
#define TT_COV_MAX_BATCH    (4U << 20) /* sanity bound on total_size */

struct tt_cov_batch_hdr {
	uint32_t magic, version, total_size, flags, seq, nrecords;
	char tag[TT_COV_TAG_MAX];
};

struct tenstorrent_get_device_info {
	struct { __u32 output_size_bytes; } in;
	struct {
		__u32 output_size_bytes;
		__u16 vendor_id, device_id, subsystem_vendor_id, subsystem_id;
		__u16 bus_dev_fn, max_dma_buf_size_log2, pci_domain, reserved;
	} out;
};

struct tenstorrent_noc_io {
	__u32 argsz, flags;
	__u16 x, y;
	__u8 noc, width, reserved0[2];
	__u64 addr, value;
};

struct tenstorrent_noc_block_io {
	__u32 argsz, flags;
	__u16 x, y;
	__u8 noc, reserved0[3];
	__u64 addr, data_ptr, data_len, bytes_transferred;
};

static volatile sig_atomic_t g_stop;
static uint64_t g_spa_base = KER_SPA_BASE_K;

static void handle_signal(int sig)
{
	(void)sig;
	g_stop = 1;
}

static int read32_ioctl(int fd, uint64_t spa, uint32_t *value)
{
	struct tenstorrent_noc_io io = {.argsz = sizeof(io), .width = 4, .addr = spa};

	if (ioctl(fd, TENSTORRENT_IOCTL_NOC_READ, &io) < 0) {
		return -errno;
	}
	*value = (uint32_t)io.value;
	return 0;
}

static int write32_ioctl(int fd, uint64_t spa, uint32_t value)
{
	struct tenstorrent_noc_io io = {.argsz = sizeof(io), .width = 4, .addr = spa, .value = value};

	return ioctl(fd, TENSTORRENT_IOCTL_NOC_WRITE, &io) < 0 ? -errno : 0;
}

static int read64_ioctl(int fd, uint64_t spa, uint64_t *value)
{
	struct tenstorrent_noc_io io = {.argsz = sizeof(io), .width = 8, .addr = spa};

	if (ioctl(fd, TENSTORRENT_IOCTL_NOC_READ, &io) < 0) {
		return -errno;
	}
	*value = io.value;
	return 0;
}

static int read_bulk64(int fd, uint64_t spa, void *buf, size_t len)
{
	struct tenstorrent_noc_block_io io = {
		.argsz = sizeof(io), .addr = spa, .data_ptr = (uintptr_t)buf, .data_len = len};

	if (ioctl(fd, TENSTORRENT_IOCTL_DEV_NOC_READ_BLOCK, &io) < 0) {
		return -errno;
	}
	return io.bytes_transferred == len ? 0 : -EIO;
}

// Read [spa, spa+len) in 4 KiB spans widened to 8-byte alignment. Falls back to 64-bit scalar
// reads when the kmd lacks the block ioctl (or KER_NO_BULK is set).
static int read_mem(int fd, uint64_t spa, void *out, size_t len)
{
	static int bulk = -1;
	uint64_t words[4096 / 8 + 2];

	while (len) {
		size_t n = len > 4096 ? 4096 : len;
		uint64_t start = spa & ~7ULL;
		size_t span = (size_t)(((spa + n + 7) & ~7ULL) - start);
		int rc;

		if (bulk < 0) {
			bulk = !getenv("KER_NO_BULK") && read_bulk64(fd, start, NULL, 4) == -EFAULT;
		}
		if (bulk) {
			rc = read_bulk64(fd, start, words, span);
			if (rc) {
				return rc;
			}
		} else {
			for (size_t i = 0; i < span / 8; i++) {
				rc = read64_ioctl(fd, start + i * 8, &words[i]);
				if (rc) {
					return rc;
				}
			}
		}
		memcpy(out, (unsigned char *)words + (spa - start), n);
		out = (unsigned char *)out + n;
		spa += n;
		len -= n;
	}
	return 0;
}

static uint32_t le32(const unsigned char *p)
{
	return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static size_t up4(size_t v)
{
	return (v + 3) & ~(size_t)3;
}

// Decode one batch into the console gcov format. state->in_dump tracks START/END framing so a
// dump split over several batches yields a single START..END block.
static int emit_batch(FILE *out, const unsigned char *b, size_t len, int *in_dump)
{
	struct tt_cov_batch_hdr h;
	size_t off = sizeof(h);

	if (len < sizeof(h)) {
		return -EINVAL;
	}
	h.magic = le32(b);
	h.version = le32(b + 4);
	h.total_size = le32(b + 8);
	h.flags = le32(b + 12);
	h.seq = le32(b + 16);
	h.nrecords = le32(b + 20);
	memcpy(h.tag, b + 24, TT_COV_TAG_MAX);
	h.tag[TT_COV_TAG_MAX - 1] = '\0';

	if (h.magic != TT_COV_MAGIC || h.version != TT_COV_VERSION || h.total_size != len) {
		fprintf(stderr, "bad batch header (magic %08x version %u size %u/%zu)\n",
			h.magic, h.version, h.total_size, len);
		return -EPROTO;
	}

	if (h.seq == 0) {
		if (*in_dump) {
			fputs("\nGCOV_COVERAGE_DUMP_END\n", out);
		}
		fputs("\nGCOV_COVERAGE_DUMP_START", out);
		if (h.flags & TT_COV_FLAG_HAS_TAG) {
			fprintf(out, " %s", h.tag);
		}
		*in_dump = 1;
	}

	for (uint32_t i = 0; i < h.nrecords; i++) {
		uint32_t nlen, dlen;

		if (off + 8 > len) {
			return -EPROTO;
		}
		nlen = le32(b + off);
		dlen = le32(b + off + 4);
		off += 8;
		if (nlen == 0 || off + up4(nlen) + up4(dlen) > len || b[off + nlen - 1] != '\0') {
			return -EPROTO;
		}
		fprintf(out, "\n*%s<", (const char *)(b + off));
		off += up4(nlen);
		for (uint32_t j = 0; j < dlen; j++) {
			fprintf(out, "%02x", b[off + j]);
		}
		off += up4(dlen);
	}

	if (h.flags & TT_COV_FLAG_LAST) {
		fputs("\nGCOV_COVERAGE_DUMP_END\n", out);
		*in_dump = 0;
	}
	fflush(out);
	return 0;
}

static int parse_mode(const char *arg)
{
	static const struct { const char *name; uint64_t base; } modes[] = {
		{"k", KER_SPA_BASE_K}, {"m0", KER_SPA_BASE_M0}, {"m1", KER_SPA_BASE_M1},
		{"m2", KER_SPA_BASE_M2}, {"m3", KER_SPA_BASE_M3}, {"q0", KER_SPA_BASE_Q0},
		{"k1", KER_SPA_BASE_K1}, {"m4", KER_SPA_BASE_M4}, {"m5", KER_SPA_BASE_M5},
		{"q1", KER_SPA_BASE_Q1}, {"q2", KER_SPA_BASE_Q2},
	};

	for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); i++) {
		if (!strcasecmp(arg, modes[i].name)) {
			g_spa_base = modes[i].base;
			return 0;
		}
	}
	return -EINVAL;
}

static int open_tt_dev(const char *path)
{
	struct tenstorrent_get_device_info info = {.in.output_size_bytes = sizeof(info.out)};
	int fd = open(path, O_RDWR | O_APPEND);

	if (fd < 0) {
		return -errno;
	}
	if (ioctl(fd, TENSTORRENT_IOCTL_GET_DEVICE_INFO, &info) < 0 ||
	    info.out.vendor_id != TENSTORRENT_PCI_VENDOR_ID ||
	    info.out.device_id != KERAUNOS_PCI_DEVICE_ID) {
		close(fd);
		return -ENODEV;
	}
	return fd;
}

static int parse_file(const char *path)
{
	FILE *f = fopen(path, "rb");
	unsigned char *buf = malloc(TT_COV_MAX_BATCH);
	size_t n;
	int in_dump = 0, rc;

	if (!f || !buf) {
		perror(path);
		return 1;
	}
	n = fread(buf, 1, TT_COV_MAX_BATCH, f);
	rc = emit_batch(stdout, buf, n, &in_dump);
	free(buf);
	fclose(f);
	return rc ? 1 : 0;
}

static void usage(const char *prog)
{
	fprintf(stderr,
		"usage: %s <k|k1|m0-m5|q0-q2> <device_id> [-o file] [-i idle_ms]\n"
		"       %s --parse <batch.bin>\n", prog, prog);
}

int main(int argc, char **argv)
{
	const char *out_path = NULL;
	long idle_ms = 0;
	char dev_path[64];
	FILE *out = stdout;
	unsigned char *buf;
	uint64_t reg_spa;
	int fd, in_dump = 0, rc = 0, idle = 0, warned = 0;

	if (argc == 3 && !strcmp(argv[1], "--parse")) {
		return parse_file(argv[2]);
	}
	if (argc < 3 || parse_mode(argv[1])) {
		usage(argv[0]);
		return 2;
	}
	for (int i = 3; i < argc; i++) {
		if (!strcmp(argv[i], "-o") && i + 1 < argc) {
			out_path = argv[++i];
		} else if (!strcmp(argv[i], "-i") && i + 1 < argc) {
			idle_ms = strtol(argv[++i], NULL, 0);
		} else {
			usage(argv[0]);
			return 2;
		}
	}

	snprintf(dev_path, sizeof(dev_path), "/dev/tenstorrent/%ld", strtol(argv[2], NULL, 0));
	fd = open_tt_dev(dev_path);
	if (fd < 0) {
		fprintf(stderr, "open %s failed: %s\n", dev_path, strerror(-fd));
		return 1;
	}
	if (out_path && !(out = fopen(out_path, "w"))) {
		perror(out_path);
		return 1;
	}
	buf = malloc(TT_COV_MAX_BATCH);
	if (!buf || signal(SIGINT, handle_signal) == SIG_ERR) {
		return 1;
	}

	reg_spa = g_spa_base + KER_SCRATCH_DEBUG_OFFSET;
	while (!g_stop) {
		struct tt_cov_batch_hdr h;
		uint32_t local = 0, total;
		unsigned char raw[28];

		rc = read32_ioctl(fd, reg_spa, &local);
		if (rc) {
			fprintf(stderr, "read handoff register: %s\n", strerror(-rc));
			break;
		}
		if (local == 0) {
			if (idle_ms && ++idle > idle_ms) {
				break;
			}
			usleep(1000);
			continue;
		}
		idle = 0;

		if (local < KER_SMC_CORE_LOCAL_BASE) {
			/* Not a batch address: some images leave a sentinel (e.g. 0x600dcafe) in the
			 * register. Leave it alone and keep polling. */
			if (!warned) {
				fprintf(stderr, "ignoring non-SMC-local handoff value 0x%08x\n", local);
				warned = 1;
			}
			usleep(1000);
			continue;
		}
		rc = read_mem(fd, g_spa_base + (local - KER_SMC_CORE_LOCAL_BASE), raw, sizeof(raw));
		total = le32(raw + 8);
		if (!rc && (le32(raw) != TT_COV_MAGIC || total < sizeof(h) || total > TT_COV_MAX_BATCH)) {
			fprintf(stderr, "bad batch header at 0x%08x\n", local);
			rc = -EPROTO;
		}
		if (!rc) {
			rc = read_mem(fd, g_spa_base + (local - KER_SMC_CORE_LOCAL_BASE), buf, total);
		}
		if (!rc) {
			rc = emit_batch(out, buf, total, &in_dump);
		}
		/* Release the batch even on a parse error so the firmware does not wedge. */
		if (write32_ioctl(fd, reg_spa, 0) && !rc) {
			rc = -EIO;
		}
		if (rc) {
			fprintf(stderr, "batch failed: %s\n", strerror(-rc));
			break;
		}
	}

	free(buf);
	close(fd);
	return rc ? 1 : 0;
}
