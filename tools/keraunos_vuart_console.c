// SPDX-FileCopyrightText: © 2026 Tenstorrent Inc.
// SPDX-License-Identifier: GPL-2.0-only
//
// Keraunos VUART console via TENSTORRENT_IOCTL_NOC_READ/_NOC_WRITE.
//
// Firmware contract:
//   - SMC cpu_ctrl SCRATCH_2 stores a 32-bit pointer to a VUART descriptor.
//   - Descriptor layout follows struct tt_vuart (same as BH tooling).
//
// Build:
//   gcc -O2 -Wall -Wextra -o keraunos_vuart_console keraunos_vuart_console.c
//
// Run:
//   ./keraunos_vuart_console <device_id>
//   ./keraunos_vuart_console --helper <device_id>
//

#include <errno.h>
#include <ctype.h>
#include <fcntl.h>
#include <linux/types.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#define TENSTORRENT_IOCTL_MAGIC 0xFA
#define TENSTORRENT_IOCTL_GET_DEVICE_INFO _IO(TENSTORRENT_IOCTL_MAGIC, 0)
#define TENSTORRENT_IOCTL_NOC_READ        _IO(TENSTORRENT_IOCTL_MAGIC, 18)
#define TENSTORRENT_IOCTL_NOC_WRITE       _IO(TENSTORRENT_IOCTL_MAGIC, 19)
#define TENSTORRENT_IOCTL_DEV_NOC_READ_BLOCK  _IO(TENSTORRENT_IOCTL_MAGIC, 0x81)

#define TENSTORRENT_PCI_VENDOR_ID 0x1e52
#define KERAUNOS_PCI_DEVICE_ID    0xfeed

#define KER_SMC_CORE_LOCAL_BASE 0xC0000000ULL
#define KER_SPA_BASE_K       0x1202000000ULL
#define KER_SPA_BASE_M0      0x1300000000ULL
#define KER_SPA_BASE_M1      0x1308000000ULL
#define KER_SPA_BASE_M2      0x1310000000ULL
#define KER_SPA_BASE_M3      0x1318000000ULL
#define KER_SPA_BASE_Q0      0x19D8000000ULL
#define KER_SCRATCH2_OFFSET  0x10110ULL
#define KER_SCRATCH0_OFFSET  0x10100ULL
/* SCRATCH[15], the "debug" scratch-reg in the MMK/qsr1a1 SMC board DTS. Coverage heap hand-off. */
#define KER_SCRATCH_DEBUG_OFFSET 0x10178ULL
#define KER_HEAP_MARKER      "GCOV_HEAP_CHUNK "
#define KER_HEAP_WAIT_MS     2000
#define KER_VUART_MAGIC       0x775e21a1u
#define KER_VUART_MAX_CAP     8192u
#define KER_VUART_POLL_US     10000

struct tenstorrent_get_device_info {
	struct {
		__u32 output_size_bytes;
	} in;
	struct {
		__u32 output_size_bytes;
		__u16 vendor_id;
		__u16 device_id;
		__u16 subsystem_vendor_id;
		__u16 subsystem_id;
		__u16 bus_dev_fn;
		__u16 max_dma_buf_size_log2;
		__u16 pci_domain;
		__u16 reserved;
	} out;
};

struct tenstorrent_noc_io {
	__u32 argsz;
	__u32 flags;
	__u16 x;
	__u16 y;
	__u8 noc;
	__u8 width;
	__u8 reserved0[2];
	__u64 addr;
	__u64 value;
};

struct tenstorrent_noc_block_io {
	__u32 argsz;
	__u32 flags;
	__u16 x;
	__u16 y;
	__u8 noc;
	__u8 reserved0[3];
	__u64 addr;
	__u64 data_ptr;
	__u64 data_len;
	__u64 bytes_transferred;
};

#define KER_READ_SPAN_MAX 4096u

struct tt_vuart_desc {
	uint32_t magic;
	uint32_t rx_cap;
	uint32_t rx_head;
	uint32_t rx_tail;
	uint32_t tx_cap;
	uint32_t tx_head;
	uint32_t tx_oflow;
	uint32_t tx_tail;
	uint32_t version;
};

struct host_state {
	int fd;
	uint64_t desc_spa;
	struct tt_vuart_desc d;

	/* Pending stdout bytes, flushed in one write per drain span. */
	unsigned char obuf[8192];
	size_t olen;
	/* Coverage heap hand-off marker matcher (see heap_handoff()). */
	size_t mpos;
	int in_digits;
	char digits[16];
	size_t ndigits;
};

static struct termios g_term_old;
static int g_term_saved;
static int g_stdin_tty;
static int g_stdin_flags_saved;
static int g_stdin_flags;
static volatile sig_atomic_t g_stop;
static uint64_t g_spa_base = KER_SPA_BASE_K;

static uint32_t buf_size(uint32_t head, uint32_t tail)
{
	return tail - head;
}

static uint32_t buf_space(uint32_t head, uint32_t tail, uint32_t cap)
{
	return cap - buf_size(head, tail);
}

static uint64_t scratch0_spa(void)
{
	return g_spa_base + KER_SCRATCH0_OFFSET;
}

static uint64_t scratch2_spa(void)
{
	return g_spa_base + KER_SCRATCH2_OFFSET;
}

static int parse_mode_arg(const char *arg)
{
	if (arg == NULL) {
		return -EINVAL;
	}

	if (!strcasecmp(arg, "k")) {
		g_spa_base = KER_SPA_BASE_K;
		return 0;
	}
	if (!strcasecmp(arg, "m0")) {
		g_spa_base = KER_SPA_BASE_M0;
		return 0;
	}
	if (!strcasecmp(arg, "m1")) {
		g_spa_base = KER_SPA_BASE_M1;
		return 0;
	}
	if (!strcasecmp(arg, "m2")) {
		g_spa_base = KER_SPA_BASE_M2;
		return 0;
	}
	if (!strcasecmp(arg, "m3")) {
		g_spa_base = KER_SPA_BASE_M3;
		return 0;
	}
	if (!strcasecmp(arg, "q0")) {
		g_spa_base = KER_SPA_BASE_Q0;
		return 0;
	}

	return -EINVAL;
}

static int read32_ioctl(int fd, uint64_t spa, uint32_t *value)
{
	struct tenstorrent_noc_io io = {0};

	io.argsz = sizeof(io);
	io.width = sizeof(uint32_t);
	io.addr = spa;
	if (ioctl(fd, TENSTORRENT_IOCTL_NOC_READ, &io) < 0) {
		return -errno;
	}

	*value = (uint32_t)io.value;
	return 0;
}

static int read64_ioctl(int fd, uint64_t spa, uint64_t *value)
{
	struct tenstorrent_noc_io io = {0};

	io.argsz = sizeof(io);
	io.width = sizeof(uint64_t);
	io.addr = spa;
	if (ioctl(fd, TENSTORRENT_IOCTL_NOC_READ, &io) < 0) {
		return -errno;
	}

	*value = io.value;
	return 0;
}

static int write32_ioctl(int fd, uint64_t spa, uint32_t value)
{
	struct tenstorrent_noc_io io = {0};

	io.argsz = sizeof(io);
	io.width = sizeof(uint32_t);
	io.addr = spa;
	io.value = value;
	if (ioctl(fd, TENSTORRENT_IOCTL_NOC_WRITE, &io) < 0) {
		return -errno;
	}

	return 0;
}

static int read_bulk64_ioctl(int fd, uint64_t spa, void *buf, size_t len)
{
	struct tenstorrent_noc_block_io io = {0};

	io.argsz = sizeof(io);
	io.addr = spa;
	io.data_ptr = (uintptr_t)buf;
	io.data_len = len;
	if (ioctl(fd, TENSTORRENT_IOCTL_DEV_NOC_READ_BLOCK, &io) < 0) {
		return -errno;
	}

	/* The kernel reports a short transfer as an error, but never trust a partial copy. */
	if (io.bytes_transferred != len) {
		return -EIO;
	}

	return 0;
}

// Probe without touching the device: a NULL buffer passes request validation and then fails
// page pinning with EFAULT. Older kmds reject the unknown ioctl (EINVAL/ENOTTY) and get the
// 64-bit scalar fallback.
static int has_bulk_read(int fd, uint64_t spa)
{
	static int supported = -1;

	if (supported < 0) {
		/* KER_NO_BULK=1 forces the scalar 64-bit path (debugging aid). */
		if (getenv("KER_NO_BULK")) {
			supported = 0;
		} else {
			supported = (read_bulk64_ioctl(fd, spa, NULL, 4) == -EFAULT);
		}
	}
	return supported;
}

// Read bytes [spa, spa + len) with one block ioctl (len <= KER_READ_SPAN_MAX). The span is
// widened to 8-byte alignment so the driver can use 64-bit accesses.
static int read_span(int fd, uint64_t spa, void *out, size_t len)
{
	uint64_t words[KER_READ_SPAN_MAX / 8 + 2];
	uint64_t start = spa & ~0x7ULL;
	uint64_t end = (spa + len + 7) & ~0x7ULL;
	size_t span = (size_t)(end - start);
	int rc;

	if (len == 0) {
		return 0;
	}
	if (len > KER_READ_SPAN_MAX) {
		return -EINVAL;
	}

	if (has_bulk_read(fd, start)) {
		rc = read_bulk64_ioctl(fd, start, words, span);
		if (rc) {
			return rc;
		}
	} else {
		for (size_t i = 0; i < span / 8; i++) {
			rc = read64_ioctl(fd, start + (i * 8ULL), &words[i]);
			if (rc) {
				return rc;
			}
		}
	}

	memcpy(out, (unsigned char *)words + (spa - start), len);
	return 0;
}

/*
 * Write all of buf to fd, retrying short writes and EAGAIN. *done is set to the number of bytes
 * actually written, even on error, so the caller advances the device ring by exactly that much.
 */
static int write_all(int fd, const void *buf, size_t len, size_t *done)
{
	const unsigned char *p = buf;

	*done = 0;
	while (*done < len) {
		ssize_t n = write(fd, p + *done, len - *done);

		if (n < 0) {
			if (errno == EINTR) {
				if (g_stop) {
					return -EINTR;
				}
				continue;
			}
			if (errno == EAGAIN || errno == EWOULDBLOCK) {
				struct pollfd pfd = { .fd = fd, .events = POLLOUT };

				(void)poll(&pfd, 1, 100);
				if (g_stop) {
					return -EINTR;
				}
				continue;
			}
			return -errno;
		}
		*done += (size_t)n;
	}
	return 0;
}

static int write_u8_ioctl(int fd, uint64_t spa, uint8_t value)
{
	uint64_t word_spa = spa & ~0x3ULL;
	uint32_t word = 0;
	uint32_t shift = (uint32_t)((spa & 0x3ULL) * 8ULL);
	uint32_t mask = 0xffu << shift;
	int rc;

	rc = read32_ioctl(fd, word_spa, &word);
	if (rc) {
		return rc;
	}

	word = (word & ~mask) | ((uint32_t)value << shift);
	return write32_ioctl(fd, word_spa, word);
}

static int read_desc(struct host_state *hs)
{
	int rc;
	uint32_t words[9];

	rc = read_span(hs->fd, hs->desc_spa, words, sizeof(words));
	if (rc) {
		return rc;
	}

	hs->d.magic = words[0];
	hs->d.rx_cap = words[1];
	hs->d.rx_head = words[2];
	hs->d.rx_tail = words[3];
	hs->d.tx_cap = words[4];
	hs->d.tx_head = words[5];
	hs->d.tx_oflow = words[6];
	hs->d.tx_tail = words[7];
	hs->d.version = words[8];
	return 0;
}

// Reads scratch2 and the VUART descriptor, validating both. On success hs->desc_spa
// and hs->d are populated with a live descriptor. Safe to call repeatedly to
// (re)acquire the VUART after firmware transiently zeroes scratch2 during boot.
static int acquire_vuart(struct host_state *hs)
{
	uint32_t ptr32 = 0;
	uint64_t desc_spa;
	int rc;

	rc = read32_ioctl(hs->fd, scratch2_spa(), &ptr32);
	if (rc) {
		return rc;
	}

	/* Standalone images (no BL0/BL1 handoff) never publish SCRATCH_2; allow the local descriptor address to be given. */
	if (ptr32 == 0 && getenv("KER_VUART_DESC")) {
		ptr32 = (uint32_t)strtoul(getenv("KER_VUART_DESC"), NULL, 0);
	}

	desc_spa = (ptr32 >= KER_SMC_CORE_LOCAL_BASE)
			   ? (g_spa_base + ((uint64_t)ptr32 - KER_SMC_CORE_LOCAL_BASE))
			   : (uint64_t)ptr32;
	if (desc_spa == 0 || desc_spa == 0xffffffffu) {
		return -EINVAL;
	}

	hs->desc_spa = desc_spa;
	rc = read_desc(hs);
	if (rc) {
		return rc;
	}

	if (hs->d.magic != KER_VUART_MAGIC) {
		return -EINVAL;
	}
	if (hs->d.tx_cap == 0 || hs->d.rx_cap == 0) {
		return -EINVAL;
	}

	return 0;
}

static int write_rx_tail(struct host_state *hs, uint32_t val)
{
	return write32_ioctl(hs->fd, hs->desc_spa + (3ULL * 4ULL), val);
}

static int write_tx_head(struct host_state *hs, uint32_t val)
{
	return write32_ioctl(hs->fd, hs->desc_spa + (5ULL * 4ULL), val);
}

static uint64_t tx_buf_spa(const struct host_state *hs)
{
	return hs->desc_spa + (9ULL * 4ULL);
}

static uint64_t rx_buf_spa(const struct host_state *hs)
{
	return tx_buf_spa(hs) + hs->d.tx_cap;
}

static int out_flush(struct host_state *hs)
{
	size_t done = 0;
	int rc;

	if (hs->olen == 0) {
		return 0;
	}
	rc = write_all(STDOUT_FILENO, hs->obuf, hs->olen, &done);
	if (rc) {
		return rc;
	}
	hs->olen = 0;
	return 0;
}

static int out_put(struct host_state *hs, unsigned char c)
{
	int rc = 0;

	if (hs->olen == sizeof(hs->obuf)) {
		rc = out_flush(hs);
		if (rc) {
			return rc;
		}
	}
	hs->obuf[hs->olen++] = c;
	return 0;
}

/*
 * Coverage heap hand-off. The firmware prints "GCOV_HEAP_CHUNK <size>" and then stores the local
 * address of a heap buffer in the debug scratch reg. Read those bytes from SRAM, hex-encode them
 * into the stream in place of the marker line (the format coverage.py already parses), then clear
 * the reg to acknowledge the chunk so the firmware can free it.
 */
static int heap_handoff(struct host_state *hs, size_t size)
{
	uint64_t reg_spa = g_spa_base + KER_SCRATCH_DEBUG_OFFSET;
	uint64_t value = 0;
	uint64_t spa;
	unsigned int waited = 0;
	size_t off = 0;
	int rc;

	rc = out_flush(hs);
	if (rc) {
		return rc;
	}

	for (;;) {
		rc = read64_ioctl(hs->fd, reg_spa, &value);
		if (rc) {
			return rc;
		}
		if ((value & 0xffffffffULL) != 0) {
			break;
		}
		if (waited >= KER_HEAP_WAIT_MS) {
			return -ETIMEDOUT;
		}
		usleep(1000);
		waited++;
	}

	if ((value & 0xffffffffULL) < KER_SMC_CORE_LOCAL_BASE) {
		return -EINVAL;
	}
	spa = g_spa_base + ((value & 0xffffffffULL) - KER_SMC_CORE_LOCAL_BASE);

	while (off < size) {
		unsigned char tmp[KER_READ_SPAN_MAX];
		size_t n = size - off;

		if (n > sizeof(tmp)) {
			n = sizeof(tmp);
		}
		rc = read_span(hs->fd, spa + off, tmp, n);
		if (rc) {
			return rc;
		}
		for (size_t i = 0; i < n; i++) {
			static const char hex_digits[] = "0123456789abcdef";

			rc = out_put(hs, (unsigned char)hex_digits[tmp[i] >> 4]);
			if (rc) {
				return rc;
			}
			rc = out_put(hs, (unsigned char)hex_digits[tmp[i] & 0xf]);
			if (rc) {
				return rc;
			}
		}
		off += n;
	}

	return write32_ioctl(hs->fd, reg_spa, 0);
}

/* Feed one byte of the device's TX stream through the marker matcher and on to stdout. */
static int feed_byte(struct host_state *hs, unsigned char c)
{
	const char *marker = KER_HEAP_MARKER;
	int rc;

	if (hs->in_digits) {
		/* The VUART stream uses CRLF line endings, so the marker line ends in "\r\n". */
		if (c == '\r') {
			return 0;
		}
		if (c >= '0' && c <= '9' && hs->ndigits < sizeof(hs->digits) - 1) {
			hs->digits[hs->ndigits++] = (char)c;
			return 0;
		}
		if (c != '\n' || hs->ndigits == 0) {
			/* Malformed marker: drop it and resume normal forwarding instead of wedging. */
			fprintf(stderr, "\r\ncoverage heap marker malformed, ignoring\r\n");
			hs->in_digits = 0;
			hs->ndigits = 0;
			return 0;
		}
		hs->digits[hs->ndigits] = '\0';
		hs->in_digits = 0;
		return heap_handoff(hs, (size_t)strtoul(hs->digits, NULL, 10));
	}

	if (c == (unsigned char)marker[hs->mpos]) {
		hs->mpos++;
		if (marker[hs->mpos] == '\0') {
			hs->mpos = 0;
			hs->in_digits = 1;
			hs->ndigits = 0;
		}
		return 0;
	}

	if (hs->mpos > 0) {
		/* A partial marker did not complete: emit what matched, then re-check this byte. */
		for (size_t i = 0; i < hs->mpos; i++) {
			rc = out_put(hs, (unsigned char)marker[i]);
			if (rc) {
				return rc;
			}
		}
		hs->mpos = 0;
		return feed_byte(hs, c);
	}

	return out_put(hs, c);
}

static int drain_device_tx(struct host_state *hs)
{
	int rc;
	uint32_t head;
	uint32_t tail;
	uint32_t cap;

	rc = read_desc(hs);
	if (rc) {
		return rc;
	}

	if (hs->d.magic != KER_VUART_MAGIC) {
		return -EINVAL;
	}

	head = hs->d.tx_head;
	tail = hs->d.tx_tail;
	cap = hs->d.tx_cap;
	rc = 0;

	/* Copy out each contiguous run of the ring with one bulk read. Advance head only by the
	 * bytes that were actually written to stdout, so a failed or partial write is never re-sent.
	 */
	while (rc == 0 && buf_size(head, tail) > 0) {
		unsigned char out[KER_READ_SPAN_MAX];
		uint32_t idx = head % cap;
		uint32_t n = buf_size(head, tail);

		if (n > cap - idx) {
			n = cap - idx;
		}
		if (n > sizeof(out)) {
			n = sizeof(out);
		}

		rc = read_span(hs->fd, tx_buf_spa(hs) + idx, out, n);
		if (rc) {
			break;
		}
		for (uint32_t i = 0; i < n && rc == 0; i++) {
			rc = feed_byte(hs, out[i]);
		}
		if (rc == 0) {
			rc = out_flush(hs);
		}
		if (rc == 0) {
			head += n;
		}
	}

	if (head != hs->d.tx_head) {
		int wrc = write_tx_head(hs, head);

		if (rc == 0) {
			rc = wrc;
		}
	}

	return rc;
}

static int send_host_char(struct host_state *hs, unsigned char ch)
{
	int rc;
	uint32_t head;
	uint32_t tail;
	uint32_t cap;
	uint32_t idx;

	rc = read_desc(hs);
	if (rc) {
		return rc;
	}
	if (hs->d.magic != KER_VUART_MAGIC) {
		return -EINVAL;
	}

	head = hs->d.rx_head;
	tail = hs->d.rx_tail;
	cap = hs->d.rx_cap;

	if (buf_space(head, tail, cap) == 0) {
		return -EAGAIN;
	}

	idx = tail % cap;
	rc = write_u8_ioctl(hs->fd, rx_buf_spa(hs) + idx, ch);
	if (rc) {
		return rc;
	}

	tail++;
	return write_rx_tail(hs, tail);
}

static int open_tt_dev(const char *path, uint16_t expected_device_id)
{
	int fd;
	struct tenstorrent_get_device_info info = {
		.in.output_size_bytes = sizeof(info.out),
	};

	fd = open(path, O_RDWR | O_APPEND);
	if (fd < 0) {
		return -errno;
	}

	if (ioctl(fd, TENSTORRENT_IOCTL_GET_DEVICE_INFO, &info) < 0) {
		int rc = -errno;
		close(fd);
		return rc;
	}

	if (info.out.vendor_id != TENSTORRENT_PCI_VENDOR_ID ||
	    info.out.device_id != expected_device_id) {
		close(fd);
		return -ENODEV;
	}

	return fd;
}

static int set_terminal_raw(void)
{
	struct termios t;

	g_stdin_tty = isatty(STDIN_FILENO);
	if (!g_stdin_tty) {
		return 0;
	}

	if (tcgetattr(STDIN_FILENO, &g_term_old) < 0) {
		return -errno;
	}
	g_term_saved = 1;

	t = g_term_old;
	cfmakeraw(&t);
	if (tcsetattr(STDIN_FILENO, TCSANOW, &t) < 0) {
		return -errno;
	}

	g_stdin_flags = fcntl(STDIN_FILENO, F_GETFL, 0);
	if (g_stdin_flags < 0) {
		return -errno;
	}
	g_stdin_flags_saved = 1;
	if (fcntl(STDIN_FILENO, F_SETFL, g_stdin_flags | O_NONBLOCK) < 0) {
		return -errno;
	}

	return 0;
}

static void restore_terminal(void)
{
	if (g_stdin_flags_saved) {
		(void)fcntl(STDIN_FILENO, F_SETFL, g_stdin_flags);
		g_stdin_flags_saved = 0;
	}

	if (g_term_saved) {
		tcsetattr(STDIN_FILENO, TCSAFLUSH, &g_term_old);
		g_term_saved = 0;
	}
}

static void handle_signal(int sig)
{
	(void)sig;
	g_stop = 1;
}

static void usage(const char *prog)
{
	fprintf(stderr, "Usage:\n");
	fprintf(stderr, "  %s <k|m0|m1|m2|m3|q0> <device_id>\n", prog);
	fprintf(stderr, "  %s <k|m0|m1|m2|m3|q0> --helper <device_id>\n", prog);
	fprintf(stderr, "  %s <k|m0|m1|m2|m3|q0> -H <device_id>\n", prog);
	fprintf(stderr, "Examples:\n");
	fprintf(stderr, "  %s k 0\n", prog);
	fprintf(stderr, "  %s m1 --helper 0\n", prog);
}

static int dump_scratch_helper(int fd)
{
	uint32_t scratch0;
	uint32_t scratch2;
	uint64_t desc_spa;
	int rc;

	rc = read32_ioctl(fd, scratch0_spa(), &scratch0);
	if (rc) {
		return rc;
	}

	rc = read32_ioctl(fd, scratch2_spa(), &scratch2);
	if (rc) {
		return rc;
	}

	printf("SCRATCH_0 [0x%012llx] = 0x%08x\n",
	       (unsigned long long)scratch0_spa(), scratch0);
	printf("SCRATCH_2 [0x%012llx] = 0x%08x\n",
	       (unsigned long long)scratch2_spa(), scratch2);

	desc_spa = (scratch2 >= KER_SMC_CORE_LOCAL_BASE)
			   ? (g_spa_base + ((uint64_t)scratch2 - KER_SMC_CORE_LOCAL_BASE))
			   : (uint64_t)scratch2;
	printf("DESC_SPA  [converted]  = 0x%012llx\n", (unsigned long long)desc_spa);

	return 0;
}

int main(int argc, char **argv)
{
	char dev_path[64];
	const char *dev_arg = NULL;
	long dev_id;
	char *endptr = NULL;
	struct host_state hs = {0};
	int ctrl_a_pressed = 0;
	int helper_mode = 0;
	int retcode = 0;
	int vuart_lost = 0;
	int rc;

	if (signal(SIGINT, handle_signal) == SIG_ERR) {
		fprintf(stderr, "failed to install SIGINT handler: %s\n", strerror(errno));
		return 1;
	}

	if (argc < 3 || argc > 4) {
		usage(argv[0]);
		return 2;
	}

	rc = parse_mode_arg(argv[1]);
	if (rc) {
		fprintf(stderr, "Invalid mode '%s'. Expected 'k', 'm0', 'm1', 'm2', 'm3', or 'q0'.\n", argv[1]);
		usage(argv[0]);
		return 2;
	}

	if (argc == 3) {
		dev_arg = argv[2];
	} else if (argc == 4 && (!strcmp(argv[2], "--helper") || !strcmp(argv[2], "-H"))) {
		helper_mode = 1;
		dev_arg = argv[3];
	} else {
		usage(argv[0]);
		return 2;
	}

	dev_id = strtol(dev_arg, &endptr, 0);
	if (endptr == dev_arg || *endptr != '\0' || dev_id < 0 || dev_id > 255) {
		fprintf(stderr, "Invalid device_id: %s\n", dev_arg);
		return 2;
	}

	snprintf(dev_path, sizeof(dev_path), "/dev/tenstorrent/%ld", dev_id);
	hs.fd = open_tt_dev(dev_path, KERAUNOS_PCI_DEVICE_ID);
	if (hs.fd < 0) {
		fprintf(stderr, "open %s failed: %s\n", dev_path, strerror(-hs.fd));
		return 1;
	}

	if (helper_mode) {
		rc = dump_scratch_helper(hs.fd);
		if (rc) {
			fprintf(stderr, "helper read failed: %s\n", strerror(-rc));
			close(hs.fd);
			return 1;
		}
		close(hs.fd);
		return 0;
	}

	rc = acquire_vuart(&hs);
	if (rc) {
		fprintf(stderr, "acquire VUART descriptor failed: %s\n", strerror(-rc));
		close(hs.fd);
		return 1;
	}

	fprintf(stderr,
		"Initial pointers: tx_head=%u tx_tail=%u rx_head=%u rx_tail=%u tx_oflow=%u\n",
		hs.d.tx_head, hs.d.tx_tail, hs.d.rx_head, hs.d.rx_tail, hs.d.tx_oflow);

	fprintf(stderr,
		"Keraunos VUART: desc=0x%llx tx_cap=%u rx_cap=%u version=0x%08x\n"
		"Ctrl-C to exit.\n",
		(unsigned long long)hs.desc_spa, hs.d.tx_cap, hs.d.rx_cap, hs.d.version);
	fprintf(stderr, "Press Ctrl-C or Ctrl-a,x to quit\n");

	rc = set_terminal_raw();
	if (rc) {
		fprintf(stderr, "failed to set terminal raw mode: %s\n", strerror(-rc));
		close(hs.fd);
		return 1;
	}

	for (; !g_stop;) {
		unsigned char ch;
		ssize_t n = -1;

		if (g_stdin_tty) {
			n = read(STDIN_FILENO, &ch, 1);
		}

		if (vuart_lost) {
			rc = acquire_vuart(&hs);
			if (rc == 0) {
				fprintf(stderr, "\r\nVUART reacquired, resuming log\r\n");
				vuart_lost = 0;
			}
		} else {
			rc = drain_device_tx(&hs);
			if (rc && rc != -EAGAIN) {
				fprintf(stderr, "\r\nVUART lost (%s), waiting for it to come back...\r\n",
					strerror(-rc));
				vuart_lost = 1;
			}
		}

		if (n > 0) {
			if (ctrl_a_pressed) {
				if (ch == 'x' || ch == 'X') {
					break;
				}
				ctrl_a_pressed = 0;
			} else if (ch == 0x01) {
				ctrl_a_pressed = 1;
				continue;
			} else if (ch == 0x03) {
				break;
			} else if (!vuart_lost) {
				rc = send_host_char(&hs, ch);
				if (rc && rc != -EAGAIN) {
					fprintf(stderr, "\r\nVUART lost on write (%s), waiting for it to come back...\r\n",
						strerror(-rc));
					vuart_lost = 1;
				}
			}
		} else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
			fprintf(stderr, "stdin read failed: %s\n", strerror(errno));
			retcode = 1;
			break;
		}

		usleep(KER_VUART_POLL_US);
	}

	restore_terminal();
	close(hs.fd);
	return retcode;
}
