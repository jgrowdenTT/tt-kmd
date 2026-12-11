// SPDX-FileCopyrightText: © 2026 Tenstorrent Inc.
// SPDX-License-Identifier: GPL-2.0-only
//
// Keraunos reset helper via TENSTORRENT_IOCTL_NOC_READ/_NOC_WRITE.
//
// Behavior:
//   keraunos_reset 0 -> hold SMC RISC-V core in reset
//   keraunos_reset 1 -> release SMC RISC-V core from reset
//   keraunos_reset --kbl1 <image.bin> -> hold reset, load image, release reset
//
// Addressing:
//   SMC_CPU_SMC_CPU_CTRL_RESET_CTRL_REG_ADDR
//     global: 0x08010020
//     local : 0xC0010020
//     SPA   : 0x1202010020
//
//   SMC_CPU_SMC_CPU_CTRL_RESET_VECTOR_0_REG_ADDR
//     global: 0x08010000
//     local : 0xC0010000
//     SPA   : 0x1202010000
//
// Build:
//   gcc -O2 -Wall -Wextra -o keraunos_reset keraunos_reset.c
//
// Run:
//   ./keraunos_reset <0|1> [device_id]
//   ./keraunos_reset --sysbuild <dir> --topology <mmk|qsr1a1|qsr3a2> [--skip-bl0p5-load]
//                    [--gddr-image <file>] [--pause] [device_id]
//
// --topology selects the chip family the sysbuild images are staged for:
//   mmk    : BL0 wipes M0, M1, K; BUN2 = kbl1[0], mbl1[1], d2d[2];
//            BUN3 = kmis[0], mmis[1]
//   qsr1a1 : BL0 wipes M0, M1, M2, M3, Q0, K; BUN2 = kbl1[0], mbl1[1], d2d[2], qbl1[4];
//            BUN3 = kmis[0], mmis[1], qmis[2]
//   qsr3a2 : BL0 wipes M0-M5, Q0-Q2, K1, K; BUN2 = kbl1[0], mbl1[1], d2d[2], qbl1[4], k1bl1[5];
//            BUN3 = kmis[0], mmis[1], qmis[2], k1mis[3]. K (k0) boots everything else, K1
//            included; K1 runs its own BL1/MIS (sysbuild images bl1_keraunos_k1, mis_keraunos_k1).
//
// Each BL1's TOC load address and entry point come from the zephyr.elf next to its zephyr.bin
// (lowest PT_LOAD address with file data, and e_entry), so they follow the board's ram0.
//
// BUN2 slot 3 holds the Mimir GDDR image (the GDDR params, plus for silicon GDDR the controller
// and PHY regconfigs and PHY uController images), which K BL1 copies to each Mimir once it pings
// ready. It is staged when bl1_mimir is built with CONFIG_MEMC_TT_MIMIR (default file
// <sysbuild>/bl1_mimir/zephyr/gddr_image.bin) or given with --gddr-image; otherwise slot 3
// stays empty and K copies nothing.
//

#include <dirent.h>
#include <elf.h>
#include <pwd.h>
#include <errno.h>
#include <ctype.h>
#include <time.h>
#include <fcntl.h>
#include <linux/types.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#define TENSTORRENT_IOCTL_MAGIC 0xFA
#define TENSTORRENT_IOCTL_GET_DEVICE_INFO _IO(TENSTORRENT_IOCTL_MAGIC, 0)
#define TENSTORRENT_IOCTL_NOC_READ        _IO(TENSTORRENT_IOCTL_MAGIC, 18)
#define TENSTORRENT_IOCTL_NOC_WRITE       _IO(TENSTORRENT_IOCTL_MAGIC, 19)
#define TENSTORRENT_IOCTL_DEV_NOC_READ_BLOCK  _IO(TENSTORRENT_IOCTL_MAGIC, 0x81)
#define TENSTORRENT_IOCTL_DEV_NOC_WRITE_BLOCK _IO(TENSTORRENT_IOCTL_MAGIC, 0x82)

#define TENSTORRENT_PCI_VENDOR_ID 0x1e52
#define KERAUNOS_PCI_DEVICE_ID    0xfeed

#define KER_SMC_CORE_LOCAL_BASE 0xC0000000ULL
#define KER_SPA_BASE_K          0x1202000000ULL
#define KER_SPA_BASE_M0         0x1300000000ULL
#define KER_SPA_BASE_M1         0x1308000000ULL
#define KER_SPA_BASE_M2         0x1310000000ULL
#define KER_SPA_BASE_M3         0x1318000000ULL
#define KER_SPA_BASE_Q0         0x19D8000000ULL
/* QSR3.A2 only */
#define KER_SPA_BASE_K1         0x1222000000ULL
#define KER_SPA_BASE_M4         0x1320000000ULL
#define KER_SPA_BASE_M5         0x1328000000ULL
#define KER_SPA_BASE_Q1         0x1BD8000000ULL
#define KER_SPA_BASE_Q2         0x1DD8000000ULL
#define KER_RESET_CTRL_OFFSET   0x10020ULL
#define KER_RESET_VECTOR0_OFFSET 0x10000ULL
#define KER_SCRATCH_BASE_OFFSET 0x10100ULL
#define KER_SCRATCH_STRIDE      0x8ULL
#define KER_SCRATCH_DUMP_COUNT  4u
#define KER_SCRATCH_CLEAR_COUNT 16u  /* covers indices 0-15, above our highest use of [12] */
/* SMC reset unit PERIPHERAL_RESETS (local 0xC00020A0). A core reset leaves the I3C endpoint alone, so an
 * OCCP transfer aborted by an earlier run would still be pending when BL0 starts. The reset value holds
 * I3C in reset (i3c_reset_n, bit 0, clear) until BL0 releases it. */
#define KER_PERIPHERAL_RESETS_OFFSET  0x20A0ULL
#define KER_PERIPHERAL_RESETS_DEFAULT 0x10000000u
/* SMC reset unit SS_COLD_RESET_N (local 0xC0002040): one cold reset_n per subsystem, 0 = held in reset.
 * A core reset leaves it alone, so D2D tiles BL1 released stay out of reset and their links stay trained. Parking
 * clears only the bits that hold D2D tiles: Keraunos RST_ID_D2D0..4, Mimir MIMIR_RST_D2D0/1, and on Quasar the SMN
 * its tiles are reached through; and on Mimir the GDDR tiles with their CCEs (MIMIR_RST_GDDR0/1, MIMIR_RST_CCE0/1
 * with DEBUG and TL1), which memc releases again. Everything else, k0's PCIe among it, is left as it is. */
#define KER_SS_COLD_RESET_N_OFFSET    0x2040ULL
#define KER_SS_D2D_MASK_KERAUNOS      0x000001F0u
#define KER_SS_D2D_MASK_MIMIR         0x00110000u
#define KER_SS_GDDR_MASK_MIMIR        0x11007700u
#define KER_SS_D2D_MASK_QUASAR        0x00000002u
/* SMC PLL wrapper (local 0xC0003000). A core reset leaves it alone, so CGM outputs that BL0P5 or BL1 moved their
 * consumers onto (the SMC core clock among them) would still be selected when BL0 starts. Parking hands every CGM
 * output back to the 100 MHz refclk, as at power-on: the AG (anti-glitch) mux first, then the refclk mux. Keraunos and
 * Mimir have one select register each; Quasar packs both into AG_MUX_SELECT, whose AWM selects are left alone. The CGM
 * programming itself is left as it is; nothing runs from it once the muxes are back on refclk. */
#define KER_PLL_REFCLK_MUX_SELECT_OFFSET 0x3020ULL /* Keraunos/Mimir */
#define KER_PLL_AG_MUX_SELECT_OFFSET     0x3028ULL /* Keraunos/Mimir */
#define QSR_PLL_AG_MUX_SELECT_OFFSET     0x3020ULL /* Quasar */
#define QSR_PLL_CGM_CLKMUX_SEL_MASK      0x000000FFu
#define QSR_PLL_CGM_AG_MUX_SEL_MASK      0x0000FF00u
/* BL0 owns SRAM below 0xC0066400. */
#define KER_SMC_BL1_RESET_VECTOR 0xC0066400ULL
#define KER_SMC_BL0_RESET_VECTOR 0xC0040000ULL
#define KER_SMC_SRAM_BASE 0xC0060000ULL
#define KER_SMC_SRAM_SIZE 0x00100000ULL
/* Bundle staging area is the upper 512KB of SRAM */
#define KER_SMC_BUNDLE_STAGING_BASE (KER_SMC_SRAM_BASE + 0x80000ULL)
/* KeraunosSmcCpu_ResetCtrl_reg_t.core0_reset_n_n0_scan */
#define KER_RESET_CTRL_CORE0_RESET_N_BIT 0u

/* BL0P5 execute location: 64KB from end of ram0 (0xC0160000 - 0x10000) */
#define KER_SMC_BL0P5_LOAD_ADDR         0xC0150000ULL
#define KER_SMC_KMIS_LOAD_ADDR          0xC0067000ULL
/* Scratch registers used for the BL0P5 <-> host handshake (local addresses) */
#define KER_HOST_BOOT_STATE_LOCAL        0xC0010160ULL  /* SCRATCH[12] */
#define KER_BUNDLE_VALIDATION_LOCAL      0xC0010150ULL  /* SCRATCH[10] */
#define KER_SMC_SCRATCH_SMC_STATUS_TO_SEP 0xC0010148ULL /* SCRATCH[9]  */
#define KER_SEP_SAFE_OFFSET_SCRATCH      13u
#define KER_SEP_SAFE_SIZE_SCRATCH        14u
#define KER_SEP_SAFE_OFFSET              0u
#define KER_SEP_SAFE_SIZE                (25u * 1024u)
/* SEP handshake values */
#define SMC_SEP_STATUS_SRAM_INIT_BIT 0      /* SMC SRAM initialized */
#define SMC_SEP_STATUS_MANIFEST_READY_BIT 1 /* Manifest ready */
#define SMC_SEP_STATUS_BUFFER_READY_BIT 2   /* Status buffer ready */

#define SMC_SEP_STATUS_SRAM_INIT (1U << SMC_SEP_STATUS_SRAM_INIT_BIT)
#define SMC_SEP_STATUS_MANIFEST_READY (1U << SMC_SEP_STATUS_MANIFEST_READY_BIT)
#define SMC_SEP_STATUS_BUFFER_READY (1U << SMC_SEP_STATUS_BUFFER_READY_BIT)
/* Handshake values written to the host-boot-state scratch register */
#define HOST_BOOT_STATE_WAIT_FOR_BUNDLE  1u
#define HOST_BOOT_STATE_BUNDLE_STAGED    2u
/* Bits in the bundle-validation scratch register */
#define BUNDLE_READY_FOR_VALIDATION_BIT  0x1u
#define BUNDLE_VALIDATED_BIT             0x2u
/* fw_bundle_manifest/toc layout constants (from tt_bundle_loader.h) */
#define BUNDLE_MANIFEST_SIZE             1184u
#define BUNDLE_MANIFEST_PAYLOAD_OFF_OFF  1160u   /* byte offset of payload_offset in manifest */
#define BUNDLE_TOC_ID                    0x434f5450u  /* "PTOC" */
#define BUNDLE_TOC_HDR_SIZE              32u
#define BUNDLE_TOC_VERSION_MAJOR         1u
#define BUNDLE_TOC_ENTRY_SIZE            216u
#define BUNDLE_TOC_IMG_TYPE_BL1_LO       0x42434d53u  /* low  32b of FW_BUNDLE_IMG_TYPE_SMC_BL1 */
#define BUNDLE_TOC_IMG_TYPE_BL1_HI       0x0000314cu  /* high 32b of FW_BUNDLE_IMG_TYPE_SMC_BL1 */
#define BUNDLE_TOC_IMG_TYPE_MIS_LO       0x42434d53u  /* low  32b of FW_BUNDLE_IMG_TYPE_SMC_MIS */
#define BUNDLE_TOC_IMG_TYPE_MIS_HI       0x0000324cu  /* high 32b of FW_BUNDLE_IMG_TYPE_SMC_MIS */
/* Mimir GDDR image slot: gddr-image-toc-index in the chiplet-boot overlays */
#define BUN2_GDDR_IMAGE_TOC_INDEX        3u
#define GDDR_IMAGE_MAX_SIZE              0xb4bf8u     /* TT_GDDR_IMAGE_MAX_SIZE */
#define GDDR_IMAGE_MAGIC                 0x304d4947u  /* MEMC_TT_MIMIR_GDDR_IMAGE_MAGIC, "GIM0" */
/* Quasar image slots. Mimir uses BUN2 0/1/2 and BUN3 0/1, so Quasar takes the next free
 * slots; BUN2 slot 3 is the GDDR image slot. */
#define BUN2_QUASAR_BL1_TOC_INDEX        4u
#define BUN3_QUASAR_MIS_TOC_INDEX        2u
/* QSR3.A2 secondary Keraunos (k1) image slots, after the Quasar ones */
#define BUN2_K1_BL1_TOC_INDEX            5u
#define BUN3_K1_MIS_TOC_INDEX            3u
#define BUNDLE_POLL_TIMEOUT_US           100000000u  /* 100 s */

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

static uint64_t g_spa_base = KER_SPA_BASE_K;

/* --pause: wait for Enter at critical boot-flow steps (off by default) */
static int g_pause;

static void pause_step(const char *next_step)
{
    int c;

    if (!g_pause) {
        return;
    }
    printf("[pause] Next: %s -- press Enter to continue...", next_step);
    fflush(stdout);
    while ((c = getchar()) != '\n' && c != EOF) {
    }
    if (c == EOF) {
        /* stdin closed: don't spin on every later pause, just stop pausing */
        printf("\n[pause] stdin closed; continuing without further pauses\n");
        g_pause = 0;
    }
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

static int write64_ioctl(int fd, uint64_t spa, uint64_t value)
{
    struct tenstorrent_noc_io io = {0};

    io.argsz = sizeof(io);
    io.width = sizeof(uint64_t);
    io.addr = spa;
    io.value = value;
    if (ioctl(fd, TENSTORRENT_IOCTL_NOC_WRITE, &io) < 0) {
        return -errno;
    }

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

static int bulk64_ioctl(int fd, unsigned long req, uint64_t spa, const void *buf, size_t len)
{
    struct tenstorrent_noc_block_io io = {0};

    io.argsz = sizeof(io);
    io.addr = spa;
    io.data_ptr = (uintptr_t)buf;
    io.data_len = len;
    if (ioctl(fd, req, &io) < 0) {
        return -errno;
    }

    return 0;
}

/*
 * Probe for the block ioctls without touching the device: a NULL buffer passes request validation
 * and then fails page pinning with EFAULT. Older kmds reject the unknown ioctl (EINVAL/ENOTTY) and
 * get the 64-bit scalar fallback.
 */
static int has_bulk(int fd)
{
    static int supported = -1;

    if (supported < 0) {
        supported = (bulk64_ioctl(fd, TENSTORRENT_IOCTL_DEV_NOC_WRITE_BLOCK, g_spa_base, NULL, 4) == -EFAULT);
    }
    return supported;
}

/* spa 8-aligned, len a multiple of 8. */
static int write_words64(int fd, uint64_t spa, const void *buf, size_t len)
{
    if (has_bulk(fd)) {
        return bulk64_ioctl(fd, TENSTORRENT_IOCTL_DEV_NOC_WRITE_BLOCK, spa, buf, len);
    }
    for (size_t off = 0; off < len; off += 8) {
        uint64_t v;
        int rc;

        memcpy(&v, (const uint8_t *)buf + off, sizeof(v));
        rc = write64_ioctl(fd, spa + off, v);
        if (rc) {
            return rc;
        }
    }
    return 0;
}

/* spa 8-aligned, len a multiple of 8. */
static int read_words64(int fd, uint64_t spa, void *buf, size_t len)
{
    if (has_bulk(fd)) {
        return bulk64_ioctl(fd, TENSTORRENT_IOCTL_DEV_NOC_READ_BLOCK, spa, buf, len);
    }
    for (size_t off = 0; off < len; off += 8) {
        uint64_t v;
        int rc = read64_ioctl(fd, spa + off, &v);

        if (rc) {
            return rc;
        }
        memcpy((uint8_t *)buf + off, &v, sizeof(v));
    }
    return 0;
}

static void print_progress_bar(off_t done, off_t total);

/*
 * Write len bytes (a multiple of 4) to 4-aligned spa: 32-bit writes for an unaligned first/last
 * word, 64-bit bulk writes in between. Optionally draws a progress bar.
 */
static int write_words(int fd, uint64_t spa, const uint8_t *data, size_t len, int progress)
{
    const size_t chunk = 64 * 1024;
    size_t done = 0;
    size_t mid;
    uint32_t w;
    int rc;

    if ((spa & 0x3ULL) || (len & 0x3u)) {
        return -EINVAL;
    }

    if ((spa & 0x7ULL) && len >= 4) {
        memcpy(&w, data, 4);
        rc = write32_ioctl(fd, spa, w);
        if (rc) {
            return rc;
        }
        done = 4;
    }

    mid = done + ((len - done) & ~(size_t)0x7);
    while (done < mid) {
        size_t n = (mid - done < chunk) ? (mid - done) : chunk;

        rc = write_words64(fd, spa + done, data + done, n);
        if (rc) {
            return rc;
        }
        done += n;
        if (progress) {
            print_progress_bar((off_t)done, (off_t)len);
        }
    }

    if (done < len) {
        memcpy(&w, data + done, 4);
        rc = write32_ioctl(fd, spa + done, w);
        if (rc) {
            return rc;
        }
    }
    if (progress) {
        print_progress_bar((off_t)len, (off_t)len);
    }
    return 0;
}

static int zero_words(int fd, uint64_t spa, size_t len)
{
    uint8_t *zeros = calloc(1, len ? len : 1);
    int rc;

    if (!zeros) {
        return -ENOMEM;
    }
    rc = write_words(fd, spa, zeros, len, 0);
    free(zeros);
    return rc;
}

/* Read bytes [spa, spa + len) via 8-aligned bulk reads. */
static int read_bytes(int fd, uint64_t spa, uint8_t *out, size_t len)
{
    uint64_t start = spa & ~0x7ULL;
    size_t span = (size_t)(((spa + len + 7) & ~0x7ULL) - start);
    uint8_t *tmp;
    int rc;

    if (len == 0) {
        return 0;
    }
    tmp = malloc(span);
    if (!tmp) {
        return -ENOMEM;
    }
    rc = read_words64(fd, start, tmp, span);
    if (!rc) {
        memcpy(out, tmp + (spa - start), len);
    }
    free(tmp);
    return rc;
}

/* Read a regular file into a malloc'd buffer zero-padded to a multiple of 4 bytes. */
static int read_image_file(const char *image_path, uint8_t **buf, size_t *size)
{
    struct stat st;
    size_t got = 0;
    uint8_t *data;
    int rc;
    int image_fd = open(image_path, O_RDONLY);

    if (image_fd < 0) {
        fprintf(stderr, "open image %s failed: %s\n", image_path, strerror(errno));
        return -errno;
    }
    if (fstat(image_fd, &st) < 0) {
        rc = -errno;
        fprintf(stderr, "stat image %s failed: %s\n", image_path, strerror(errno));
        close(image_fd);
        return rc;
    }
    if (!S_ISREG(st.st_mode)) {
        fprintf(stderr, "image %s is not a regular file\n", image_path);
        close(image_fd);
        return -EINVAL;
    }

    data = calloc(1, ((size_t)st.st_size + 3) & ~(size_t)3);
    if (!data && st.st_size) {
        close(image_fd);
        return -ENOMEM;
    }
    while (got < (size_t)st.st_size) {
        ssize_t n = read(image_fd, data + got, (size_t)st.st_size - got);

        if (n <= 0) {
            rc = n < 0 ? -errno : -EIO;
            fprintf(stderr, "read image %s failed at offset %zu: %s\n", image_path, got,
                    n < 0 ? strerror(errno) : "short read");
            free(data);
            close(image_fd);
            return rc;
        }
        got += (size_t)n;
    }

    close(image_fd);
    *buf = data;
    *size = got;
    return 0;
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

enum topology {
    TOPO_NONE = 0,
    TOPO_MMK,
    TOPO_QSR1A1,
    TOPO_QSR3A2,
};

static int parse_topology_arg(const char *arg, enum topology *topo)
{
    if (arg == NULL) {
        return -EINVAL;
    }

    if (!strcasecmp(arg, "mmk")) {
        *topo = TOPO_MMK;
    } else if (!strcasecmp(arg, "qsr1a1")) {
        *topo = TOPO_QSR1A1;
    } else if (!strcasecmp(arg, "qsr3a2")) {
        *topo = TOPO_QSR3A2;
    } else {
        return -EINVAL;
    }
    return 0;
}

/*
 * The topology a ttsim VM was launched with: launch.sh passes it to QEMU as the SMBIOS type 11 OEM string
 * TTSIM_TOPOLOGY=<name>. Returns -ENOENT outside such a VM.
 */
static int topology_from_smbios(char *name, size_t name_len)
{
    static const char key[] = "TTSIM_TOPOLOGY=";

    for (int i = 0; i < 8; i++) {
        char path[64];
        char buf[512];
        FILE *f;
        size_t len;

        snprintf(path, sizeof(path), "/sys/firmware/dmi/entries/11-%d/raw", i);
        f = fopen(path, "rb");
        if (f == NULL) {
            continue;
        }
        len = fread(buf, 1, sizeof(buf) - 1, f);
        fclose(f);
        buf[len] = '\0';
        /* The strings follow the formatted area, each NUL-terminated. */
        for (size_t off = (len > 1) ? (uint8_t)buf[1] : len; off < len; off += strlen(buf + off) + 1) {
            if (!strncmp(buf + off, key, sizeof(key) - 1)) {
                snprintf(name, name_len, "%s", buf + off + sizeof(key) - 1);
                return 0;
            }
        }
    }
    return -ENOENT;
}

static void usage(const char *prog)
{
    fprintf(stderr, "Usage:\n");
    fprintf(stderr, "  %s --sysbuild <sysbuild_dir> --topology <mmk|qsr1a1|qsr3a2> [--skip-bl0p5-load]\n"
                    "      [--gddr-image <file>] [device_id]\n", prog);
    fprintf(stderr, "  %s <k|k1|m0-m5|q0-q2> <0|1> [device_id]\n", prog);
    fprintf(stderr, "  %s <k|k1|m0-m5|q0-q2> --kbl1 <build_dir> [-r <hex_addr>] [device_id]\n", prog);
    fprintf(stderr, "  %s <k|k1|m0-m5|q0-q2> --blop5 --sysbuild <sysbuild_dir> --topology <mmk|qsr1a1|qsr3a2> [device_id]\n", prog);
    fprintf(stderr, "  %s <k|k1|m0-m5|q0-q2> --bl0 [device_id]\n", prog);
    fprintf(stderr, "  %s --bl0 [--topology <mmk|qsr1a1|qsr3a2>] [device_id]\n", prog);
    fprintf(stderr, "  k = SPA base 0x12020..., m0..m3 = SPA base 0x1300/0x1308/0x1310/0x1318..., m = m1, q0 = SPA base 0x19D8... (Q0)\n");
    fprintf(stderr, "  QSR3.A2 only: k1 = 0x12220..., m4/m5 = 0x1320/0x1328..., q1/q2 = 0x1BD8/0x1DD8...\n");
    fprintf(stderr, "  0 = hold SMC RISC-V in reset\n");
    fprintf(stderr, "  1 = release SMC RISC-V from reset\n");
    fprintf(stderr, "  --kbl1 = hold reset, load <build_dir>/zephyr/zephyr.bin, release reset\n");
    fprintf(stderr, "  -r <hex_addr> = (with -i/--kbl1 only) load/execute from this local address instead of the default\n");
    fprintf(stderr, "  --blop5 --sysbuild = boot blop5 using all images from a sysbuild directory\n");
    fprintf(stderr, "  --topology = required with --sysbuild; mmk (Mimir), qsr1a1 (Quasar) or qsr3a2 (Quasar + K1) image set\n");
    fprintf(stderr, "  --pause = (with --sysbuild) wait for Enter before each critical boot step\n");
    fprintf(stderr, "  --skip-bl0p5-load = (with --sysbuild) don't launch K BL0/BL0P5; start at the bundle-ready poll\n");
    fprintf(stderr, "  --gddr-image = (with --sysbuild) Mimir GDDR image for BUN2 slot 3; default\n"
                    "      <sysbuild>/bl1_mimir/zephyr/gddr_image.bin when bl1_mimir has CONFIG_MEMC_TT_MIMIR\n");
    fprintf(stderr, "  --bl0 = hold reset, wipe SRAM, set RESET_VECTOR[0] to 0xC0040000, release reset\n");
    fprintf(stderr, "  --bl0 with no chiplet = park every chiplet of the topology in BL0, as --sysbuild does first;\n");
    fprintf(stderr, "      without --topology, the topology comes from the VM's SMBIOS TTSIM_TOPOLOGY OEM string\n");
    fprintf(stderr, "Examples:\n");
    fprintf(stderr, "  %s k 0\n", prog);
    fprintf(stderr, "  %s k 1 3\n", prog);
    fprintf(stderr, "  %s m --kbl1 build\n", prog);
    fprintf(stderr, "  %s --sysbuild build --topology mmk\n", prog);
    fprintf(stderr, "  %s --bl0\n", prog);
    fprintf(stderr, "  %s k --blop5 --sysbuild build --topology qsr1a1\n", prog);
}

static int parse_mode_arg(const char *arg)
{
    if (arg == NULL) {
        return -EINVAL;
    }

    if (!strcasecmp(arg, "k")) {
        g_spa_base = KER_SPA_BASE_K;
    } else if (!strcasecmp(arg, "m0")) {
        g_spa_base = KER_SPA_BASE_M0;
    } else if (!strcasecmp(arg, "m") || !strcasecmp(arg, "m1")) {
        g_spa_base = KER_SPA_BASE_M1;
    } else if (!strcasecmp(arg, "m2")) {
        g_spa_base = KER_SPA_BASE_M2;
    } else if (!strcasecmp(arg, "m3")) {
        g_spa_base = KER_SPA_BASE_M3;
    } else if (!strcasecmp(arg, "q0")) {
        g_spa_base = KER_SPA_BASE_Q0;
    } else if (!strcasecmp(arg, "k1")) {
        g_spa_base = KER_SPA_BASE_K1;
    } else if (!strcasecmp(arg, "m4")) {
        g_spa_base = KER_SPA_BASE_M4;
    } else if (!strcasecmp(arg, "m5")) {
        g_spa_base = KER_SPA_BASE_M5;
    } else if (!strcasecmp(arg, "q1")) {
        g_spa_base = KER_SPA_BASE_Q1;
    } else if (!strcasecmp(arg, "q2")) {
        g_spa_base = KER_SPA_BASE_Q2;
    } else {
        return -EINVAL;
    }
    return 0;
}

static uint64_t reset_ctrl_spa(void)
{
    return g_spa_base + KER_RESET_CTRL_OFFSET;
}

static uint64_t reset_vector0_spa(void)
{
    return g_spa_base + KER_RESET_VECTOR0_OFFSET;
}

static uint64_t local_addr_to_spa(uint64_t addr);

static int set_reset_vector(int fd, uint64_t reset_vector)
{
    int rc;
    uint32_t readback = 0;

    rc = write32_ioctl(fd, reset_vector0_spa(), (uint32_t)reset_vector);
    if (rc) {
        fprintf(stderr, "write RESET_VECTOR[0] (0x%012llx) failed: %s\n",
                (unsigned long long)reset_vector0_spa(), strerror(-rc));
        return rc;
    }

    rc = read32_ioctl(fd, reset_vector0_spa(), &readback);
    if (rc) {
        fprintf(stderr, "readback RESET_VECTOR[0] (0x%012llx) failed: %s\n",
                (unsigned long long)reset_vector0_spa(), strerror(-rc));
        return rc;
    }

    if (readback != (uint32_t)reset_vector) {
        fprintf(stderr, "RESET_VECTOR[0] readback mismatch: expected 0x%08x got 0x%08x\n",
                (uint32_t)reset_vector, readback);
        return -EIO;
    }

    printf("RESET_VECTOR[0] = 0x%08x (SPA=0x%012llx)\n",
           readback, (unsigned long long)reset_vector0_spa());
    return 0;
}

static int wipe_smc_sram(int fd)
{
    uint64_t base = local_addr_to_spa(KER_SMC_SRAM_BASE);
    uint64_t end = base + KER_SMC_SRAM_SIZE;
    uint8_t *zeros = calloc(1, KER_SMC_SRAM_SIZE);
    int rc;

    if (!zeros) {
        return -ENOMEM;
    }
    printf("Wiping SMC SRAM at SPA=0x%012llx..0x%012llx\n",
           (unsigned long long)base, (unsigned long long)(end - 1));
    rc = write_words64(fd, base, zeros, KER_SMC_SRAM_SIZE);
    if (rc) {
        fprintf(stderr, "wipe SRAM at SPA 0x%012llx failed: %s\n",
                (unsigned long long)base, strerror(-rc));
    }
    free(zeros);
    return rc;
}

static uint64_t scratch_spa(unsigned int idx)
{
    return g_spa_base + KER_SCRATCH_BASE_OFFSET + ((uint64_t)idx * KER_SCRATCH_STRIDE);
}

/* Settle time before the post-reset register dump: long enough for the SMC to have run past reset. */
#define POST_RESET_DUMP_DELAY_US 10000

static int dump_post_reset_registers(int fd)
{
    int rc;
    uint32_t val;
    unsigned int i;

    usleep(POST_RESET_DUMP_DELAY_US);
    printf("Post-reset register dump after %u ms (base=0x%012llx):\n",
           POST_RESET_DUMP_DELAY_US / 1000, (unsigned long long)g_spa_base);

    rc = read32_ioctl(fd, reset_ctrl_spa(), &val);
    if (rc) {
        fprintf(stderr, "read RESET_CTRL (0x%012llx) failed: %s\n",
                (unsigned long long)reset_ctrl_spa(), strerror(-rc));
        return rc;
    }
    printf("RESET_CTRL [0x%012llx] = 0x%08x\n",
           (unsigned long long)reset_ctrl_spa(), val);

    for (i = 0; i < KER_SCRATCH_DUMP_COUNT; i++) {
        uint64_t spa = scratch_spa(i);

        rc = read32_ioctl(fd, spa, &val);
        if (rc) {
            fprintf(stderr, "read SCRATCH_%u (0x%012llx) failed: %s\n",
                    i, (unsigned long long)spa, strerror(-rc));
            return rc;
        }
        printf("SCRATCH_%u  [0x%012llx] = 0x%08x\n",
               i, (unsigned long long)spa, val);
    }

    return 0;
}

static int clear_scratch_regs(int fd)
{
    unsigned int i;

    printf("Clearing %u scratch registers\n", KER_SCRATCH_CLEAR_COUNT);
    for (i = 0; i < KER_SCRATCH_CLEAR_COUNT; i++) {
        int rc = write32_ioctl(fd, scratch_spa(i), 0u);
        if (rc) {
            fprintf(stderr, "clear SCRATCH_%u (0x%012llx) failed: %s\n",
                    i, (unsigned long long)scratch_spa(i), strerror(-rc));
            return rc;
        }
    }
    return 0;
}

static int reset_peripherals(int fd)
{
    uint64_t spa = g_spa_base + KER_PERIPHERAL_RESETS_OFFSET;
    int rc;

    printf("PERIPHERAL_RESETS [0x%012llx] = 0x%08x (I3C held in reset)\n",
           (unsigned long long)spa, KER_PERIPHERAL_RESETS_DEFAULT);
    rc = write32_ioctl(fd, spa, KER_PERIPHERAL_RESETS_DEFAULT);
    if (rc) {
        fprintf(stderr, "write PERIPHERAL_RESETS (0x%012llx) failed: %s\n",
                (unsigned long long)spa, strerror(-rc));
    }
    return rc;
}

/* The SS_COLD_RESET_N bits parked for the current chiplet, by its SPA base: its D2D tiles, and on Mimir its GDDR tiles. */
static uint32_t d2d_cold_reset_mask(void)
{
    switch (g_spa_base) {
    case KER_SPA_BASE_K:
    case KER_SPA_BASE_K1:
        return KER_SS_D2D_MASK_KERAUNOS;
    case KER_SPA_BASE_Q0:
    case KER_SPA_BASE_Q1:
    case KER_SPA_BASE_Q2:
        return KER_SS_D2D_MASK_QUASAR;
    default:
        return KER_SS_D2D_MASK_MIMIR | KER_SS_GDDR_MASK_MIMIR;
    }
}

/* Put the chiplet's D2D (and Mimir GDDR) tiles back into cold reset, which drops every link through them. */
static int reset_d2d_tiles(int fd)
{
    uint64_t spa = g_spa_base + KER_SS_COLD_RESET_N_OFFSET;
    uint32_t mask = d2d_cold_reset_mask();
    uint32_t val = 0;
    int rc;

    rc = read32_ioctl(fd, spa, &val);
    if (rc == 0) {
        printf("SS_COLD_RESET_N [0x%012llx] = 0x%08x -> 0x%08x (D2D/GDDR tiles held in cold reset)\n",
               (unsigned long long)spa, val, val & ~mask);
        rc = write32_ioctl(fd, spa, val & ~mask);
    }
    if (rc) {
        fprintf(stderr, "SS_COLD_RESET_N (0x%012llx) failed: %s\n", (unsigned long long)spa, strerror(-rc));
    }
    return rc;
}

static int is_quasar_chiplet(void)
{
    return g_spa_base == KER_SPA_BASE_Q0 || g_spa_base == KER_SPA_BASE_Q1 || g_spa_base == KER_SPA_BASE_Q2;
}

/* Clear the given select bits of one PLL mux register. */
static int clear_mux_bits(int fd, uint64_t offset, uint32_t mask, const char *name)
{
    uint64_t spa = g_spa_base + offset;
    uint32_t val = 0;
    int rc;

    rc = read32_ioctl(fd, spa, &val);
    if (rc == 0) {
        printf("%s [0x%012llx] = 0x%08x -> 0x%08x\n", name, (unsigned long long)spa, val, val & ~mask);
        rc = write32_ioctl(fd, spa, val & ~mask);
    }
    if (rc) {
        fprintf(stderr, "%s (0x%012llx) failed: %s\n", name, (unsigned long long)spa, strerror(-rc));
    }
    return rc;
}

/* Put every CGM consumer, the SMC core clock included, back on the 100 MHz refclk. */
static int reset_smc_clocks(int fd)
{
    int rc;

    if (is_quasar_chiplet()) {
        rc = clear_mux_bits(fd, QSR_PLL_AG_MUX_SELECT_OFFSET, QSR_PLL_CGM_AG_MUX_SEL_MASK,
                            "AG_MUX_SELECT.cgm_ag_mux_sel");
        if (rc) return rc;
        return clear_mux_bits(fd, QSR_PLL_AG_MUX_SELECT_OFFSET, QSR_PLL_CGM_CLKMUX_SEL_MASK,
                              "AG_MUX_SELECT.cgm_clkmux_sel");
    }
    rc = clear_mux_bits(fd, KER_PLL_AG_MUX_SELECT_OFFSET, 0xFFFFFFFFu, "CGM_AG_MUX_SELECT");
    if (rc) return rc;
    return clear_mux_bits(fd, KER_PLL_REFCLK_MUX_SELECT_OFFSET, 0xFFFFFFFFu, "CGM_REFCLK_MUX_SELECT");
}

static int set_reset_state(int fd, uint32_t requested_state);

static int do_bl0_boot(int fd)
{
    int rc;

    rc = set_reset_state(fd, 0u);
    if (rc) return rc;

    rc = reset_peripherals(fd);
    if (rc) return rc;

    rc = reset_d2d_tiles(fd);
    if (rc) return rc;

    rc = reset_smc_clocks(fd);
    if (rc) return rc;

    rc = clear_scratch_regs(fd);
    if (rc) return rc;

    rc = wipe_smc_sram(fd);
    if (rc) return rc;

    rc = set_reset_vector(fd, KER_SMC_BL0_RESET_VECTOR);
    if (rc) return rc;

    return set_reset_state(fd, 1u);
}

static int set_reset_state(int fd, uint32_t requested_state)
{
    int rc;
    uint32_t old_val = 0;
    uint32_t new_val;
    uint32_t rb_val = 0;
    uint32_t bit_now;
    uint32_t mask = 1u << KER_RESET_CTRL_CORE0_RESET_N_BIT;

    rc = read32_ioctl(fd, reset_ctrl_spa(), &old_val);
    if (rc) {
        fprintf(stderr, "read RESET_CTRL (0x%012llx) failed: %s\n",
                (unsigned long long)reset_ctrl_spa(), strerror(-rc));
        return rc;
    }

    new_val = old_val;
    if (requested_state == 0u) {
        new_val &= ~mask;
    } else {
        new_val |= mask;
    }

    rc = write32_ioctl(fd, reset_ctrl_spa(), new_val);
    if (rc) {
        fprintf(stderr, "write RESET_CTRL (0x%012llx) failed: %s\n",
                (unsigned long long)reset_ctrl_spa(), strerror(-rc));
        return rc;
    }

    rc = read32_ioctl(fd, reset_ctrl_spa(), &rb_val);
    if (rc) {
        fprintf(stderr, "readback RESET_CTRL (0x%012llx) failed: %s\n",
                (unsigned long long)reset_ctrl_spa(), strerror(-rc));
        return rc;
    }

    bit_now = (rb_val >> KER_RESET_CTRL_CORE0_RESET_N_BIT) & 1u;
    printf("RESET_CTRL old=0x%08x new=0x%08x readback=0x%08x\n", old_val, new_val, rb_val);
    printf("core0_reset_n=%u (%s)\n", bit_now, bit_now ? "out of reset" : "held in reset");

    if (requested_state != bit_now) {
        fprintf(stderr, "ERROR: requested state=%u but readback bit=%u\n", requested_state, bit_now);
        return -EIO;
    }

    return 0;
}

static uint64_t local_addr_to_spa(uint64_t addr)
{
    if (addr >= KER_SMC_CORE_LOCAL_BASE && addr < KER_SMC_CORE_LOCAL_BASE + 0x1000000ULL) {
        return g_spa_base + (addr - KER_SMC_CORE_LOCAL_BASE);
    }
    return addr;
}

static void print_progress_bar(off_t done, off_t total)
{
    static const char fill[] = "########################################";
    const int width = (int)(sizeof(fill) - 1);
    int pct = (total > 0) ? (int)((done * 100) / total) : 100;
    int filled = (pct * width) / 100;

    printf("\r[%.*s%*s] %3d%%", filled, fill, width - filled, "", pct);
    fflush(stdout);
}

static int load_image_to_spa(int fd, const char *image_path, uint64_t load_spa)
{
    uint8_t *data = NULL;
    size_t size = 0;
    size_t padded;
    int rc;

    rc = read_image_file(image_path, &data, &size);
    if (rc) {
        return rc;
    }
    if (load_spa & 0x3ULL) {
        fprintf(stderr, "load SPA 0x%012llx is not 4-byte aligned\n", (unsigned long long)load_spa);
        free(data);
        return -EINVAL;
    }

    printf("Loading %zu bytes from %s to SPA=0x%012llx\n",
           size, image_path, (unsigned long long)load_spa);

    /* Preserve the target bytes past the end of the image in its last partial word. */
    padded = (size + 3) & ~(size_t)3;
    if (padded != size) {
        uint32_t old_word = 0;
        uint64_t spa = load_spa + padded - 4;

        rc = read32_ioctl(fd, spa, &old_word);
        if (rc) {
            fprintf(stderr, "read target word failed at SPA 0x%012llx: %s\n",
                    (unsigned long long)spa, strerror(-rc));
            free(data);
            return rc;
        }
        for (size_t i = size; i < padded; i++) {
            data[i] = (uint8_t)(old_word >> (8 * (i - (padded - 4))));
        }
    }

    rc = write_words(fd, load_spa, data, padded, 1);
    printf("\n");
    if (rc) {
        fprintf(stderr, "write image to SPA 0x%012llx failed: %s\n",
                (unsigned long long)load_spa, strerror(-rc));
    }
    free(data);
    return rc;
}

static int verify_image_at_spa(int fd, const char *image_path, uint64_t load_spa)
{
    uint8_t *expected = NULL;
    uint8_t *actual;
    size_t size = 0;
    int rc;

    rc = read_image_file(image_path, &expected, &size);
    if (rc) {
        return rc;
    }

    printf("Verifying %zu bytes at SPA=0x%012llx\n", size, (unsigned long long)load_spa);

    actual = malloc(size ? size : 1);
    if (!actual) {
        free(expected);
        return -ENOMEM;
    }
    rc = read_bytes(fd, load_spa, actual, size);
    if (rc) {
        fprintf(stderr, "read back from SPA 0x%012llx during verify failed: %s\n",
                (unsigned long long)load_spa, strerror(-rc));
        goto out;
    }

    for (size_t off = 0; off < size; off++) {
        if (actual[off] != expected[off]) {
            size_t word_off = off & ~(size_t)3;
            uint32_t exp_word = 0;
            uint32_t act_word = 0;

            for (size_t i = 0; i < 4 && word_off + i < size; i++) {
                exp_word |= (uint32_t)expected[word_off + i] << (8 * i);
                act_word |= (uint32_t)actual[word_off + i] << (8 * i);
            }
            fprintf(stderr,
                    "verify mismatch at SPA 0x%012llx (offset %zu): expected 0x%08x got 0x%08x\n",
                    (unsigned long long)(load_spa + word_off), word_off, exp_word, act_word);
            rc = -EIO;
            goto out;
        }
    }
    printf("Image verify passed\n");

out:
    free(actual);
    free(expected);
    return rc;
}

static int verify_image_in_smc(int fd, const char *image_path)
{
    return verify_image_at_spa(fd, image_path, local_addr_to_spa(KER_SMC_BL1_RESET_VECTOR));
}

static int poll_scratch_eq(int fd, uint64_t spa, uint32_t expected)
{
    uint32_t val = 0;
    int rc;
    uint32_t elapsed_us = 0;

    printf("Polling SPA=0x%012llx == 0x%08x...\n", (unsigned long long)spa, expected);
    for (;;) {
        rc = read32_ioctl(fd, spa, &val);
        if (rc) {
            fprintf(stderr, "read SPA 0x%012llx failed: %s\n",
                    (unsigned long long)spa, strerror(-rc));
            return rc;
        }
        if (val == expected) {
            printf("  -> 0x%08x\n", val);
            return 0;
        }
        usleep(1000000);
        elapsed_us += 1000000;
        //if (elapsed_us >= BUNDLE_POLL_TIMEOUT_US) {
        //    fprintf(stderr, "timeout: SPA 0x%012llx expected 0x%08x, got 0x%08x\n",
        //            (unsigned long long)spa, expected, val);
        //    return -ETIMEDOUT;
        //}
    }
}

static int poll_scratch_bit(int fd, uint64_t spa, uint32_t mask)
{
    uint32_t val = 0;
    int rc;
    uint32_t elapsed_us = 0;

    printf("Polling SPA=0x%012llx & 0x%08x...\n", (unsigned long long)spa, mask);
    for (;;) {
        rc = read32_ioctl(fd, spa, &val);
        if (rc) {
            fprintf(stderr, "read SPA 0x%012llx failed: %s\n",
                    (unsigned long long)spa, strerror(-rc));
            return rc;
        }
        if ((val & mask) == mask) {
            printf("  -> 0x%08x\n", val);
            return 0;
        }
        usleep(1000000);
        elapsed_us += 1000000;
        //if (elapsed_us >= BUNDLE_POLL_TIMEOUT_US) {
        //    fprintf(stderr, "timeout: SPA 0x%012llx mask 0x%08x, got 0x%08x\n",
        //            (unsigned long long)spa, mask, val);
        //    return -ETIMEDOUT;
        //}
    }
}

/*
 * Fake a BUN1 being present in SRAM loaded by SEP BL0
 */
static int write_bun1_to_staging(int fd)
{
    int rc;
    uint64_t staging_spa = local_addr_to_spa(KER_SMC_BL1_RESET_VECTOR);

    uint32_t hdr_words = (BUNDLE_MANIFEST_SIZE + BUNDLE_TOC_HDR_SIZE + 2u * BUNDLE_TOC_ENTRY_SIZE) / 4;
    uint32_t payload_len = BUNDLE_TOC_HDR_SIZE + 2u * BUNDLE_TOC_ENTRY_SIZE;

    printf("Staging BUN1 at SPA=0x%012llx: manifest+toc+entries=%u bytes\n",
           (unsigned long long)staging_spa,
           BUNDLE_MANIFEST_SIZE + BUNDLE_TOC_HDR_SIZE + 3u * BUNDLE_TOC_ENTRY_SIZE);

    /* Zero the header region so unset fields don't contain stale values */
    rc = zero_words(fd, staging_spa, hdr_words * 4u);
    if (rc) {
        fprintf(stderr, "zero staging header failed: %s\n", strerror(-rc));
        return rc;
    }
    uint64_t toc_spa = staging_spa + BUNDLE_MANIFEST_SIZE;

    /* Manifest: only payload_offset (int64 at +1160) is read by the BL0p5 loader */
    rc = write32_ioctl(fd, staging_spa + BUNDLE_MANIFEST_PAYLOAD_OFF_OFF, BUNDLE_MANIFEST_SIZE);
    if (rc) return rc;

    /* TOC header */
    rc = write32_ioctl(fd, toc_spa + 0, BUNDLE_TOC_ID); /* toc_identifier */
    if (rc) return rc;

    rc = write32_ioctl(fd, toc_spa + 4, BUNDLE_TOC_VERSION_MAJOR); /* major=1, minor=0 */
    if (rc) return rc;

    rc = write32_ioctl(fd, toc_spa + 8, payload_len); /* payload_length lo */
    if (rc) return rc;

    /* payload_length hi = 0 (already zeroed) */
    rc = write32_ioctl(fd, toc_spa + 16, 3u); /* image_count = 3 */
    if (rc) return rc;

    /*The rest doesn't really matter maybe...*/
    return 0;
}

/* One image described by a bundle TOC entry. */
struct bundle_img {
    uint32_t toc_index;    /* TOC slot; each slot must be used at most once */
    uint64_t type;         /* FW_BUNDLE_IMG_TYPE_* */
    const char *path;      /* host file to stage */
    uint64_t size;
    uint64_t load_addr;    /* core-local; 0 = leave the entry field zero */
    uint64_t entry_point;  /* core-local; 0 = leave the entry field zero */
    uint64_t offset;       /* payload-relative data offset, set by bundle_layout() */
};

#define BUNDLE_IMG_TYPE_BL1 (((uint64_t)BUNDLE_TOC_IMG_TYPE_BL1_HI << 32) | BUNDLE_TOC_IMG_TYPE_BL1_LO)
#define BUNDLE_IMG_TYPE_MIS (((uint64_t)BUNDLE_TOC_IMG_TYPE_MIS_HI << 32) | BUNDLE_TOC_IMG_TYPE_MIS_LO)

static uint64_t bundle_data_start(uint32_t entry_count)
{
    return BUNDLE_TOC_HDR_SIZE + (uint64_t)entry_count * BUNDLE_TOC_ENTRY_SIZE;
}

static uint32_t bundle_entry_count(const struct bundle_img *imgs, size_t n)
{
    uint32_t count = 0;

    for (size_t i = 0; i < n; i++) {
        if (imgs[i].toc_index + 1u > count) {
            count = imgs[i].toc_index + 1u;
        }
    }
    return count;
}

/*
 * Assign payload-relative data offsets in array order, starting right after the
 * TOC table. Each image starts on an `align` boundary. Returns the payload length.
 */
static uint64_t bundle_layout(struct bundle_img *imgs, size_t n, uint32_t entry_count,
                              uint64_t align)
{
    uint64_t off = bundle_data_start(entry_count);

    for (size_t i = 0; i < n; i++) {
        off = (off + align - 1) & ~(align - 1);
        imgs[i].offset = off;
        off += imgs[i].size;
    }
    return off;
}

/* Write a 64-bit value as two little-endian 32-bit words at spa. */
static int write_u64_pair(int fd, uint64_t spa, uint64_t value)
{
    int rc = write32_ioctl(fd, spa, (uint32_t)value);

    if (rc) return rc;
    return write32_ioctl(fd, spa + 4, (uint32_t)(value >> 32));
}

/*
 * Write manifest + TOC + entries + image data for one bundle.
 * The manifest sits at the BL1 reset vector (local); the TOC sits payload_rel bytes
 * past it. The bundle must end below max_end_local (local address).
 */
static int write_bundle(int fd, uint64_t payload_rel, struct bundle_img *imgs, size_t n,
                        uint64_t align, uint64_t max_end_local)
{
    uint64_t staging_spa = local_addr_to_spa(KER_SMC_BL1_RESET_VECTOR);
    uint32_t entry_count = bundle_entry_count(imgs, n);
    uint64_t payload_len;
    uint64_t payload_spa;
    int rc;

    payload_len = bundle_layout(imgs, n, entry_count, align);
    if (KER_SMC_BL1_RESET_VECTOR + payload_rel + payload_len > max_end_local) {
        fprintf(stderr, "bundle (%llu bytes at 0x%08llx) overruns limit 0x%08llx\n",
                (unsigned long long)payload_len,
                (unsigned long long)KER_SMC_BL1_RESET_VECTOR,
                (unsigned long long)max_end_local);
        return -ENOSPC;
    }

    payload_spa = staging_spa + payload_rel;
    printf("Staging bundle at SPA=0x%012llx: %u TOC entries, payload=%llu bytes\n",
           (unsigned long long)payload_spa, entry_count, (unsigned long long)payload_len);

    /* Clear manifest + TOC table so unused slots read as empty */
    rc = zero_words(fd, staging_spa, payload_rel + bundle_data_start(entry_count));
    if (rc) {
        fprintf(stderr, "zero staging header failed: %s\n", strerror(-rc));
        return rc;
    }

    rc = write_u64_pair(fd, staging_spa + BUNDLE_MANIFEST_PAYLOAD_OFF_OFF, payload_rel);
    if (rc) return rc;

    rc = write32_ioctl(fd, payload_spa + 0, BUNDLE_TOC_ID);
    if (rc) return rc;
    rc = write32_ioctl(fd, payload_spa + 4, BUNDLE_TOC_VERSION_MAJOR);
    if (rc) return rc;
    rc = write_u64_pair(fd, payload_spa + 8, payload_len);
    if (rc) return rc;
    rc = write_u64_pair(fd, payload_spa + 16, entry_count);
    if (rc) return rc;

    for (size_t i = 0; i < n; i++) {
        uint64_t e = payload_spa + BUNDLE_TOC_HDR_SIZE +
                     (uint64_t)imgs[i].toc_index * BUNDLE_TOC_ENTRY_SIZE;

        rc = write_u64_pair(fd, e + 0, imgs[i].type);
        if (rc) return rc;
        rc = write_u64_pair(fd, e + 8, imgs[i].offset);
        if (rc) return rc;
        rc = write_u64_pair(fd, e + 16, imgs[i].size);
        if (rc) return rc;
        if (imgs[i].load_addr) {
            rc = write_u64_pair(fd, e + 32, imgs[i].load_addr);
            if (rc) return rc;
        }
        if (imgs[i].entry_point) {
            rc = write_u64_pair(fd, e + 40, imgs[i].entry_point);
            if (rc) return rc;
        }
    }

    for (size_t i = 0; i < n; i++) {
        rc = load_image_to_spa(fd, imgs[i].path, payload_spa + imgs[i].offset);
        if (rc) return rc;
    }
    return 0;
}

/*
 * BUN2 (read by BL0P5): manifest at the BL1 reset vector, TOC right after it.
 * Must stay below BL0P5's load address, which BL0P5 is still executing from, and
 * below K BL1's load address, where BL0P5 copies K BL1 out of it.
 */
static int write_bun2_to_staging(int fd, struct bundle_img *imgs, size_t n, uint64_t kbl1_load)
{
    uint64_t limit = kbl1_load < KER_SMC_BL0P5_LOAD_ADDR ? kbl1_load : KER_SMC_BL0P5_LOAD_ADDR;

    return write_bundle(fd, BUNDLE_MANIFEST_SIZE, imgs, n, 4, limit);
}

/*
 * BUN3 (read by K-BL1). The K-MIS image is linked at KER_SMC_KMIS_LOAD_ADDR and is
 * jumped to in place, so it must be the first image (TOC index 0) and the TOC has to
 * end exactly where it starts. Must stay below BL1, which is still executing.
 */
static int write_mis_bundle_to_staging(int fd, struct bundle_img *imgs, size_t n,
                                       uint64_t kbl1_load)
{
    uint32_t entry_count = bundle_entry_count(imgs, n);
    uint64_t payload_rel;

    if (n == 0 || imgs[0].toc_index != 0) {
        fprintf(stderr, "BUN3: K-MIS must be TOC index 0\n");
        return -EINVAL;
    }

    payload_rel = KER_SMC_KMIS_LOAD_ADDR - KER_SMC_BL1_RESET_VECTOR - bundle_data_start(entry_count);
    printf("K-MIS placed at local=0x%08llx\n", (unsigned long long)KER_SMC_KMIS_LOAD_ADDR);
    return write_bundle(fd, payload_rel, imgs, n, 8, kbl1_load);
}

static int stat_image(const char *path, const char *what, uint64_t *size)
{
    struct stat st;

    if (stat(path, &st) < 0 || !S_ISREG(st.st_mode)) {
        fprintf(stderr, "cannot stat %s image %s: %s\n", what, path, strerror(errno));
        return -errno;
    }
    *size = (uint64_t)st.st_size;
    return 0;
}

/*
 * Where a Zephyr BL1 loads and starts. zephyr.bin is the image's loadable segments from
 * the lowest load address on, so it loads at the lowest PT_LOAD physical address with
 * file data and starts at e_entry, both read from the zephyr.elf next to it.
 */
static int image_load_info(const char *bin_path, const char *what, uint64_t *load_addr,
                           uint64_t *entry_point)
{
    static const char bin_name[] = "zephyr.bin";
    size_t len = strlen(bin_path);
    char elf_path[PATH_MAX];
    uint64_t lowest = UINT64_MAX;
    Elf64_Ehdr eh;
    FILE *f;
    int rc = -EINVAL;

    if (len < sizeof(bin_name) - 1 || len >= sizeof(elf_path) ||
        strcmp(bin_path + len - (sizeof(bin_name) - 1), bin_name)) {
        fprintf(stderr, "%s image %s is not a zephyr.bin; cannot find its ELF\n", what, bin_path);
        return -EINVAL;
    }
    memcpy(elf_path, bin_path, len - 3);
    memcpy(elf_path + len - 3, "elf", 4);

    f = fopen(elf_path, "rb");
    if (!f) {
        rc = -errno;
        fprintf(stderr, "cannot open %s ELF %s: %s\n", what, elf_path, strerror(errno));
        return rc;
    }
    if (fread(&eh, sizeof(eh), 1, f) != 1 || memcmp(eh.e_ident, ELFMAG, SELFMAG) ||
        eh.e_ident[EI_CLASS] != ELFCLASS64 || eh.e_ident[EI_DATA] != ELFDATA2LSB ||
        eh.e_machine != EM_RISCV || eh.e_phentsize != sizeof(Elf64_Phdr)) {
        fprintf(stderr, "%s: not a little-endian RV64 ELF\n", elf_path);
        goto out;
    }
    for (unsigned int i = 0; i < eh.e_phnum; i++) {
        Elf64_Phdr ph;

        if (fseek(f, (long)(eh.e_phoff + (uint64_t)i * sizeof(ph)), SEEK_SET) != 0 ||
            fread(&ph, sizeof(ph), 1, f) != 1) {
            fprintf(stderr, "%s: truncated program headers\n", elf_path);
            goto out;
        }
        if (ph.p_type == PT_LOAD && ph.p_filesz != 0 && ph.p_paddr < lowest) {
            lowest = ph.p_paddr;
        }
    }
    if (lowest == UINT64_MAX || eh.e_entry < lowest) {
        fprintf(stderr, "%s: no loadable segment at or below entry 0x%llx\n", elf_path,
                (unsigned long long)eh.e_entry);
        goto out;
    }
    *load_addr = lowest;
    *entry_point = eh.e_entry;
    printf("%s: load 0x%08llx, entry 0x%08llx\n", what, (unsigned long long)lowest,
           (unsigned long long)eh.e_entry);
    rc = 0;
out:
    fclose(f);
    return rc;
}

/* The GDDR image for the Mimir slot: at most its size, starting with its magic */
static int check_gddr_image(const char *path, uint64_t *size)
{
    const char *what = "GDDR image";
    uint8_t m[4];
    uint32_t magic;
    FILE *f;
    int rc = stat_image(path, what, size);

    if (rc) return rc;
    if (*size < sizeof(m) || *size > GDDR_IMAGE_MAX_SIZE) {
        fprintf(stderr, "%s %s is %llu bytes; the Mimir slot holds %u\n", what, path,
                (unsigned long long)*size, GDDR_IMAGE_MAX_SIZE);
        return -EINVAL;
    }
    f = fopen(path, "rb");
    if (!f) {
        rc = -errno;
        fprintf(stderr, "cannot open %s %s: %s\n", what, path, strerror(errno));
        return rc;
    }
    rc = fread(m, sizeof(m), 1, f) == 1 ? 0 : -EIO;
    fclose(f);
    if (rc) return rc;
    magic = (uint32_t)m[0] | (uint32_t)m[1] << 8 | (uint32_t)m[2] << 16 | (uint32_t)m[3] << 24;
    if (magic != GDDR_IMAGE_MAGIC) {
        fprintf(stderr, "%s %s: magic 0x%08x, expected 0x%08x\n", what, path, magic,
                GDDR_IMAGE_MAGIC);
        return -EINVAL;
    }
    return 0;
}

/* 1 if <sysbuild>/<image>/zephyr/.config sets <option>=y, else 0 */
static int sysbuild_image_has_option(const char *sysbuild_dir, const char *image_name,
                                     const char *option)
{
    char path[PATH_MAX];
    char line[512];
    size_t opt_len = strlen(option);
    int found = 0;
    FILE *f;

    if (snprintf(path, sizeof(path), "%s/%s/zephyr/.config", sysbuild_dir, image_name) >=
        (int)sizeof(path)) {
        return 0;
    }
    f = fopen(path, "r");
    if (!f) {
        return 0;
    }
    while (!found && fgets(line, sizeof(line), f)) {
        found = !strncmp(line, option, opt_len) && !strcmp(line + opt_len, "=y\n");
    }
    fclose(f);
    return found;
}

/*
 * Boot blop5 with the sysbuild images. mbl1/mmis are the Mimir images. qbl1/qmis are
 * the Quasar images and are staged alongside them when non-NULL (qsr1a1, qsr3a2).
 * k1bl1/k1mis are the secondary Keraunos (k1) images, staged when non-NULL (qsr3a2); k0's
 * BL1 loads them onto k1.
 */
static int do_blop5_boot(int fd, const char *blop5_path, const char *bl1_path,
                         const char *mbl1_path, const char *d2d_path, const char *kmis_path,
                         const char *mmis_path, const char *qbl1_path, const char *qmis_path,
                         const char *k1bl1_path, const char *k1mis_path,
                         const char *gddr_image_path, int skip_bl0p5_load)
{
    int rc;
    uint32_t val;
    uint64_t bl1_size, mbl1_size, d2d_size, kmis_size, mmis_size, qbl1_size = 0, qmis_size = 0;
    uint64_t k1bl1_size = 0, k1mis_size = 0, gddr_image_size = 0;
    uint64_t bl1_load, bl1_entry, mbl1_load, mbl1_entry;
    uint64_t qbl1_load = 0, qbl1_entry = 0, k1bl1_load = 0, k1bl1_entry = 0;
    struct bundle_img bun2[6];
    struct bundle_img bun3[4];
    size_t bun2_n = 0;
    size_t bun3_n = 0;

    if ((rc = stat_image(bl1_path, "BL1", &bl1_size)) ||
        (rc = stat_image(mbl1_path, "mbl1", &mbl1_size)) ||
        (rc = stat_image(d2d_path, "d2d", &d2d_size)) ||
        (rc = stat_image(kmis_path, "kmis", &kmis_size)) ||
        (rc = stat_image(mmis_path, "mmis", &mmis_size))) {
        return rc;
    }
    if (qbl1_path && (rc = stat_image(qbl1_path, "qbl1", &qbl1_size))) {
        return rc;
    }
    if (qmis_path && (rc = stat_image(qmis_path, "qmis", &qmis_size))) {
        return rc;
    }
    if (k1bl1_path && (rc = stat_image(k1bl1_path, "k1bl1", &k1bl1_size))) {
        return rc;
    }
    if (k1mis_path && (rc = stat_image(k1mis_path, "k1mis", &k1mis_size))) {
        return rc;
    }
    if (gddr_image_path && (rc = check_gddr_image(gddr_image_path, &gddr_image_size))) {
        return rc;
    }
    if ((rc = image_load_info(bl1_path, "BL1", &bl1_load, &bl1_entry)) ||
        (rc = image_load_info(mbl1_path, "mbl1", &mbl1_load, &mbl1_entry))) {
        return rc;
    }
    if (qbl1_path && (rc = image_load_info(qbl1_path, "qbl1", &qbl1_load, &qbl1_entry))) {
        return rc;
    }
    if (k1bl1_path && (rc = image_load_info(k1bl1_path, "k1bl1", &k1bl1_load, &k1bl1_entry))) {
        return rc;
    }

    /* BUN2 slots: 0 = K BL1, 1 = Mimir BL1, 2 = D2D, 3 = GDDR image, 4 = Quasar BL1, 5 = K1 BL1 */
    bun2[bun2_n++] = (struct bundle_img){
        .toc_index = 0, .type = BUNDLE_IMG_TYPE_BL1, .path = bl1_path, .size = bl1_size,
        .load_addr = bl1_load, .entry_point = bl1_entry,
    };
    bun2[bun2_n++] = (struct bundle_img){
        .toc_index = 1, .type = BUNDLE_IMG_TYPE_BL1, .path = mbl1_path, .size = mbl1_size,
        .load_addr = mbl1_load, .entry_point = mbl1_entry,
    };
    bun2[bun2_n++] = (struct bundle_img){
        .toc_index = 2, .type = BUNDLE_IMG_TYPE_BL1, .path = d2d_path, .size = d2d_size,
    };
    if (gddr_image_path) {
        /* Data, not code: K BL1 copies it to each Mimir's GDDR image area, so no load/entry */
        bun2[bun2_n++] = (struct bundle_img){
            .toc_index = BUN2_GDDR_IMAGE_TOC_INDEX, .type = BUNDLE_IMG_TYPE_BL1,
            .path = gddr_image_path, .size = gddr_image_size,
        };
    }
    if (qbl1_path) {
        bun2[bun2_n++] = (struct bundle_img){
            .toc_index = BUN2_QUASAR_BL1_TOC_INDEX, .type = BUNDLE_IMG_TYPE_BL1,
            .path = qbl1_path, .size = qbl1_size,
            .load_addr = qbl1_load, .entry_point = qbl1_entry,
        };
    }
    if (k1bl1_path) {
        bun2[bun2_n++] = (struct bundle_img){
            .toc_index = BUN2_K1_BL1_TOC_INDEX, .type = BUNDLE_IMG_TYPE_BL1,
            .path = k1bl1_path, .size = k1bl1_size,
            .load_addr = k1bl1_load, .entry_point = k1bl1_entry,
        };
    }

    /* BUN3 slots: 0 = K MIS (must be first), 1 = Mimir MIS, 2 = Quasar MIS, 3 = K1 MIS */
    bun3[bun3_n++] = (struct bundle_img){
        .toc_index = 0, .type = BUNDLE_IMG_TYPE_MIS, .path = kmis_path, .size = kmis_size,
        .load_addr = KER_SMC_KMIS_LOAD_ADDR, .entry_point = KER_SMC_KMIS_LOAD_ADDR,
    };
    bun3[bun3_n++] = (struct bundle_img){
        .toc_index = 1, .type = BUNDLE_IMG_TYPE_MIS, .path = mmis_path, .size = mmis_size,
        .load_addr = KER_SMC_KMIS_LOAD_ADDR, .entry_point = KER_SMC_KMIS_LOAD_ADDR,
    };
    if (qmis_path) {
        bun3[bun3_n++] = (struct bundle_img){
            .toc_index = BUN3_QUASAR_MIS_TOC_INDEX, .type = BUNDLE_IMG_TYPE_MIS,
            .path = qmis_path, .size = qmis_size,
            .load_addr = KER_SMC_KMIS_LOAD_ADDR, .entry_point = KER_SMC_KMIS_LOAD_ADDR,
        };
    }
    if (k1mis_path) {
        bun3[bun3_n++] = (struct bundle_img){
            .toc_index = BUN3_K1_MIS_TOC_INDEX, .type = BUNDLE_IMG_TYPE_MIS,
            .path = k1mis_path, .size = k1mis_size,
            .load_addr = KER_SMC_KMIS_LOAD_ADDR, .entry_point = KER_SMC_KMIS_LOAD_ADDR,
        };
    }

    if (skip_bl0p5_load) {
        printf("Skipping BL0P5 load; assuming it is already running\n");
        goto wait_for_bundle_ready;
    }

    pause_step("K: hold in reset, boot BL0 to init SEP-safe region");
    /* Hold the core in reset */
    rc = set_reset_state(fd, 0u);
    if (rc) return rc;

    /* Aim the reset vector at BL0. This lets it setup up the SEP-safe region */
    rc = set_reset_vector(fd, KER_SMC_BL0_RESET_VECTOR);
    if (rc) return rc;

    /* Release reset; BL0 boots and initialises sep safe region*/
    rc = set_reset_state(fd, 1u);
    if (rc) return rc;

    /* SEP-BL0 (?) Wait for SEP-SRAM init */
    rc = poll_scratch_bit(fd, local_addr_to_spa(KER_SMC_SCRATCH_SMC_STATUS_TO_SEP),
                          SMC_SEP_STATUS_SRAM_INIT);

    rc = set_reset_state(fd, 0u);
    if (rc) return rc;

    pause_step("K: load BUN1 and BL0P5");
    /* Load BUN1 to its stage */
    rc = write_bun1_to_staging(fd);
    if (rc) return rc;

    /* Load BL0P5 to its execute location */
    rc = load_image_to_spa(fd, blop5_path, local_addr_to_spa(KER_SMC_BL0P5_LOAD_ADDR));
    if (rc) return rc;

    rc = verify_image_at_spa(fd, blop5_path, local_addr_to_spa(KER_SMC_BL0P5_LOAD_ADDR));
    if (rc) return rc;

    pause_step("K: release reset into BL0P5");
    /* Aim the reset vector at BL0P5 */
    rc = set_reset_vector(fd, KER_SMC_BL0P5_LOAD_ADDR);
    if (rc) return rc;

    /* Release reset; BL0P5 boots and initialises the bun2 loader */
    rc = set_reset_state(fd, 1u);
    if (rc) return rc;

wait_for_bundle_ready:
    /* B) Wait for BL0P5 to signal it is ready to receive a bundle */
    printf("Waiting for BL0P5 bundle-ready signal...\n");
    rc = poll_scratch_eq(fd, local_addr_to_spa(KER_HOST_BOOT_STATE_LOCAL),
                         HOST_BOOT_STATE_WAIT_FOR_BUNDLE);
    if (rc) return rc;

    pause_step("stage BUN2 bundle");
    /* C+D) Write bundle manifest, TOC entries, and images into the staging area */
    rc = write_bun2_to_staging(fd, bun2, bun2_n, bl1_load);
    if (rc) return rc;

    /* Signal that the bundle is staged */
    rc = write32_ioctl(fd, local_addr_to_spa(KER_HOST_BOOT_STATE_LOCAL),
                       HOST_BOOT_STATE_BUNDLE_STAGED);
    if (rc) return rc;

    /* E) Wait for the bun2 loader to request validation */
    printf("Waiting for bun2 loader validation request...\n");
    rc = poll_scratch_bit(fd, local_addr_to_spa(KER_BUNDLE_VALIDATION_LOCAL),
                          BUNDLE_READY_FOR_VALIDATION_BIT);
    if (rc) return rc;

    pause_step("confirm BUN2 validation");
    /* F) Confirm the bundle is valid */
    rc = read32_ioctl(fd, local_addr_to_spa(KER_BUNDLE_VALIDATION_LOCAL), &val);
    if (rc) return rc;
    rc = write32_ioctl(fd, local_addr_to_spa(KER_BUNDLE_VALIDATION_LOCAL),
                       val | BUNDLE_VALIDATED_BIT);
    if (rc) return rc;

    /* K-MIS signals that it is ready for the next host bundle handshake. */
    printf("Waiting for K-MIS bundle-ready signal...\n");
    rc = poll_scratch_eq(fd, local_addr_to_spa(KER_HOST_BOOT_STATE_LOCAL),
                         HOST_BOOT_STATE_WAIT_FOR_BUNDLE);
    if (rc) return rc;

    pause_step("stage BUN3 (MIS) bundle");
    /* BUN2 is consumed; reuse its staging area for the BUN3 MIS bundle. */
    rc = write_mis_bundle_to_staging(fd, bun3, bun3_n, bl1_load);
    if (rc) return rc;

    rc = write32_ioctl(fd, local_addr_to_spa(KER_HOST_BOOT_STATE_LOCAL),
                       HOST_BOOT_STATE_BUNDLE_STAGED);
    if (rc) return rc;

    printf("Waiting for BUN3 validation request...\n");
    rc = poll_scratch_bit(fd, local_addr_to_spa(KER_BUNDLE_VALIDATION_LOCAL),
                          BUNDLE_READY_FOR_VALIDATION_BIT);
    if (rc) return rc;

    pause_step("confirm BUN3 validation");
    rc = read32_ioctl(fd, local_addr_to_spa(KER_BUNDLE_VALIDATION_LOCAL), &val);
    if (rc) return rc;
    rc = write32_ioctl(fd, local_addr_to_spa(KER_BUNDLE_VALIDATION_LOCAL),
                       val | BUNDLE_VALIDATED_BIT);
    if (rc) return rc;

    printf("Handshake complete; MIS at should now be executing\n");

    return dump_post_reset_registers(fd);
}

/*
 * BL0 pre-boot for the sysbuild flow: wipe each chiplet's SRAM and park it
 * before K. The set of chiplets depends on the topology. K is always last.
 */
static int do_sysbuild_bl0_boot(int fd, enum topology topo)
{
    static const uint64_t mmk_bases[] = {
        KER_SPA_BASE_M0, KER_SPA_BASE_M1, KER_SPA_BASE_K,
    };
    static const uint64_t qsr1a1_bases[] = {
        KER_SPA_BASE_M0, KER_SPA_BASE_M1, KER_SPA_BASE_M2, KER_SPA_BASE_M3,
        KER_SPA_BASE_Q0, KER_SPA_BASE_K,
    };
    /* K1 is parked in BL0 like the other remotes; K (k0) boots it later. */
    static const uint64_t qsr3a2_bases[] = {
        KER_SPA_BASE_M0, KER_SPA_BASE_M1, KER_SPA_BASE_M2, KER_SPA_BASE_M3,
        KER_SPA_BASE_M4, KER_SPA_BASE_M5, KER_SPA_BASE_Q0, KER_SPA_BASE_Q1,
        KER_SPA_BASE_Q2, KER_SPA_BASE_K1, KER_SPA_BASE_K,
    };
    const uint64_t *bases = mmk_bases;
    size_t count = sizeof(mmk_bases) / sizeof(mmk_bases[0]);
    int rc;

    if (topo == TOPO_QSR1A1) {
        bases = qsr1a1_bases;
        count = sizeof(qsr1a1_bases) / sizeof(qsr1a1_bases[0]);
    } else if (topo == TOPO_QSR3A2) {
        bases = qsr3a2_bases;
        count = sizeof(qsr3a2_bases) / sizeof(qsr3a2_bases[0]);
    }

    pause_step("hold every core in reset");
    /* Hold every core before any D2D tile drops, so no running firmware uses a link as it goes down. */
    for (size_t i = 0; i < count; i++) {
        g_spa_base = bases[i];
        rc = set_reset_state(fd, 0u);
        if (rc) {
            return rc;
        }
    }
    pause_step("BL0 pre-boot of each chiplet (reset peripherals/D2D, wipe SRAM, park in BL0)");
    for (size_t i = 0; i < count; i++) {
        g_spa_base = bases[i];
        rc = do_bl0_boot(fd);
        if (rc) {
            return rc;
        }
    }
    return 0;
}

static char *make_image_path(const char *build_dir)
{
    size_t len = strlen(build_dir) + sizeof("/zephyr/zephyr.bin");
    char *path = malloc(len);

    if (!path) {
        fprintf(stderr, "out of memory\n");
        return NULL;
    }
    snprintf(path, len, "%s/zephyr/zephyr.bin", build_dir);
    return path;
}

static char *make_image_path_from_sysbuild(const char *sysbuild_dir, const char *image_name)
{
    const char *suffix = "/zephyr/zephyr.bin";
    size_t len = strlen(sysbuild_dir) + 1 + strlen(image_name) + strlen(suffix) + 1;
    char *path = malloc(len);

    if (!path) {
        fprintf(stderr, "out of memory\n");
        return NULL;
    }
    snprintf(path, len, "%s/%s%s", sysbuild_dir, image_name, suffix);
    return path;
}

static char *make_d2d_image_path_from_sysbuild(const char *sysbuild_dir)
{
    const char *suffix = "/grendel-sival-sdk/grendel_sival_sdk/firmware/libs/chip_init/d2d_fw/d2d_fw.bin";
    size_t len = strlen(sysbuild_dir) + 1 + strlen("bl1_keraunos") + strlen(suffix) + 1;
    char *path = malloc(len);

    if (!path) {
        fprintf(stderr, "out of memory\n");
        return NULL;
    }
    snprintf(path, len, "%s/%s%s", sysbuild_dir, "bl1_keraunos", suffix);

    /* The Sival SDK is now extracted into a shared cache (see cmake/sival_sdk.cmake)
     * rather than the build dir, so fall back to the newest cached copy. */
    if (access(path, R_OK) != 0) {
        const char *rel = "/grendel_sival_sdk/firmware/libs/chip_init/d2d_fw/d2d_fw.bin";
        const char *env = getenv("TT_SIVAL_SDK_CACHE");
        const char *home = getenv("HOME");
        char cache[PATH_MAX];
        char best[PATH_MAX] = "";
        time_t best_mtime = 0;
        DIR *dir;
        struct dirent *de;

        if (env) {
            snprintf(cache, sizeof(cache), "%s", env);
        } else if (home) {
            /* Under sudo, HOME is root's; use the invoking user's cache. */
            const char *sudo_user = getenv("SUDO_USER");
            struct passwd *pw = sudo_user ? getpwnam(sudo_user) : NULL;

            snprintf(cache, sizeof(cache), "%s/.cache/tt-sival-sdk",
                     pw ? pw->pw_dir : home);
        } else {
            return path;
        }

        dir = opendir(cache);
        if (!dir) {
            return path;
        }
        while ((de = readdir(dir)) != NULL) {
            char cand[PATH_MAX];
            struct stat st;

            if (de->d_name[0] == '.') {
                continue;
            }
            if (snprintf(cand, sizeof(cand), "%s/%s%s", cache, de->d_name, rel) >= (int)sizeof(cand)) {
                continue;
            }
            if (stat(cand, &st) == 0 && S_ISREG(st.st_mode) && st.st_mtime >= best_mtime) {
                best_mtime = st.st_mtime;
                snprintf(best, sizeof(best), "%s", cand);
            }
        }
        closedir(dir);

        if (best[0]) {
            char *resolved = strdup(best);
            if (resolved) {
                free(path);
                path = resolved;
            }
        }
    }
    return path;
}

int main(int argc, char **argv)
{
    char dev_path[64];
    long reset_state = -1;
    long dev_id = 0;
    char *endptr = NULL;
    char *image_path = NULL;
    char *blop5_path = NULL;
    char *mbl1_path = NULL;
    char *d2d_path = NULL;
    char *kmis_path = NULL;
    char *mmis_path = NULL;
    char *qbl1_path = NULL;
    char *qmis_path = NULL;
    char *k1bl1_path = NULL;
    char *k1mis_path = NULL;
    char *gddr_image_path = NULL;
    char *sysbuild_path = NULL;
    char *topology_arg = NULL;
    enum topology topology = TOPO_NONE;
    int image_mode = 0;
    int blop5_mode = 0;
    int verify = 0;
    int scratch = 0;
    int bl0_mode = 0;
    int direct_sysbuild_mode = 0;
    int skip_bl0p5_load = 0;
    char *reset_vector_arg = NULL;
    uint64_t custom_reset_vector = 0;
    int have_custom_reset_vector = 0;
    int fd;
    int rc;

    /* Pre-scan: extract --topology <mmk|qsr1a1|qsr3a2> or --topology=<mmk|qsr1a1|qsr3a2> from anywhere */
    for (int topo_i = 1; topo_i < argc; topo_i++) {
        if (!strncmp(argv[topo_i], "--topology=", sizeof("--topology=") - 1)) {
            topology_arg = argv[topo_i] + sizeof("--topology=") - 1;
            for (int topo_j = topo_i; topo_j < argc - 1; topo_j++) {
                argv[topo_j] = argv[topo_j + 1];
            }
            argc -= 1;
            break;
        }
        if (!strcmp(argv[topo_i], "--topology")) {
            if (topo_i + 1 >= argc) {
                fprintf(stderr, "--topology requires a value (mmk or qsr1a1)\n");
                usage(argv[0]);
                return 2;
            }
            topology_arg = argv[topo_i + 1];
            for (int topo_j = topo_i; topo_j < argc - 2; topo_j++) {
                argv[topo_j] = argv[topo_j + 2];
            }
            argc -= 2;
            break;
        }
    }

    /* --bl0 with no chiplet: park every chiplet of the topology in BL0, as the --sysbuild flow does first. */
    if (argc >= 2 && argc <= 3 && !strcmp(argv[1], "--bl0")) {
        char smbios_topology[32];

        if (argc == 3) {
            dev_id = strtol(argv[2], &endptr, 0);
            if (*argv[2] == '\0' || *endptr != '\0' || dev_id < 0) {
                fprintf(stderr, "Invalid device_id '%s'\n", argv[2]);
                return 2;
            }
        }
        if (topology_arg == NULL) {
            if (topology_from_smbios(smbios_topology, sizeof(smbios_topology))) {
                fprintf(stderr, "--bl0 with no chiplet needs --topology outside a ttsim VM\n");
                usage(argv[0]);
                return 2;
            }
            topology_arg = smbios_topology;
            printf("Topology %s (from SMBIOS)\n", topology_arg);
        }
        if (parse_topology_arg(topology_arg, &topology)) {
            fprintf(stderr, "Invalid topology '%s'. Expected mmk, qsr1a1 or qsr3a2.\n", topology_arg);
            return 2;
        }
        snprintf(dev_path, sizeof(dev_path), "/dev/tenstorrent/%ld", dev_id);
        fd = open_tt_dev(dev_path, KERAUNOS_PCI_DEVICE_ID);
        if (fd < 0) {
            fprintf(stderr, "open %s failed: %s\n", dev_path, strerror(-fd));
            return 1;
        }
        rc = do_sysbuild_bl0_boot(fd, topology);
        close(fd);
        return rc ? 1 : 0;
    }

    if (argc < 3) {
        usage(argv[0]);
        return 2;
    }

    direct_sysbuild_mode = !strcmp(argv[1], "--sysbuild");
    if (direct_sysbuild_mode) {
        blop5_mode = 1;
    } else {
        rc = parse_mode_arg(argv[1]);
    }
    if (!direct_sysbuild_mode && rc) {
        fprintf(stderr, "Invalid mode '%s'. Expected 'k', 'm0', 'm1', 'm2', 'm3' or 'q0'.\n", argv[1]);
        usage(argv[0]);
        return 2;
    }

    /* Pre-scan: extract --blop5 before mode-specific argument parsing */
    for (int blop5_i = 2; blop5_i < argc; blop5_i++) {
        if (!strcmp(argv[blop5_i], "--blop5")) {
            blop5_mode = 1;
            for (int blop5_j = blop5_i; blop5_j < argc - 1; blop5_j++) {
                argv[blop5_j] = argv[blop5_j + 1];
            }
            argc -= 1;
            break;
        }
    }

    for (int pause_i = 1; pause_i < argc; pause_i++) {
        if (!strcmp(argv[pause_i], "--pause")) {
            g_pause = 1;
            for (int pause_j = pause_i; pause_j < argc - 1; pause_j++) {
                argv[pause_j] = argv[pause_j + 1];
            }
            argc -= 1;
            break;
        }
    }

    for (int skip_i = 1; skip_i < argc; skip_i++) {
        if (!strcmp(argv[skip_i], "--skip-bl0p5-load")) {
            skip_bl0p5_load = 1;
            for (int skip_j = skip_i; skip_j < argc - 1; skip_j++) {
                argv[skip_j] = argv[skip_j + 1];
            }
            argc -= 1;
            break;
        }
    }

    /* Pre-scan: extract --gddr-image <file> */
    for (int gp_i = 1; gp_i < argc; gp_i++) {
        if (!strcmp(argv[gp_i], "--gddr-image")) {
            if (gp_i + 1 >= argc) {
                fprintf(stderr, "--gddr-image requires a file argument\n");
                usage(argv[0]);
                return 2;
            }
            gddr_image_path = argv[gp_i + 1];
            for (int gp_j = gp_i; gp_j < argc - 2; gp_j++) {
                argv[gp_j] = argv[gp_j + 2];
            }
            argc -= 2;
            break;
        }
    }

    /* Pre-scan: extract --sysbuild <path> before mode-specific argument parsing */
    for (int sysbuild_i = direct_sysbuild_mode ? 1 : 2; sysbuild_i < argc; sysbuild_i++) {
        if (!strcmp(argv[sysbuild_i], "--sysbuild")) {
            if (sysbuild_i + 1 >= argc) {
                fprintf(stderr, "--sysbuild requires a path argument\n");
                usage(argv[0]);
                return 2;
            }
            sysbuild_path = argv[sysbuild_i + 1];
            for (int sysbuild_j = sysbuild_i; sysbuild_j < argc - 2; sysbuild_j++) {
                argv[sysbuild_j] = argv[sysbuild_j + 2];
            }
            argc -= 2;
            break;
        }
    }

    /* Pre-scan: extract -r <hex_addr> before mode-specific argument parsing (only valid with -i/--kbl1) */
    for (int rv_i = 2; rv_i < argc; rv_i++) {
        if (!strcmp(argv[rv_i], "-r")) {
            if (rv_i + 1 >= argc) {
                fprintf(stderr, "-r requires a hex address argument\n");
                usage(argv[0]);
                return 2;
            }
            reset_vector_arg = argv[rv_i + 1];
            for (int rv_j = rv_i; rv_j < argc - 2; rv_j++) {
                argv[rv_j] = argv[rv_j + 2];
            }
            argc -= 2;
            break;
        }
    }

    if ((!direct_sysbuild_mode && argc < 2) || argc > 4) {
        usage(argv[0]);
        return 2;
    }

    if (blop5_mode) {
        image_mode = 1;
        int first_device_arg = direct_sysbuild_mode ? 1 : 2;
        int expected_argc = direct_sysbuild_mode ? 1 : 2;
        if (argc != expected_argc && argc != expected_argc + 1) {
            usage(argv[0]);
            return 2;
        }
        if (argc == expected_argc + 1) {
            endptr = NULL;
            dev_id = strtol(argv[first_device_arg], &endptr, 0);
            if (endptr == argv[first_device_arg] || *endptr != '\0' || dev_id < 0 || dev_id > 255) {
                fprintf(stderr, "Invalid device_id: %s\n", argv[first_device_arg]);
                return 2;
            }
        }
    } else if (!strcmp(argv[2], "--bl0")) {
        bl0_mode = 1;
        if (argc != 3 && argc != 4) {
            usage(argv[0]);
            return 2;
        }
        if (argc == 4) {
            endptr = NULL;
            dev_id = strtol(argv[3], &endptr, 0);
            if (endptr == argv[3] || *endptr != '\0' || dev_id < 0 || dev_id > 255) {
                fprintf(stderr, "Invalid device_id: %s\n", argv[3]);
                return 2;
            }
        }
    } else if (!strcmp(argv[2], "--kbl1") ||
               (!blop5_mode && !strcmp(argv[2], "-i"))) {
        image_mode = 1;
        if (argc != 4 && argc != 5) {
            usage(argv[0]);
            return 2;
        }
        image_path = argv[3];
        if (argc == 5) {
            endptr = NULL;
            dev_id = strtol(argv[4], &endptr, 0);
            if (endptr == argv[4] || *endptr != '\0' || dev_id < 0 || dev_id > 255) {
                fprintf(stderr, "Invalid device_id: %s\n", argv[4]);
                return 2;
            }
        }
    } else if (!strcmp(argv[2], "-i") && blop5_mode) {
        fprintf(stderr, "-i is not valid with --blop5; use --kbl1 <kbl1_build_dir>\n");
        usage(argv[0]);
        return 2;
    } else if (!strcmp(argv[2], "-v")) {
        verify = 1;
        if (argc != 4 && argc != 5) {
            usage(argv[0]);
            return 2;
        }
        image_path = argv[3];
        if (argc == 5) {
            endptr = NULL;
            dev_id = strtol(argv[4], &endptr, 0);
            if (endptr == argv[4] || *endptr != '\0' || dev_id < 0 || dev_id > 255)
            {
                fprintf(stderr, "Invalid device_id: %s\n", argv[4]);
                return 2;
            }
        }
    } else if (!strcmp(argv[2], "-s")) {
        scratch = 1;
    } else {
        if (argc != 3 && argc != 4) {
            usage(argv[0]);
            return 2;
        }
        reset_state = strtol(argv[2], &endptr, 0);
        if (endptr == argv[2] || *endptr != '\0' || (reset_state != 0 && reset_state != 1)) {
            fprintf(stderr, "Invalid reset state: %s\n", argv[2]);
            usage(argv[0]);
            return 2;
        }
        if (argc == 4) {
            endptr = NULL;
            dev_id = strtol(argv[3], &endptr, 0);
            if (endptr == argv[3] || *endptr != '\0' || dev_id < 0 || dev_id > 255) {
                fprintf(stderr, "Invalid device_id: %s\n", argv[3]);
                return 2;
            }
        }
    }

    if (skip_bl0p5_load && !blop5_mode) {
        fprintf(stderr, "--skip-bl0p5-load is only valid with --sysbuild\n");
        usage(argv[0]);
        return 2;
    }

    if (blop5_mode && !sysbuild_path) {
        fprintf(stderr, "--blop5 requires --sysbuild <sysbuild_dir>\n");
        usage(argv[0]);
        return 2;
    }

    if (gddr_image_path && !blop5_mode) {
        fprintf(stderr, "--gddr-image is only valid with --sysbuild\n");
        usage(argv[0]);
        return 2;
    }

    if (sysbuild_path) {
        if (!topology_arg) {
            fprintf(stderr, "--sysbuild requires --topology <mmk|qsr1a1|qsr3a2>\n");
            usage(argv[0]);
            return 2;
        }
        if (parse_topology_arg(topology_arg, &topology)) {
            fprintf(stderr, "Invalid topology '%s'. Expected 'mmk', 'qsr1a1' or 'qsr3a2'.\n", topology_arg);
            usage(argv[0]);
            return 2;
        }
    } else if (topology_arg) {
        fprintf(stderr, "--topology is only valid with --sysbuild\n");
        usage(argv[0]);
        return 2;
    }

    if (reset_vector_arg) {
        if (!image_mode || blop5_mode) {
            fprintf(stderr, "-r <hex_addr> is only valid with -i/--kbl1\n");
            usage(argv[0]);
            return 2;
        }
        endptr = NULL;
        custom_reset_vector = strtoull(reset_vector_arg, &endptr, 16);
        if (endptr == reset_vector_arg || *endptr != '\0') {
            fprintf(stderr, "Invalid reset vector: %s\n", reset_vector_arg);
            return 2;
        }
        have_custom_reset_vector = 1;
    }

    if (image_path) {
        char *p = make_image_path(image_path);
        if (!p) return 1;
        image_path = p;
    }
    if (blop5_mode) {
        /* Mimir images are staged for both topologies; Quasar images are added for qsr1a1 */
        blop5_path = make_image_path_from_sysbuild(sysbuild_path, "bl0p5_keraunos");
        image_path = make_image_path_from_sysbuild(sysbuild_path, "bl1_keraunos");
        mbl1_path = make_image_path_from_sysbuild(sysbuild_path, "bl1_mimir");
        d2d_path = make_d2d_image_path_from_sysbuild(sysbuild_path);
        kmis_path = make_image_path_from_sysbuild(sysbuild_path, "mis");
        mmis_path = make_image_path_from_sysbuild(sysbuild_path, "mis_mimir");
        if (topology == TOPO_QSR1A1 || topology == TOPO_QSR3A2) {
            qbl1_path = make_image_path_from_sysbuild(sysbuild_path, "bl1_quasar");
            qmis_path = make_image_path_from_sysbuild(sysbuild_path, "mis_quasar");
            if (!qbl1_path || !qmis_path) {
                return 1;
            }
        }
        if (topology == TOPO_QSR3A2) {
            k1bl1_path = make_image_path_from_sysbuild(sysbuild_path, "bl1_keraunos_k1");
            k1mis_path = make_image_path_from_sysbuild(sysbuild_path, "mis_keraunos_k1");
            if (!k1bl1_path || !k1mis_path) {
                return 1;
            }
        }
        if (!blop5_path || !image_path || !mbl1_path || !d2d_path || !kmis_path || !mmis_path) {
            return 1;
        }
        /* A Mimir BL1 with the memc driver needs its GDDR image from K; one without has none */
        if (!gddr_image_path) {
            if (sysbuild_image_has_option(sysbuild_path, "bl1_mimir", "CONFIG_MEMC_TT_MIMIR")) {
                static char default_image[PATH_MAX];

                if (snprintf(default_image, sizeof(default_image),
                             "%s/bl1_mimir/zephyr/gddr_image.bin", sysbuild_path) >=
                    (int)sizeof(default_image)) {
                    fprintf(stderr, "sysbuild path too long\n");
                    return 1;
                }
                gddr_image_path = default_image;
            } else {
                printf("bl1_mimir has no memc driver; BUN2 GDDR image slot left empty\n");
            }
        }
    }

    /* Check every sysbuild image before touching hardware: the BL0 pre-boot resets chiplets */
    if (blop5_mode) {
        uint64_t sz;
        const struct { const char *path; const char *what; } imgs[] = {
            { blop5_path, "bl0p5" }, { image_path, "bl1" }, { mbl1_path, "mbl1" },
            { d2d_path, "d2d" }, { kmis_path, "kmis" }, { mmis_path, "mmis" },
            { qbl1_path, "qbl1" }, { qmis_path, "qmis" },
            { k1bl1_path, "k1bl1" }, { k1mis_path, "k1mis" },
        };
        const struct { const char *path; const char *what; } bl1s[] = {
            { image_path, "BL1" }, { mbl1_path, "mbl1" }, { qbl1_path, "qbl1" },
            { k1bl1_path, "k1bl1" },
        };
        uint64_t load, entry;

        for (size_t i = 0; i < sizeof(imgs) / sizeof(imgs[0]); i++) {
            if (imgs[i].path && (rc = stat_image(imgs[i].path, imgs[i].what, &sz)) != 0) {
                return 1;
            }
        }
        for (size_t i = 0; i < sizeof(bl1s) / sizeof(bl1s[0]); i++) {
            if (bl1s[i].path &&
                (rc = image_load_info(bl1s[i].path, bl1s[i].what, &load, &entry)) != 0) {
                return 1;
            }
        }
        if (gddr_image_path && check_gddr_image(gddr_image_path, &sz) != 0) {
            return 1;
        }
    }

    snprintf(dev_path, sizeof(dev_path), "/dev/tenstorrent/%ld", dev_id);
    fd = open_tt_dev(dev_path, KERAUNOS_PCI_DEVICE_ID);
    if (fd < 0) {
        fprintf(stderr, "open %s failed: %s\n", dev_path, strerror(-fd));
        return 1;
    }

    if (direct_sysbuild_mode) {
        if (!skip_bl0p5_load) {
            rc = do_sysbuild_bl0_boot(fd, topology);
            if (rc) {
                close(fd);
                return 1;
            }
        }

        g_spa_base = KER_SPA_BASE_K;
        rc = do_blop5_boot(fd, blop5_path, image_path, mbl1_path, d2d_path,
                   kmis_path, mmis_path, qbl1_path, qmis_path, k1bl1_path, k1mis_path,
                               gddr_image_path, skip_bl0p5_load);
        if (rc) {
            close(fd);
            return 1;
        }
    } else if (image_mode) {
        if (blop5_mode) {
            rc = do_blop5_boot(fd, blop5_path, image_path, mbl1_path, d2d_path,
                               kmis_path, mmis_path, qbl1_path, qmis_path, k1bl1_path, k1mis_path,
                               gddr_image_path, skip_bl0p5_load);
            if (rc) {
                close(fd);
                return 1;
            }
        } else {
            uint64_t effective_vector = have_custom_reset_vector ? custom_reset_vector
                                                                  : KER_SMC_BL1_RESET_VECTOR;

            rc = set_reset_state(fd, 0u);
            if (rc) {
                close(fd);
                return 1;
            }

            rc = load_image_to_spa(fd, image_path, local_addr_to_spa(effective_vector));
            if (rc) {
                close(fd);
                return 1;
            }

            rc = verify_image_at_spa(fd, image_path, local_addr_to_spa(effective_vector));
            if (rc) {
                close(fd);
                return 1;
            }

            rc = set_reset_vector(fd, effective_vector);
            if (rc) {
                close(fd);
                return 1;
            }

            rc = set_reset_state(fd, 1u);
            if (rc) {
                close(fd);
                return 1;
            }

            rc = dump_post_reset_registers(fd);
            if (rc) {
                close(fd);
                return 1;
            }
        }
    } else if (bl0_mode) {
        rc = do_bl0_boot(fd);
        if (rc) {
            close(fd);
            return 1;
        }
    } else if (verify) {
        rc = verify_image_in_smc(fd, image_path);
        if (rc)
        {
            close(fd);
            return 1;
        }
    } else if (scratch) {
        rc = dump_post_reset_registers(fd);
        if (rc)
        {
            close(fd);
            return 1;
        }
    } else {
        rc = set_reset_state(fd, (uint32_t)reset_state);
        if (rc) {
            close(fd);
            return 1;
        }

        if (reset_state == 1) {
            rc = dump_post_reset_registers(fd);
            if (rc) {
                close(fd);
                return 1;
            }
        }
    }

    close(fd);
    return 0;
}
