/*
 * MM6108 firmware + BCF boot test (see mm_fwboot.h). Boot sequence and register addresses follow the facts of Morse
 * Micro's morse_driver (digital reset, ELF segment load, .fw_info TLVs, BCF at the address it names, AON / CLK_CTRL /
 * MSI trigger, host table pointer in the manifest register). The firmware ELF and BCF ELF are linked into flash by
 * mm_fw_blob.S (MM_FW_EMBEDDED); they are parsed in place.
 */
#include "mm_fwboot.h"
#include "radio.h"
#include "tx_api.h"
#include <string.h>

#define MS_TO_TICKS(ms)  ((ULONG)(((ms) * TX_TIMER_TICKS_PER_SECOND) / 1000UL))

#define MM_REG_CHIP_ID          0x10054D20UL
#define MM_REG_DIGITAL_RESET    0x10054050UL
#define MM_REG_CLK_CTRL         0x1005406CUL
#define MM_REG_BOOT_ADDR        0x10054020UL
#define MM_REG_MANIFEST_PTR     0x10054D40UL
#define MM_REG_AON_0            0x10058094UL
#define MM_REG_AON_1            0x10058098UL
#define MM_REG_AON_LATCH        0x1005807CUL
#define MM_REG_MSI              0x02000000UL
#define MM_REG_TEST_WR          0x10054108UL    /* returns the bit-reversed value at TEST_RD */
#define MM_REG_TEST_RD          0x1005410CUL

#define MM_RESET_KEY            0xDEADUL
#define MM_CLK_CTRL_EARLY       0xE5UL
#define MM_CLK_CTRL_BOOT        0xEFUL
#define MM_HOST_TABLE_MAGIC     0xDEADBEEFUL
#define MM_RESET_WAIT_MS        400U
#define MM_BOOT_POLL_MS         500U
#define MM_BOOT_POLL_STEP_MS    5U

#define PT_LOAD                 1U
#define FWINFO_TLV_BCF_ADDR     1U
#define FWINFO_TLV_BCF_MAX      3U
#define FWINFO_DEFAULT_BCF_MAX  2048U
#define SEG_CODE_LIMIT          0x80000000UL    /* IMEM / ROM below, DMEM at and above */
#define SEG_RODMEM_ADDR         0x00150000UL
#define VERIFY_CHUNK            4096U
#define BCF_BUF_SIZE            2048U

#define HS_REG_ITERS            1000U
#define HS_MAX_CONSEC_FAIL      10U
#define HS_BULK_ITERS           10U
#define HS_BULK_MAX_CONSEC_FAIL 3U
#define RUN_CHECK_ITERS         100U
#define RUN_CHECK_MAX_CONSEC    10U

#define NR MM_FWBOOT_NOT_READ

/* Initial values of g_mm_fwboot: one definition for the static initialiser and the per-run reset. */
#define MM_FWBOOT_INIT { \
    .magic = MM_FWBOOT_MAGIC, \
    .done = 0, .embedded = 0, .step = 0, .fail_step = 0, .booted = 0, \
    .fail_err = NR, .fail_addr = NR, .post_reset_chip_id = NR, \
    .seg_count = NR, .seg_bytes = NR, .load_us = NR, \
    .seg_addr = { [0 ... MM_FWBOOT_MAX_SEGS - 1U] = NR }, .seg_len = { [0 ... MM_FWBOOT_MAX_SEGS - 1U] = NR }, \
    .verify_fail_count = NR, .verify_first_bad_addr = NR, .verify_us = NR, \
    .bcf_addr = NR, .bcf_max = NR, .bcf_len = NR, .entry = NR, \
    .boot_ms = NR, .host_table_ptr = NR, .host_magic = NR, \
    .fw_version = NR, .fw_major = NR, .fw_minor = NR, .fw_patch = NR, .fw_flags = NR, \
    .hs_clk_hz = NR, .hs_reg_rd_ok = NR, .hs_reg_rd_fail = NR, .hs_reg_wr_ok = NR, .hs_reg_wr_fail = NR, \
    .hs_rd_verify_fail = NR, .hs_bulk_wr_ok = NR, .hs_bulk_wr_fail = NR, .hs_bulk_wr_verify_fail = NR, \
    .hs_after_magic = NR, .hs_after_chip_id = NR, .hs_final_point = NR, \
    .cfg_gpio_speed = NR, .cfg_negedge = NR, .clkcr = NR, .hs_clkcr = NR, \
    .load_point = NR, .load_clk_hz = NR, .run_point = NR, .run_clk_hz = NR, .run_check_fail = NR, .run_final_point = NR, \
}

static const struct mm_fwboot mm_fwboot_init = MM_FWBOOT_INIT;

volatile struct mm_fwboot g_mm_fwboot = MM_FWBOOT_INIT;

#define S g_mm_fwboot

#ifdef MM_FW_EMBEDDED

extern const uint8_t mm_fw_start[], mm_fw_end[];
extern const uint8_t mm_bcf_start[], mm_bcf_end[];

struct seg {
    uint32_t paddr;
    uint32_t off;       /* file offset of the segment data */
    uint32_t fsz;       /* p_filesz (unpadded) */
};

static struct seg segs[MM_FWBOOT_MAX_SEGS];
static uint32_t seg_n;

static uint8_t chunk_buf[VERIFY_CHUNK] __attribute__((aligned(4)));
static uint32_t bcf_buf[BCF_BUF_SIZE / 4U];
static uint32_t tail_buf;

/* ---- little-endian ELF32 access, bounds-checked against the blob ---- */

static uint32_t rd16(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int elf_valid(const uint8_t *e, uint32_t size)
{
    return size >= 52U && e[0] == 0x7FU && e[1] == 'E' && e[2] == 'L' && e[3] == 'F' &&
           e[4] == 1U /* ELFCLASS32 */ && e[5] == 1U /* little endian */;
}

/* Find section `name`; 0 found (off/len within the blob), -1 not found or malformed. addr may be NULL. */
static int elf_section(const uint8_t *e, uint32_t size, const char *name, uint32_t *off, uint32_t *len,
                       uint32_t *addr)
{
    uint32_t shoff = rd32(e + 32), shentsize = rd16(e + 46), shnum = rd16(e + 48), shstrndx = rd16(e + 50);
    uint32_t stroff, strsize;

    if (shoff == 0U || shentsize < 40U || shstrndx >= shnum || shoff + shnum * shentsize > size) {
        return -1;
    }
    stroff = rd32(e + shoff + shstrndx * shentsize + 16U);
    strsize = rd32(e + shoff + shstrndx * shentsize + 20U);
    if (stroff > size || strsize > size - stroff) {
        return -1;
    }
    for (uint32_t i = 0; i < shnum; i++) {
        const uint8_t *sh = e + shoff + i * shentsize;
        uint32_t n = rd32(sh), o = rd32(sh + 16), l = rd32(sh + 20);
        size_t k = 0;

        if (n >= strsize) {
            continue;
        }
        while (name[k] != '\0' && n + k < strsize && e[stroff + n + k] == (uint8_t)name[k]) {
            k++;
        }
        if (name[k] != '\0' || n + k >= strsize || e[stroff + n + k] != 0U) {
            continue;
        }
        if (o > size || l > size - o) {
            return -1;
        }
        *off = o;
        *len = l;
        if (addr != NULL) {
            *addr = rd32(sh + 12);
        }
        return 0;
    }
    return -1;
}

static int fail(uint32_t step, uint32_t addr)
{
    S.fail_step = step;
    S.fail_err = radio_sdio_error();
    S.fail_addr = addr;
    return -1;
}

static uint32_t cyc_to_us(uint32_t cyc)
{
    return cyc / (SystemCoreClock / 1000000U);
}

static uint32_t pad4(uint32_t n)
{
    return (n + 3U) & ~3U;
}

/* ---- segment write / compare ---- */

static int seg_write(const struct seg *s)
{
    const uint8_t *src = mm_fw_start + s->off;
    uint32_t body = s->fsz & ~3U, rem = s->fsz & 3U;

    if (body != 0U && mm_bulk_write(s->paddr, src, body) != 0) {
        return -1;
    }
    if (rem != 0U) {
        tail_buf = 0xFFFFFFFFUL;
        memcpy(&tail_buf, src + body, rem);
        if (mm_bulk_write(s->paddr + body, &tail_buf, 4U) != 0) {
            return -1;
        }
    }
    return 0;
}

/* Read the segment back in 4 KB chunks and compare with flash (padding 0xFF). Returns failing chunks. */
static uint32_t seg_compare(const struct seg *s, uint32_t *first_bad)
{
    const uint8_t *src = mm_fw_start + s->off;
    uint32_t padded = pad4(s->fsz), bad = 0;

    for (uint32_t o = 0; o < padded; o += VERIFY_CHUNK) {
        uint32_t n = (padded - o < VERIFY_CHUNK) ? (padded - o) : VERIFY_CHUNK;
        uint32_t at = NR;

        if (mm_bulk_read(s->paddr + o, chunk_buf, n) != 0) {
            at = s->paddr + o;
        } else {
            for (uint32_t k = 0; k < n; k++) {
                uint8_t exp = (o + k < s->fsz) ? src[o + k] : 0xFFU;

                if (chunk_buf[k] != exp) {
                    at = s->paddr + o + k;
                    break;
                }
            }
        }
        if (at != NR) {
            bad++;
            if (*first_bad == NR) {
                *first_bad = at;
            }
        }
    }
    return bad;
}

/* ---- boot steps ---- */

static int step_reset(void)
{
    uint32_t id;

    S.step = MM_FWBOOT_STEP_RESET;
    if (mm_reg32_write(MM_REG_DIGITAL_RESET, MM_RESET_KEY) != 0) {
        return fail(MM_FWBOOT_STEP_RESET, MM_REG_DIGITAL_RESET);
    }
    tx_thread_sleep(MS_TO_TICKS(MM_RESET_WAIT_MS));
    radio_window_invalidate();      /* the SDIO window registers reset with the chip */
    if (mm_reg32_write(MM_REG_CLK_CTRL, MM_CLK_CTRL_EARLY) != 0) {
        return fail(MM_FWBOOT_STEP_RESET, MM_REG_CLK_CTRL);
    }
    if (mm_reg32_read(MM_REG_CHIP_ID, &id) != 0) {
        return fail(MM_FWBOOT_STEP_RESET, MM_REG_CHIP_ID);
    }
    S.post_reset_chip_id = id;
    if (id != g_radio_status.chip_id_4bit) {
        return fail(MM_FWBOOT_STEP_RESET, MM_REG_CHIP_ID);
    }
    return 0;
}

static int step_load(uint32_t size)
{
    uint32_t phoff = rd32(mm_fw_start + 28), phentsize = rd16(mm_fw_start + 42), phnum = rd16(mm_fw_start + 44);
    uint32_t t0;

    S.step = MM_FWBOOT_STEP_LOAD;
    if (phentsize < 32U || phoff + phnum * phentsize > size) {
        return fail(MM_FWBOOT_STEP_LOAD, phoff);
    }
    S.seg_count = 0;
    S.seg_bytes = 0;
    seg_n = 0;
    t0 = DWT->CYCCNT;
    for (uint32_t i = 0; i < phnum; i++) {
        const uint8_t *ph = mm_fw_start + phoff + i * phentsize;
        uint32_t off = rd32(ph + 4), paddr = rd32(ph + 12), filesz = rd32(ph + 16), memsz = rd32(ph + 20);

        if (rd32(ph) != PT_LOAD || memsz == 0U || filesz == 0U || off == 0U || off >= size ||
            filesz >= size - off || paddr == 0x400000UL || paddr == 0xC00000UL) {
            continue;
        }
        if (seg_n >= MM_FWBOOT_MAX_SEGS || (off & 3U) != 0U || (paddr & 3U) != 0U) {
            return fail(MM_FWBOOT_STEP_LOAD, paddr);
        }
        segs[seg_n] = (struct seg){ .paddr = paddr, .off = off, .fsz = filesz };
        if (seg_write(&segs[seg_n]) != 0) {
            return fail(MM_FWBOOT_STEP_LOAD, paddr);
        }
        S.seg_addr[seg_n] = paddr;
        S.seg_len[seg_n] = pad4(filesz);
        S.seg_bytes += pad4(filesz);
        seg_n++;
        S.seg_count = seg_n;
    }
    S.load_us = cyc_to_us(DWT->CYCCNT - t0);
    return (seg_n == 0U) ? fail(MM_FWBOOT_STEP_LOAD, 0) : 0;
}

static int step_verify(void)
{
    uint32_t bad = 0, first_bad = NR, t0;

    S.step = MM_FWBOOT_STEP_VERIFY;
    t0 = DWT->CYCCNT;
    for (uint32_t i = 0; i < seg_n; i++) {
        bad += seg_compare(&segs[i], &first_bad);
    }
    S.verify_us = cyc_to_us(DWT->CYCCNT - t0);
    S.verify_fail_count = bad;
    S.verify_first_bad_addr = first_bad;
    return (bad != 0U) ? fail(MM_FWBOOT_STEP_VERIFY, first_bad) : 0;
}

static int step_fwinfo(uint32_t size)
{
    uint32_t off, len, bcf_addr = 0, bcf_max = FWINFO_DEFAULT_BCF_MAX;

    S.step = MM_FWBOOT_STEP_FWINFO;
    if (elf_section(mm_fw_start, size, ".fw_info", &off, &len, NULL) != 0) {
        return fail(MM_FWBOOT_STEP_FWINFO, 0);
    }
    for (uint32_t p = 0; p + 4U <= len;) {
        const uint8_t *tlv = mm_fw_start + off + p;
        uint32_t type = rd16(tlv), l = rd16(tlv + 2);

        if (p + 4U + l > len) {
            break;
        }
        if (type == FWINFO_TLV_BCF_ADDR && l >= 4U) {
            bcf_addr = rd32(tlv + 4);
        } else if (type == FWINFO_TLV_BCF_MAX && l >= 4U) {
            bcf_max = rd32(tlv + 4);
        }
        p += 4U + l;
    }
    S.bcf_addr = bcf_addr;
    S.bcf_max = bcf_max;
    return (bcf_addr == 0U || (bcf_addr & 3U) != 0U) ? fail(MM_FWBOOT_STEP_FWINFO, bcf_addr) : 0;
}

/* Copy up to n-1 bytes of a section's text into a zeroed word array (GDB x/s). */
static void copy_text(const char *name, uint32_t size, volatile uint32_t *dst, uint32_t dst_bytes)
{
    uint32_t off, len;
    uint8_t tmp[32] = { 0 };

    memset((void *)dst, 0, dst_bytes);
    if (elf_section(mm_bcf_start, size, name, &off, &len, NULL) == 0) {
        if (len > dst_bytes - 1U) {
            len = dst_bytes - 1U;
        }
        memcpy(tmp, mm_bcf_start + off, len);
        memcpy((void *)dst, tmp, dst_bytes);
    }
}

static int step_bcf(void)
{
    uint32_t size = (uint32_t)(mm_bcf_end - mm_bcf_start);
    uint32_t bc_off, bc_len, rd_off, rd_len, total;

    S.step = MM_FWBOOT_STEP_BCF;
    if (!elf_valid(mm_bcf_start, size) ||
        elf_section(mm_bcf_start, size, ".board_config", &bc_off, &bc_len, NULL) != 0 ||
        elf_section(mm_bcf_start, size, ".regdom_US", &rd_off, &rd_len, NULL) != 0) {
        return fail(MM_FWBOOT_STEP_BCF, 0);
    }
    total = pad4(bc_len) + pad4(rd_len);
    S.bcf_len = total;
    if (total > S.bcf_max || total > sizeof(bcf_buf)) {
        return fail(MM_FWBOOT_STEP_BCF, total);
    }
    memset(bcf_buf, 0xFF, sizeof(bcf_buf));
    memcpy(bcf_buf, mm_bcf_start + bc_off, bc_len);
    memcpy((uint8_t *)bcf_buf + pad4(bc_len), mm_bcf_start + rd_off, rd_len);
    copy_text(".build_ver", size, S.bcf_build_ver, sizeof(S.bcf_build_ver));
    copy_text(".board_desc", size, S.bcf_board_desc, sizeof(S.bcf_board_desc));
    return (total == 0U || mm_bulk_write(S.bcf_addr, bcf_buf, total) != 0) ? fail(MM_FWBOOT_STEP_BCF, S.bcf_addr) : 0;
}

static int step_trigger(void)
{
    uint32_t v;

    S.step = MM_FWBOOT_STEP_TRIGGER;
    if (mm_reg32_write(MM_REG_AON_0, 0) != 0) {
        return fail(MM_FWBOOT_STEP_TRIGGER, MM_REG_AON_0);
    }
    if (mm_reg32_write(MM_REG_AON_1, 0) != 0) {
        return fail(MM_FWBOOT_STEP_TRIGGER, MM_REG_AON_1);
    }
    if (mm_reg32_read(MM_REG_AON_LATCH, &v) != 0) {
        return fail(MM_FWBOOT_STEP_TRIGGER, MM_REG_AON_LATCH);
    }
    if (mm_reg32_write(MM_REG_AON_LATCH, v & ~1UL) != 0) {
        return fail(MM_FWBOOT_STEP_TRIGGER, MM_REG_AON_LATCH);
    }
    tx_thread_sleep(MS_TO_TICKS(5));
    if (mm_reg32_write(MM_REG_AON_LATCH, v | 1UL) != 0) {
        return fail(MM_FWBOOT_STEP_TRIGGER, MM_REG_AON_LATCH);
    }
    tx_thread_sleep(MS_TO_TICKS(5));
    if (mm_reg32_write(MM_REG_AON_LATCH, v & ~1UL) != 0) {
        return fail(MM_FWBOOT_STEP_TRIGGER, MM_REG_AON_LATCH);
    }
    tx_thread_sleep(MS_TO_TICKS(5));
    if (mm_reg32_write(MM_REG_CLK_CTRL, MM_CLK_CTRL_BOOT) != 0) {
        return fail(MM_FWBOOT_STEP_TRIGGER, MM_REG_CLK_CTRL);
    }
    if (mm_reg32_write(MM_REG_MSI, 1U) != 0) {      /* boots the firmware */
        return fail(MM_FWBOOT_STEP_TRIGGER, MM_REG_MSI);
    }
    tx_thread_sleep(MS_TO_TICKS(1));
    return 0;
}

static int step_poll(void)
{
    S.step = MM_FWBOOT_STEP_POLL;
    for (uint32_t ms = 0; ms <= MM_BOOT_POLL_MS; ms += MM_BOOT_POLL_STEP_MS) {
        uint32_t ptr;

        if (mm_reg32_read(MM_REG_MANIFEST_PTR, &ptr) != 0) {
            return fail(MM_FWBOOT_STEP_POLL, MM_REG_MANIFEST_PTR);
        }
        if (ptr != 0U) {
            S.host_table_ptr = ptr;
            S.boot_ms = ms;
            return 0;
        }
        tx_thread_sleep(MS_TO_TICKS(MM_BOOT_POLL_STEP_MS));
    }
    return fail(MM_FWBOOT_STEP_POLL, MM_REG_MANIFEST_PTR);
}

static int step_host_table(void)
{
    uint32_t ptr = S.host_table_ptr, magic, ver, flags;

    S.step = MM_FWBOOT_STEP_HOST_TABLE;
    if (mm_reg32_read(ptr, &magic) != 0) {
        return fail(MM_FWBOOT_STEP_HOST_TABLE, ptr);
    }
    S.host_magic = magic;
    if (mm_reg32_read(ptr + 4U, &ver) != 0) {
        return fail(MM_FWBOOT_STEP_HOST_TABLE, ptr + 4U);
    }
    S.fw_version = ver;
    S.fw_major = (ver >> 22) & 0x3FFU;
    S.fw_minor = (ver >> 10) & 0xFFFU;
    S.fw_patch = ver & 0x3FFU;
    if (mm_reg32_read(ptr + 12U, &flags) != 0) {
        return fail(MM_FWBOOT_STEP_HOST_TABLE, ptr + 12U);
    }
    S.fw_flags = flags;
    S.booted = (magic == MM_HOST_TABLE_MAGIC) ? 1U : 0U;
    return 0;
}

/*
 * Light link check at run_point: 100 chip ID reads, 100 register write + bit-reversed readback pairs, then the host
 * magic again. Any failure (or a failed switch) drops to point 1; the card may be wedged, so only record it.
 */
static void step_run_point(void)
{
    uint32_t id, magic, consec = 0;

    S.run_point = g_radio_cfg.run_point;
    S.run_check_fail = 0;
    if (radio_set_speed(S.run_point) != 0) {
        S.run_check_fail = 1;
        goto fallback;
    }
    S.run_clk_hz = radio_sdio_clk_hz();
    for (uint32_t i = 0; i < RUN_CHECK_ITERS && consec < RUN_CHECK_MAX_CONSEC; i++) {
        if (mm_reg32_read(MM_REG_CHIP_ID, &id) == 0 && id == S.post_reset_chip_id) {
            consec = 0;
        } else {
            S.run_check_fail++;
            consec++;
        }
    }
    for (uint32_t i = 0; i < RUN_CHECK_ITERS && consec < RUN_CHECK_MAX_CONSEC; i++) {
        uint32_t x = 0x9E3779B9UL * i, got;

        if (mm_reg32_write(MM_REG_TEST_WR, x) == 0 && mm_reg32_read(MM_REG_TEST_RD, &got) == 0 &&
            got == __RBIT(x)) {
            consec = 0;
        } else {
            S.run_check_fail++;
            consec++;
        }
    }
    if (mm_reg32_read(S.host_table_ptr, &magic) != 0 || magic != MM_HOST_TABLE_MAGIC) {
        S.run_check_fail++;
    }
fallback:
    if (S.run_check_fail == 0U) {
        S.run_final_point = S.run_point;
    } else {
        S.run_final_point = 1;
        (void)radio_set_speed(1);
    }
}

/* 50 MHz write test on the running chip. Only the test registers and the identical .mac_rodmem bytes are written. */
static void step_hs_test(void)
{
    uint32_t id, magic, ok = 1, consec, rd_verify = 0, first_bad = NR;
    const struct seg *rod = NULL;

    S.step = MM_FWBOOT_STEP_HS_TEST;
    S.cfg_gpio_speed = g_radio_cfg.gpio_speed;
    S.cfg_negedge = g_radio_cfg.negedge;
    S.clkcr = SDMMC1->CLKCR;
    if (radio_set_speed(2) != 0) {
        (void)fail(MM_FWBOOT_STEP_HS_TEST, 0);
        S.hs_final_point = 1;
        (void)radio_set_speed(1);
        return;
    }
    S.hs_clk_hz = radio_sdio_clk_hz();
    S.hs_clkcr = SDMMC1->CLKCR;

    /* a. chip ID reads */
    S.hs_reg_rd_ok = 0;
    S.hs_reg_rd_fail = 0;
    for (uint32_t i = 0; i < HS_REG_ITERS; i++) {
        if (mm_reg32_read(MM_REG_CHIP_ID, &id) == 0 && id == S.post_reset_chip_id) {
            S.hs_reg_rd_ok++;
        } else {
            S.hs_reg_rd_fail++;
        }
    }

    /* b. register write + bit-reversed readback */
    S.hs_reg_wr_ok = 0;
    S.hs_reg_wr_fail = 0;
    consec = 0;
    for (uint32_t i = 0; i < HS_REG_ITERS; i++) {
        uint32_t x = 0x9E3779B9UL * i, got;

        if (mm_reg32_write(MM_REG_TEST_WR, x) == 0 && mm_reg32_read(MM_REG_TEST_RD, &got) == 0 &&
            got == __RBIT(x)) {
            S.hs_reg_wr_ok++;
            consec = 0;
        } else {
            S.hs_reg_wr_fail++;
            if (++consec >= HS_MAX_CONSEC_FAIL) {
                break;
            }
        }
    }

    /* c. re-read the code segments (IMEM / ROM only: DMEM changes once the firmware runs) */
    for (uint32_t i = 0; i < seg_n; i++) {
        if (segs[i].paddr < SEG_CODE_LIMIT) {
            rd_verify += seg_compare(&segs[i], &first_bad);
        }
        if (segs[i].paddr == SEG_RODMEM_ADDR) {
            rod = &segs[i];
        }
    }
    S.hs_rd_verify_fail = rd_verify;

    /* d. rewrite .mac_rodmem with identical bytes, then compare */
    S.hs_bulk_wr_ok = 0;
    S.hs_bulk_wr_fail = 0;
    S.hs_bulk_wr_verify_fail = NR;
    if (rod != NULL) {
        uint32_t unused = NR;

        consec = 0;
        for (uint32_t i = 0; i < HS_BULK_ITERS; i++) {
            if (seg_write(rod) == 0) {
                S.hs_bulk_wr_ok++;
                consec = 0;
            } else {
                S.hs_bulk_wr_fail++;
                if (++consec >= HS_BULK_MAX_CONSEC_FAIL) {
                    break;
                }
            }
        }
        S.hs_bulk_wr_verify_fail = seg_compare(rod, &unused);
    }

    /* e. host table and chip ID still alive */
    if (mm_reg32_read(S.host_table_ptr, &magic) == 0) {
        S.hs_after_magic = magic;
    }
    if (mm_reg32_read(MM_REG_CHIP_ID, &id) == 0) {
        S.hs_after_chip_id = id;
    }

    ok = S.hs_reg_rd_fail == 0U && S.hs_reg_wr_fail == 0U && S.hs_reg_wr_ok == HS_REG_ITERS &&
         rd_verify == 0U && rod != NULL && S.hs_bulk_wr_fail == 0U && S.hs_bulk_wr_verify_fail == 0U &&
         S.hs_after_magic == MM_HOST_TABLE_MAGIC && S.hs_after_chip_id == S.post_reset_chip_id;
    if (ok) {
        S.hs_final_point = 2;
    } else {
        S.hs_final_point = 1;
        (void)radio_set_speed(1);
    }
}

void mm_fwboot_run(void)
{
    uint32_t fw_size = (uint32_t)(mm_fw_end - mm_fw_start);

    memcpy((void *)&g_mm_fwboot, &mm_fwboot_init, sizeof(g_mm_fwboot));
    S.embedded = 1;
    S.load_point = g_radio_cfg.load_point;
    if (radio_set_speed(S.load_point) != 0) {
        (void)fail(MM_FWBOOT_STEP_RESET, 0);
        goto out;
    }
    S.load_clk_hz = radio_sdio_clk_hz();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    if (!elf_valid(mm_fw_start, fw_size) || (((uintptr_t)mm_fw_start | (uintptr_t)mm_bcf_start) & 3U) != 0U) {
        (void)fail(MM_FWBOOT_STEP_LOAD, 0);
        goto out;
    }
    if (step_reset() != 0) {
        goto out;
    }
    S.step = MM_FWBOOT_STEP_MANIFEST;
    if (mm_reg32_write(MM_REG_MANIFEST_PTR, 0) != 0) {
        (void)fail(MM_FWBOOT_STEP_MANIFEST, MM_REG_MANIFEST_PTR);
        goto out;
    }
    if (step_load(fw_size) != 0 || step_verify() != 0 || step_fwinfo(fw_size) != 0 || step_bcf() != 0) {
        goto out;
    }
    S.step = MM_FWBOOT_STEP_ENTRY;
    S.entry = rd32(mm_fw_start + 24);
    if (S.entry != 0U && mm_reg32_write(MM_REG_BOOT_ADDR, S.entry) != 0) {
        (void)fail(MM_FWBOOT_STEP_ENTRY, MM_REG_BOOT_ADDR);
        goto out;
    }
    if (step_trigger() != 0 || step_poll() != 0 || step_host_table() != 0) {
        goto out;
    }
    if (S.booted != 0U) {
        step_run_point();
        if (S.run_check_fail == 0U && g_radio_cfg.fw_hs_test != 0U) {     /* heavy test only on a healthy link */
            step_hs_test();
        }
    }
    if (S.fail_step == 0U) {
        S.step = MM_FWBOOT_STEP_DONE;
    }
out:
    S.done = 1;
}

#else /* !MM_FW_EMBEDDED */

void mm_fwboot_run(void)
{
    memcpy((void *)&g_mm_fwboot, &mm_fwboot_init, sizeof(g_mm_fwboot));
    S.embedded = 0;
    S.fail_step = MM_FWBOOT_FAIL_NOT_EMBEDDED;
    S.done = 1;
}

#endif
