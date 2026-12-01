#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Exercise the driver's actual firmware helpers with ASan/UBSan.

Run with Python 3 and a C compiler (CC defaults to clang). Optional local
firmware checks use --firmware VARIANT:PATH, for example d21:/tmp/panel.bin.
Firmware is read in place and is never copied into the repository.
"""

import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / "drivers/input/touchscreen/apple_z2.c"
VARIANTS = {"generic": 0, "j172": 1, "j207": 2, "d11": 3, "d111": 4, "d21": 5}


def definition(source, name, kind="function"):
    if kind == "function":
        match = re.search(r"^static [^;{]*\b" + name + r"\([^;]*?\)\n\{", source, re.M)
    else:
        match = re.search(r"^" + kind + r" " + name + r"\s*\{", source, re.M)
    if not match:
        raise ValueError(f"Cannot find {name} in {DRIVER}")
    start = source.index("{", match.start())
    depth = 1
    end = start + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end] + (";" if kind != "function" else "")


STUBS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint16_t __le16;
typedef uint32_t __le32;
#define BIT(n) (1U << (n))
#define U16_MAX UINT16_MAX
#define U32_MAX UINT32_MAX
#define GFP_KERNEL 0
#define fallthrough __attribute__((fallthrough))
#define round_up(n, a) (((n) + (a) - 1) & ~((a) - 1))
#define ERR_PTR(e) ((void *)(intptr_t)(e))
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)
#define PTR_ERR(p) ((intptr_t)(p))
#define swap(a, b) do { u8 tmp = (a); (a) = (b); (b) = tmp; } while (0)
static void cleanup_free(void *p) { free(*(void **)p); }
#define __free(fn) __attribute__((cleanup(cleanup_free)))
#define no_free_ptr(p) ({ __typeof__(p) result = (p); (p) = NULL; result; })
#define kzalloc(n, flags) calloc(1, (n))
struct firmware { size_t size; const u8 *data; };
struct device { const u8 *calibration; int size; int error; };
struct spi_device { struct device dev; int irq; };
struct completion { unsigned int done; };
static unsigned int irq_depth = 1, irq_enables, irq_disables, slept_ms;
static unsigned long waited_timeout;
static struct completion *edge_on_enable;
static bool *booted_pointer, booted_at_enable;
#define dev_warn(...) ((void)0)
#define dev_dbg(...) ((void)0)
#define dev_info(...) ((void)0)
#define dev_err(...) ((void)0)
static void enable_irq(int irq) {
    (void)irq; assert(irq_depth == 1); irq_depth--; irq_enables++;
    booted_at_enable = booted_pointer && *booted_pointer;
    if (edge_on_enable) edge_on_enable->done++;
}
static void disable_irq(int irq) {
    (void)irq; assert(irq_depth == 0); irq_depth++; irq_disables++;
}
static void reinit_completion(struct completion *c) { c->done = 0; }
static unsigned long msecs_to_jiffies(unsigned long ms) { return ms; }
static unsigned long wait_for_completion_timeout(struct completion *c,
                                                  unsigned long timeout) {
    waited_timeout = timeout;
    if (!c->done) return 0;
    c->done--;
    return 1;
}
static void msleep(unsigned int ms) { slept_ms = ms; }
static u32 get_unaligned_le32(const void *p) {
    const u8 *b = p;
    return (u32)b[0] | (u32)b[1] << 8 | (u32)b[2] << 16 | (u32)b[3] << 24;
}
static void put_unaligned_be16(u16 n, void *p) {
    u8 *b = p; b[0] = n >> 8; b[1] = n;
}
static bool device_property_present(struct device *d, const char *p) {
    (void)p; return d->calibration != NULL;
}
static int device_property_count_u8(struct device *d, const char *p) {
    (void)p; return d->size;
}
static int device_property_read_u8_array(struct device *d, const char *p,
                                       u8 *out, int size) {
    (void)p;
    if (d->error) return d->error;
    memcpy(out, d->calibration, size);
    return 0;
}
"""


TESTS = r"""
static void le32(u8 *b, u32 n) {
    b[0] = n; b[1] = n >> 8; b[2] = n >> 16; b[3] = n >> 24;
}
static size_t record(u8 *b, u32 command, const u8 *data, size_t size) {
    le32(b, command); le32(b + 4, size);
    if (size) memcpy(b + 8, data, size);
    memset(b + 8 + size, 0, round_up(size, 4) - size);
    return 8 + round_up(size, 4);
}
static int validate(const struct apple_z2 *z2, const u8 *b, size_t size) {
    const struct firmware fw = { .size = size, .data = b };
    return apple_z2_validate_firmware(z2, &fw);
}
static void test_records(void) {
    u8 b[512] = {0}, config[44] = {0}, wait[4], init[] = {0x1a, 0xa1, 0x18, 0xe1};
    u8 blob[] = {0x1f, 0x01}, cal[12] = {0}, raw[16] = {0};
    struct apple_z2 z2 = { .variant = APPLE_Z2_VARIANT_D21 };
    struct apple_z2 generic = { .variant = APPLE_Z2_VARIANT_GENERIC };
    struct apple_z2_fw_record decoded;
    size_t n = 8, start, end;
    le32(b, APPLE_Z2_FW_MAGIC); le32(b + 4, APPLE_Z2_FW_VERSION_1);
    le32(config, 0x17f); le32(config + 4, 16); le32(config + 16, 1);
    le32(config + 20, 1); le32(config + 36, 500); le32(wait, 500);
    n += record(b + n, LOAD_COMMAND_SET_CONFIG, config, sizeof(config));
    n += record(b + n, LOAD_COMMAND_INIT_PAYLOAD, init, sizeof(init));
    start = n;
    n += record(b + n, LOAD_COMMAND_SEND_BLOB, blob, sizeof(blob));
    end = n;
    assert(validate(&z2, b, n) == -EINVAL); /* Missing readiness. */
    n += record(b + n, LOAD_COMMAND_WAIT_IRQ, wait, sizeof(wait));
    assert(validate(&z2, b, n) == 0);
    z2.firmware_settle_delay_ms = 50;
    assert(validate(&z2, b, n) == 0);
    for (size_t size = 0; size < n; size++)
        assert(validate(&z2, b, size) == -EINVAL);
    assert(validate(&z2, b, n + 1) == -EINVAL);
    le32(b + end + 8, 0); assert(validate(&z2, b, n) == -EINVAL);
    le32(b + end + 8, 5001); assert(validate(&z2, b, n) == -EINVAL);
    le32(b + end + 8, 500);
    le32(b + start, 99); assert(validate(&z2, b, n) == -EINVAL);
    le32(b + start, LOAD_COMMAND_SEND_BLOB);
    le32(b + start + 4, U32_MAX); assert(validate(&z2, b, n) == -EINVAL);
    le32(b + start + 4, 0); assert(validate(&z2, b, n) == -EINVAL);
    le32(b + start + 4, sizeof(blob));
    le32(b + 16 + 36, 5001); assert(validate(&z2, b, n) == -EINVAL);
    le32(b + 16 + 36, 500);
    le32(b + 16 + 16, 2); assert(validate(&z2, b, n) == -EINVAL);
    le32(b + 16 + 16, 1);
    le32(b + 16 + 8, U32_MAX);
    assert(validate(&z2, b, n) == -EINVAL);
    le32(b + 16 + 8, APPLE_Z2_MAX_FW_DELAY_MS * 1000U);
    assert(validate(&z2, b, n) == 0);
    le32(b + 16 + 8, 0);
    le32(b + 16 + 12, U32_MAX);
    assert(validate(&z2, b, n) == -EINVAL);
    le32(b + 16 + 12, APPLE_Z2_MAX_FW_DELAY_MS * 1000U);
    assert(validate(&z2, b, n) == 0);
    le32(b + 16 + 12, 0);
    assert(validate(&z2, b, n) == 0);
    assert(validate(&z2, b, n + record(b + n, LOAD_COMMAND_SEND_BLOB,
                                     blob, sizeof(blob))) == -EINVAL);
    /* The generic parser also requires all alignment bytes. */
    assert(validate(&generic, b, end) == 0);
    assert(validate(&generic, b, end - 1) == -EINVAL);
    /* Legacy calibration's second word is an address, not payload length. */
    le32(b + 8, LOAD_COMMAND_SEND_CALIBRATION); le32(b + 12, U32_MAX);
    assert(validate(&generic, b, 16) == 0);
    const struct firmware fw = { .data = b, .size = 16 };
    assert(apple_z2_fw_next_record(&fw, SIZE_MAX, &decoded) == -EINVAL);
    /* Terminal calibration and raw transfers are valid readiness sources. */
    n = 8;
    n += record(b + n, LOAD_COMMAND_SET_CONFIG, config, sizeof(config));
    n += record(b + n, LOAD_COMMAND_INIT_PAYLOAD, init, sizeof(init));
    start = n;
    le32(cal + 4, 0x400);
    n += record(b + n, LOAD_COMMAND_SEND_CALIBRATION_V2, cal, sizeof(cal));
    n += record(b + n, LOAD_COMMAND_WAIT_IRQ, wait, sizeof(wait));
    assert(validate(&z2, b, n) == 0);
    le32(b + start + 8 + 8, 6); assert(validate(&z2, b, n) == -EINVAL);
    le32(b + start + 8 + 8, 0); le32(b + start + 8 + 4, 0);
    assert(validate(&z2, b, n) == -EINVAL);
    le32(raw, 4); le32(raw + 4, 4);
    assert(apple_z2_validate_raw_xfer(raw, sizeof(raw)) == 0);
    n = start + record(b + start, LOAD_COMMAND_RAW_XFER, raw, sizeof(raw));
    n += record(b + n, LOAD_COMMAND_WAIT_IRQ, wait, sizeof(wait));
    assert(validate(&z2, b, n) == 0);
    le32(raw + 4, 3); assert(apple_z2_validate_raw_xfer(raw, sizeof(raw)) == -EINVAL);
    le32(raw + 4, 4); le32(raw + 8, 2);
    assert(apple_z2_validate_raw_xfer(raw, sizeof(raw)) == -EINVAL);
    /* Deterministic malformed records under the sanitizers. */
    uint32_t state = 1;
    for (unsigned i = 0; i < 20000; i++) {
        state = state * 1664525U + 1013904223U;
        size_t pos = 8 + state % (n - 8);
        u8 saved = b[pos]; b[pos] ^= (state >> 24) | 1;
        (void)validate(&z2, b, n); b[pos] = saved;
    }
}
static void test_calibration(void) {
    size_t padded = 0, size = 0;
    assert(apple_z2_calibration_size(0, U32_MAX, &padded) == -EINVAL);
    assert(apple_z2_calibration_size(-ENOENT, U32_MAX, &padded) == -ENOENT);
    assert(apple_z2_calibration_size(5, 4, &padded) == -E2BIG);
    assert(apple_z2_calibration_size(U16_MAX * 4, U32_MAX, &padded) == 0);
    assert(padded == U16_MAX * 4);
    assert(apple_z2_calibration_size(U16_MAX * 4 + 1, U32_MAX, &padded) == -E2BIG);
    const u8 data[] = {1, 2, 3, 4, 5};
    struct spi_device spi = { .dev = { .calibration = data, .size = sizeof(data) } };
    struct apple_z2 z2 = { .spidev = &spi };
    const u8 expected[] = {0x18, 0xe1, 0x30, 1, 0, 2, 0x56, 0x78,
                           0x12, 0x34, 1, 0x16, 2, 1, 4, 3, 0, 5, 0, 0,
                           0, 15, 0, 0};
    const u8 *out = apple_z2_build_hbpp14_cal(&z2, CAL_PROP_NAME, 0x12345678,
                                            8, &size);
    assert(!IS_ERR(out)); assert(size == sizeof(expected));
    assert(memcmp(out, expected, size) == 0); free((void *)out);
    spi.dev.error = -EIO;
    out = apple_z2_build_hbpp14_cal(&z2, CAL_PROP_NAME, 0, 8, &size);
    assert(IS_ERR(out) && PTR_ERR(out) == -EIO);
    spi.dev.calibration = NULL;
    out = apple_z2_build_hbpp14_cal(&z2, CAL_PROP_NAME, 0, 8, &size);
    assert(IS_ERR(out) && PTR_ERR(out) == -ENOENT);
}
static void test_irq_handover(void) {
    struct spi_device spi = {0};
    struct apple_z2 z2 = {
        .variant = APPLE_Z2_VARIANT_D21, .spidev = &spi,
        .upload_irq_masked = true, .protocol_state = APPLE_Z2_STATE_HBPP_READY,
    };
    booted_pointer = &z2.booted;
    /* Intermediate upload records clear stale completions and stay masked. */
    z2.boot_irq.done = 1;
    apple_z2_prepare_firmware_irq(&z2, false);
    assert(!z2.boot_irq.done && !z2.irq_enabled && z2.upload_irq_masked);
    assert(irq_enables == 0 && irq_disables == 0);
    /* Even an edge delivered synchronously on enable must remain available. */
    z2.boot_irq.done = 1;
    edge_on_enable = &z2.boot_irq;
    apple_z2_prepare_firmware_irq(&z2, true);
    edge_on_enable = NULL;
    assert(z2.boot_irq.done == 1 && z2.irq_enabled && !z2.upload_irq_masked);
    assert(irq_enables == 1 && !booted_at_enable);
    assert(apple_z2_wait_ready_irq(&z2, 500) == 0);
    assert(waited_timeout == 500 && z2.boot_irq.done == 0);
    assert(z2.protocol_state == APPLE_Z2_STATE_FIRMWARE_READY);
    assert(!z2.irq_enabled && z2.upload_irq_masked && !z2.booted);
    assert(irq_disables == 1 && irq_depth == 1);
    apple_z2_enable_runtime_irq(&z2);
    assert(z2.booted && z2.irq_enabled && !z2.upload_irq_masked);
    assert(booted_at_enable && irq_depth == 0 && irq_enables == 2);
    apple_z2_disable_irq(&z2);
    /* A missing final ready edge fails without claiming runtime readiness. */
    z2.booted = false; z2.upload_irq_masked = true;
    z2.protocol_state = APPLE_Z2_STATE_HBPP_READY;
    apple_z2_prepare_firmware_irq(&z2, true);
    assert(apple_z2_wait_ready_irq(&z2, 123) == -ETIMEDOUT);
    assert(waited_timeout == 123 && !z2.booted);
    assert(z2.protocol_state == APPLE_Z2_STATE_HBPP_READY);
    assert(z2.irq_enabled); /* The boot error path owns this cleanup. */
    apple_z2_disable_irq(&z2);
    /* Settling platforms keep IRQs masked through upload and initialization. */
    z2.upload_irq_masked = true; z2.firmware_settle_delay_ms = 50;
    z2.boot_irq.done = 1;
    unsigned int enables_before = irq_enables;
    apple_z2_prepare_firmware_irq(&z2, true);
    assert(!z2.boot_irq.done && !z2.irq_enabled && z2.upload_irq_masked);
    assert(irq_enables == enables_before);
    assert(apple_z2_settle_firmware(&z2) == 0);
    assert(slept_ms == 50 && !z2.irq_enabled && z2.upload_irq_masked);
    assert(z2.protocol_state == APPLE_Z2_STATE_FIRMWARE_READY && !z2.booted);
    apple_z2_enable_runtime_irq(&z2);
    assert(z2.booted && booted_at_enable && irq_enables == enables_before + 1);
    apple_z2_disable_irq(&z2);
    /* A delay never substitutes for a valid HBPP boot sequence. */
    z2.booted = false; z2.protocol_state = APPLE_Z2_STATE_OFF;
    assert(apple_z2_settle_firmware(&z2) == -EPROTO);
    assert(!z2.booted && !z2.irq_enabled && irq_depth == 1);
    booted_pointer = NULL;
}
int main(int argc, char **argv) {
    test_records(); test_calibration(); test_irq_handover();
    for (int i = 1; i + 1 < argc; i += 2) {
        struct apple_z2 z2 = { .variant = atoi(argv[i]) };
        FILE *f = fopen(argv[i + 1], "rb"); assert(f);
        assert(fseek(f, 0, SEEK_END) == 0); long len = ftell(f); assert(len >= 0);
        rewind(f); u8 *data = malloc(len ? len : 1); assert(data);
        assert(fread(data, 1, len, f) == (size_t)len); fclose(f);
        assert(validate(&z2, data, len) == 0);
        z2.firmware_settle_delay_ms = 50;
        assert(validate(&z2, data, len) == 0);
        printf("Validated local firmware: %s (%ld bytes)\n", argv[i + 1], len);
        free(data);
    }
    puts("Firmware parser, HBPP14 calibration, and IRQ handover tests passed.");
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--firmware", action="append", default=[], metavar="VARIANT:PATH")
    args = parser.parse_args()
    fixtures = []
    for item in args.firmware:
        variant, separator, path = item.partition(":")
        if not separator or variant not in VARIANTS:
            parser.error("--firmware needs VARIANT:PATH; variants: " + ", ".join(VARIANTS))
        fixtures.extend((str(VARIANTS[variant]), str(Path(path).resolve())))
    source = DRIVER.read_text()
    pieces = [STUBS]
    pieces += re.findall(r"^#define\s+\w+[^\n]*", source, re.M)
    for name in ("apple_z2_variant", "apple_z2_calibration_provider",
                 "apple_z2_hbpp14_init_kind", "apple_z2_protocol_state"):
        pieces.append(definition(source, name, "enum"))
    pieces.append("struct apple_z2 { enum apple_z2_variant variant; "
                  "unsigned int firmware_settle_delay_ms; struct spi_device *spidev; "
                  "struct completion boot_irq; bool irq_enabled, upload_irq_masked, booted; "
                  "enum apple_z2_protocol_state protocol_state; };")
    for name in ("apple_z2_fw_hdr", "apple_z2_fw_calibration", "apple_z2_fw_record"):
        pieces.append(definition(source, name, "struct"))
    for name in ("apple_z2_is_j172", "apple_z2_is_d11", "apple_z2_is_d111",
                 "apple_z2_is_iphone7_plus", "apple_z2_is_mobile",
                 "apple_z2_uses_firmware_settle", "apple_z2_calibration_property",
                 "apple_z2_calibration_size", "apple_z2_build_hbpp14_cal",
                 "apple_z2_hbpp14_init_command", "apple_z2_validate_raw_xfer",
                 "apple_z2_fw_config_word", "apple_z2_validate_fw_config",
                 "apple_z2_fw_next_record", "apple_z2_validate_firmware",
                 "apple_z2_enable_irq", "apple_z2_disable_irq", "apple_z2_advance_protocol",
                 "apple_z2_prepare_firmware_irq", "apple_z2_wait_firmware_irq",
                 "apple_z2_wait_ready_irq", "apple_z2_settle_firmware",
                 "apple_z2_enable_runtime_irq"):
        pieces.append(definition(source, name))
    pieces.append(TESTS)
    with tempfile.TemporaryDirectory(prefix="apple-z2-firmware-") as temp:
        c_file, executable = Path(temp) / "firmware.c", Path(temp) / "firmware"
        c_file.write_text("\n\n".join(pieces))
        command = shlex.split(os.environ.get("CC", "clang"))
        subprocess.run(command + ["-std=gnu11", "-Wall", "-Wextra", "-Werror",
                                  "-Wno-sign-compare", "-fsanitize=address,undefined",
                                  "-fno-omit-frame-pointer", "-g", str(c_file),
                                  "-o", str(executable)], check=True)
        subprocess.run([str(executable)] + fixtures, check=True)


if __name__ == "__main__":
    main()
