#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the driver's IRQ/power lifecycle with injected failures on a host C compiler."""

import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile


def function(source, name):
    match = re.search(r"^static [^\n]*\b" + name + r"\([^;{]*\)\n\{.*?^\}",
                      source, re.M | re.S)
    if not match:
        raise ValueError(f"Cannot find {name}")
    return match.group()


PREAMBLE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <errno.h>

#define MT_TOOL_FINGER 0
#define APPLE_Z2_STATE_OFF 0
#define APPLE_Z2_STATE_POWERED 1
#define APPLE_Z2_STATE_SPI_CONFIGURED 2
#define APPLE_Z2_STATE_BOOT_IRQ 3
#define msecs_to_jiffies(x) (x)
struct input_mt { unsigned int num_slots; };
struct input_dev { struct input_mt *mt; bool active[4]; unsigned int slot; int frames; };
struct spi_device { int irq; };
struct regulator { int refs; int error; };
struct apple_z2 {
    struct spi_device *spidev;
    struct input_dev *input_dev;
    struct regulator *hv_supply, *core_supply;
    bool irq_enabled, upload_irq_masked, booted, platform_powered;
    bool requires_supplies, hv_enabled, core_enabled, ipad;
    bool runtime_frame_valid, first_runtime_packet, surface_descriptor_valid;
    int reset_gpio, power_ana_gpio, power_ldo_gpio;
    int boot_irq, protocol_state, index_parity;
    unsigned int boot_timeout_ms;
};
static int irq_depth, failure;
static bool fail_disable;
static void enable_irq(int irq) { (void)irq; assert(irq_depth == 1); irq_depth--; }
static void disable_irq(int irq) { (void)irq; irq_depth++; }
static void input_mt_slot(struct input_dev *input, unsigned int slot) { input->slot = slot; }
static void input_mt_report_slot_state(struct input_dev *input, int tool, bool active)
{ (void)tool; input->active[input->slot] = active; }
static void input_mt_sync_frame(struct input_dev *input) { input->frames++; }
static void input_sync(struct input_dev *input) { (void)input; }
static void gpiod_set_value_cansleep(int gpio, int value) { (void)gpio; (void)value; }
static void apple_z2_set_gpio(int gpio, int value) { (void)gpio; (void)value; }
static void usleep_range(int low, int high) { (void)low; (void)high; }
static void msleep(int milliseconds) { (void)milliseconds; }
static void reinit_completion(int *completion) { *completion = 0; }
static bool apple_z2_is_j172(struct apple_z2 *z2) { return z2->ipad; }
static bool apple_z2_is_iphone7_plus(struct apple_z2 *z2) { return !z2->ipad; }
static int apple_z2_j172_sync_set_active(struct apple_z2 *z2) { (void)z2; return 0; }
static int regulator_enable(struct regulator *supply)
{ if (supply->error) return supply->error; supply->refs++; return 0; }
static void apple_z2_platform_power_off(struct apple_z2 *z2)
{
    if (!fail_disable) {
        if (z2->core_enabled) { z2->core_supply->refs--; z2->core_enabled = false; }
        if (z2->hv_enabled) { z2->hv_supply->refs--; z2->hv_enabled = false; }
    }
    z2->platform_powered = false;
}
static int apple_z2_enable_clock(struct apple_z2 *z2) { (void)z2; return failure == 1 ? -EIO : 0; }
static int apple_z2_apply_initial_config(struct apple_z2 *z2) { (void)z2; return failure == 2 ? -EINVAL : 0; }
static int apple_z2_boot_preamble(struct apple_z2 *z2, bool duplex)
{ assert(duplex != z2->ipad); z2->protocol_state = APPLE_Z2_STATE_SPI_CONFIGURED; return 0; }
static int apple_z2_pulse_reset(struct apple_z2 *z2)
{ assert(irq_depth == (z2->ipad ? 0 : 1)); return 0; }
static int apple_z2_iphone7_plus_post_boot_preamble(struct apple_z2 *z2)
{ assert(!z2->ipad); return 0; }
static int wait_for_completion_timeout(int *completion, int timeout)
{ (void)completion; (void)timeout; return !irq_depth && failure != 3; }
static int apple_z2_advance_protocol(struct apple_z2 *z2, int expected, int next)
{ assert(z2->protocol_state == expected); z2->protocol_state = next; return 0; }
#define dev_info(...) ((void)0)
"""

TESTS = r"""
static void assert_released(struct input_dev *input)
{ for (unsigned int i = 0; i < input->mt->num_slots; i++) assert(!input->active[i]); }

static void test_family(bool ipad)
{
    struct input_mt mt = { .num_slots = 4 };
    struct input_dev input = { .mt = &mt };
    struct spi_device spi = { .irq = 1 };
    struct regulator hv = {0}, core = {0};
    struct apple_z2 z2 = { .spidev = &spi, .input_dev = &input,
        .requires_supplies = !ipad, .ipad = ipad, .hv_supply = &hv, .core_supply = &core,
        .boot_timeout_ms = 500 };
    irq_depth = 1;
    failure = 0;
    fail_disable = false;
    assert(!apple_z2_boot(&z2));
    assert(irq_depth == 0 && z2.irq_enabled && z2.booted);
    input.active[0] = input.active[3] = true;
    apple_z2_stop(&z2);
    assert_released(&input);
    assert(irq_depth == 1 && !z2.irq_enabled);

    /* Each failed resume can be followed by suspend/remove and another boot. */
    for (int stage = 1; stage <= 4; stage++) {
        failure = stage;
        input.active[1] = true;
        assert(apple_z2_boot(&z2) < 0);
        assert_released(&input);
        assert(irq_depth == 1 && !z2.irq_enabled && !z2.booted);
        apple_z2_stop(&z2);
        apple_z2_stop(&z2);
        assert(irq_depth == 1);
        failure = 0;
        assert(!apple_z2_boot(&z2));
        assert(irq_depth == 0 && z2.booted);
        apple_z2_stop(&z2);
        assert(hv.refs == 0 && core.refs == 0);
    }

    if (!ipad) {
        /* A failed regulator disable must not acquire a second reference at boot. */
        assert(!apple_z2_boot(&z2));
        fail_disable = true;
        apple_z2_stop(&z2);
        assert(hv.refs == 1 && core.refs == 1);
        assert(!apple_z2_boot(&z2));
        assert(hv.refs == 1 && core.refs == 1);
        fail_disable = false;
        apple_z2_stop(&z2);
        assert(hv.refs == 0 && core.refs == 0);
        core.error = -EIO;
        assert(apple_z2_boot(&z2) == -EIO);
        assert(hv.refs == 0 && core.refs == 0 && irq_depth == 1);
        puts("PASS: iPhone regulator retries");
    }
    printf("PASS: %s suspend releases contacts; IRQ recovery at four failure stages\n",
           ipad ? "iPad" : "iPhone");
}

int main(void)
{
    test_family(false);
    test_family(true);
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path(__file__).resolve().parents[2]
                        / "drivers/input/touchscreen/apple_z2.c")
    args = parser.parse_args()
    source = args.source.read_text()
    names = ["apple_z2_enable_irq", "apple_z2_disable_irq", "apple_z2_release_touches",
             "apple_z2_reset_protocol", "apple_z2_enable_runtime_irq",
             "apple_z2_iphone7_plus_power_on", "apple_z2_j172_power_on"]
    code = PREAMBLE + "\n".join(function(source, name) for name in names)
    code += r"""
static int apple_z2_platform_power_on(struct apple_z2 *z2)
{ return z2->ipad ? apple_z2_j172_power_on(z2) : apple_z2_iphone7_plus_power_on(z2); }
static int apple_z2_upload_firmware(struct apple_z2 *z2)
{ if (failure == 4) return -EIO; apple_z2_enable_runtime_irq(z2); return 0; }
"""
    code += function(source, "apple_z2_boot") + function(source, "apple_z2_stop") + TESTS
    with tempfile.TemporaryDirectory(prefix="apple-z2-lifecycle-") as directory:
        test = Path(directory) / "test.c"
        executable = Path(directory) / "test"
        test.write_text(code)
        subprocess.run(shlex.split(os.environ.get("CC", "cc")) + ["-std=gnu11", "-Wall",
                       "-Wextra", "-Werror", "-fsanitize=address,undefined", str(test),
                       "-o", str(executable)], check=True)
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
