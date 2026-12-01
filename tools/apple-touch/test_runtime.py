#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Compile the driver's runtime code against a small host input/SPI harness."""

import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile


FUNCTIONS = (
    "apple_z2_float_to_integer",
    "apple_z2_scale_j172_coord",
    "apple_z2_scale_iphone7_coord",
    "apple_z2_parse_j172_touches",
    "apple_z2_parse_touches",
    "apple_z2_dispatch_frame",
    "apple_z2_gen2_packet_valid",
    "apple_z2_z2_checksum",
    "apple_z2_z2_checksum_valid",
    "apple_z2_set_spi_delay",
    "apple_z2_effective_cs_delay_us",
    "apple_z2_apply_z2_delays",
    "apple_z2_post_z2_xfer_delay",
    "apple_z2_read_packet",
    "apple_z2_store_surface_descriptor",
)


def function(source, name):
    match = re.search(r"^static [^;{]*\b" + name + r"\([^;{]*\)\n\{", source, re.M)
    if not match:
        raise ValueError(f"Cannot find driver function {name}")
    start = match.start()
    position = match.end()
    depth = 1
    while depth:
        if source[position] == "{":
            depth += 1
        elif source[position] == "}":
            depth -= 1
        position += 1
    return source[start:position]


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--driver", type=Path, default=here.parents[1] /
                        "drivers/input/touchscreen/apple_z2.c")
    args = parser.parse_args()
    source = args.driver.read_text()
    declarations = source[source.index("#define APPLE_Z2_NUM_FINGERS_OFFSET"):
                          source.index("static void apple_z2_apply_z2_delays")]
    compiler = shlex.split(os.environ.get("CC", "cc"))
    with tempfile.TemporaryDirectory(prefix="apple-z2-runtime-") as directory:
        directory = Path(directory)
        (directory / "apple_z2_runtime.h").write_text(
            declarations + "\n\n" + "\n\n".join(
                function(source, name) for name in FUNCTIONS))
        executable = directory / "test_runtime"
        subprocess.run(compiler + ["-std=gnu11", "-Wall", "-Wextra", "-Werror",
                       "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                       "-Wno-unused-parameter", "-Wno-unused-function",
                       "-Wno-sign-compare", "-I", str(directory),
                       str(here / "test_runtime.c"), "-o", str(executable)],
                       check=True)
        return subprocess.run([str(executable)]).returncode


if __name__ == "__main__":
    sys.exit(main())
