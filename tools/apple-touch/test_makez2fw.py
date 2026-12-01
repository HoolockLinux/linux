#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the mobile converter using synthetic, non-Apple firmware data."""

import copy
import pathlib
import plistlib
import struct
import subprocess
import sys
import tempfile
import unittest


PROVIDERS = (
    ("multi-touch-calibration", 0, 4096),
    ("orb-gap-cal", 1, 992),
    ("orb-force-cal", 2, 1476),
    ("shape-dynamic-accel-cal", 3, 208),
    ("multitouch-to-display-offset", 4, 512),
    ("firefly-calibration", 5, 5120),
)


def wire32(value):
    return struct.pack(">HH", value & 0xffff, value >> 16)


def register_write(address, mask, value):
    body = wire32(address) + wire32(mask) + wire32(value)
    return b"\x1e\x33" + body + struct.pack(">H", sum(body))


def records(data):
    if data[:8] != b"Z2FW\x01\x00\x00\x00":
        raise AssertionError("Expected a Z2FW version 1 container")
    result = []
    offset = 8
    while offset < len(data):
        if len(data) - offset < 8:
            raise AssertionError("Truncated record header")
        command, size = struct.unpack_from("<II", data, offset)
        start = offset + 8
        offset = start + ((size + 3) & ~3)
        if offset > len(data):
            raise AssertionError("Truncated record payload")
        result.append((command, data[start:start + size]))
    return result


class MobileConverterTests(unittest.TestCase):
    def convert(self, profile, expect_success=True, personality="Synthetic"):
        with tempfile.TemporaryDirectory(prefix="makez2fw-test-") as directory:
            source = pathlib.Path(directory) / "synthetic.mtprops"
            output = pathlib.Path(directory) / "synthetic.bin"
            source.write_bytes(plistlib.dumps({personality: profile}))
            result = subprocess.run(
                [str(CONVERTER), "--dynamic-calibration", personality,
                 str(source), str(output)], capture_output=True, text=True,
                timeout=10,
            )
            if not expect_success:
                self.assertNotEqual(result.returncode, 0, result.stderr)
                self.assertFalse(output.exists(), "Invalid input produced firmware")
                return []
            self.assertEqual(result.returncode, 0, result.stderr)
            return records(output.read_bytes())

    @staticmethod
    def configuration():
        return {
            "Min DMA Transfer Size": 16,
            "Z2 Config": {"Inter Packet Delay": 125},
            "SPI Config": {"Clock Phase": 1, "Clock Polarity": 1,
                           "CS Delay": 10000},
            "Boot Timeout": {"Normal Boot Ms": 500},
        }

    @staticmethod
    def property_record(name="multi-touch-calibration", size=4096):
        return {"Type": "Property", "Address": 0x100400,
                "MaxSize": size, "Property": name, "SysConfigKey": "MtCl"}

    def test_array_profile_keeps_config_calibration_and_boot_order(self):
        profile = [{"Type": "Binary", "Address": 0,
                    "Payload": b"\x01\x02\x03\x04"}]
        profile += [self.property_record(name, size)
                    for name, _, size in PROVIDERS]
        profile += [
            {"Type": "ReadModifyWrite", "Address": 0x10003400, "Value": 1},
            {"Type": "RequestCalibration"},
            {"Type": "Config", "Config": self.configuration()},
        ]
        actual = self.convert(profile, personality="C1F5E,4")
        self.assertEqual([command for command, _ in actual],
                         [4, 0, 1] + [6] * 6 + [1, 1, 3])
        words = struct.unpack("<11I", actual[0][1])
        self.assertEqual(words[:6], (0x11f, 16, 125, 10000, 1, 1))
        self.assertEqual(words[9], 500)
        self.assertEqual(actual[1], (0, b"\x1a\xa1\x18\xe1"))
        # A four-byte, address-zero HBPP payload has zero encoded word count.
        self.assertEqual(actual[2][1], bytes.fromhex(
            "18e13001000000000000000002010403000a0000"))
        for record, (_, provider, size) in zip(actual[3:9], PROVIDERS):
            self.assertEqual(record, (6, struct.pack("<III", 0x100400, size, provider)))
        self.assertEqual(actual[-3], (1, register_write(0x10003400, 0xffffffff, 1)))
        self.assertEqual(actual[-2], (1, b"\x1f\x01"))
        self.assertEqual(actual[-1], (3, struct.pack("<I", 500)))

    def configured_profile(self, constructed):
        config = self.configuration()
        config["Calibration Sequence"] = [
            {"Address": 0x100400 + index * 0x1000, "Max Size": size,
             "Provider": name}
            for index, (name, _, size) in enumerate(
                [PROVIDERS[0], PROVIDERS[4], PROVIDERS[5]])
        ]
        config["Boot Sequence"] = [
            {"Address": 0x102c00, "Value": 0},
            {"Address": 0x400b0000, "Mask": 1, "Value": 1},
        ]
        return {"Constructed Firmware": constructed,
                "Firmware Config": plistlib.dumps(config)}

    def test_single_blob_uses_embedded_calibration_and_boot(self):
        blob = b"synthetic-single-blob"
        actual = self.convert(self.configured_profile(blob), personality="K1F19,2")
        self.assertEqual([command for command, _ in actual],
                         [0, 0, 0, 0, 4, 6, 6, 6, 1, 1, 1, 3])
        self.assertEqual(actual[0], (0, b"\x19\xc1"))
        self.assertEqual(actual[1:4], [(0, b"\x1a\xa1" + b"\x18\xe1" * 7)] * 3)
        self.assertEqual([struct.unpack("<III", payload)[2]
                          for command, payload in actual if command == 6], [0, 4, 5])
        self.assertEqual(actual[8], (1, blob))
        self.assertEqual(actual[9], (1, register_write(0x102c00, 0xffffffff, 0)))
        self.assertEqual(actual[10], (1, register_write(0x400b0000, 1, 1)))
        self.assertEqual(actual[11], (3, struct.pack("<I", 500)))

    def test_constructed_array_retains_payload_before_calibration(self):
        blobs = [b"first-payload", b"second-payload"]
        actual = self.convert(self.configured_profile(blobs))
        self.assertEqual(actual[:3], [(0, b"\x1a\xa1\x18\xe1")]
                         + [(1, blob) for blob in blobs])
        self.assertEqual([command for command, _ in actual[3:]],
                         [4, 6, 6, 6, 1, 1, 3])

    def test_unknown_property_does_not_use_baked_payload(self):
        record = self.property_record("unknown-calibration")
        record["Payload"] = b"panel-specific-fallback"
        self.convert([record], expect_success=False)

    def test_missing_or_invalid_property_fields_fail(self):
        original = self.property_record()
        for field, value in (("MaxSize", 0), ("MaxSize", 1 << 32),
                             ("Address", 0), ("Address", 1 << 32),
                             ("Property", None), ("MaxSize", None)):
            with self.subTest(field=field, value=value):
                record = copy.deepcopy(original)
                if value is None:
                    del record[field]
                else:
                    record[field] = value
                self.convert([record], expect_success=False)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(f"usage: {sys.argv[0]} /path/to/patched/makez2fw")
    CONVERTER = pathlib.Path(sys.argv.pop()).resolve(strict=True)
    unittest.main()
