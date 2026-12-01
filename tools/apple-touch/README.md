# Mobile Z2 touchscreen firmware

The kernel does not contain Apple firmware or panel calibration.  Build a
device-independent Z2FW container with `makez2fw`; m1n1 copies calibration from
the live Apple Device Tree at every boot.

The driver uses the original Z2FW version 1 containers unchanged. On mobile
devices that do not signal firmware readiness, the device tree supplies the
post-upload settling delay and the terminal `WAIT_IRQ` record is retained as a
container compatibility marker. The D20/D201, D21/D211, and J207/J208 device
trees use a 50 ms settling delay.

## Build the converter

Use [`Pauli1Go/HoolockLinux-linux-firmware`](https://github.com/Pauli1Go/HoolockLinux-linux-firmware)
at revision `944541e67b4c603df328c77d30093551de802c17` with the companion
[`makez2fw-mobile.patch`](makez2fw-mobile.patch). The patch adds the mobile
calibration providers, processes calibration and boot instructions embedded in
single-blob firmware, and preserves the configuration and calibration requests
in iPhone array profiles. The unpatched converter cannot generate these files
with `--dynamic-calibration`.

A C compiler, `make`, and `ar` are required; Python 3 runs the regression tests.
Replace `/path/to/hoolock-linux` below with this kernel checkout:

```sh
git clone https://github.com/Pauli1Go/HoolockLinux-linux-firmware.git
git -C HoolockLinux-linux-firmware checkout 944541e67b4c603df328c77d30093551de802c17
git -C HoolockLinux-linux-firmware apply \
  /path/to/hoolock-linux/tools/apple-touch/makez2fw-mobile.patch
make -C HoolockLinux-linux-firmware/makez2fw
python3 /path/to/hoolock-linux/tools/apple-touch/test_makez2fw.py \
  HoolockLinux-linux-firmware/makez2fw/makez2fw
```

The tests generate synthetic firmware descriptions and require no Apple
firmware or device calibration.

## iPhone 8 (D20/D201)

Extract the IM4P payload, then select the `C1F5D,3` personality:

```sh
ipsw img4 im4p extract \
  --output D20_Multitouch.mtfw \
  D20_Multitouch.im4p

HoolockLinux-linux-firmware/makez2fw/makez2fw \
  --dynamic-calibration \
  'C1F5D,3' \
  D20_Multitouch.mtfw \
  dfrmtfw-d20-c1f5d-3.bin
```

Install the result as `/lib/firmware/apple/dfrmtfw-d20-c1f5d-3.bin`.

## iPhone 8 Plus (D21/D211)

Extract the IM4P payload, then select the `C1F5E,4` personality:

```sh
ipsw img4 im4p extract \
  --output D211_Multitouch.mtfw \
  D211_Multitouch.im4p

HoolockLinux-linux-firmware/makez2fw/makez2fw \
  --dynamic-calibration \
  'C1F5E,4' \
  D211_Multitouch.mtfw \
  dfrmtfw-d21-c1f5e-4.bin
```

Install the result as `/lib/firmware/apple/dfrmtfw-d21-c1f5e-4.bin`.

## iPad Pro 10.5-inch (J207/J208)

Extract `usr/share/firmware/multitouch/J207.mtprops` from the iPadOS system
image. J207 and J208 use identical files in iPadOS 17.7.11 (21H461). Then run:

```sh
HoolockLinux-linux-firmware/makez2fw/makez2fw \
  --dynamic-calibration \
  'K1F19,2' \
  J207.mtprops \
  dfrmtfw-j207-k1f19-2.bin
```

Install the result as `/lib/firmware/apple/dfrmtfw-j207-k1f19-2.bin`.

## Driver regression tests

From this kernel checkout, run:

```sh
python3 tools/apple-touch/test_runtime.py
python3 tools/apple-touch/test_firmware.py
python3 tools/apple-touch/test_lifecycle.py
```

These tests compile the driver's packet, firmware, and lifecycle functions with
AddressSanitizer and UndefinedBehaviorSanitizer, using synthetic input, SPI, and
power responses. They cover malformed reports and containers, calibration wire
encoding, and recovery from boot failures. They require a host C compiler with
sanitizer support. They do not verify power sequencing, IRQ timing, or touch
accuracy on physical devices.

To validate an existing container without uploading it, add, for example,
`--firmware d21:/path/to/dfrmtfw-d21-c1f5e-4.bin` to `test_firmware.py`.
Use variant `j207` for J207/J208 and `d21` for both iPhone 8 profiles.

## Calibration requirements

The containers request panel calibration from the bootloader at each boot.
The iPhone 8 and 8 Plus profiles require `apple,z2-cal-blob`,
`apple,z2-orb-gap-cal-blob`, `apple,z2-orb-force-cal-blob`, and
`apple,z2-shape-accel-cal-blob` (maximum sizes 1800, 992, 1476, and 208 bytes).
The J207/J208 profile requires `apple,z2-cal-blob`,
`apple,z2-display-offset-cal-blob`, and `apple,z2-firefly-cal-blob` (maximum
sizes 4096, 512, and 5120 bytes). Missing calibration prevents a complete
firmware upload; calibration from another panel must not be substituted.
