# Mobile Z2 touchscreen firmware

The kernel does not contain Apple firmware or panel calibration.  Build a
device-independent Z2FW container with `makez2fw`; m1n1 copies calibration from
the live Apple Device Tree at every boot.

Apply the companion converter patch to
[`Pauli1Go/HoolockLinux-linux-firmware`](https://github.com/Pauli1Go/HoolockLinux-linux-firmware):

```sh
git -C HoolockLinux-linux-firmware apply \
  /path/to/hoolock-linux/tools/apple-touch/makez2fw-mobile.patch
make -C HoolockLinux-linux-firmware/makez2fw
```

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

The converter patch adds typed runtime providers for the J207 display-offset
and Firefly records and teaches the single-blob HBPP path to use the firmware's
own calibration and boot sequences. It also makes property-based C1F5E
profiles use dynamic calibration.
