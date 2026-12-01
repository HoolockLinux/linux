#!/usr/bin/env bash
set -Eeuo pipefail

# Build a Debian 13 arm64 initramfs for Hoolock with USB-NCM networking,
# a BusyBox telnetd Bash shell, NFS access to the host, and Apple Z2
# touchscreen firmware for every currently supported mobile target.

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REPACK_SCRIPT="$SCRIPT_DIR/regenerate-initramfs.sh"

TARGET_ARCH="${TARGET_ARCH:-arm64}"
DEBIAN_SUITE="${DEBIAN_SUITE:-trixie}"
DEBIAN_MIRROR="${DEBIAN_MIRROR:-https://deb.debian.org/debian}"
SECURITY_MIRROR="${SECURITY_MIRROR:-https://security.debian.org/debian-security}"

ROOTFS_DIR="${ROOTFS_DIR:-$PWD/rootfs-final}"
OUTPUT_FILE="${OUTPUT_FILE:-$PWD/initramfs.gz}"
TOUCH_FIRMWARE_DIR="${TOUCH_FIRMWARE_DIR:-$PWD/touch-firmware}"
INCLUDE_TOUCH_FIRMWARE="${INCLUDE_TOUCH_FIRMWARE:-1}"

IPAD_IP="${IPAD_IP:-172.16.42.1}"
HOST_IP="${HOST_IP:-172.16.42.2}"
DNS_SERVER_1="${DNS_SERVER_1:-1.1.1.1}"
DNS_SERVER_2="${DNS_SERVER_2:-8.8.8.8}"
NFS_EXPORT="${NFS_EXPORT:-/Users/Shared/Hoolock}"
NFS_MOUNT_POINT="${NFS_MOUNT_POINT:-/mnt/mac}"

BASE_PACKAGES="${BASE_PACKAGES:-apt,bash,busybox-static,ca-certificates,debian-archive-keyring,iproute2,iputils-ping,kmod,libtirpc-common,ncurses-base,netbase,nfs-common}"
EXTRA_PACKAGES="${EXTRA_PACKAGES:-}"
INSTALL_HOST_DEPS="${INSTALL_HOST_DEPS:-1}"
USE_SUDO="${USE_SUDO:-auto}"

TOUCH_FIRMWARE_FILES=(
	dfrmtfw-d20-c1f5d-3.bin
	dfrmtfw-d21-c1f5e-4.bin
	dfrmtfw-j207-k1f19-2.bin
)

usage() {
	cat <<'EOF'
Usage: build-debian-initramfs.sh [EXTRA_DEBIAN_PACKAGE ...]

Important environment variables:
  ROOTFS_DIR              Destination rootfs (default: ./rootfs-final)
  OUTPUT_FILE             Output archive (default: ./initramfs.gz)
  TOUCH_FIRMWARE_DIR      Directory containing dfrmtfw-*.bin files
                          (default: ./touch-firmware)
  INCLUDE_TOUCH_FIRMWARE  Require and install all touch firmware (default: 1)
  INSTALL_HOST_DEPS       Install mmdebstrap/cpio/gzip dependencies (default: 1)
  USE_SUDO                auto, 1, or 0 (default: auto)

The destination rootfs must not already exist. The script never deletes or
reuses an existing rootfs. Use regenerate-initramfs.sh to repack one instead.
EOF
}

if [[ ${1:-} == "-h" || ${1:-} == "--help" ]]; then
	usage
	exit 0
fi

SUDO_COMMAND=""
case "$USE_SUDO" in
	auto|1|yes|true)
		if (( EUID != 0 )); then
			SUDO_COMMAND=sudo
		fi
		;;
	0|no|false)
		;;
	*)
		echo "Error: USE_SUDO must be auto, 1, or 0." >&2
		exit 2
		;;
esac

if [[ -n "$SUDO_COMMAND" ]] && ! command -v sudo >/dev/null 2>&1; then
	echo "Error: sudo is unavailable; run as root or set USE_SUDO=0." >&2
	exit 1
fi

run_privileged() {
	if [[ -n "$SUDO_COMMAND" ]]; then
		"$SUDO_COMMAND" "$@"
	else
		"$@"
	fi
}

if [[ ! -x "$REPACK_SCRIPT" ]]; then
	echo "Error: initramfs repacker is missing or not executable: $REPACK_SCRIPT" >&2
	exit 1
fi

if [[ -e "$ROOTFS_DIR" ]]; then
	echo "Error: rootfs destination already exists: $ROOTFS_DIR" >&2
	echo "Use regenerate-initramfs.sh to repack an existing rootfs." >&2
	exit 1
fi

if [[ "$INCLUDE_TOUCH_FIRMWARE" == "1" ]]; then
	for firmware_file in "${TOUCH_FIRMWARE_FILES[@]}"; do
		firmware_source="$TOUCH_FIRMWARE_DIR/$firmware_file"
		if [[ ! -s "$firmware_source" ]]; then
			echo "Error: touchscreen firmware is missing: $firmware_source" >&2
			echo "Copy the three generated dfrmtfw files into $TOUCH_FIRMWARE_DIR" >&2
			exit 1
		fi
		firmware_header="$(od -An -tx1 -N8 "$firmware_source" | tr -d '[:space:]')"
		if [[ "$firmware_header" != "5a32465701000000" ]]; then
			echo "Error: invalid Z2FW header in $firmware_source" >&2
			exit 1
		fi
	done
fi

if ! command -v dpkg >/dev/null 2>&1; then
	echo "Error: this builder requires a native Debian or Ubuntu host." >&2
	exit 1
fi

HOST_ARCH="$(dpkg --print-architecture)"
if [[ "$HOST_ARCH" != "$TARGET_ARCH" ]]; then
	echo "Error: host is $HOST_ARCH, target is $TARGET_ARCH." >&2
	echo "This builder expects a native arm64 Debian or Ubuntu host." >&2
	exit 1
fi

if [[ -n "$SUDO_COMMAND" ]]; then
	"$SUDO_COMMAND" -v
fi

if [[ "$INSTALL_HOST_DEPS" == "1" ]]; then
	run_privileged apt-get update
	run_privileged apt-get install -y \
		cpio debian-archive-keyring gzip gnupg mmdebstrap
fi

for command_name in mmdebstrap cpio gzip sort find; do
	if ! command -v "$command_name" >/dev/null 2>&1; then
		echo "Error: required command is missing: $command_name" >&2
		exit 1
	fi
done

KEYRING=/usr/share/keyrings/debian-archive-keyring.gpg
if [[ ! -r "$KEYRING" ]]; then
	echo "Error: Debian archive keyring missing: $KEYRING" >&2
	exit 1
fi

PACKAGE_LIST="$BASE_PACKAGES"
if [[ -n "$EXTRA_PACKAGES" ]]; then
	PACKAGE_LIST+=",$EXTRA_PACKAGES"
fi
for package_name in "$@"; do
	PACKAGE_LIST+=",$package_name"
done
PACKAGE_LIST="${PACKAGE_LIST// /,}"

mkdir -p -- "$(dirname -- "$ROOTFS_DIR")" "$(dirname -- "$OUTPUT_FILE")"

echo "Building Debian $DEBIAN_SUITE rootfs with: $PACKAGE_LIST"
run_privileged mmdebstrap \
	--architectures="$TARGET_ARCH" \
	--variant=minbase \
	--keyring="$KEYRING" \
	--aptopt='APT::Sandbox::User "root"' \
	--include="$PACKAGE_LIST" \
	--dpkgopt='path-exclude=/usr/share/man/*' \
	--dpkgopt='path-exclude=/usr/share/doc/*' \
	--dpkgopt='path-exclude=/usr/share/info/*' \
	--dpkgopt='path-exclude=/usr/share/locale/*' \
	"$DEBIAN_SUITE" "$ROOTFS_DIR" "$DEBIAN_MIRROR"

run_privileged tee "$ROOTFS_DIR/etc/apt/sources.list" >/dev/null <<EOF
deb [signed-by=/usr/share/keyrings/debian-archive-keyring.gpg] $DEBIAN_MIRROR $DEBIAN_SUITE main
deb [signed-by=/usr/share/keyrings/debian-archive-keyring.gpg] $DEBIAN_MIRROR ${DEBIAN_SUITE}-updates main
deb [signed-by=/usr/share/keyrings/debian-archive-keyring.gpg] $SECURITY_MIRROR ${DEBIAN_SUITE}-security main
EOF

run_privileged tee "$ROOTFS_DIR/etc/hoolock-init.conf" >/dev/null <<EOF
IPAD_IP='$IPAD_IP'
HOST_IP='$HOST_IP'
DNS_SERVER_1='$DNS_SERVER_1'
DNS_SERVER_2='$DNS_SERVER_2'
NFS_EXPORT='$NFS_EXPORT'
NFS_MOUNT_POINT='$NFS_MOUNT_POINT'
EOF

run_privileged tee "$ROOTFS_DIR/root/.bashrc" >/dev/null <<'EOF'
export TERM="${TERM:-xterm-256color}"
export HISTFILE=/root/.bash_history
export HISTSIZE=1000
export HISTFILESIZE=2000
PS1='\u@\h:\w# '
EOF

run_privileged tee "$ROOTFS_DIR/init" >/dev/null <<'INIT_SCRIPT'
#!/bin/busybox sh

BB=/bin/busybox
PATH=/usr/sbin:/usr/bin:/sbin:/bin
export PATH

IPAD_IP=172.16.42.1
HOST_IP=172.16.42.2
DNS_SERVER_1=1.1.1.1
DNS_SERVER_2=8.8.8.8
NFS_EXPORT=/Users/Shared/Hoolock
NFS_MOUNT_POINT=/mnt/mac

[ -r /etc/hoolock-init.conf ] && . /etc/hoolock-init.conf

rescue_shell() {
	echo "Entering emergency BusyBox shell."
	exec "$BB" sh
}

"$BB" mkdir -p /proc /sys /dev /dev/pts /run /tmp /sys/kernel/config
"$BB" mount -t proc proc /proc 2>/dev/null || true
"$BB" mount -t sysfs sysfs /sys 2>/dev/null || true
"$BB" mount -t devtmpfs devtmpfs /dev 2>/dev/null || true
"$BB" mkdir -p /dev/pts /run /tmp /sys/kernel/config
"$BB" mount -t devpts devpts /dev/pts 2>/dev/null || true
"$BB" mount -t tmpfs tmpfs /run 2>/dev/null || true
"$BB" mount -t tmpfs tmpfs /tmp 2>/dev/null || true
"$BB" mount -t configfs configfs /sys/kernel/config 2>/dev/null || true

"$BB" hostname hoolock-ipad 2>/dev/null || true

G=/sys/kernel/config/usb_gadget/hoolock
if [ ! -d /sys/kernel/config/usb_gadget ]; then
	echo "USB ConfigFS is unavailable."
	rescue_shell
fi

"$BB" mkdir -p "$G/strings/0x409" "$G/configs/c.1/strings/0x409"
echo 0x05ac > "$G/idVendor"
echo 0x4142 > "$G/idProduct"
echo 0x0200 > "$G/bcdUSB"
echo 0x0100 > "$G/bcdDevice"
echo HoolockLinux > "$G/strings/0x409/manufacturer"
echo 'Debian 13 USB NCM' > "$G/strings/0x409/product"
echo 00000001 > "$G/strings/0x409/serialnumber"
echo 'USB networking' > "$G/configs/c.1/strings/0x409/configuration"
echo 250 > "$G/configs/c.1/MaxPower"

"$BB" mkdir -p "$G/functions/ncm.usb0"
[ -e "$G/configs/c.1/ncm.usb0" ] || \
	"$BB" ln -s "$G/functions/ncm.usb0" "$G/configs/c.1/ncm.usb0"

set -- /sys/class/udc/*
[ -e "$1" ] || rescue_shell
echo "${1##*/}" > "$G/UDC"

NET_INTERFACE=""
attempt=0
while [ "$attempt" -lt 15 ]; do
	if [ -r "$G/functions/ncm.usb0/ifname" ]; then
		NET_INTERFACE="$("$BB" cat "$G/functions/ncm.usb0/ifname")"
	fi
	if [ -n "$NET_INTERFACE" ] && [ -e "/sys/class/net/$NET_INTERFACE" ]; then
		break
	fi

	NET_INTERFACE=""
	for net_path in /sys/class/net/usb0 /sys/class/net/ncm0 /sys/class/net/*; do
		[ -e "$net_path" ] || continue
		net_name="${net_path##*/}"
		[ "$net_name" = lo ] && continue
		NET_INTERFACE="$net_name"
		break
	done
	[ -n "$NET_INTERFACE" ] && break
	attempt=$((attempt + 1))
	"$BB" sleep 1
done

[ -n "$NET_INTERFACE" ] || rescue_shell

ip link set lo up
ip link set "$NET_INTERFACE" up
ip address flush dev "$NET_INTERFACE" 2>/dev/null || true
ip address add "$IPAD_IP/24" dev "$NET_INTERFACE"
ip route replace default via "$HOST_IP" dev "$NET_INTERFACE"

"$BB" rm -f /etc/resolv.conf
{
	echo "nameserver $DNS_SERVER_1"
	echo "nameserver $DNS_SERVER_2"
} > /etc/resolv.conf

export TERM="${TERM:-xterm-256color}"
echo "USB interface: $NET_INTERFACE"
echo "Device: $IPAD_IP; host gateway: $HOST_IP"

if "$BB" --list | "$BB" grep -qx telnetd; then
	"$BB" telnetd -F -p 23 -l /bin/bash &
	echo "Bash telnet shell: telnet $IPAD_IP 23"
else
	echo "Warning: BusyBox has no telnetd applet."
fi

mount_mac_nfs() {
	mount_attempt=0
	"$BB" mkdir -p "$NFS_MOUNT_POINT"

	if ! "$BB" grep -qw nfs /proc/filesystems; then
		echo "NFS mount skipped: CONFIG_NFS_FS is not built into the kernel."
		return 1
	fi
	if ! command -v mount.nfs >/dev/null 2>&1; then
		echo "NFS mount skipped: mount.nfs is missing."
		return 1
	fi

	while [ "$mount_attempt" -lt 30 ]; do
		if mount.nfs \
			-o vers=3,tcp,nolock,soft,timeo=20,retrans=2,retry=0 \
			"$HOST_IP:$NFS_EXPORT" "$NFS_MOUNT_POINT"; then
			echo "Mounted Mac NFS share at $NFS_MOUNT_POINT"
			return 0
		fi
		mount_attempt=$((mount_attempt + 1))
		"$BB" sleep 1
	done

	echo "NFS mount failed. Retry manually with:"
	echo "  mount -t nfs -o vers=3,tcp,nolock $HOST_IP:$NFS_EXPORT $NFS_MOUNT_POINT"
	return 1
}

mount_mac_nfs &
exec /bin/bash -l
INIT_SCRIPT

run_privileged chmod 0755 "$ROOTFS_DIR/init"
run_privileged mkdir -p "$ROOTFS_DIR/dev/pts" "$ROOTFS_DIR/proc" \
	"$ROOTFS_DIR/sys" "$ROOTFS_DIR/run" "$ROOTFS_DIR/tmp"

if [[ ! -e "$ROOTFS_DIR/dev/console" ]]; then
	run_privileged mknod -m 600 "$ROOTFS_DIR/dev/console" c 5 1
fi
if [[ ! -e "$ROOTFS_DIR/dev/null" ]]; then
	run_privileged mknod -m 666 "$ROOTFS_DIR/dev/null" c 1 3
fi

if ! run_privileged chroot "$ROOTFS_DIR" /bin/busybox --list | grep -qx telnetd; then
	echo "Error: this busybox-static package does not provide telnetd." >&2
	exit 1
fi

for network_database in protocols rpc services netconfig; do
	if [[ ! -s "$ROOTFS_DIR/etc/$network_database" ]]; then
		echo "Error: required NFS/RPC database is missing: /etc/$network_database" >&2
		exit 1
	fi
done

if [[ "$INCLUDE_TOUCH_FIRMWARE" == "1" ]]; then
	firmware_destination="$ROOTFS_DIR/lib/firmware/apple"
	run_privileged install -d -m 0755 "$firmware_destination"
	for firmware_file in "${TOUCH_FIRMWARE_FILES[@]}"; do
		run_privileged install -m 0644 \
			"$TOUCH_FIRMWARE_DIR/$firmware_file" \
			"$firmware_destination/$firmware_file"
	done
	echo "Installed touchscreen firmware in /lib/firmware/apple"
fi

run_privileged chroot "$ROOTFS_DIR" apt-get clean
run_privileged find "$ROOTFS_DIR/var/lib/apt/lists" -mindepth 1 -delete

USE_SUDO="$USE_SUDO" "$REPACK_SCRIPT" "$ROOTFS_DIR" "$OUTPUT_FILE"

echo
echo "Included touchscreen firmware:"
for firmware_file in "${TOUCH_FIRMWARE_FILES[@]}"; do
	if [[ -f "$ROOTFS_DIR/lib/firmware/apple/$firmware_file" ]]; then
		ls -lh "$ROOTFS_DIR/lib/firmware/apple/$firmware_file"
	fi
done
