#!/usr/bin/env bash
set -Eeuo pipefail

# Repack an existing root filesystem as a gzip-compressed newc initramfs.
# The rootfs is read only; the output is assembled in a temporary file and
# atomically moved into place after gzip validation succeeds.

usage() {
	cat <<'EOF'
Usage: regenerate-initramfs.sh [ROOTFS_DIR [OUTPUT_FILE]]

Defaults:
  ROOTFS_DIR   $ROOTFS_DIR, or ./rootfs-final
  OUTPUT_FILE  $OUTPUT_FILE, or ./initramfs.gz

Environment:
  USE_SUDO=auto  Use sudo when not already root (default).
  USE_SUDO=1     Always use sudo when reading the rootfs.
  USE_SUDO=0     Never use sudo; useful for a user-owned rootfs.

The existing output is replaced atomically. The rootfs is never modified.
GNU cpio produces the same reproducible, root-owned archive as the original
Debian builder. On macOS, Homebrew's gcpio is preferred automatically; BSD
cpio is also supported, but preserves source ownership and archive metadata.
EOF
}

if [[ ${1:-} == "-h" || ${1:-} == "--help" ]]; then
	usage
	exit 0
fi

if (( $# > 2 )); then
	usage >&2
	exit 2
fi

ROOTFS_DIR="${1:-${ROOTFS_DIR:-$PWD/rootfs-final}}"
OUTPUT_FILE="${2:-${OUTPUT_FILE:-$PWD/initramfs.gz}}"
USE_SUDO="${USE_SUDO:-auto}"

if [[ ! -d "$ROOTFS_DIR" ]]; then
	echo "Error: rootfs directory does not exist: $ROOTFS_DIR" >&2
	exit 1
fi

ROOTFS_DIR="$(cd -- "$ROOTFS_DIR" && pwd -P)"
if [[ "$ROOTFS_DIR" == "/" ]]; then
	echo "Error: refusing to archive the host root directory." >&2
	exit 1
fi

if [[ ! -f "$ROOTFS_DIR/init" || ! -x "$ROOTFS_DIR/init" ]]; then
	echo "Error: rootfs must contain an executable /init: $ROOTFS_DIR/init" >&2
	exit 1
fi

OUTPUT_DIR="$(dirname -- "$OUTPUT_FILE")"
OUTPUT_NAME="$(basename -- "$OUTPUT_FILE")"
mkdir -p -- "$OUTPUT_DIR"
OUTPUT_DIR="$(cd -- "$OUTPUT_DIR" && pwd -P)"
OUTPUT_FILE="$OUTPUT_DIR/$OUTPUT_NAME"

case "$OUTPUT_FILE" in
	"$ROOTFS_DIR"|"$ROOTFS_DIR"/*)
		echo "Error: output must not be inside the rootfs: $OUTPUT_FILE" >&2
		exit 1
		;;
esac

if command -v gcpio >/dev/null 2>&1; then
	CPIO="$(command -v gcpio)"
else
	CPIO="$(command -v cpio || true)"
fi

if command -v gsort >/dev/null 2>&1; then
	SORT="$(command -v gsort)"
else
	SORT="$(command -v sort || true)"
fi

FIND="$(command -v find || true)"
GZIP="$(command -v gzip || true)"

for tool_name in CPIO SORT FIND GZIP; do
	if [[ -z ${!tool_name} ]]; then
		echo "Error: required tool is missing: $tool_name" >&2
		exit 1
	fi
done

if ! printf 'b\0a\0' | "$SORT" -z >/dev/null 2>&1; then
	echo "Error: $SORT does not support NUL-delimited sorting (-z)." >&2
	echo "Install GNU coreutils or set SORT to a compatible executable." >&2
	exit 1
fi

CPIO_KIND=bsd
if "$CPIO" --version 2>&1 | grep -qi 'GNU cpio'; then
	CPIO_KIND=gnu
fi

SUDO_COMMAND=""
case "$USE_SUDO" in
	auto)
		if (( EUID != 0 )); then
			SUDO_COMMAND=sudo
		fi
		;;
	1|yes|true)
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
	echo "Error: sudo is required to read this rootfs; run as root or set USE_SUDO=0." >&2
	exit 1
fi

run_privileged() {
	if [[ -n "$SUDO_COMMAND" ]]; then
		"$SUDO_COMMAND" "$@"
	else
		"$@"
	fi
}

PARTIAL_FILE="$(mktemp "$OUTPUT_DIR/.${OUTPUT_NAME}.partial.XXXXXX")"
FILE_LIST="$(mktemp "${TMPDIR:-/tmp}/hoolock-initramfs-list.XXXXXX")"

cleanup() {
	rm -f -- "$PARTIAL_FILE" "$FILE_LIST"
}
trap cleanup EXIT HUP INT TERM

if [[ -n "$SUDO_COMMAND" ]]; then
	"$SUDO_COMMAND" -v
fi

echo "Collecting files from $ROOTFS_DIR"
run_privileged /bin/bash -c 'cd -- "$1"; exec "$2" . -xdev -print0' \
	bash "$ROOTFS_DIR" "$FIND" | "$SORT" -z > "$FILE_LIST"

ENTRY_COUNT="$(tr -cd '\000' < "$FILE_LIST" | wc -c | tr -d '[:space:]')"
if [[ "$ENTRY_COUNT" == "0" ]]; then
	echo "Error: rootfs file list is empty." >&2
	exit 1
fi

echo "Packing $ENTRY_COUNT entries as newc with $CPIO_KIND cpio"
if [[ "$CPIO_KIND" == "gnu" ]]; then
	run_privileged /bin/bash -c '
		cd -- "$1"
		exec "$2" --null --create --format=newc --owner=0:0 --reproducible
	' bash "$ROOTFS_DIR" "$CPIO" < "$FILE_LIST" |
		"$GZIP" -n -9 > "$PARTIAL_FILE"
else
	echo "Warning: BSD cpio creates a valid initramfs but is not byte-reproducible." >&2
	echo "Install Homebrew cpio for gcpio and reproducible root ownership." >&2
	run_privileged /bin/bash -c '
		cd -- "$1"
		exec "$2" -0 -o --format newc
	' bash "$ROOTFS_DIR" "$CPIO" < "$FILE_LIST" |
		"$GZIP" -n -9 > "$PARTIAL_FILE"
fi

"$GZIP" -t "$PARTIAL_FILE"
chmod 0644 "$PARTIAL_FILE"
mv -f -- "$PARTIAL_FILE" "$OUTPUT_FILE"

trap - EXIT HUP INT TERM
rm -f -- "$FILE_LIST"

echo
echo "Created initramfs:"
ls -lh -- "$OUTPUT_FILE"
if command -v sha256sum >/dev/null 2>&1; then
	sha256sum "$OUTPUT_FILE"
elif command -v shasum >/dev/null 2>&1; then
	shasum -a 256 "$OUTPUT_FILE"
fi
