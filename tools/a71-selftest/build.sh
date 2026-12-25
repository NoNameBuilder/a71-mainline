#!/bin/sh
# Build an A71 hardware self-test ramdisk + boot image from an existing
# ramdisk/kernel/dtb output directory. Does not flash anything.
#
# Usage:
#   A71_OUT=/path/to/out [A71_TEMPLATE=/path/boot.img] \
#   [A71_BOOTIMG_TOOL=/path/bootimg_tool.py] ./build.sh
#
# A71_OUT must contain kernel, dtb and ramdisk (zstd compressed initramfs).

set -eu

HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
REPO=$(CDPATH= cd -- "$HERE/../.." && pwd)

OUT_DIR=${A71_OUT:-}
if [ -z "$OUT_DIR" ]; then
	for cand in "$REPO/out" "$REPO/../../a71-mainline/out" "/home/signalss/a71-mainline/out"; do
		if [ -f "$cand/kernel" ] && [ -f "$cand/dtb" ] && [ -f "$cand/ramdisk" ]; then
			OUT_DIR=$cand
			break
		fi
	done
fi
[ -n "$OUT_DIR" ] || { echo "build: set A71_OUT to the kernel build output dir" >&2; exit 1; }
[ -d "$OUT_DIR" ] || { echo "build: no such out dir: $OUT_DIR" >&2; exit 1; }

TEMPLATE=${A71_TEMPLATE:-$OUT_DIR/../boot-a71-clean.img}
if [ ! -f "$TEMPLATE" ]; then
	for cand in "$REPO/../../a71-mainline/boot-a71-clean.img" "/home/signalss/a71-mainline/boot-a71-clean.img"; do
		[ -f "$cand" ] && { TEMPLATE=$cand; break; }
	done
fi

TOOL=${A71_BOOTIMG_TOOL:-}
if [ -z "$TOOL" ]; then
	for cand in "$REPO/../../a71-mainline/bootimg_tool.py" "/home/signalss/a71-mainline/bootimg_tool.py" "$REPO/bootimg_tool.py"; do
		[ -f "$cand" ] && { TOOL=$cand; break; }
	done
fi
[ -n "$TOOL" ] && [ -f "$TOOL" ] || { echo "build: bootimg_tool.py not found (set A71_BOOTIMG_TOOL)" >&2; exit 1; }

BASE_RAMDISK=$OUT_DIR/ramdisk
KERNEL=$OUT_DIR/kernel
DTB=$OUT_DIR/dtb
OUT_RAMDISK=$OUT_DIR/ramdisk-a71-selftest
OUT_IMG=${A71_IMG:-$OUT_DIR/boot-a71-selftest.img}

work=$(mktemp -d)
cleanup() { rm -rf "$work"; }
trap cleanup EXIT

echo "== extracting $BASE_RAMDISK"
(
	cd "$work"
	zstd -dc "$BASE_RAMDISK" | cpio -idmu --quiet
)

# Replace the normal install/rootfs init with the hardware self-test init.
rm -f "$work/init"
cp "$HERE/init" "$work/init"
chmod 755 "$work/init"
cp "$HERE/selftest.sh" "$work/selftest.sh"
chmod 755 "$work/selftest.sh"
mkdir -p "$work/bin"
ln -sf /selftest.sh "$work/bin/selftest"

# Place firmware at the paths current A71 DTS firmware-name properties use.
# The base ramdisk already carries A71 adsp/cdsp/a615_zap/ipa_fws/ath10k/qca
# firmware; move them to qcom/sm7150/samsung/a71 instead of duplicating.
FW=$work/lib/firmware
FW_A71=$FW/qcom/sm7150/samsung/a71
mkdir -p "$FW_A71"

# Keep the legacy flat paths for the currently flashed older DTB and also
# expose the same files under the board path used by current master DTS.
for pat in adsp cdsp; do
	for f in "$FW/$pat".*; do
		[ -f "$f" ] || continue
		cp "$f" "$FW_A71/${f##*/}"
	done
done
for f in "$FW"/qcom/a615_zap.*; do
	[ -f "$f" ] || continue
	cp "$f" "$FW_A71/${f##*/}"
done

# The small stock IPA ELF loads from the same board directory.
for ipa in "$REPO/firmware/qcom/sm7150/samsung/a71/ipa_fws.elf" \
	/usr/lib/firmware/qcom/sm7150/samsung/a71/ipa_fws.elf; do
	if [ -f "$ipa" ]; then
		cp "$ipa" "$FW_A71/ipa_fws.elf"
		break
	fi
done

# Touch firmware is also built into the kernel, but keep it in the ramdisk
# so a stale vmlinux can still probe the touchscreen.
if [ -d "$REPO/firmware/tsp_sec" ]; then
	mkdir -p "$FW/tsp_sec"
	for f in "$REPO"/firmware/tsp_sec/*.bin; do
		[ -f "$f" ] && cp "$f" "$FW/tsp_sec/${f##*/}"
	done
fi

# Keep the legacy split ipa_fws.* files for older DTBs as well.

echo "== packing ramdisk"
(
	cd "$work"
	find . -print | cpio -o -H newc --quiet | zstd -19 -T0 -q -c
) > "$OUT_RAMDISK"
ls -l "$OUT_RAMDISK"

echo "== packing boot image"
if [ -f "$TEMPLATE" ]; then
	python3 "$TOOL" pack --from "$TEMPLATE" \
		--kernel "$KERNEL" --ramdisk "$OUT_RAMDISK" --dtb "$DTB" \
		--out "$OUT_IMG"
else
	python3 "$TOOL" pack \
		--kernel "$KERNEL" --ramdisk "$OUT_RAMDISK" --dtb "$DTB" \
		--out "$OUT_IMG"
fi

ls -l "$OUT_IMG"
echo "built: $OUT_IMG"
