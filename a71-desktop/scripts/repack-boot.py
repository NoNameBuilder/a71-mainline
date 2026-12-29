#!/usr/bin/env python3
"""Pure-Python Android boot.img v2 builder/repacker for Samsung Galaxy A71 (SM-A715F).

Builds a flashable boot.img from:
  - Image.gz (mainline ARM64 kernel)
  - sm7150-samsung-a71.dtb (optionally auto-patched to dr_mode="host" via dtc)
  - Early-boot firmware directory (packed into a gzipped newc cpio initramfs)
    OR an existing boot.img whose ramdisk/header you want to reuse.

Example (building from scratch with your phone's firmware directory):
  python3 repack-boot.py \
    --kernel Image.gz \
    --dtb sm7150-samsung-a71.dtb \
    --fw-dir ./a71-early-fw \
    --root /dev/sda34 \
    --host-mode \
    --landscape \
    --output boot-ubuntu-a71.img
"""
import argparse
import gzip
import os
import shutil
import struct
import subprocess
import tempfile

PAGE_SIZE = 4096
KERNEL_ADDR = 0x00008000
RAMDISK_ADDR = 0x01000000
SECOND_ADDR = 0x00F00000
TAGS_ADDR = 0x00000100
DTB_ADDR = 0x01F00000
HEADER_VERSION = 2
HEADER_SIZE = 1660


def pad_page(data: bytes, page_size: int = PAGE_SIZE) -> bytes:
    rem = len(data) % page_size
    return data + (b"\x00" * (page_size - rem) if rem else b"")


def cpio_entry(path_str: str, data: bytes, mode: int, ino: int) -> bytes:
    path_b = path_str.encode() + b"\x00"
    hdr = (
        f"070701{ino:08x}{mode:08x}00000000000000000000000100000000"
        f"{len(data):08x}00000000000000000000000000000000"
        f"{len(path_b):08x}00000000"
    ).encode()
    chunk = hdr + path_b
    chunk += b"\x00" * ((4 - (len(chunk) % 4)) % 4)
    chunk += data
    chunk += b"\x00" * ((4 - (len(chunk) % 4)) % 4)
    return chunk


def build_fw_ramdisk(fw_dir: str) -> bytes:
    """Pack a directory tree under lib/firmware/ into a gzipped newc cpio archive."""
    cpio = bytearray()
    ino = 100
    seen_dirs = set()

    def ensure_dir(rel: str) -> None:
        nonlocal ino
        parts = rel.split("/")
        cur = ""
        for p in parts:
            cur = f"{cur}/{p}" if cur else p
            if cur not in seen_dirs:
                seen_dirs.add(cur)
                cpio.extend(cpio_entry(cur, b"", 0o040755, ino))
                ino += 1

    ensure_dir("lib/firmware")
    for root, _, files in os.walk(fw_dir):
        rel_root = os.path.relpath(root, fw_dir)
        target_dir = "lib/firmware" if rel_root == "." else f"lib/firmware/{rel_root}"
        ensure_dir(target_dir)
        for fn in sorted(files):
            full = os.path.join(root, fn)
            if os.path.isfile(full):
                data = open(full, "rb").read()
                cpio.extend(cpio_entry(f"{target_dir}/{fn}", data, 0o100644, ino))
                ino += 1

    cpio.extend(cpio_entry("TRAILER!!!", b"", 0, 0))
    return gzip.compress(bytes(cpio), compresslevel=9)


def patch_dtb_host_mode(dtb_path: str) -> bytes:
    with tempfile.TemporaryDirectory() as tmp:
        dts_path = os.path.join(tmp, "a71.dts")
        out_dtb = os.path.join(tmp, "a71_host.dtb")
        subprocess.check_call(["dtc", "-I", "dtb", "-O", "dts", "-o", dts_path, dtb_path])
        with open(dts_path) as f:
            dts = f.read()
        dts = dts.replace('dr_mode = "otg";', 'dr_mode = "host";')
        with open(dts_path, "w") as f:
            f.write(dts)
        subprocess.check_call(["dtc", "-I", "dts", "-O", "dtb", "-o", out_dtb, dts_path])
        return open(out_dtb, "rb").read()


def main() -> None:
    ap = argparse.ArgumentParser(description="Build/repack Galaxy A71 mainline Android boot.img v2")
    ap.add_argument("--kernel", required=True, help="Path to Image.gz")
    ap.add_argument("--dtb", required=True, help="Path to sm7150-samsung-a71.dtb")
    ap.add_argument("--fw-dir", help="Directory containing early-boot firmware (a615_zap.*, a630_sqe.fw, a630_gmu.bin, tsp_sec/y771_a71.bin)")
    ap.add_argument("--base-boot", help="Existing boot.img v2 to reuse ramdisk from")
    ap.add_argument("--root", default="/dev/sda34", help="Linux rootfs partition (default: /dev/sda34)")
    ap.add_argument("--host-mode", action="store_true", help="Patch DTB dr_mode from otg to host (for wired USB hubs/DisplayLink)")
    ap.add_argument("--landscape", action="store_true", help="Force landscape orientation on internal AMOLED panel")
    ap.add_argument("--output", required=True, help="Output boot.img path")
    args = ap.parse_args()

    kernel = open(args.kernel, "rb").read()
    dtb = patch_dtb_host_mode(args.dtb) if args.host_mode else open(args.dtb, "rb").read()

    ramdisk = b""
    if args.base_boot:
        src = open(args.base_boot, "rb").read()
        assert src[:8] == b"ANDROID!", "base-boot is not an Android boot image"
        k_sz, _, r_sz, _, _, _, _, pg, hv, _ = struct.unpack_from("<10I", src, 8)
        assert hv == 2, f"Expected header v2, got {hv}"
        r_off = pg + ((k_sz + pg - 1) // pg) * pg
        ramdisk = src[r_off : r_off + r_sz]
    if args.fw_dir:
        extra = build_fw_ramdisk(args.fw_dir)
        if ramdisk:
            ramdisk += b"\x00" * ((4 - (len(ramdisk) % 4)) % 4)
        ramdisk += extra

    cmdline_parts = [f"root={args.root}", "rootwait", "rw", "console=tty0"]
    if args.landscape:
        cmdline_parts.append("video=DSI-1:panel_orientation=right_side_up")
    cmdline_parts.extend(["clk_ignore_unused", "pd_ignore_unused", "loglevel=7"])
    cmdline_str = " ".join(cmdline_parts)
    cmdline = cmdline_str.encode()
    assert len(cmdline) < 512

    hdr = bytearray(PAGE_SIZE)
    hdr[0:8] = b"ANDROID!"
    struct.pack_into(
        "<10I", hdr, 8,
        len(kernel), KERNEL_ADDR,
        len(ramdisk), RAMDISK_ADDR,
        0, SECOND_ADDR,
        TAGS_ADDR, PAGE_SIZE,
        HEADER_VERSION, 0,
    )
    hdr[64 : 64 + len(cmdline)] = cmdline
    struct.pack_into("<IQIIQ", hdr, 1632, 0, 0, HEADER_SIZE, len(dtb), DTB_ADDR)

    out = bytes(hdr) + pad_page(kernel) + (pad_page(ramdisk) if ramdisk else b"") + pad_page(dtb)
    assert len(out) < 64 * 1024 * 1024, "boot.img exceeds 64 MiB partition!"
    with open(args.output, "wb") as f:
        f.write(out)
    print(f"Built {args.output} ({len(out) / (1024*1024):.2f} MiB)")
    print(f"  cmdline: {cmdline_str}")
    print(f"  kernel={len(kernel)} ramdisk={len(ramdisk)} dtb={len(dtb)}")


if __name__ == "__main__":
    main()
