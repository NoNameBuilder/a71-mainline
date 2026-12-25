# A71 hardware self-test initramfs

A minimal boot image that replaces the normal rootfs pivot/install `init`
with a hardware health check. It uses the existing kernel and DTB, mounts
`/proc`, `/sys`, `/dev`, debugfs and configfs, mounts the installed rootfs
and the stock firmware partitions read-only only to locate firmware files,
and prints one compact status line per hardware block:

```
✅ firmware: all required firmware files present
✅ display (DPU/DSI/panel): card0-DSI-1=connected; backlight:dsi0
🚫 WiFi (WCN3990): ath10k_snoc=1 netdev=none
   dmesg tail (last 10 lines):
   | ... up to ten matching dmesg lines ...
```

Legend: `✅` passed, `🚫` failed (followed by the last 10 relevant dmesg
lines), `⚠️` probe passed but the function is known to be partial/unsupported
in the current mainline drivers (camera capture, fingerprint, ADSP sensors, MST).

## What it does

- Does **not** mount the rootfs as `/`, does **not** run its init or any
  userspace. The rootfs is only mounted read-only at `/mnt/root` to look for
  `/usr/lib/firmware`; the stock `sda17`/`sda18` vfat firmware partitions are
  also mounted read-only and searched if firmware is missing from the ramdisk.
- Keeps legacy flat firmware names (`adsp.mdt`, `cdsp.mdt`, `qcom/a615_zap.mdt`,
  `ipa_fws.mdt`) for older DTBs and also exposes the same files under the
  `qcom/sm7150/samsung/a71/` paths current master DTS uses, and adds
  `ipa_fws.elf`.
- Copies missing `modem.*` (and any missing DSP firmware) from the mounted
  stock/module partitions into `/lib/firmware/qcom/sm7150/samsung/a71/` and
  links it into the flat legacy path when needed.
- Re-probes unbound devices once firmware is in place.
- Starts the modem remoteproc (the A71 MPSS PAS record has `auto_boot = false`).
- Runs checks for: clamshell clocks/regulators, CPU cpufreq/OSM, TSENS/PMIC
  thermal zones, BCL battery-limit zones, PMIC ADC, RTC, watchdog, UFS + UFS
  PHY, SD card controller, QCE crypto, UFS inline crypto, display panel/DSI/
  backlight, touchscreen, GPU, Venus video, USB DWC3/QUSB2, USB Type-C,
  charger, fuel gauge, battery hub, vibrator, flash/torch LEDs, modem, ADSP,
  CDSP, IPA, WiFi, Bluetooth, NFC, eSE, Q6DSP sound card, TAS2562, WCD937x,
  camera probe (CAMSS/CCI/3 sensors), grip sensors, keys/hall, fingerprint,
  ADSP sensors and MST.
- Writes the report to stdout/console, `/dev/tty0`, `/dev/kmsg` (so it also
  lands in pstore/ramoops) and `/tmp/a71-selftest.log`.
- Brings up a USB ACM+ECM gadget and an interactive shell on `/dev/ttyGS0`
  (`/dev/ttyACM0` on the host). It prints `/tmp/a71-selftest.log` on connect;
  `selftest` re-runs the checks, `cat /tmp/a71-selftest.log` shows the report.

## Build

```sh
A71_OUT=/home/signalss/a71-mainline/out ./tools/a71-selftest/build.sh
```

`A71_OUT` must contain the built `kernel`, `dtb` and zstd `ramdisk`.
Optional overrides: `A71_TEMPLATE` (boot image template used for header
geometry), `A71_BOOTIMG_TOOL`, `A71_IMG`. The build produces
`boot-a71-selftest.img` and `ramdisk-a71-selftest` in `A71_OUT`. Nothing is
flashed automatically. The script wraps whatever kernel/dtb/ramdisk are in
`A71_OUT`; rebuild the kernel/dtb first if you want to exercise newer master
changes than the last build output.

Flash `boot-a71-selftest.img` to the BOOT partition with the same
mechanism used for the normal boot image, boot it, and read the output on
the phone screen/console, in pstore, or through the USB ACM shell.
