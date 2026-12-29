# 🔴 Advanced / Developer Technical Guide: Galaxy A71 Mainline Linux + Wired USB Host + DisplayLink

This document captures the exact hardware reverse engineering, register maps, kernel build flags, and Wayland multi-GPU fixes behind running bare-metal Ubuntu 26.04 GNOME 50 + wired 1080p DisplayLink on the **Samsung Galaxy A71 (`SM-A715F` / Qualcomm `SM7150`)**.

---

## 1. The Wired USB Host Mode Breakthrough (`S2MU106` Charger + MUIC)

### Why USB Host Doesn't Enumerate Out of the Box on `a71-mainline`
Even with `dr_mode = "host"` patched into `sm7150-samsung-a71.dtb`, live `/dev/mem` inspection confirms the Snapdragon SoC side is already 100% healthy:
- **xHCI (`0x0a600000`):** `USBCMD = 0x00000005` (running), `USBSTS = 0x00000000`, `PORTSC_USB2 (0x0a600420) = 0x0a0002a0` (`PP=1`, `PLS=5 RxDetect`, `CCS=0`).
- **DWC3 (`0x0a60c000`):** `GCTL = 0x00101000` (`PRTCAPDIR=HOST`), `GSTS = 0x7e800001` (`CURMOD=1 HOST`), `GUSB2PHYCFG0 = 0x00002400`.
- **QUSB2 v2 PHY (`0x088e2000`):** `PLL_STATUS (+0x1a0) = 0x17` (locked), `PORT_POWERDOWN (+0x210) = 0x22` (powered up), `PORT_TUNE1 (+0x240) = 0xb2`, `PORT_TUNE2 (+0x244) = 0x2b`.

The physical bottleneck is outside the SoC, in Samsung's **S2MU106 PMIC/Charger/MUIC/USB-PD IC** (whose mainline `drivers/usb/typec/tcpm/s2mu106.c` driver is currently a read-only probe):

1. **VBUS 5V Boost (`i2c-4 @ 0x3d` — `S2MU106` Charger):**
   Simply writing `0x05` (`REG_MODE_OTG | REG_MODE_BUCK`) to `CHG_CTRL0 (0x18)` does **not** bring up OTG boost cleanly.
   Samsung's downstream `s2mu106_charger_otg_control(ON)` (`drivers/battery_v2/s2mu106_charger.c`) executes an exact 8-step sequence:
   - `0x1B` (`CHG_CTRL3`): set bits `[5:4] = 0x20` (OTG/TX switches always ON)
   - `0x3B`: clear bits `[3:2] = 0x00` (input s/w current sense off) → `30 ms` delay
   - `0x21` (`CHG_CTRL9`): clear bit `4` (`0x10`) (keep `QBAT` ON even if BAT OCP) → `10 ms` delay
   - `0x3A`: clear bits `[1:0]` (`SET_SYNC = 0`)
   - `0x18` (`CHG_CTRL0`): write **`0x06`** (`REG_MODE_OTG | REG_MODE_CHG`, **clearing** `REG_MODE_BUCK` bit 0!) → `20 ms` delay
   - `0x94`: set bits `[3:2] = 0x0C` (OTG fault debounce 15 ms)
   - `0x1B` (`CHG_CTRL3`): set bits `[5:4] = 0x10` (default)
   - `0x3B`: set bits `[3:2] = 0x04` (input s/w current sense on)

   Live verification via the built-in **S2MU106 Power Meter** (`i2c-4 @ 0x3e`, `s2mu106_pmeter.c`):
   - `VCHGIN` (`0x12`, `0x13`): `((r12 << 4) | (r13 >> 4)) * 5` → **`5100 mV` (`5.10V` live on VBUS!)**
   - `IOTG` (`0x26`, `0x27`): `(r26 << 4) | (r27 >> 4)` → **`250–340 mA`** live load current when driving a DisplayLink adapter!
   - `CHG_STATUS2` (`0x3d` reg `0x10`): transitions from `0x83` → **`0xC3`**.

2. **The Active-Low `SWITCH_OPEN` Trap (`i2c-4 @ 0x3e` — `S2MU106` MUIC):**
   Even with 5.10V on VBUS, D+/D- remain physically isolated unless `S2MU106_REG_MUIC_CTRL1 (0x6D)` is configured properly:
   - Bit `4` (`MUIC_CTRL1_SWITCH_OPEN_MASK = 0x10`) is **ACTIVE-LOW**:
     - `0` = **all D+/D- switches OPEN (disconnected)**
     - `1` = **switches CLOSED (normal / connected)**
   - Bit `2` (`MUIC_CTRL1_MANUAL_SW_MASK = 0x04`): `0` = manual switch control (`MANUAL_SW_CTRL 0x70`), `1` = auto.
   - `MANUAL_SW_CTRL (0x70)`: `0x24` (`DM=001`, `DP=001` = route D-/D+ to AP USB).
   - Writing `0x70 = 0x24` and `0x6D = 0x12` (`SWITCH_OPEN=1 | WAIT=1`, `MANUAL_SW=0`) immediately flips `xHCI PORTSC_USB2` from `0x0a0002a0` → **`0x00000e43`** (High-Speed 480 Mbps connected) and enumerates plugged-in USB devices!

3. **USB-PD Controller (`i2c-3 @ 0x3c`):**
   - `0x18` (`PLUG_CTRL_PORT`): `0xE1` (DFP)
   - `0x19`: `0x61` (`DATA_ROLE_DFP | POWER_ROLE_SOURCE`)

All three are automated at boot by [`a71-s2mu106-usb-host.py`](../a71-s2mu106-usb-host.py) + [`a71-s2mu106-usb-host.service`](../systemd/a71-s2mu106-usb-host.service).

> **Upstream kernel note:** A proper kernel-space follow-up is to implement `s2mu106-charger` OTG regulator / `extcon` + `s2mu106-muic` switch control + `s2mu106` TCPM driver in-tree so `dr_mode = "otg"` can dynamically switch between Device and Host modes on CC attach without needing a static `dr_mode = "host"` DTB patch.

---

## 2. Why DisplayLink Over USB 2.0 (Not DisplayPort Alt-Mode)

The Galaxy A71 (`SM-A715F`) physically omits SuperSpeed / DP Alt-Mode lanes on its USB-C receptacle (USB 2.0 High-Speed only, `480 Mbps`). Using a USB DisplayLink DL-3xxx/5xxx adapter (such as the **StarTech `USB32HDDVII`**, VID/PID `17e9:4301`) with Synaptics' official ARM64 `displaylink-driver` (6.4.0) + kernel module **`evdi.ko` v1.15.1** delivers real hardware-composited **1920×1080@60Hz** video + USB HDMI audio directly over USB 2.0 High-Speed.

---

## 3. Building Kernel + `evdi.ko` + `hid-magicmouse.ko` via GitHub Actions

See [`.github/workflows/build_a71_linux.yml`](../../.github/workflows/build_a71_linux.yml). Key Kconfig requirements on top of `a71_defconfig`:
- **`CONFIG_MODULES=y` + `CONFIG_MODULE_UNLOAD=y`** — required for out-of-tree `evdi.ko` and loadable `hid-magicmouse.ko`.
- **`CONFIG_UIO=y`** — required built-in by `drivers/soc/qcom/rmtfs_mem.c` (upstream `d509937`).
- **`CONFIG_DRM_KMS_HELPER=y` + `CONFIG_DRM_GEM_SHMEM_HELPER=y` + `CONFIG_FB_DEVICE=y` + `CONFIG_I2C=y`** — required by `EVDI v1.15.1`.
- **`CONFIG_HID_MAGICMOUSE=m`** — enables capacitive touch scrolling, scroll acceleration, and 3-button emulation on Apple Magic Mouse 1 & 2 (`004C:0269`).
- **Build target:** Run `make -j$(nproc) Image.gz dtbs modules` (not `modules_prepare`) before building `evdi-src/module` so `Module.symvers` exists for `MODPOST`.
- **Fast standalone module builds:** Because `CONFIG_MODVERSIONS` is disabled, single `.ko` modules (like `hid-magicmouse.ko` in [`.github/workflows/build_magicmouse.yml`](../../.github/workflows/build_magicmouse.yml)) compile in ~20s with `modules_prepare` + `KBUILD_MODPOST_WARN=1` as long as `vermagic` matches `uname -r` exactly (watch out for trailing `+` from `scripts/setlocalversion` on dirty trees!).

---

## 4. `boot.img` v2 Layout & Early-Boot Firmware Initramfs

Galaxy A71 ABL expects Android Boot Image **Header Version 2**:
- `page_size = 4096`, `kernel_addr = 0x00008000`, `ramdisk_addr = 0x01000000`, `dtb_addr = 0x01f00000`
- Recommended cmdline:
  ```text
  root=/dev/sda34 rootwait rw console=tty0 video=DSI-1:panel_orientation=right_side_up clk_ignore_unused pd_ignore_unused loglevel=7
  ```
- **Flat firmware paths (post-`fcad13c`):** `sm7150-samsung-a71.dts` loads `a615_zap.mdt`, `adsp.mdt`, `cdsp.mdt`, `modem.mdt` from `/lib/firmware/` (root) and `qcom/venus-5.4/venus.mdt` for Venus. Pack `lib/firmware/a615_zap.*`, `lib/firmware/qcom/a630_{sqe.fw,gmu.bin}`, and `lib/firmware/tsp_sec/y771_a71.bin` into the gzipped `newc` cpio initramfs using [`repack-boot.py`](../scripts/repack-boot.py) (which also concatenates seamlessly onto an existing ramdisk!).

---

## 5. GNOME 50 Wayland + Adreno 618 (`FD618`) + DisplayLink EVDI Fixes

1. **Primary GPU Selection (`61-mutter-primary-gpu.rules`):**
   Because `evdi` initializes as `/dev/dri/card0` and `msm_dpu` as `/dev/dri/card1`, tag `msm_dpu` with `TAG+="mutter-device-preferred-primary"` so Mutter renders 3D acceleration on Adreno 618 (`FD618`) and blits to `card0`.
2. **Invisible Cursor Fix (`MUTTER_DEBUG_DISABLE_HW_CURSORS=1`):**
   GNOME 50 Mutter's hardware cursor plane on secondary `evdi` connectors renders invisible. Setting `MUTTER_DEBUG_DISABLE_HW_CURSORS=1` in `/etc/environment` and `~/.config/environment.d/90-evdi-cursor.conf` forces software cursor compositing into the EVDI framebuffer — completely fixing cursor visibility with zero noticeable overhead.
3. **Persistent Dual-Display Primary Config:**
   Configure via GNOME Settings or `org.gnome.Mutter.DisplayConfig.ApplyMonitorsConfig` (`method=1` immediate, saved in `~/.config/monitors.xml`).

---

## 6. WCN3990 Wi-Fi & BlueZ 5.88 Notes

- **Wi-Fi (`ath10k_snoc`):** Requires `rmtfs`, `pd-mapper`, and `tqftpserv` running. Copy the A71's stock `bdwlan.bin` to `/lib/firmware/ath10k/WCN3990/hw1.0/board.bin` and remove/disable generic `board-2.bin` (which crashes `wlan_process`).
- **Bluetooth (`BlueZ 5.88`):**
  - `/etc/bluetooth/input.conf`: `IdleTimeout=0`, `ClassicBondedOnly=false`, `UserspaceHID=true`
  - `/etc/bluetooth/main.conf`: `JustWorksRepairing = always`, `FastConnectable = true`, `AutoEnable = true`
  - Apple Magic Keyboard (`004C:0267`) advertises a blank name and uses SSP confirmation that times out quickly in GUI dialogs; [`pair-apple-bt.py`](../scripts/pair-apple-bt.py) drives `bluetoothctl` over a PTY and auto-accepts the passkey.
  - Apple Magic Mouse 2 (`004C:0269`) falls back to `hid-generic` (no scroll) unless `hid-magicmouse.ko` is loaded with `emulate_scroll_wheel=1 scroll_speed=45 scroll_acceleration=1 emulate_3button=1`.
