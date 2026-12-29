# Samsung Galaxy A71 (`SM-A715F`) — Mainline Ubuntu 26.04 Desktop + Wired External Monitor (DisplayLink)

Run **real, bare-metal Ubuntu 26.04.1 LTS (GNOME 50 Wayland)** dual-booted alongside Android on a **Samsung Galaxy A71 (`SM-A715F` / Snapdragon 730 `SM7150`)** — complete with **Adreno 618 3D GPU acceleration**, **native Wi-Fi & Bluetooth**, **real wired USB Host Mode** (via reverse-engineered Samsung `S2MU106` 5.1V OTG + MUIC switching), and a **real 1080p@60Hz external monitor over wired USB DisplayLink** (zero VNC/RDP shortcuts!).

> **Big credit:** The mainline Linux `6.18` SM7150 / Galaxy A71 kernel base comes from **[NoNameBuilder/a71-mainline](https://github.com/NoNameBuilder/a71-mainline)**. Samsung `S2MU106` register sequences were verified against **[eun0115/android_kernel_samsung_sm7150](https://github.com/eun0115/android_kernel_samsung_sm7150)**.

---

## Choose Your Guide

- ### 🟢 [Complete Beginner ("Noob") Tutorial](a71-desktop/docs/BEGINNER_GUIDE.md)
  Never installed Linux on a phone before? Start here! Plain-English explanations, warnings, what adapters you need, and copy-paste commands from start to finish — including how to dual-boot safely and get back to Android anytime.

- ### 🔴 [Advanced / Developer Guide](a71-desktop/docs/ADVANCED_GUIDE.md)
  Want the exact `S2MU106` I2C register reverse engineering, `DWC3`/`QUSB2` host notes, `boot.img` v2 repacking, out-of-tree `EVDI v1.15.1` & `hid-magicmouse.ko` compilation, GitHub Actions CI, and GNOME 50 Wayland multi-GPU fixes? Dive straight in here.

- ### 📦 [Prebuilt Binaries (GitHub Releases)](../../releases)
  Download the tested `6.18.71` kernel (`Image.gz`), `dr_mode="host"` DTB, `evdi.ko` (v1.15.1), and `hid-magicmouse.ko` ready to drop onto your A71.

---

---

## 💖 Support This Project (Donations)

If this saved you hours of work or brought your old Galaxy A71 back to life as a real Linux desktop, tips are hugely appreciated!

| Coin | Address |
| --- | --- |
| **Bitcoin (BTC)** | `bc1qmr340n5gcwmpetfazegr8falz2lqzmhmpqjug8` |
| **Litecoin (LTC)** | `LT8DYrTykWXr5fSwbv3tqZYXpVMoDZB61d` |

```text
BTC: bc1qmr340n5gcwmpetfazegr8falz2lqzmhmpqjug8
LTC: LT8DYrTykWXr5fSwbv3tqZYXpVMoDZB61d
```

---

## Hardware Status (Tested Live on `SM-A715F` 8GB/128GB)

| Feature | Status | Notes |
| --- | --- | --- |
| **OS & Desktop** | ✅ Working | Stock Ubuntu 26.04.1 LTS (ARM64) — GNOME 50 Wayland |
| **3D GPU Acceleration** | ✅ Working | Adreno 618 (`FD618` / Freedreno Mesa) |
| **Internal AMOLED + Touch** | ✅ Working | 2400×1080 landscape (`video=DSI-1:panel_orientation=right_side_up`) + `s6sy761` touchscreen |
| **Wired USB Host Mode** | ✅ Working | 480 Mbps High-Speed + 5.10V OTG VBUS via `a71-s2mu106-usb-host.service` |
| **Wired External Monitor (1080p@60Hz)** | ✅ Working | Via USB DisplayLink adapter (e.g., StarTech `USB32HDDVII`) + `EVDI v1.15.1` + `MUTTER_DEBUG_DISABLE_HW_CURSORS=1` |
| **Wi-Fi (`WCN3990`)** | ✅ Working | `ath10k_snoc` with stock `bdwlan.bin` + `rmtfs`/`pd-mapper`/`tqftpserv` |
| **Bluetooth 5 (`WCN3990`)** | ✅ Working | BlueZ 5.88 + Apple Magic Keyboard + Magic Mouse 2 smooth scrolling (`hid-magicmouse.ko`) |
| **HDMI / USB Audio** | ✅ Working | Audio out over DisplayLink HDMI or USB audio dongles |
| **Hardware Video Decode** | ✅ Loaded | `qcom-venus` (`venus-5.4`) |
| **App Store** | ✅ Working | GNOME Software + Flatpak / Flathub ARM64 + APT `.deb` |
| **Sleep / Wake** | ✅ Working | Screen sleep & wake cleanly |
| **Dual-Boot w/ Android** | ✅ Working | Dedicated GPT `linux` partition; Android + Recovery stay untouched |
| **DisplayPort Alt-Mode (USB-C)** | ❌ Hardware limit | The Galaxy A71 physically only wires USB 2.0 lanes to its USB-C port — **DisplayLink over USB** is the real wired monitor solution |
| **Built-in Phone Speakers (`ADSP`)** | 🚧 WIP | Upstream ADSP/WCD937x bring-up is still in progress; use HDMI audio, Bluetooth audio, or a USB-C/USB-A DAC |
| **Cameras / Cellular Calls** | 🚧 WIP | Not yet supported on mainline |

---

## What's Included in This Repo

```text
a71-desktop/
├── a71-s2mu106-usb-host.py          # Reverse-engineered Samsung S2MU106 5.1V OTG + MUIC USB Host activator
├── bluetooth/input.conf             # BlueZ fixes for Apple Magic Keyboard & Magic Mouse
├── docs/
│   ├── BEGINNER_GUIDE.md            # Step-by-step noob-friendly tutorial
│   └── ADVANCED_GUIDE.md            # Full S2MU106 register map, kernel & Wayland deep dive
├── modprobe/
│   ├── evdi.conf                    # EVDI DisplayLink module config
│   └── magicmouse.conf              # Smooth inertial scrolling & middle-click for Magic Mouse 2
├── scripts/
│   ├── install-desktop-fixes.sh     # 1-command Ubuntu desktop installer (DisplayLink, App Store, cursor fix, USB Host)
│   ├── pair-apple-bt.py             # Auto-pairing helper for Apple Magic Keyboard / Mouse
│   └── repack-boot.py               # Pure-Python Android boot.img v2 builder (dr_mode="host" + firmware initramfs)
├── systemd/
│   ├── a71-s2mu106-usb-host.service # Auto-enables wired USB Host Mode on every boot
│   └── displaylink-override.conf    # Loads custom-compiled evdi.ko before DisplayLinkManager starts
└── udev/
    ├── 61-mutter-primary-gpu.rules  # Keeps Adreno 618 as primary GPU when EVDI is active
    └── 99-a71-hide-android-parts.rules # Hides internal Android partitions from Ubuntu Dock

.github/workflows/
├── build_a71_linux.yml              # 1-click GitHub Actions builder for Image.gz + DTB + evdi.ko + hid-magicmouse.ko
└── build_magicmouse.yml             # Fast (~60s) standalone hid-magicmouse.ko builder
```

> **Note on proprietary firmware:** This repository does **not** redistribute Samsung proprietary firmware binaries (`y771_a71.bin`, `bdwlan.bin`, `a615_zap.*`, `adsp.*`, etc.). Both guides show you how to copy them directly from your own Galaxy A71's stock partitions in seconds.
