# 🟢 Beginner ("Noob") Step-by-Step Guide: Ubuntu Desktop + External Monitor on Galaxy A71

Welcome! This guide assumes you have **never installed Linux on a phone before**. Every step is explained in plain English with copy-paste commands.

> ⚠️ **READ THIS FIRST — IMPORTANT WARNINGS:**
> 1. **This ONLY works on the Samsung Galaxy A71 4G (`SM-A715F` — Snapdragon 730 / `SM7150`).** Do **NOT** flash these files on the A71 5G (Exynos 980) or any other phone!
> 2. **Back up everything on your phone first!** Unlocking the bootloader and resizing partitions **will wipe your Android data**.
> 3. **Dual-boot safe:** When done properly, your Recovery partition stays untouched, so you can always switch back to Android or fix anything via `adb`.

---

## What You Need Before Starting

### Hardware
- **Samsung Galaxy A71 (`SM-A715F`)** with **unlocked bootloader**
- **A custom recovery installed** with root `adb` (we used **EvolutionX Recovery**, TWRP/OrangeFox also work)
- **A computer** (Windows, Mac, or Linux) + a good **USB-C data cable**
- **For an external monitor (optional, but awesome!):**
  - A **USB DisplayLink video adapter** (we used a **StarTech USB 3.0 to HDMI/DVI DisplayLink adapter**, model `USB32HDDVII` / USB ID `17e9:4301`) — *regular cheap USB-C-to-HDMI cables will NOT work because the A71 has no DisplayPort Alt-Mode hardware!*
  - A **passive USB-C to USB-A OTG adapter** (like a Scosche USB-C to USB-A adapter) or a **powered USB-C hub/dock**
  - A **Bluetooth keyboard & mouse** (or wired USB keyboard/mouse plugged into a USB hub)

### Software on Your PC/Mac
- **`adb`** (Android Platform Tools — [download here](https://developer.android.com/tools/releases/platform-tools))
- **Python 3** (for repacking `boot.img`)
- **`dtc`** (`device-tree-compiler`, optional if using the pre-patched `sm7150-samsung-a71-usbhost.dtb` from Releases)

---

## Step 1: Download the Files from GitHub

1. Clone or download this repository onto your computer:
   ```bash
   git clone https://github.com/noahmoussa2011-pixel/a71-mainline.git
   cd a71-mainline
   ```
2. Go to the **[Releases page](https://github.com/noahmoussa2011-pixel/a71-mainline/releases)** and download:
   - `Image.gz` (the mainline Linux `6.18.71` kernel)
   - `sm7150-samsung-a71-usbhost.dtb` (pre-patched for wired USB Host Mode)
   - `evdi.ko` (DisplayLink external monitor kernel driver)
   - `hid-magicmouse.ko` (Apple Magic Mouse 2 smooth scrolling driver)

---

## Step 2: Create a Dual-Boot Linux Partition on Your Phone

Boot your Galaxy A71 into **Recovery** (hold **Power + Volume Up** while plugged into your PC), enable **ADB**, and verify it connects:

```bash
adb devices
```

> 💡 **Before changing anything**, back up your current Android `boot` partition so you can always boot back into Android in 5 seconds!

```bash
adb shell "dd if=/dev/block/by-name/boot of=/tmp/android_boot_backup.img bs=1M"
adb pull /tmp/android_boot_backup.img ./android_boot_backup.img
```

Now check your partition table on `/dev/block/sda`:
```bash
adb shell "parted /dev/block/sda unit GB print"
```

You will see `userdata` (usually partition `#32` on the 128 GB A71). To dual-boot cleanly:
1. Shrink or recreate `userdata` to ~30 GB (for Android).
2. Create a new `ext4` partition at the end of `/dev/block/sda` (e.g., partition `#34`, ~75–80 GB) and name it `linux`.
3. Format it as `ext4`:
   ```bash
   adb shell "mke2fs -t ext4 -L linux /dev/block/sda34"
   ```
*(If your new partition number is different from `34`, remember your exact `/dev/sdaXX` number — you'll pass it as `--root /dev/sdaXX` in Step 5!)*

---

## Step 3: Install Ubuntu 26.04 ARM64 GNOME Desktop onto the Partition

You have two easy ways to get a stock Ubuntu 26.04 ARM64 desktop rootfs:

- **Option A (Easiest):** Use the GitHub Actions workflow `.github/workflows/build_ubuntu_gnome.yml` in this repo (fork the repo → Actions → run workflow) to generate a ready-to-flash `ubuntu-rootfs.tar.gz` or `.img`.
- **Option B (Manual `debootstrap` on any Linux box / WSL2):**
  Bootstrap `resolute` (`arm64`) and install `ubuntu-desktop-minimal`, `network-manager`, `openssh-server`, `bluez`, `rmtfs`, `pd-mapper`, `tqftpserv`, and `sudo`, then create a user (e.g., user `a71` with password `a71`).

Mount your new Linux partition inside Recovery and extract the rootfs onto it:
```bash
adb shell "mkdir -p /mnt/ubuntu && mount /dev/block/sda34 /mnt/ubuntu"
adb push ubuntu-rootfs.tar.gz /mnt/ubuntu/
adb shell "cd /mnt/ubuntu && tar -xzpf ubuntu-rootfs.tar.gz && rm ubuntu-rootfs.tar.gz"
```

---

## Step 4: Copy Your Phone's Own Firmware (GPU, Touchscreen, Wi-Fi, Bluetooth)

Your phone already contains all the official Qualcomm/Samsung firmware on its `vendor`, `modem`, and `apnhlos` partitions! Copy them into Ubuntu's `/lib/firmware` while still in Recovery:

```bash
adb shell '
mkdir -p /mnt/vendor /mnt/modem /mnt/ubuntu/lib/firmware/qcom/sm7150/samsung/a71 /mnt/ubuntu/lib/firmware/ath10k/WCN3990/hw1.0 /mnt/ubuntu/lib/firmware/tsp_sec /mnt/ubuntu/lib/firmware/qcom/venus-5.4

mount -o ro /dev/block/by-name/vendor /mnt/vendor 2>/dev/null || true
mount -o ro /dev/block/by-name/apnhlos /mnt/modem 2>/dev/null || true

# Copy Qualcomm DSP, GPU zap shader, touchscreen, and Bluetooth/Wi-Fi firmware
cp -a /mnt/vendor/firmware/* /mnt/ubuntu/lib/firmware/qcom/sm7150/samsung/a71/ 2>/dev/null || true
cp -a /mnt/modem/image/* /mnt/ubuntu/lib/firmware/qcom/sm7150/samsung/a71/ 2>/dev/null || true
cp -a /mnt/vendor/firmware/tsp_sec/* /mnt/ubuntu/lib/firmware/tsp_sec/ 2>/dev/null || true
cp -a /mnt/vendor/firmware/a630_* /mnt/ubuntu/lib/firmware/qcom/ 2>/dev/null || true
cp -a /mnt/vendor/firmware/bdwlan.bin /mnt/ubuntu/lib/firmware/ath10k/WCN3990/hw1.0/board.bin 2>/dev/null || true
'
```

> 💡 **Important Wi-Fi tip:** Make sure `/mnt/ubuntu/lib/firmware/ath10k/WCN3990/hw1.0/board.bin` is your phone's real `bdwlan.bin`, and **delete `board-2.bin`** if Ubuntu's `linux-firmware` package installed a generic one — the generic `board-2.bin` crashes `WCN3990` Wi-Fi on the A71!

---

## Step 5: Build & Flash Your `boot.img`

Because the Adreno 618 GPU and touchscreen load **before** `/` is mounted, we pack those tiny files (~1 MB) into an early-boot initramfs inside `boot.img` using our included Python script:

1. Pull the tiny early-boot firmware files into a folder `./a71-early-fw/` on your PC:
   - `a71-early-fw/a615_zap.{b00,b01,b02,mdt}` (flat path for kernel `6.18.71`)
   - `a71-early-fw/qcom/a630_sqe.fw` and `a71-early-fw/qcom/a630_gmu.bin`
   - `a71-early-fw/tsp_sec/y771_a71.bin`
2. Build `boot-ubuntu-a71.img` (replace `/dev/sda34` if your partition number differs):
   ```bash
   python3 a71-desktop/scripts/repack-boot.py \
     --kernel Image.gz \
     --dtb sm7150-samsung-a71-usbhost.dtb \
     --fw-dir ./a71-early-fw \
     --root /dev/sda34 \
     --landscape \
     --output boot-ubuntu-a71.img
   ```
3. Also copy `evdi.ko`, `hid-magicmouse.ko`, and the `a71-desktop/` folder into your Ubuntu home directory while in Recovery:
   ```bash
   adb push evdi.ko /mnt/ubuntu/lib/modules/6.18.71-g94b9c98e693c/extra/evdi.ko
   adb push hid-magicmouse.ko /mnt/ubuntu/lib/modules/6.18.71-g94b9c98e693c/extra/hid-magicmouse.ko
   adb push a71-desktop /mnt/ubuntu/home/a71/a71-desktop
   ```
4. Flash `boot-ubuntu-a71.img` and reboot:
   ```bash
   adb push boot-ubuntu-a71.img /tmp/boot-ubuntu-a71.img
   adb shell "dd if=/tmp/boot-ubuntu-a71.img of=/dev/block/by-name/boot bs=1M conv=fsync && sync && reboot"
   ```

In ~15 seconds, your Galaxy A71 will boot straight into **landscape Ubuntu 26.04 GNOME 50** with touchscreen and 3D acceleration!

---

## Step 6: Run the 1-Command Desktop Installer (DisplayLink, USB Host, Cursor Fix, App Store!)

1. Connect to your Wi-Fi in Ubuntu Settings.
2. Open **Terminal** on the phone (or SSH in via `ssh a71@a71.local`) and run:
   ```bash
   cd ~/a71-desktop/scripts
   ./install-desktop-fixes.sh
   sudo depmod -a "$(uname -r)" || true
   sudo reboot
   ```

This single script automatically sets up:
- ✅ **Wired USB Host Mode on every boot** (`a71-s2mu106-usb-host.service`)
- ✅ **DisplayLink 6.4.0 ARM64 + EVDI v1.15.1** for external monitors
- ✅ **Visible mouse cursor fix** (`MUTTER_DEBUG_DISABLE_HW_CURSORS=1`)
- ✅ **Adreno 618 Primary GPU pinning** (`61-mutter-primary-gpu.rules`)
- ✅ **Apple Magic Mouse 2 smooth scrolling** (`hid-magicmouse.ko`) + Magic Keyboard BlueZ fixes
- ✅ **GNOME Software App Store** with **Flathub ARM64** + `.deb` apps
- ✅ **Clean Ubuntu Dock** (hides all 30+ internal Android partitions!)

---

## Step 7: Plug In Your Monitor!

1. Plug your **USB-C to USB-A OTG adapter** (or powered USB hub) into the Galaxy A71.
2. Plug your **StarTech / DisplayLink USB adapter** into it and connect HDMI/DVI to your monitor.
3. Within 5–10 seconds, your **1080p@60Hz external monitor lights up automatically!**
4. Open **Settings → Displays** to make your external monitor the **Primary Display**.

---

## Pairing an Apple Magic Keyboard or Magic Mouse

1. Flip the keyboard/mouse power switch **OFF → ON** (blinking green LED).
2. Find its MAC address with `bluetoothctl scan on`, then run:
   ```bash
   python3 ~/a71-desktop/scripts/pair-apple-bt.py AA:BB:CC:DD:EE:FF
   ```
   It automatically confirms the passkey, bonds, trusts, and connects!

---

## How to Boot Back into Android (Dual-Boot!)

Want to go back to Android anytime? Just reboot into Recovery (**Power + Volume Up** while plugged in) and flash your saved Android `boot` backup:
```bash
adb push android_boot_backup.img /tmp/android_boot_backup.img
adb shell "dd if=/tmp/android_boot_backup.img of=/dev/block/by-name/boot bs=1M conv=fsync && sync && reboot"
```
To switch back to Ubuntu, flash `boot-ubuntu-a71.img` the exact same way!
