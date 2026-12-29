#!/usr/bin/env bash
# One-shot Galaxy A71 Ubuntu 26.04 GNOME Desktop setup script.
# Run this directly on your Galaxy A71 (via Terminal or SSH) after booting Ubuntu.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
KREL="$(uname -r)"

echo "=== Galaxy A71 Ubuntu 26.04 Desktop Setup (kernel: $KREL) ==="

echo "[1/9] Installing core desktop utilities, time sync, mDNS, Bluetooth manager, and App Store..."
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
  systemd-timesyncd avahi-daemon blueman epiphany-browser device-tree-compiler \
  python3 curl ca-certificates \
  gnome-software gnome-software-plugin-flatpak gnome-software-plugin-deb \
  flatpak packagekit appstream apt-config-icons

sudo systemctl enable --now systemd-timesyncd avahi-daemon
sudo flatpak remote-add --if-not-exists flathub https://dl.flathub.org/repo/flathub.flatpakrepo
sudo flatpak update --appstream -y || true
sudo appstreamcli refresh --force || true

echo "[2/9] Installing S2MU106 Wired USB Host Mode service (5.1V OTG + MUIC SWITCH_OPEN)..."
sudo install -m 0755 "$SCRIPT_DIR/a71-s2mu106-usb-host.py" /usr/local/sbin/a71-s2mu106-usb-host.py
sudo install -m 0644 "$SCRIPT_DIR/systemd/a71-s2mu106-usb-host.service" /etc/systemd/system/a71-s2mu106-usb-host.service
sudo systemctl daemon-reload
sudo systemctl enable a71-s2mu106-usb-host.service

echo "[3/9] Installing udev rules (Adreno 618 primary GPU + hide internal Android partitions)..."
sudo install -m 0644 "$SCRIPT_DIR/udev/61-mutter-primary-gpu.rules" /etc/udev/rules.d/61-mutter-primary-gpu.rules
sudo install -m 0644 "$SCRIPT_DIR/udev/99-a71-hide-android-parts.rules" /etc/udev/rules.d/99-a71-hide-android-parts.rules
sudo udevadm control --reload-rules

echo "[4/9] Fixing invisible mouse cursor on DisplayLink/EVDI under GNOME 50 Wayland..."
grep -q "MUTTER_DEBUG_DISABLE_HW_CURSORS" /etc/environment 2>/dev/null || \
  echo "MUTTER_DEBUG_DISABLE_HW_CURSORS=1" | sudo tee -a /etc/environment > /dev/null
mkdir -p "$HOME/.config/environment.d"
echo "MUTTER_DEBUG_DISABLE_HW_CURSORS=1" > "$HOME/.config/environment.d/90-evdi-cursor.conf"

echo "[5/9] Configuring BlueZ for Apple Magic Keyboard & Magic Mouse stability..."
sudo install -m 0644 "$SCRIPT_DIR/bluetooth/input.conf" /etc/bluetooth/input.conf
if [ -f /etc/bluetooth/main.conf ]; then
  sudo sed -i 's/^#JustWorksRepairing = never/JustWorksRepairing = always/' /etc/bluetooth/main.conf
  sudo sed -i 's/^#FastConnectable = false/FastConnectable = true/' /etc/bluetooth/main.conf
  sudo sed -i 's/^#AutoEnable=true/AutoEnable=true/' /etc/bluetooth/main.conf
fi
sudo systemctl restart bluetooth || true

echo "[6/9] Installing DisplayLink 6.4.0 ARM64 + EVDI 1.15.1 user-space drivers..."
TMPDL="$(mktemp -d)"
trap 'rm -rf "$TMPDL"' EXIT
curl -fsSL -o "$TMPDL/synaptics-keyring.deb" \
  "https://www.synaptics.com/sites/default/files/Ubuntu/pool/stable/main/all/synaptics-repository-keyring.deb"
sudo dpkg -i "$TMPDL/synaptics-keyring.deb" || true
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends displaylink-driver || true

sudo mkdir -p /etc/systemd/system/displaylink-driver.service.d
sudo install -m 0644 "$SCRIPT_DIR/systemd/displaylink-override.conf" \
  /etc/systemd/system/displaylink-driver.service.d/override.conf
sudo install -m 0644 "$SCRIPT_DIR/modprobe/evdi.conf" /etc/modprobe.d/evdi.conf
echo "evdi" | sudo tee /etc/modules-load.d/evdi.conf > /dev/null

echo "[7/9] Configuring hid-magicmouse smooth scrolling options..."
sudo install -m 0644 "$SCRIPT_DIR/modprobe/magicmouse.conf" /etc/modprobe.d/magicmouse.conf
echo "hid-magicmouse" | sudo tee /etc/modules-load.d/magicmouse.conf > /dev/null

echo "[8/9] Creating flat /lib/firmware symlinks for A71 mainline (GPU/ADSP/CDSP/Modem/Venus)..."
if [ -d /lib/firmware/qcom/sm7150/samsung/a71 ]; then
  for f in /lib/firmware/qcom/sm7150/samsung/a71/*; do
    bn="$(basename "$f")"
    [ ! -e "/lib/firmware/$bn" ] && sudo ln -sf "$f" "/lib/firmware/$bn"
  done
fi
if [ -f /lib/firmware/qcom/venus-5.4/venus.mbn ] && [ ! -e /lib/firmware/qcom/venus-5.4/venus.mdt ]; then
  sudo ln -sf /lib/firmware/qcom/venus-5.4/venus.mbn /lib/firmware/qcom/venus-5.4/venus.mdt
fi
# WCN3990 Wi-Fi: ensure generic board-2.bin does not override native A71 board.bin
if [ -f /lib/firmware/ath10k/WCN3990/hw1.0/board.bin ] && [ -f /lib/firmware/ath10k/WCN3990/hw1.0/board-2.bin ]; then
  sudo mv /lib/firmware/ath10k/WCN3990/hw1.0/board-2.bin /lib/firmware/ath10k/WCN3990/hw1.0/board-2.bin.disabled
fi

echo "[9/9] Masking geoclue (fixes 25s boot stall) and refreshing systemd..."
sudo systemctl mask geoclue.service || true
sudo systemctl daemon-reload

echo ""
echo "=== DONE! ==="
echo "Next:"
echo "  1. Copy evdi.ko and hid-magicmouse.ko from the GitHub Release into:"
echo "       /lib/modules/$KREL/extra/"
echo "     then run: sudo depmod -a $KREL"
echo "  2. Reboot and plug in your USB-C OTG adapter + DisplayLink monitor!"
