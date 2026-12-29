#!/usr/bin/env python3
"""Auto-pair an Apple Magic Keyboard or Magic Mouse on BlueZ 5.8x (Ubuntu 26.04).

Apple Magic Keyboards require confirming a SSP passkey quickly before timeout.
Usage:
  1. Put your Apple Magic Keyboard/Mouse into pairing mode (switch OFF -> ON).
  2. Run: python3 pair-apple-bt.py AA:BB:CC:DD:EE:FF
"""
import os
import pty
import select
import sys
import time

if len(sys.argv) != 2:
    print(f"Usage: {sys.argv[0]} <BLUETOOTH_MAC_ADDRESS>")
    sys.exit(1)

MAC = sys.argv[1].upper()
pid, fd = pty.fork()
if pid == 0:
    os.execvp("bluetoothctl", ["bluetoothctl"])


def read_for(secs: float, auto_yes: bool = False) -> str:
    buf = ""
    end = time.time() + secs
    while time.time() < end:
        r, _, _ = select.select([fd], [], [], 0.2)
        if r:
            try:
                data = os.read(fd, 4096).decode(errors="ignore")
                buf += data
                if auto_yes and ("Confirm passkey" in buf or "(yes/no)" in buf):
                    os.write(fd, b"yes\n")
                    buf += "\n[AUTO-CONFIRMED PASSKEY]\n"
                    auto_yes = False
                if "Pairing successful" in buf or "Failed to pair" in buf:
                    time.sleep(0.5)
                    break
            except OSError:
                break
    return buf


def send(cmd: str, wait: float = 1.0, auto_yes: bool = False) -> str:
    os.write(fd, (cmd + "\n").encode())
    return read_for(wait, auto_yes=auto_yes)


print(send("power on", 0.5))
print(send("agent KeyboardDisplay", 0.5))
print(send("default-agent", 0.5))
print(send("scan on", 6.0))
print(send(f"pair {MAC}", 12.0, auto_yes=True))
print(send(f"trust {MAC}", 1.0))
print(send(f"connect {MAC}", 5.0))
print(send("scan off", 0.5))
print(send(f"info {MAC}", 1.0))
send("quit", 0.2)
os.close(fd)
