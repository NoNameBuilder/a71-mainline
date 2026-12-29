#!/usr/bin/env python3
"""Enable Samsung Galaxy A71 (SM-A715F) S2MU106 5V OTG boost + MUIC AP USB switch.

Turns on wired USB Host Mode on mainline Linux (for USB-A adapters, hubs, docks,
keyboards, mice, Ethernet, storage, and DisplayLink USB video adapters).

Register sequences verified against Samsung SM7150 downstream s2mu106_charger.c
and s2mu106-muic.c:
  - Charger (i2c-4 @ 0x3d): 8-step s2mu106_charger_otg_control(ON) -> ~5.10V VBUS
  - USB-PD  (i2c-3 @ 0x3c): advertise DFP + Source
  - MUIC    (i2c-4 @ 0x3e): MANUAL_SW_CTRL (0x70) = 0x24 (D-/D+ -> AP USB),
    MUIC_CTRL1 (0x6d) = 0x12 (SWITCH_OPEN=1 [active-low = CLOSED!], MANUAL_SW=0, WAIT=1)
"""
import fcntl
import os
import time

I2C_SLAVE_FORCE = 0x0706


def open_dev(bus: int, addr: int) -> int:
    fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)
    fcntl.ioctl(fd, I2C_SLAVE_FORCE, addr)
    return fd


def rd(fd: int, reg: int) -> int:
    os.write(fd, bytes([reg]))
    return os.read(fd, 1)[0]


def wr(fd: int, reg: int, val: int) -> None:
    os.write(fd, bytes([reg, val]))


def upd(fd: int, reg: int, val: int, mask: int) -> int:
    old = rd(fd, reg)
    new = (old & ~mask) | (val & mask)
    wr(fd, reg, new)
    return new


def main() -> None:
    chg = open_dev(4, 0x3D)
    muic = open_dev(4, 0x3E)
    pd = open_dev(3, 0x3C)
    try:
        # 1. Exact Samsung s2mu106_charger_otg_control(ON) sequence (5.10V VBUS OTG boost)
        upd(chg, 0x1B, 0x20, 0x30)   # CHG_CTRL3: OTG/TX switches always ON
        upd(chg, 0x3B, 0x00, 0x0C)   # Input s/w current sense off
        time.sleep(0.03)
        upd(chg, 0x21, 0x00, 0x10)   # CHG_CTRL9: QBAT on even if BAT OCP occurs
        time.sleep(0.01)
        upd(chg, 0x3A, 0x00, 0x03)   # SET_SYNC off
        upd(chg, 0x18, 0x06, 0x0F)   # CHG_CTRL0: REG_MODE_OTG | REG_MODE_CHG
        time.sleep(0.02)
        upd(chg, 0x94, 0x0C, 0x0C)   # OTG Fault debounce 15ms
        upd(chg, 0x1B, 0x10, 0x30)   # CHG_CTRL3: default
        upd(chg, 0x3B, 0x04, 0x0C)   # Input s/w current sense on

        # 2. S2MU106 USB-PD: advertise DFP + Source
        wr(pd, 0x18, 0xE1)
        wr(pd, 0x19, 0x61)

        # 3. S2MU106 MUIC: close D+/D- switches to AP USB
        #    Note: SWITCH_OPEN (bit 4 = 0x10) is ACTIVE-LOW (1 = CLOSED, 0 = OPEN!)
        wr(muic, 0x70, 0x24)         # MANUAL_SW_CTRL: D- = USB (001), D+ = USB (001)
        wr(muic, 0x6D, 0x12)         # MUIC_CTRL1: SWITCH_OPEN=1, MANUAL_SW=0, WAIT=1

        vchgin_mv = ((rd(muic, 0x12) << 4) | (rd(muic, 0x13) >> 4)) * 5
        iotg_ma = (rd(muic, 0x26) << 4) | (rd(muic, 0x27) >> 4)
        print(
            f"S2MU106 USB Host enabled: CHG_STS2=0x{rd(chg, 0x10):02x} "
            f"MUIC_CTRL1=0x{rd(muic, 0x6D):02x} MAN=0x{rd(muic, 0x70):02x} "
            f"VCHGIN={vchgin_mv}mV IOTG={iotg_ma}mA"
        )
    finally:
        os.close(chg)
        os.close(muic)
        os.close(pd)


if __name__ == "__main__":
    main()
