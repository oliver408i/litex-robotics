#!/usr/bin/env python3
"""Reboot the Orange Pi RV2 and leave it sitting at the U-Boot prompt (Linux not booted,
so the kernel's pinctrl never remuxes GPIO70-73 away from the SoC's primary JTAG).

    rv2_stop_in_uboot.py            reboot via ssh, catch the prompt, stay there
    rv2_stop_in_uboot.py --no-reboot   just catch the prompt (board already resetting)

U-Boot runs with bootdelay 0, so a key has to be sent continuously from the banner on.
Console: CH347 UART /dev/ttyACM0 115200. To continue booting later, type `boot` on the
console (or power-cycle).
"""
import re, subprocess, sys, time
import serial

s = serial.Serial("/dev/ttyACM0", 115200, timeout=0.05)
buf = b""


def pump(sec, until=None):
    global buf
    t = time.time()
    start = len(buf)
    while time.time() - t < sec:
        d = s.read(4096)
        if d:
            buf += d
            if until and re.search(until, buf[start:]):
                return True
    return False


s.reset_input_buffer()
if "--no-reboot" not in sys.argv:
    subprocess.Popen(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10",
                      "root@192.168.0.224", "systemctl reboot"],
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
if not pump(150, rb"U-Boot 20\d\d\.\d\d"):
    print("!! never saw the U-Boot banner"); sys.exit(2)
t = time.time()
while time.time() - t < 30:
    s.write(b" ")
    if pump(0.02, rb"=> "):
        break
else:
    print("!! no U-Boot prompt (boot continued)"); sys.exit(3)
time.sleep(0.3)
s.write(b"\x03")              # clear anything half-typed
pump(0.5)
s.write(b"version\r")
pump(2, rb"\n=> $")
print(buf.decode(errors="replace")[-400:].strip())
print("\n== RV2 is stopped at the U-Boot prompt (type `boot` on the console to continue) ==")
s.close()
