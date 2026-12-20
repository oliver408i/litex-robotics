#!/usr/bin/env python3
# Load a binary into a LiteX SoC through the BIOS serial boot (SFL), without a
# terminal: plain pyserial, no tty/pty (litex_term needs a real tty and fights
# the shell's). Resets the SoC over Etherbone so the BIOS hits its serial-boot
# window, uploads one frame at a time (waits for each 'K'), jumps, then copies
# console output to stdout for --listen seconds.
#   sfl_load.py image.bin [--addr 0x40000000] [--port /dev/ttyUSB0]
#               [--eb 192.168.0.51] [--listen 30]
import argparse, sys, time
import serial
from litex.tools.litex_term import crc16
from litex.tools.remote.comm_udp import CommUDP

MAGIC_REQ = b"sL5DdSMmkekro"
MAGIC_ACK = b"z6IHG7cYDID6o\n"

def frame(cmd, payload):
    return bytes([len(payload)]) + crc16(cmd + payload).to_bytes(2, "big") + cmd + payload

p = argparse.ArgumentParser()
p.add_argument("image")
p.add_argument("--addr", default="0x40000000")
p.add_argument("--port", default="/dev/ttyUSB0")
p.add_argument("--eb", default="192.168.0.51")
p.add_argument("--listen", type=float, default=30)
a = p.parse_args()
addr = int(a.addr, 0)
data = open(a.image, "rb").read()

s = serial.Serial(a.port, 115200, timeout=0.05)
s.reset_input_buffer()
c = CommUDP(a.eb, 1234, timeout=1); c.open(); c.write(0xf0000000, 1); c.close()  # ctrl_reset

buf, t = b"", time.time()
while MAGIC_REQ not in buf:
    buf = (buf + s.read(256))[-4096:]
    if time.time() - t > 20:
        sys.exit("no serial-boot request from the BIOS")
s.write(MAGIC_ACK)
print(f"sfl: uploading {len(data)} B to {addr:#x}", flush=True)

CHUNK = 251
for off in range(0, len(data), CHUNK):
    payload = (addr + off).to_bytes(4, "big") + data[off:off + CHUNK]
    for attempt in range(5):
        s.write(frame(b"\x01", payload))
        ack, t = b"", time.time()
        while not ack and time.time() - t < 2:
            ack = s.read(1)
        if ack == b"K":
            break
    else:
        sys.exit(f"sfl: no ack at offset {off} (last {ack!r})")
s.write(frame(b"\x02", addr.to_bytes(4, "big")))
print("sfl: jumped", flush=True)

t = time.time()
while time.time() - t < a.listen:
    out = s.read(4096)
    if out:
        sys.stdout.write(out.decode(errors="replace").replace("\r", ""))
        sys.stdout.flush()
