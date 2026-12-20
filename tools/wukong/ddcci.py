#!/usr/bin/env python3
# DDC/CI VCP get/set through the SoC's bit-banged I2CMaster, via litex_server
# (Etherbone or jtagbone) on localhost:1234.
#   ddcci.py get <vcp>          e.g. get 0x10   (brightness)
#   ddcci.py set <vcp> <value>  e.g. set 0x10 30
import sys, time
from litex import RemoteClient

I2C_W, I2C_R = 0xf0002000, 0xf0002004
SCL, OE, SDA = 1, 2, 4
wb = RemoteClient(port=1234); wb.open()
st = {"scl": 1, "sda": 1}
def w(): wb.write(I2C_W, (SCL if st["scl"] else 0) | OE | (SDA if st["sda"] else 0))
def scl(v): st["scl"] = v; w()
def sda(v): st["sda"] = v; w()
def rd(): return wb.read(I2C_R) & 1
def start(): sda(1); scl(1); sda(0); scl(0)
def stop():  sda(0); scl(1); sda(1)
def wbyte(b):
    for i in range(8):
        sda((b >> (7 - i)) & 1); scl(1); scl(0)
    sda(1); scl(1); ack = rd() == 0; scl(0)
    return ack
def rbyte(ack):
    sda(1); v = 0
    for _ in range(8):
        scl(1); v = (v << 1) | rd(); scl(0)
    sda(0 if ack else 1); scl(1); scl(0); sda(1)
    return v

def ddc_write(payload):
    msg = [0x51, 0x80 | len(payload)] + payload
    cs = 0x6e
    for b in msg: cs ^= b
    start()
    ok = wbyte(0x37 << 1) and all(wbyte(b) for b in msg + [cs])
    stop()
    return ok

def ddc_read(n):
    start()
    if not wbyte(0x37 << 1 | 1):
        stop(); return None
    r = [rbyte(i < n - 1) for i in range(n)]
    stop()
    return r

def vcp_get(code):
    if not ddc_write([0x01, code]):
        return None
    time.sleep(0.05)
    r = ddc_read(11)
    if not r or r[2] != 0x02 or r[3] != 0:
        return None
    return r[6] << 8 | r[7], r[8] << 8 | r[9]

def vcp_set(code, val):
    return ddc_write([0x03, code, val >> 8, val & 0xff])

op, code = sys.argv[1], int(sys.argv[2], 0)
if op == "set":
    val = int(sys.argv[3], 0)
    print("set", "ACK" if vcp_set(code, val) else "NAK")
    time.sleep(0.1)  # DDC/CI: host waits >= 50 ms after a set before the next command
r = vcp_get(code)
print(f"VCP 0x{code:02x}: " + (f"current={r[1]} max={r[0]}" if r else "no valid reply"))
wb.close()
