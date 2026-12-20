#!/usr/bin/env python3
# Full DDC bus check over jtagbone (litex_server on localhost:1234): HPD, raw I2C
# bit-bang on the LiteX I2CMaster CSRs, EDID ext block, HDCP port, DDC/CI.
import sys, time
from litex import RemoteClient

I2C_W, I2C_R, HPD = 0xf0002000, 0xf0002004, 0xf0001800
SCL, OE, SDA = 1, 2, 4
wb = RemoteClient(port=1234); wb.open()

st = {"scl": 1, "sda": 1}
def w():
    wb.write(I2C_W, (SCL if st["scl"] else 0) | OE | (SDA if st["sda"] else 0))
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

def xfer(addr, wdata=b"", rlen=0, restart=True):
    """write wdata, then (repeated-start) read rlen. Returns (acked, bytes)."""
    out = []
    if wdata:
        start()
        if not wbyte(addr << 1):
            stop(); return False, []
        for b in wdata:
            if not wbyte(b):
                stop(); return False, []
        if not rlen or not restart:
            stop()
    if rlen:
        start()
        if not wbyte(addr << 1 | 1):
            stop(); return False, []
        out = [rbyte(i < rlen - 1) for i in range(rlen)]
        stop()
    return True, out

def hexs(b): return " ".join(f"{x:02x}" for x in b)

print(f"HPD pin (A3): {wb.read(HPD) & 1}")
print(f"idle lines: SDA reads {rd()} (1 = pulled up)")

# EDID extension block (128..255).
ok, ext = xfer(0x50, bytes([0x80]), 128)
print(f"\nEDID ext block (ack={ok}):")
for i in range(0, len(ext), 16):
    print(f"  {0x80+i:02x}: {hexs(ext[i:i+16])}")
if ext and ext[0] == 2:
    print(f"  CEA rev {ext[1]}, flags 0x{ext[3]:02x}: underscan={bool(ext[3]&0x80)} "
          f"basic_audio={bool(ext[3]&0x40)} YCbCr444={bool(ext[3]&0x20)} YCbCr422={bool(ext[3]&0x10)}")
    i, d = 4, ext[2]
    names = {1: "audio", 2: "video", 3: "vendor", 4: "speaker", 7: "extended"}
    while i < d:
        tag, ln = ext[i] >> 5, ext[i] & 31
        blk = ext[i+1:i+1+ln]
        extra = ""
        if tag == 3 and blk[:3] == [0x03, 0x0c, 0x00]:
            extra = f" HDMI-1.x VSDB phys addr {blk[3]>>4}.{blk[3]&15}.{blk[4]>>4}.{blk[4]&15}" + \
                    (f" max TMDS {blk[6]*5} MHz" if ln >= 7 else "")
        elif tag == 3 and blk[:3] == [0xd8, 0x5d, 0xc4]:
            extra = " HDMI-Forum VSDB"
        elif tag == 1:
            extra = " " + ", ".join(f"fmt{(blk[j]>>3)&15} {(blk[j]&7)+1}ch" for j in range(0, ln, 3))
        print(f"  block {names.get(tag, tag)} len {ln}: {hexs(blk)}{extra}")
        i += 1 + ln

# HDCP receiver port (8-bit 0x74 = 7-bit 0x3a).
ok, bksv = xfer(0x3a, bytes([0x00]), 5)
ok2, bcaps = xfer(0x3a, bytes([0x40]), 1)
ok3, bstat = xfer(0x3a, bytes([0x41]), 2)
print(f"\nHDCP 0x3a: Bksv {hexs(bksv)} (ones={sum(bin(x).count('1') for x in bksv)}, valid KSV has 20)")
if bcaps:
    c = bcaps[0]
    print(f"  Bcaps 0x{c:02x}: HDMI_CAPABLE={bool(c&0x80)} REPEATER={bool(c&0x40)} "
          f"READY={bool(c&0x20)} FAST={bool(c&0x10)} 1.1_FEATURES={bool(c&2)} FAST_REAUTH={bool(c&1)}")
if bstat:
    s = bstat[0] | bstat[1] << 8
    print(f"  Bstatus 0x{s:04x}: HDMI_MODE={bool(s & 0x1000)} (1 = sink thinks it gets HDMI, 0 = DVI)")

# DDC/CI (0x37): Get VCP feature 0x10 (brightness), then 0x12 (contrast).
def vcp_get(code):
    msg = [0x51, 0x82, 0x01, code]
    cs = 0x6e
    for b in msg: cs ^= b
    ok, _ = xfer(0x37, bytes(msg + [cs]))
    if not ok:
        return None
    time.sleep(0.05)
    ok, r = xfer(0x37, b"", 11)
    return r
for code, name in ((0x10, "brightness"), (0x12, "contrast")):
    r = vcp_get(code)
    if r is None:
        print(f"\nDDC/CI {name}: write NAK"); continue
    print(f"\nDDC/CI {name}: reply {hexs(r)}")
    if len(r) >= 10 and r[2] == 0x02:
        print(f"  result={'ok' if r[3]==0 else 'unsupported'} max={r[6]<<8|r[7]} current={r[8]<<8|r[9]}")

# Other responders seen in i2c_scan.
for a in (0x4a, 0x4b):
    ok, b = xfer(a, b"", 8)
    print(f"\n0x{a:02x}: ack={ok} raw read {hexs(b)}")
wb.close()
