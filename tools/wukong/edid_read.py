#!/usr/bin/env python3
# Read + decode the monitor's EDID through the LiteX BIOS over the JTAG console
# server (tools/jtag_console_server.py on localhost:20002).
#   edid_read.py <csr.csv>
import re, socket, sys, time

csr = {}
for line in open(sys.argv[1]):
    f = line.strip().split(",")
    if len(f) >= 3 and f[0] == "csr_register":
        csr[f[1]] = int(f[2], 0)

s = socket.socket()
for _ in range(25):
    try:
        s.connect(("localhost", 20002)); break
    except OSError:
        time.sleep(0.2)
s.settimeout(0.1)

def drain(t):
    out, end = b"", time.time() + t
    while time.time() < end:
        try:
            d = s.recv(4096)
            if d:
                out += d; end = max(end, time.time() + 0.4)  # extend while data flows
        except socket.timeout:
            pass
    return out.decode(errors="replace")

def cmd(c, t=1.0):
    for ch in (c + "\r").encode():
        s.send(bytes([ch])); time.sleep(0.02)
    return drain(t)

drain(0.5)
cmd("")
if "hdmi_hpd_in" in csr:
    print("HPD:", cmd(f"mr 0x{csr['hdmi_hpd_in']:08x} 4").strip().splitlines()[1:2])
print(cmd("i2c_scan", 2.0))

edid = []
for blk in range(4):               # base block + up to 3 extensions
    out = cmd(f"i2c_read 0x50 0x{blk*128 & 0xff:02x} 128", 2.0) if blk < 2 else ""
    if blk >= 2:
        break                      # >256 B needs the E-DDC segment pointer (0x30); skip
    data = []
    for m in re.finditer(r"0x[0-9a-fA-F]{8}  ((?:[0-9a-fA-F]{2} ){16})", out):
        data += [int(x, 16) for x in m.group(1).split()]
    if len(data) != 128:
        print(f"block {blk}: got {len(data)} bytes\n{out}")
        break
    edid += data
    if blk == 0 and data[126] == 0:
        break

if len(edid) < 128:
    sys.exit("no EDID")
b = edid
print("raw base block:")
for i in range(0, 128, 16):
    print(f"  {i:02x}: " + " ".join(f"{x:02x}" for x in b[i:i+16]))
print("header ok:", b[0:8] == [0, 255, 255, 255, 255, 255, 255, 0],
      " checksum ok:", sum(b[:128]) % 256 == 0)
m = (b[8] << 8) | b[9]
mfg = "".join(chr(((m >> sh) & 31) + 64) for sh in (10, 5, 0))
print(f"mfg {mfg} product 0x{b[11]<<8|b[10]:04x} week {b[16]} year {1990+b[17]} EDID {b[18]}.{b[19]}")
print("digital input:", bool(b[20] & 0x80), f" size {b[21]}x{b[22]} cm")
est = {35: ["720x400@70", "720x400@88", "640x480@60", "640x480@67", "640x480@72", "640x480@75", "800x600@56", "800x600@60"],
       36: ["800x600@72", "800x600@75", "832x624@75", "1024x768@87i", "1024x768@60", "1024x768@70", "1024x768@75", "1280x1024@75"]}
print("established:", [n for byte, names in est.items() for bit, n in enumerate(names) if b[byte] & (0x80 >> bit)])
std = []
for i in range(38, 54, 2):
    if b[i] == 1 and b[i+1] == 1:
        continue
    h = (b[i] + 31) * 8
    ar = {0: (16, 10), 1: (4, 3), 2: (5, 4), 3: (16, 9)}[b[i+1] >> 6]
    std.append(f"{h}x{h*ar[1]//ar[0]}@{(b[i+1] & 63) + 60}")
print("standard:", std)

def dtd(d):
    pc = (d[0] | d[1] << 8) * 10e3
    ha = d[2] | (d[4] & 0xf0) << 4; hb = d[3] | (d[4] & 0x0f) << 8
    va = d[5] | (d[7] & 0xf0) << 4; vb = d[6] | (d[7] & 0x0f) << 8
    hfp = d[8] | (d[11] & 0xc0) << 2; hs = d[9] | (d[11] & 0x30) << 4
    vfp = d[10] >> 4 | (d[11] & 0x0c) << 2; vs = d[10] & 15 | (d[11] & 3) << 4
    hz = pc / ((ha + hb) * (va + vb))
    return f"{ha}x{va}@{hz:.2f} pix {pc/1e6:.3f} MHz  htot {ha+hb} (fp {hfp} sync {hs})  vtot {va+vb} (fp {vfp} sync {vs})"

for i in range(54, 126, 18):
    d = b[i:i+18]
    if d[0] or d[1]:
        print("DTD:", dtd(d))
    elif d[3] == 0xfc:
        print("name:", bytes(d[5:18]).decode(errors="replace").strip())
    elif d[3] == 0xfd:
        print(f"range: V {d[5]}-{d[6]} Hz, H {d[7]}-{d[8]} kHz, max pix {d[9]*10} MHz")
print("extensions:", b[126])
if len(edid) >= 256 and edid[128] == 2:
    e = edid[128:256]
    dofs = e[2]
    i = 4
    while i < dofs:
        tag, ln = e[i] >> 5, e[i] & 31
        if tag == 2:
            print("CEA VICs:", [x & 0x7f for x in e[i+1:i+1+ln]], "(4=720p60, 16=1080p60, 19=720p50, 62=720p30)")
        if tag == 3 and e[i+1:i+4] == [0x03, 0x0c, 0x00]:
            print("HDMI VSDB present (sink is HDMI, not DVI-only)")
        i += 1 + ln
    j = dofs
    while j + 18 <= 127 and (e[j] or e[j+1]):
        print("ext DTD:", dtd(e[j:j+18])); j += 18
