#!/usr/bin/env python3
"""Send test frames to the Wukong network display receiver (gateware/netdisp.py, fix #20).

    netdisp_send.py [--host 192.168.0.51] [--port 5000] [--fmt 565|8888] [--frames N]
                    [--pattern bars|gradient|moving] [--pace-us 0] [--status]

Pure standard library (runs on the PC through the SBC bridge, or on the SBC itself).
Each frame: every row split into runs of up to 726 (RGB565) / 363 (XRGB8888) pixels,
one UDP packet each, into the back buffer; then FLIP with the packet count. The FPGA
replies once the scanout shows that buffer, with how many packets of the frame it got;
a short count means packets were lost and the frame is resent (up to 3 times).
"""
import argparse, socket, struct, sys, time

MAGIC, VER = 0x4644, 1
OP_565, OP_8888, OP_FLIP, OP_STATUS = 1, 2, 3, 4
W, H = 1024, 600

ap = argparse.ArgumentParser()
ap.add_argument("--host", default="192.168.0.51")
ap.add_argument("--port", type=int, default=5000)
ap.add_argument("--fmt", default="565", choices=["565", "8888"])
ap.add_argument("--frames", type=int, default=10)
ap.add_argument("--pattern", default="moving", choices=["bars", "gradient", "moving"])
ap.add_argument("--pace-us", type=float, default=0)
ap.add_argument("--status", action="store_true")
a = ap.parse_args()

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 << 20)
s.settimeout(0.5)
dst = (a.host, a.port)


def hdr(op, frame=0, seq=0, x=0, y=0, n=0, buf=0):
    return struct.pack("<HBBHHHHHBB", MAGIC, VER, op, frame, seq, x, y, n, buf, 0)


def reply():
    d, _ = s.recvfrom(64)
    m, v, op, fr, got, drops, rxp = struct.unpack("<HBBHHII", d[:16])
    return op, fr, got, drops, rxp


if a.status:
    s.sendto(hdr(OP_STATUS), dst)
    op, fr, got, drops, rxp = reply()
    print(f"status: op {op:#x} frame {fr} got {got} drops {drops} rx_packets {rxp}")
    sys.exit()

bpp = 2 if a.fmt == "565" else 4
run = 726 if bpp == 2 else 363
op_px = OP_565 if bpp == 2 else OP_8888


def color(x, y, t):
    if a.pattern == "bars":
        c = [(255, 255, 255), (255, 255, 0), (0, 255, 255), (0, 255, 0),
             (255, 0, 255), (255, 0, 0), (0, 0, 255), (0, 0, 0)][x * 8 // W]
    elif a.pattern == "gradient":
        c = (x * 255 // W, y * 255 // H, (x ^ y) & 255)
    else:  # moving: diagonal bands that shift every frame
        v = ((x + y + 8 * t) // 32) & 7
        c = ((v & 1) * 255, (v >> 1 & 1) * 255, (v >> 2 & 1) * 255)
    return c


def row_bytes(y, t):
    out = bytearray()
    for x in range(W):
        r, g, b = color(x, y, t)
        if bpp == 2:
            out += struct.pack("<H", (r >> 3) << 11 | (g >> 2) << 5 | (b >> 3))
        else:
            out += struct.pack("<I", r << 16 | g << 8 | b)
    return bytes(out)


# Precompute frames (the moving pattern repeats every 32 px of shift = 4 frames).
nvar = 4 if a.pattern == "moving" else 1
print(f"building {nvar} frame(s) of {W}x{H} {a.fmt} ...", flush=True)
frames = []
for t in range(nvar):
    pk = []
    for y in range(H):
        rb = row_bytes(y, t)
        for x0 in range(0, W, run):
            n = min(run, W - x0)
            pk.append((x0, y, n, rb[x0 * bpp:(x0 + n) * bpp]))
    frames.append(pk)

total_bytes = 0
t0 = time.time()
resends = 0
fid = 0
for f in range(a.frames):
    buf = (f + 1) & 1
    pk = frames[f % nvar]
    for attempt in range(3):
        fid = fid % 65535 + 1            # fresh, nonzero frame id per attempt (the FPGA counts per id)
        for seq, (x0, y, n, data) in enumerate(pk):
            s.sendto(hdr(op_px, fid, seq, x0, y, n, buf) + data, dst)
            total_bytes += 16 + len(data)
            if a.pace_us:
                end = time.perf_counter() + a.pace_us * 1e-6
                while time.perf_counter() < end:
                    pass
        s.sendto(hdr(OP_FLIP, fid, len(pk), 0, 0, len(pk), buf), dst)
        try:
            op, fr, got, drops, rxp = reply()
        except socket.timeout:
            print(f"frame {f}: no FLIP reply"); got = -1
        if got == len(pk):
            break
        resends += 1
        print(f"frame {f}: FPGA got {got}/{len(pk)} packets (drops total {drops if got >= 0 else '?'}), resending")
dt = time.time() - t0
print(f"{a.frames} frames in {dt:.2f} s = {a.frames/dt:.1f} fps, {total_bytes/dt/1e6:.1f} MB/s on the wire, "
      f"{resends} resend(s)")
