#!/usr/bin/env python3
"""DAU command mode over the network, end to end (no FPGA CPU involved).

    dau_net_test.py <csr.csv> [--buf 1] [--seed N] [--op6]

1. uploads an ARGB image (random alpha incl. 0/255) and an A8 mask into the resource heap
   with NetDisplayRx WRITE_8888 to buf 3 (raw bytes);
2. reads the target region of framebuffer `buf` (default 1) over Etherbone;
3. runs DAU ops (FILL, FILL_OPA, FILL_MASK from the heap, BLEND_ARGB from the heap, COPY)
   as REGSEQ packets: write the DAU CSRs, op.start, then WAIT until dau_status.busy == 0
   (the receiver's parser waits too, so later packets cannot race the DAU);
   With --op6 the ops go out instead as compact NetDisplayRx op 6 records (20 B each,
   hardware address computation, DAU command FIFO) in ONE packet, followed by one REGSEQ
   WAIT dau_status.busy == 0 as the fence;
4. reads the region back and compares every pixel with the DAU simulation model
   (fpga-mcu sim/test_dau.py).
"""
import os, random, socket, struct, sys
sys.path.insert(0, "/workspace/vscode-linux/fpga-mcu/sim")
import test_dau as M                                           # noqa: E402 (model only)
from litex.tools.remote.comm_udp import CommUDP                # noqa: E402

csr = {l.split(',')[1]: int(l.split(',')[2], 0) for l in open(sys.argv[1]) if l.startswith('csr_register')}
BUF = int(sys.argv[sys.argv.index("--buf") + 1]) if "--buf" in sys.argv else 1
SEED = int(sys.argv[sys.argv.index("--seed") + 1]) if "--seed" in sys.argv else 1
OP6 = "--op6" in sys.argv
STRIDE = 4096
eb = CommUDP("192.168.0.51", 1234, timeout=float(os.environ.get("EB_TIMEOUT", "2"))); eb.open()
FB = eb.read(csr[f"netdisp_fb{BUF}"])
HEAP = eb.read(csr["netdisp_heap"])
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(1.0)
DST = ("192.168.0.51", 5000)
fid = [100]


def hdr(op, x=0, y=0, n=0, buf=0, frame=0):
    return struct.pack("<HBBHHHHHBB", 0x4644, 1, op, frame, 0, x, y, n, buf, 0)


def regseq(steps):
    fid[0] += 1
    s.sendto(hdr(5, n=len(steps), frame=fid[0]) + b"".join(steps), DST)
    while True:
        d, _ = s.recvfrom(256)
        if d[3] == 0x85 and struct.unpack("<H", d[4:6])[0] == fid[0]:
            status = struct.unpack("<H", d[6:8])[0]
            nr = struct.unpack("<I", d[8:12])[0]
            return status, list(struct.unpack(f"<{nr}I", d[16:16 + 4 * nr]))


def W(addr, val): return struct.pack("<4I", 1, addr, val, 0)
def WAIT(addr, val, mask): return struct.pack("<4I", 3, addr, val, mask)


def heap_write(x, y, words):           # one row of 32-bit words at heap (x, y)
    for i in range(0, len(words), 363):
        chunk = words[i:i + 363]
        s.sendto(hdr(2, x + i, y, len(chunk), buf=3) + struct.pack(f"<{len(chunk)}I", *chunk), DST)


def eb_read(addr, nbytes):
    words = []
    for i in range(0, nbytes // 4, 255):
        words += eb.read(addr + 4 * i, min(255, nbytes // 4 - i), burst="incr")
    return bytearray(struct.pack(f"<{len(words)}I", *words))


rng = random.Random(SEED)
# ---- resources in the heap ------------------------------------------------------------
IW, IH = 40, 24                        # ARGB image at heap (0, 0)
img = []
for _ in range(IW * IH):
    a = rng.choice([0, 255, rng.randint(1, 254)])
    img.append(a << 24 | rng.getrandbits(24))
for y in range(IH):
    heap_write(0, y, img[y * IW:(y + 1) * IW])
MW, MH = 32, 20                        # A8 mask at heap byte offset (256*4, 0), 4 px per word
mask = [rng.choice([0, 255, rng.randint(1, 254)]) for _ in range(MW * MH)]
for y in range(MH):
    row = mask[y * MW:(y + 1) * MW]
    heap_write(256, y, [row[i] | row[i+1] << 8 | row[i+2] << 16 | row[i+3] << 24 for i in range(0, MW, 4)])
# make sure the uploads landed before the DAU reads them (STATUS round trip = in order)
s.sendto(hdr(4), DST); s.recvfrom(64)

# ---- ops (offsets relative to the framebuffer / heap) ----------------------------------
K = M
ops = [
    dict(kind=K.KIND_FILL,       x=10,  y=10, w=120, h=40, color=0x00336699, opa=255),
    dict(kind=K.KIND_FILL_OPA,   x=60,  y=30, w=100, h=50, color=0x00ffcc00, opa=100),
    dict(kind=K.KIND_FILL_MASK,  x=20,  y=70, w=MW, h=MH, color=0x00ff2040, opa=200, src="mask"),
    dict(kind=K.KIND_BLEND_ARGB, x=150, y=20, w=IW, h=IH, color=0, opa=255, src="img"),
    dict(kind=K.KIND_BLEND_ARGB, x=170, y=60, w=IW, h=IH, color=0, opa=128, src="img"),
    dict(kind=K.KIND_COPY,       x=230, y=10, w=IW, h=IH, color=0, opa=255, src="img"),
]
ROWS = 100
COLS = 300
before_fb = eb_read(FB, ROWS * STRIDE)
heap_img = eb_read(HEAP, IH * STRIDE)

# local model memory: [framebuffer rows][heap rows], addresses relative to its start
mem = bytearray(before_fb) + bytearray(heap_img)
HOFF = ROWS * STRIDE
recs = []
for op in ops:
    mop = dict(kind=op["kind"], w=op["w"], h=op["h"], color=op["color"], opa=op["opa"],
               dst=op["y"] * STRIDE + 4 * op["x"], dst_stride=STRIDE, src=0, src_stride=STRIDE)
    if op.get("src") == "img":
        mop["src"] = HOFF
    elif op.get("src") == "mask":
        mop["src"] = HOFF + 256 * 4
    M.model(mem, mop)
    if OP6:                                 # compact record: buffers + pixel coordinates
        sbuf, sx = (3, 0) if op.get("src") == "img" else (3, 256 * 4) if op.get("src") == "mask" else (0, 0)
        recs.append(struct.pack("<5I", op["kind"] | BUF << 8 | sbuf << 10 | op["opa"] << 16,
                                op["x"] | op["y"] << 16, op["w"] | op["h"] << 16, sx, op["color"]))
        continue
    # ---- the same op on the FPGA, as one REGSEQ packet ---------------------------------
    src_addr = HEAP + (mop["src"] - HOFF) if op.get("src") else 0
    steps = [W(csr["dau_dst_addr"], FB + mop["dst"]), W(csr["dau_dst_stride"], STRIDE),
             W(csr["dau_src_addr"], src_addr), W(csr["dau_src_stride"], STRIDE),
             W(csr["dau_size"], op["h"] << 16 | op["w"]), W(csr["dau_color"], op["color"]),
             W(csr["dau_opa"], op["opa"]), W(csr["dau_op"], op["kind"] | 1 << 8),
             WAIT(csr["dau_status"], 0, 1)]
    status, _ = regseq(steps)
    if status & 0x8000:
        print(f"REGSEQ error on op {op}"); sys.exit(1)

if OP6:
    fid[0] += 1
    s.sendto(hdr(6, n=len(recs), frame=fid[0]) + b"".join(recs), DST)
    status, _ = regseq([WAIT(csr["dau_status"], 0, 1)])
    if status & 0x8000:
        print("REGSEQ fence timed out"); sys.exit(1)
    print(f"netdisp_dau_cmds {eb.read(csr['netdisp_dau_cmds'])} netdisp_dau_done {eb.read(csr['netdisp_dau_done'])}")

after = eb_read(FB, ROWS * STRIDE)
bad = 0
first = None
for y in range(ROWS):
    for x in range(COLS):
        a = y * STRIDE + 4 * x
        g = struct.unpack("<I", after[a:a + 4])[0] | 0xff000000
        e = struct.unpack("<I", mem[a:a + 4])[0] | 0xff000000
        if g != e:
            bad += 1
            first = first or (x, y, g, e)
names = {1: "FILL", 2: "FILL_OPA", 3: "FILL_MASK", 4: "COPY", 5: "BLEND_ARGB", 6: "BLEND_OPA"}
print(f"{len(ops)} DAU ops over {'op 6 records' if OP6 else 'REGSEQ'} ({', '.join(names[o['kind']] for o in ops)}) into buffer {BUF}: "
      + ("all pixels match the model" if not bad else f"{bad} pixels differ, first {first}"))
sys.exit(1 if bad else 0)
