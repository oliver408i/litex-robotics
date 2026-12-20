#!/usr/bin/env python3
# Upload files into the Wukong's DDR3 over Etherbone (CommUDP, no server).
#   eb_upload.py file@0xADDR [file@0xADDR ...]
# Writes are paced: Etherbone over UDP has no flow control, and unpaced
# 63-word bursts dropped whole packets (2026-11-10); 1 ms/packet gave 0 errors.
# Bursts stay <= 63 words for the 64-deep record FIFO. Afterwards 32 KB of an
# unused region is read through the bus so LiteX's 8 KB Wishbone L2 writes
# back any dirty lines: VexiiRiscv reads DDR3 via its own LiteDRAM port and
# would not see data still sitting in that L2. Prints zlib.crc32 per file to
# compare with the BIOS `crc <addr> <len>` command.
import struct, sys, time, zlib
from litex.tools.remote.comm_udp import CommUDP

BURST, PACE = 63, 1e-3
EVICT_BASE, EVICT_BYTES = 0x4f000000, 32 * 1024

c = CommUDP("192.168.0.51", 1234, timeout=0.5); c.open()
for arg in sys.argv[1:]:
    path, addr = arg.rsplit("@", 1)
    addr = int(addr, 0)
    data = open(path, "rb").read()
    data += b"\0" * (-len(data) % 4)
    words = list(struct.unpack(f"<{len(data)//4}I", data))
    t = time.time()
    for i in range(0, len(words), BURST):
        c.write(addr + 4 * i, words[i:i + BURST])
        time.sleep(PACE)
    dt = time.time() - t
    raw = open(path, "rb").read()
    print(f"{path}: {len(raw)} B -> {addr:#010x} in {dt:.1f}s "
          f"({len(raw)/dt/1024:.0f} KiB/s)  crc32={zlib.crc32(raw):08x}  "
          f"BIOS: crc {addr:#x} {len(raw):#x}")
for i in range(0, EVICT_BYTES // 4, BURST):
    c.read(EVICT_BASE + 4 * i, BURST, burst="incr")
print("L2 evicted")
c.close()
