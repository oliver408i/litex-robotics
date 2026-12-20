#!/usr/bin/env python3
# Dump the lvgltest firmware's RAM log ring (0x40bf0000) over Etherbone.
import struct
from litex.tools.remote.comm_udp import CommUDP
BASE, TEXT, SIZE = 0x40bf0000, 0x40bf0010, 0xe000
c = CommUDP("192.168.0.51", 1234, timeout=0.5); c.open()
magic, n = c.read(BASE), c.read(BASE + 4)
print(f"magic {magic:08x} total {n} bytes")
words = []
for i in range(0, SIZE // 4, 255):
    words += c.read(TEXT + 4 * i, min(255, SIZE // 4 - i), burst="incr")
ring = struct.pack(f"<{len(words)}I", *words)
text = ring[n % SIZE:] + ring[:n % SIZE] if n > SIZE else ring[:n]
print(text.decode(errors="replace")[-4000:])
c.close()
