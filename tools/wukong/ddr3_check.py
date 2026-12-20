#!/usr/bin/env python3
"""DDR3 write/readback check over Etherbone (no CPU involvement).

    ddr3_check.py [base] [KiB]      default 0x48000000, 256 KiB

Writes seeded random words, reads them back 3 times, prints bad-word count and a
histogram of flipped bit positions (stuck/flipped DQ lanes show up as a few hot bits).
Wait for the BIOS to finish DDR3 init after programming (~10 s) before running it, or
the wishbone bus can wedge until the next reprogram.
"""
import random, sys
from litex.tools.remote.comm_udp import CommUDP
B = int(sys.argv[1], 0) if len(sys.argv) > 1 else 0x48000000
N = (int(sys.argv[2]) if len(sys.argv) > 2 else 256) * 1024
import os
c = CommUDP("192.168.0.51", 1234, timeout=float(os.environ.get("EB_TIMEOUT", "0.5"))); c.open()
rng = random.Random(7)
words = [rng.getrandbits(32) for _ in range(N // 4)]
import time
PACE = float(os.environ.get("EB_PACE", "0.001"))  # s between write packets: bursts wedge Etherbone (seen via the SBC bridge)
for i in range(0, len(words), 255):
    c.write(B + 4*i, words[i:i+255]); time.sleep(PACE)
worst = 0
for rep in range(3):
    got = []
    for i in range(0, N // 4, 255): got += c.read(B + 4*i, min(255, N//4 - i), burst="incr")
    bad = [(i, got[i] ^ words[i]) for i in range(len(words)) if got[i] != words[i]]
    bits = {}
    for i, x in bad:
        for b in range(32):
            if x >> b & 1: bits[b] = bits.get(b, 0) + 1
    print(f"read {rep}: {len(bad)} bad words; flipped bit histogram {dict(sorted(bits.items()))}")
    worst = max(worst, len(bad))
c.close()
sys.exit(1 if worst else 0)
