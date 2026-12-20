#!/usr/bin/env python3
# MCU-level soak of a Wukong LiteX SoC from the BIOS prompt.
#   soak_bios.py <bios.bin> <hours> [log]
# Loop until time is up:
#   - mem_test over all of main_ram (256 MB DDR3) -> "Memtest OK"
#   - CPU crc of the BIOS ROM == host zlib.crc32(bios.bin)
#   - sdcard_read 0 -> valid MBR (55aa), identical every iteration. sdcard_init
#     runs ONCE: re-init after a read shifts the next read by 8 bytes (LiteX
#     bug: block2mem DMA left enabled catches the SCR bytes).
# Meanwhile a host thread reads the whole ROM over Etherbone in 255-word bursts
# and compares it with bios.bin (bus + LiteEth + BRAM FIFO stress).
# Board must sit at litex> (send Q during the boot countdown).
import re, struct, sys, threading, time, zlib
import serial
from litex.tools.remote.comm_udp import CommUDP

bios_path, hours = sys.argv[1], float(sys.argv[2])
log = open(sys.argv[3] if len(sys.argv) > 3 else "soak.log", "a")
rom = open(bios_path, "rb").read()
rom_crc = zlib.crc32(rom)
padded = rom + b"\0" * (-len(rom) % 4)
ref = struct.unpack(f"<{len(padded)//4}I", padded)

def out(msg):
    line = f"{time.strftime('%H:%M:%S')} {msg}"
    print(line, flush=True); log.write(line + "\n"); log.flush()

s = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.2)

def cmd(text, until=b"litex\x1b[0m> ", timeout=120):
    s.reset_input_buffer()
    for ch in (text + "\n").encode():
        s.write(bytes([ch])); time.sleep(0.01)   # UART RX drops fast typing
    buf, t = b"", time.time()
    while time.time() - t < timeout:
        buf += s.read(4096)
        if buf.rstrip().endswith(until.rstrip()):
            return buf.decode(errors="replace")
    return buf.decode(errors="replace") + "\n<TIMEOUT>"

stop = threading.Event()
eb = {"passes": 0, "bad": 0, "errors": 0}

def eb_thread():
    c = CommUDP("192.168.0.51", 1234, timeout=1); c.open()
    while not stop.is_set():
        try:
            for i in range(0, len(ref), 255):
                k = min(255, len(ref) - i)
                got = c.read(4 * i, k, burst="incr")
                eb["bad"] += sum(a != b for a, b in zip(got, ref[i:i + k])) + abs(len(got) - k)
            eb["passes"] += 1
        except Exception as e:
            eb["errors"] += 1
            out(f"EB exception: {e!r}")
            time.sleep(1)

threading.Thread(target=eb_thread, daemon=True).start()
end = time.time() + hours * 3600
it = fails = 0
sd_ref = None
r0 = cmd("sdcard_init", timeout=30)
out("sdcard_init: " + ("ok" if "TIMEOUT" not in r0 else "TIMEOUT"))
out(f"soak start: {hours} h, rom {len(rom)} B crc {rom_crc:08x}")
while time.time() < end:
    it += 1
    t0 = time.time()
    r = cmd("mem_test 0x40000000 0x10000000", timeout=300)
    mt_ok = "Memtest OK" in r
    r = cmd(f"crc 0x0 {len(rom):#x}")
    m = re.search(r"CRC32:\s*([0-9a-fA-F]{8})", r)
    crc_ok = bool(m) and int(m.group(1), 16) == rom_crc
    r1 = ""
    r2 = cmd("sdcard_read 0", timeout=30)
    lines = [l for l in r2.splitlines() if re.match(r"0x[0-9a-f]{8}\s", l)]
    dump = bytes(int(x, 16) for l in lines for x in l.split()[1:17])
    if sd_ref is None and dump[510:512] == b"\x55\xaa":
        sd_ref = dump
    sd_ok = sd_ref is not None and dump == sd_ref
    ok = mt_ok and crc_ok and sd_ok
    fails += not ok
    out(f"iter {it}: memtest={'OK' if mt_ok else 'FAIL'} crc={'OK' if crc_ok else 'FAIL'} "
        f"sd={'OK' if sd_ok else 'FAIL'} ({time.time()-t0:.0f}s)  "
        f"EB passes={eb['passes']} bad_words={eb['bad']} exc={eb['errors']}")
    if not ok:
        out("---- failing iteration output ----\n" + r[-1500:] + r1[-800:] + r2[-800:])
stop.set()
out(f"soak done: {it} iterations, {fails} failed; EB passes={eb['passes']} "
    f"bad_words={eb['bad']} exc={eb['errors']}")
