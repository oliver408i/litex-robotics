#!/usr/bin/env python3
# Non-interactive JTAG UART check: patched OpenOCD jtagstream on a BSCANE2 chain,
# send a console command, print what comes back. Run with stdin held open:
#   sleep 60 | jtag_console_test.py <openocd cfg> [chain] [command]
import os, socket, sys, threading, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jtag_stream_patch  # noqa: F401
from litex.build.openocd import OpenOCD

cfg   = sys.argv[1]
chain = int(sys.argv[2]) if len(sys.argv) > 2 else 2
cmd   = sys.argv[3] if len(sys.argv) > 3 else "help"
port  = 20002

os.chdir(os.environ.get("JTAG_TMP", "/tmp"))
threading.Thread(target=lambda: OpenOCD(cfg).stream(port, chain), daemon=True).start()
s = socket.socket()
for _ in range(100):
    try:
        s.connect(("localhost", port)); break
    except ConnectionRefusedError:
        time.sleep(0.1)
s.settimeout(0.2)

def drain(sec):
    out, t = b"", time.time()
    while time.time() - t < sec:
        try:
            d = s.recv(4096)
            if d: out += d
        except socket.timeout:
            pass
    return out

drain(1.0)  # discard whatever the console printed before we connected (dropped anyway)
for ch in (cmd + "\n").encode():
    s.send(bytes([ch])); time.sleep(0.02)
out = drain(4.0)
print(out.decode(errors="replace"))
print(f"[{len(out)} bytes over JTAG chain {chain}]")
os._exit(0)
