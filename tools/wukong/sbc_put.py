#!/usr/bin/env python3
"""Copy a file to the SBC over its UART console (no network needed).

    SBC_PASS=... sbc_put.py <local file> <remote path>

Streams the file as base64 into `base64 -d > path` through a here-document, line by
line with a small delay (the console has no flow control), then compares md5 sums.
Fine for scripts and small tools (~10 KB/s).
"""
import base64, hashlib, os, subprocess, sys, time
import serial

src, dst = sys.argv[1], sys.argv[2]
data = open(src, "rb").read()
TTY = os.environ.get("SBC_TTY", "/dev/ttyACM0")
s = serial.Serial(TTY, int(os.environ.get("SBC_BAUD", "115200")), timeout=0.1)

# make sure we are at a shell prompt (logs in via sbc_console if needed)
here = os.path.dirname(os.path.abspath(__file__))
subprocess.run([sys.executable, os.path.join(here, "sbc_console.py"), "true"], check=True)

s.write(f"stty -echo; base64 -d > {dst} <<'B64EOF'\r".encode())
time.sleep(0.3)
b64 = base64.encodebytes(data).decode().splitlines()
for i, line in enumerate(b64):
    s.write((line + "\r").encode())
    time.sleep(0.012)
    if i % 64 == 0:
        s.read(65536)
s.write(b"B64EOF\r")
time.sleep(0.5)
s.write(b"stty echo\r")
time.sleep(0.3)
s.read(65536)
s.close()

want = hashlib.md5(data).hexdigest()
out = subprocess.run([sys.executable, os.path.join(here, "sbc_console.py"), f"md5sum {dst}"],
                     capture_output=True, text=True).stdout
got = out.split()[0] if out.split() else "?"
print(f"{src} -> {dst}: {len(data)} bytes, md5 {'OK' if got == want else 'MISMATCH ' + got}")
sys.exit(0 if got == want else 1)
