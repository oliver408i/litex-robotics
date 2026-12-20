#!/usr/bin/env python3
"""Run a command on the SBC over its UART console (CH347 UART, /dev/ttyACM0).

    SBC_PASS=... sbc_console.py 'uname -a'          run one command, print its output
    sbc_console.py --raw                           just show what the console prints (3 s)

Logs in as root if the console is at a login prompt (password from $SBC_PASS). Output
is delimited with unique markers, so it works without knowing the shell prompt.
Env: SBC_TTY (default /dev/ttyACM0), SBC_BAUD (default 115200), SBC_TIMEOUT (s, 20).
"""
import os, sys, time, uuid
import serial

TTY = os.environ.get("SBC_TTY", "/dev/ttyACM0")
BAUD = int(os.environ.get("SBC_BAUD", "115200"))
TMO = float(os.environ.get("SBC_TIMEOUT", "20"))

s = serial.Serial(TTY, BAUD, timeout=0.1)


def read_for(sec):
    buf = b""
    t = time.time()
    while time.time() - t < sec:
        buf += s.read(4096)
    return buf.decode(errors="replace")


def read_until(token, sec):
    buf = ""
    t = time.time()
    while time.time() - t < sec:
        buf += s.read(4096).decode(errors="replace")
        if token in buf:
            return buf, True
    return buf, False


if "--raw" in sys.argv:
    s.write(b"\r")
    print(read_for(3))
    sys.exit()

# Wake the console and log in if needed.
s.write(b"\r")
out = read_for(1.0)
if "login:" in out:
    s.write(b"root\r")
    o, _ = read_until("assword", 5)
    s.write((os.environ.get("SBC_PASS", "") + "\r").encode())
    o, _ = read_until("#", 10)
    time.sleep(0.5)
    s.read(65536)

cmd = " ".join(a for a in sys.argv[1:] if not a.startswith("--"))
tag = uuid.uuid4().hex[:8]
# printf the markers in two pieces so the terminal's echo of this command line never
# contains them verbatim -- only the real output does.
s.write(f"printf '%s%s\\n' B {tag}; {cmd}; printf '%s%s\\n' E {tag}\r".encode())
buf, ok = read_until(f"E{tag}\r", TMO)
start = buf.find(f"B{tag}\r\n")
body = buf[start + len(tag) + 3:] if start >= 0 else buf
end = body.find(f"E{tag}")
print((body[:end] if end >= 0 else body).replace("\r", "").rstrip())
if not ok:
    print(f"[sbc_console: no end marker within {TMO}s]", file=sys.stderr)
    sys.exit(1)
