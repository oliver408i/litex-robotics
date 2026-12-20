#!/usr/bin/env python3
# Interactive client for the JTAG UART stream server (tools/jtag_console_server.py,
# TCP localhost:20002). Unlike `nc`, it sends keystrokes ONE BYTE AT A TIME with a
# pause, because the JTAG stream drops bytes that arrive in a burst (a whole typed
# or pasted line through nc loses characters). Raw terminal: every key goes to the
# board immediately. Quit with Ctrl-].
#   python3 tools/jtag_console.py [--delay 0.02] [--port 20002]
import argparse, os, queue, select, socket, sys, termios, threading, time, tty

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=20002)
ap.add_argument("--delay", type=float, default=0.02, help="seconds between bytes")
args = ap.parse_args()

s = socket.socket()
s.connect(("localhost", args.port))
q = queue.Queue()

def sender():
    while True:
        b = q.get()
        s.send(b)
        time.sleep(args.delay)

threading.Thread(target=sender, daemon=True).start()

fd = sys.stdin.fileno()
old = termios.tcgetattr(fd)
try:
    tty.setraw(fd)
    sys.stdout.write("[jtag console: Ctrl-] to quit]\r\n")
    sys.stdout.flush()
    while True:
        r, _, _ = select.select([s, fd], [], [])
        if s in r:
            d = s.recv(4096)
            if not d:
                break
            # raw mode: the board's \n is already \r\n from LiteX; pass through
            os.write(sys.stdout.fileno(), d)
        if fd in r:
            for ch in os.read(fd, 1024):
                if ch == 0x1d:  # Ctrl-]
                    raise SystemExit
                q.put(bytes([ch]))
finally:
    termios.tcsetattr(fd, termios.TCSADRAIN, old)
    sys.stdout.write("\r\n")
