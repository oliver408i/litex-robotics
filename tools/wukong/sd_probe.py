#!/usr/bin/env python3
# Step a LiteSDCard init from the host over Etherbone (CommUDP), printing the
# event word and response of each command. Wukong rung5v3 CSR map.
import sys, time
from litex.tools.remote.comm_udp import CommUDP

PHY_CD, PHY_DIV, PHY_INIT = 0xf0002800, 0xf0002804, 0xf0002808
CMD_ARG, CMD_CMD, CMD_SEND, CMD_RSP, CMD_EVT = 0xf000281c, 0xf0002820, 0xf0002824, 0xf0002828, 0xf0002838
NONE, SHORT, LONG, BUSY, CRC = 0, 1, 2, 3, 4

c = CommUDP("192.168.0.51", 1234, timeout=0.5); c.open()

def cmd(idx, arg, rsp, label):
    c.write(CMD_ARG, arg); c.write(CMD_CMD, (idx << 8) | rsp); c.write(CMD_SEND, 1)
    t = time.time()
    while True:
        ev = c.read(CMD_EVT)
        if ev & 1 or time.time() - t > 1: break
    r = [c.read(CMD_RSP + 4*i) for i in range(4)]
    st = "TIMEOUT" if ev & 4 else "CRCERR" if ev & 8 else "ok" if ev & 1 else "NO-DONE"
    print(f"{label:28s} evt={ev:#04x} {st:8s} rsp={' '.join(f'{x:08x}' for x in r)}")
    return st, r

div = int(sys.argv[1]) if len(sys.argv) > 1 else 250
print(f"card_detect={c.read(PHY_CD)}  divider={div} (~{100e6/((div+1)&~1)/1e3:.0f} kHz)")
c.write(PHY_DIV, div); time.sleep(0.01)
c.write(PHY_INIT, 1); time.sleep(0.01)
cmd(0, 0, NONE, "CMD0 GO_IDLE")
cmd(8, 0x1aa, SHORT | CRC, "CMD8 SEND_IF_COND (0x1aa)")
for i in range(5):
    cmd(55, 0, SHORT | CRC, f"CMD55 APP_CMD #{i}")
    st, r = cmd(41, 0x70ff8000, BUSY, f"ACMD41 OP_COND #{i}")
    time.sleep(0.1)
c.close()
