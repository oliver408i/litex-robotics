# nextpnr --pre-route hook: dump every placed cell (placement is final before routing),
# plus all logic/BRAM/DSP sites on the device, then exit without routing.
#
#   cd build/<target>/gateware
#   PLACE_DUMP=/tmp/fp nextpnr-ecp5 <same args as build_*.sh, minus --textcfg> \
#       --pre-route ../../../tools/floorplan_dump.py
#   python3 tools/draw_floorplan.py /tmp/fp docs/<target>_floorplan.svg
import json, os

out = os.environ.get("PLACE_DUMP", "floorplan")
os.makedirs(out, exist_ok=True)
with open(os.path.join(out, "placement.jsonl"), "w") as f:
    for name, cell in ctx.cells:
        if cell.bel is None:
            continue
        loc = ctx.getBelLocation(cell.bel)
        outs, ins = [], []
        for pname, port in cell.ports:
            if port.net is None:
                continue
            (outs if str(port.type).endswith("OUT") else ins).append(port.net.name)
        attrs = {k: str(v) for k, v in cell.attrs if k in ("src", "hdlname")}
        f.write(json.dumps({"n": name, "t": cell.type, "x": loc.x, "y": loc.y, "z": loc.z,
                            "o": outs, "i": ins, "a": attrs}) + "\n")
sites = set()
for bel in ctx.getBels():
    t = ctx.getBelType(bel)
    if t in ("TRELLIS_COMB", "DP16KD", "MULT18X18D"):
        l = ctx.getBelLocation(bel)
        sites.add((t, l.x, l.y))
json.dump(sorted(sites), open(os.path.join(out, "sites.json"), "w"))
print("floorplan dumped to", out)
os._exit(0)
