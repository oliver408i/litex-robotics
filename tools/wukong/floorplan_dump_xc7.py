# nextpnr-xilinx (openXC7, himbaechel) --pre-route hook: Xilinx port of the
# repo's tools/floorplan_dump.py. Same output format (placement.jsonl +
# sites.json) so tools/draw_floorplan.py can render it.
#
#   PLACE_DUMP=/work/fp nextpnr-xilinx <same args as build_*.sh> \
#       --pre-route /work/floorplan_dump_xc7.py
#
# Differences from the ECP5 hook: site types are SLICE_LUTX / RAMB18E1 /
# RAMB36E1 / DSP48E1, and this pybind build's range iterators lack __iter__,
# so they are walked with next() (for-loops over ctx.getBels() raise TypeError).
import json, os


def walk(rng):
    it = iter(rng)
    while True:
        try:
            yield next(it)
        except StopIteration:
            return


out = os.environ.get("PLACE_DUMP", "floorplan")
os.makedirs(out, exist_ok=True)
n = 0
with open(os.path.join(out, "placement.jsonl"), "w") as f:
    for name, cell in walk(ctx.cells):
        if cell.bel is None:
            continue
        loc = ctx.getBelLocation(cell.bel)
        outs, ins = [], []
        for pname, port in walk(cell.ports):
            if port.net is None:
                continue
            (outs if str(port.type).endswith("OUT") else ins).append(str(port.net.name))
        attrs = {str(k): str(v) for k, v in walk(cell.attrs) if str(k) in ("src", "hdlname")}
        f.write(json.dumps({"n": str(name), "t": str(cell.type), "x": loc.x, "y": loc.y,
                            "z": loc.z, "o": outs, "i": ins, "a": attrs}) + "\n")
        n += 1
SITE_TYPES = ("SLICE_LUTX", "RAMB18E1_RAMB18E1", "RAMB36E1_RAMB36E1", "DSP48E1_DSP48E1")
sites = set()
for bel in walk(ctx.getBels()):
    t = str(ctx.getBelType(bel))
    if t in SITE_TYPES:
        l = ctx.getBelLocation(bel)
        sites.add((t, l.x, l.y))
json.dump(sorted(sites), open(os.path.join(out, "sites.json"), "w"))
print(f"floorplan dumped to {out}: {n} placed cells, {len(sites)} sites")
os._exit(0)
