# nextpnr-xilinx --pre-place hook: confine VexiiRiscv to one rectangle.
# Needs a netlist synthesized with FP_KEEP_CPU=1 (CPU kept as a hierarchy level,
# so constrainCellToRegion on the instance reaches every leaf cell, LUTs included).
#   FP_REGION="x0,y0,x1,y1" (nextpnr grid, inclusive); default: top-left box
#   next to the DDR3 PHY/controller, ~1.8x the CPU's LUTs (2026-11-10 sizing).
import os


def walk(rng):
    it = iter(rng)
    while True:
        try:
            yield next(it)
        except StopIteration:
            return


x0, y0, x1, y1 = (int(v) for v in os.environ.get("FP_REGION", "10,0,98,90").split(","))
ctx.createRectangularRegion("cpu", x0, y0, x1, y1)

# The CPU instance's leaf cells are named "<inst>.<...>"; find the prefix that
# leads the VexiiRiscv module's cells and constrain each leaf under it.
prefixes = {}
for name, cell in walk(ctx.cells):
    n = str(name)
    if "." in n:
        p = n.split(".", 1)[0]
        prefixes[p] = prefixes.get(p, 0) + 1
cpu_prefix = max((p for p in prefixes if "Vexii" in p or "vexii" in p.lower()),
                 key=lambda p: prefixes[p], default=None)
if cpu_prefix is None:
    raise SystemExit(f"no VexiiRiscv hierarchy found (top prefixes: "
                     f"{sorted(prefixes.items(), key=lambda kv: -kv[1])[:5]}) "
                     f"-- was the netlist built with FP_KEEP_CPU=1?")
n = 0
for name, cell in walk(ctx.cells):
    if str(name).startswith(cpu_prefix + "."):
        ctx.constrainCellToRegion(name, "cpu")
        n += 1
print(f"fp_region_cpu: {n} cells under '{cpu_prefix}.' constrained to x {x0}..{x1} y {y0}..{y1}")
