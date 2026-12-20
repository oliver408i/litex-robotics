from collections import Counter
import os, traceback
def tryit(label, f):
    try: r = f(); print(f"PROBE {label}: OK {r}")
    except Exception as e: print(f"PROBE {label}: FAIL {type(e).__name__}: {e}")
it = ctx.getBels()
print("PROBE getBels type:", type(it), [a for a in dir(it) if not a.startswith('__')][:20])
tryit("iter(getBels)", lambda: next(iter(it)))
tryit("grid", lambda: (ctx.getGridDimX(), ctx.getGridDimY()))
tryit("getBelsByTile", lambda: type(ctx.getBelsByTile(10, 10)))
tryit("list(getBelsByTile)", lambda: [str(ctx.getBelType(b)) for b in ctx.getBelsByTile(10, 10)][:5])
# placed cells: this is what the dump needs most
used = Counter(); sample = {}
for name, cell in ctx.cells:
    used[str(cell.type)] += 1
    if cell.bel is not None and str(cell.type) not in sample:
        loc = ctx.getBelLocation(cell.bel)
        sample[str(cell.type)] = (str(ctx.getBelName(cell.bel)), loc.x, loc.y, loc.z, str(ctx.getBelType(cell.bel)))
for t, n in used.most_common(20): print(f"PROBE cell {n:6d} {t:22s} {sample.get(t)}")
os._exit(0)
