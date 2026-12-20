#!/usr/bin/env python3
"""Per-frame timeline of an lvnd run (lvnd -T file), joined per frame and summarised per
LVGL benchmark scene.

  lvnd_timeline.py <timeline.bin> [--frames "Scene name"] [--csv out.csv]

Events (struct tlev in lvnd main.c: u32 type, u32 frame, u64 t_ns, u32 a, b, c, d):
  0 START   benchmark scene 0 starts (scene boundaries follow from the scene times)
  1 RENDER  LV_EVENT_RENDER_START for frame f
  2 FLUSH   last flush_cb call of frame f = render done; a = cpu, b/c = kHz cluster 0/1
  3 WAITED  wait for frame f-2's FLIP reply done; a = newest frame with a reply
  4 SENT    FLIP of frame f sent; a = packets, b = flags (1 full, 2 text as pixels),
            c = DAU records, d = bytes
  5 REPLY   FLIP reply for frame f; a = packets the FPGA got, b = packets sent,
            c = frames skipped since the previous reply (lost replies)
  6 FLIP_TMO / 7 RS_TMO   200 ms reply timeouts
  8 CREDIT  DAU credit wait; a = 0 start / 1 end
Scene boundaries are time-based (scene timers start at START), so a frame near a boundary
may be put in the neighbouring scene.
"""
import struct, sys, statistics as st
from collections import defaultdict, Counter

SCENES = [("Empty screen", 3), ("Moving wallpaper", 3), ("Single rectangle", 3),
          ("Multiple rectangles", 3), ("Multiple RGB images", 3), ("Multiple ARGB images", 3),
          ("Rotated ARGB images", 3), ("Multiple labels", 3), ("Screen sized text", 5),
          ("Multiple arcs", 3), ("Containers", 3), ("Containers with overlay", 3),
          ("Containers with opa", 3), ("Containers with opa_layer", 3),
          ("Containers with scrolling", 5), ("Widgets demo", 20)]


def load(path):
    ev = []
    data = open(path, "rb").read()
    for off in range(0, len(data) - 31, 32):
        ev.append(struct.unpack_from("<IIQIIII", data, off))
    return ev


def scene_of(t, t0):
    s = (t - t0) / 1e9
    acc = 0
    for name, dur in SCENES:
        acc += dur
        if s < acc:
            return name
    return "(after)"


def med(x):
    return st.median(x) if x else float("nan")


def main():
    path = sys.argv[1]
    frames_scene = sys.argv[sys.argv.index("--frames") + 1] if "--frames" in sys.argv else None
    csv = sys.argv[sys.argv.index("--csv") + 1] if "--csv" in sys.argv else None
    ev = load(path)
    t0 = next((e[2] for e in ev if e[0] == 0), ev[0][2])
    F = defaultdict(dict)
    credit = defaultdict(float)
    cstart = None
    tmo = Counter()
    for typ, f, t, a, b, c, d in ev:
        r = F[f]
        if typ == 1:
            r.setdefault("render", t)
        elif typ == 2:
            r["flush"] = t; r["cpu"] = a; r["khz0"] = b; r["khz1"] = c
        elif typ == 3:
            r["waited"] = t
        elif typ == 4:
            r["sent"] = t; r["pkts"] = a; r["flags"] = b; r["drecs"] = c; r["bytes"] = d
        elif typ == 5:
            if "reply" not in r:
                r["reply"] = t; r["got"] = a; r["exp"] = b; r["gap"] = c
        elif typ in (6, 7):
            tmo[(typ, f)] += 1
            r.setdefault("tmo", 0); r["tmo"] += 1
        elif typ == 8:
            if a == 0:
                cstart = t
            elif cstart is not None:
                credit[f] += (t - cstart) / 1e6; cstart = None
    rows = []
    fl = sorted(k for k in F if "sent" in F[k])
    for i, f in enumerate(fl):
        r = F[f]
        if "flush" not in r or "waited" not in r:
            continue
        x = dict(frame=f, scene=scene_of(r["sent"], t0), t=(r["sent"] - t0) / 1e9)
        x["render"] = (r["flush"] - r["render"]) / 1e6 if "render" in r else float("nan")
        x["wait"] = (r["waited"] - r["flush"]) / 1e6
        x["send"] = (r["sent"] - r["waited"]) / 1e6
        x["credit"] = credit.get(f, 0.0)
        x["reply"] = (r["reply"] - r["sent"]) / 1e6 if "reply" in r else float("nan")
        nxt = F.get(f + 1, {})
        x["idle"] = (nxt["render"] - r["sent"]) / 1e6 if "render" in nxt else float("nan")
        x["period"] = (F[fl[i + 1]]["sent"] - r["sent"]) / 1e6 if i + 1 < len(fl) else float("nan")
        x["cpu"] = r["cpu"]; x["khz"] = r["khz1"] if r["cpu"] >= 4 else r["khz0"]
        x["khz0"] = r["khz0"]; x["khz1"] = r["khz1"]
        x["pkts"] = r["pkts"]; x["full"] = r["flags"] & 1; x["pixtext"] = (r["flags"] >> 1) & 1
        x["drecs"] = r["drecs"]; x["kB"] = r["bytes"] / 1e3
        x["short"] = int("got" in r and r["got"] != r["exp"])
        x["lostrep"] = "reply" not in r
        x["got"] = r.get("got"); x["exp"] = r.get("exp")
        x["tmo"] = r.get("tmo", 0)
        rows.append(x)

    by = defaultdict(list)
    for x in rows:
        by[x["scene"]].append(x)
    print(f"{'scene':27s} {'n':>4s} {'fps':>5s} {'period':>6s} {'render':>6s} {'wait':>5s} {'send':>5s} "
          f"{'credit':>6s} {'idle':>5s} {'reply':>5s} {'kB':>6s} {'drec':>5s} {'full':>4s} {'short':>5s} {'norep':>5s}  cpus / MHz(cpu's cluster)")
    for name, _ in SCENES + [("(after)", 0)]:
        xs = by.get(name)
        if not xs:
            continue
        dur = (xs[-1]["t"] - xs[0]["t"]) if len(xs) > 1 else float("nan")
        fps = (len(xs) - 1) / dur if dur and dur == dur else float("nan")
        cpus = Counter(x["cpu"] for x in xs)
        mhz = Counter(x["khz"] // 1000 for x in xs)
        print(f"{name:27s} {len(xs):4d} {fps:5.1f} {med([x['period'] for x in xs]):6.1f} "
              f"{med([x['render'] for x in xs]):6.1f} {med([x['wait'] for x in xs]):5.1f} {med([x['send'] for x in xs]):5.1f} "
              f"{med([x['credit'] for x in xs]):6.2f} {med([x['idle'] for x in xs]):5.1f} {med([x['reply'] for x in xs if x['reply'] == x['reply']]):5.1f} "
              f"{med([x['kB'] for x in xs]):6.0f} {med([x['drecs'] for x in xs]):5.0f} {sum(x['full'] for x in xs):4d} "
              f"{sum(x['short'] for x in xs):5d} {sum(x['lostrep'] for x in xs):5d}  "
              f"{dict(sorted(cpus.items()))} {dict(sorted(mhz.items()))}")
    print("(medians in ms; period = FLIP-to-FLIP; render = RENDER_START..last flush_cb; wait = for f-2's reply;"
          " send = patches+records+FLIP; idle = FLIP sent..next RENDER_START; reply = FLIP sent..its reply)")
    shorts = [x for x in rows if x["short"] or x["lostrep"]]
    if shorts:
        print(f"short/missing replies: " + ", ".join(
            f"f{x['frame']} {x['scene']} got {x['got']}/{x['exp']}" if x["short"] else f"f{x['frame']} {x['scene']} no reply"
            for x in shorts[:40]))
    if tmo:
        print("timeouts:", dict(tmo))
    if frames_scene:
        print(f"\nframes of {frames_scene}:")
        print("frame      t  period render  wait  send credit  idle reply cpu  MHz0  MHz1 pkts  drec full ptxt short")
        for x in by.get(frames_scene, []):
            print(f"{x['frame']:5d} {x['t']:6.2f} {x['period']:6.1f} {x['render']:6.1f} {x['wait']:5.1f} {x['send']:5.1f} "
                  f"{x['credit']:6.2f} {x['idle']:5.1f} {x['reply']:5.1f} {x['cpu']:3d} {x['khz0']//1000:5d} {x['khz1']//1000:5d} "
                  f"{x['pkts']:4d} {x['drecs']:5d} {x['full']:4d} {x['pixtext']:4d} {x['short']:5d}")
    if csv:
        keys = list(rows[0].keys())
        with open(csv, "w") as fo:
            fo.write(",".join(keys) + "\n")
            for x in rows:
                fo.write(",".join(str(x[k]) for k in keys) + "\n")


if __name__ == "__main__":
    main()
