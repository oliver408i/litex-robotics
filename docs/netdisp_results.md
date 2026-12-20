# Network display (Orange Pi RV2 → Wukong FPGA): measured results

Every number we have measured on the RV2 + Wukong network display, labelled, so later changes
(raw EtherType, text/glyph DAU ops, ...) can be compared against the exact baseline. Raw
benchmark logs are in [`netdisp_results/raw/`](netdisp_results/raw/); the per-scene tables
below are generated from them by [`netdisp_results/make_tables.py`](netdisp_results/make_tables.py).

Summary charts (regenerate with `.venv/bin/python docs/netdisp_results/make_charts.py`; its
numbers are copied from this file, so update both together):

![LVGL benchmark average FPS, oldest to newest](netdisp_results/fps_progression.png)

![UDP/IPv4 vs raw EtherType: fps, RV2 CPU ms/frame, packet loss](netdisp_results/udp_vs_raw.png)

## Setup and how to read the numbers

- **Renderer:** Orange Pi RV2 (SpacemiT K1, 8× rv64gcv @ 1.6 GHz), `lvnd` (LVGL 9.5.0,
  DIRECT mode, XRGB8888 local frame, 4 pthread draw units, RVV blends), cross-built on the PC.
  cpufreq governor `schedutil` for every run up to T1 (clusters often at 409 MHz, see the
  timeline section); T2 onwards states the governor.
- **Display controller:** QMTech Wukong V3 (Artix-7 100T), LiteX + openXC7, 100 MHz sys
  clock (overclocked: STA reports 64–86 MHz; first display-controller seeds 77–86, current 70–75), VexRiscv-minimal "display-controller"
  flavour, HDMI 1024×600@60 Hz, DDR3, triple-buffered framebuffers (stride 4096 B).
- **Link:** 1 GbE, RV2 `end1` cabled straight to the FPGA; UDP port 5000 or, from
  `dispc_raw_*` on, raw EtherType 0x88B5 (NetDisplayRx `gateware/netdisp.py`, `gateware/rawether.py`).
- **Benchmark:** `lv_demo_benchmark` (16 scenes, ~80 s). Wire format **RGB565** unless a run
  says XRGB8888 (`-8`).
- **FPS / render / flush / CPU** are LVGL's own benchmark summary. FPS = frames LVGL
  rendered *and* flushed per second (capped at 60 by the display refresh, as the host waits
  for flip-done of frame f-2 before drawing frame f). Flush time includes all network
  sending and waiting. CPU % is LVGL's estimate for its own thread.
- **lvnd stats line** (`lvnd[...]: ...`, every 5 s): the frames/s and MB/s fields cover only
  the last 5 s. Everything else is cumulative for the run: cmd/patch MB, fill/copy ops,
  unsupported tasks, fence wait, short/lost frame replies, op 6 records.
- **short/lost frame replies** = FLIP replies counting fewer packets than were sent (lost
  packets), replies that never arrive (a later frame's reply comes first), or reply timeouts.
  The count printed at the end of a run also includes 1–2 replies cut off when the soak script
  kills `lvnd`. Up to T2, practically all were missing replies caused by corrupted FPGA→RV2 frames
  (timeline section). Each triggers 3 full-screen frames (self-healing, but it shows as
  tearing or a stale region for a frame or two).
- **FPGA drops** = `netdisp_rx_dropped` CSR (packets that did not fit the 8 KB receive
  buffer). Only read for some runs.

### Encoding modes (`lvnd -m`)

| Mode | What goes over the wire per frame |
|---|---|
| `pix3` | Pixels for the dirty rects of the last 3 frames (target buffer is 3 frames old), merged; >60% of the screen → full frame |
| `pix` | DAU COPY of the previous 2 frames' dirty rects from the newest complete buffer (sync on the FPGA), then pixels for this frame's dirty rects |
| `fills` | Same sync, plus DAU FILL/FILL_OPA for every plain fill task LVGL draws on the screen layer; pixels only for tasks the DAU can't reproduce |
| `text` | `fills` plus text: each glyph of a screen-layer label (A1–A8, not rotated) becomes a DAU FILL_MASK op 6 record reading an A8 **glyph atlas** in the FPGA's resource heap (buf 3, 0x42000000, 2048 rows × 4096 B, shelf-packed). New glyphs are uploaded once (op 2 to buf 3) before the frame's patches; underline/selection fills become FILLs. Implies `-c`. **Dense-text fallback** `-G us` (default 3000): if the predicted DAU time of a frame's glyph ops (FILL_MASK ≈ 65 + 11.4·h + 1.15·w·h cycles) exceeds the budget, that frame's labels go out as pixels (one patch per label), and the next 30 frames skip the label walk; `-G 0` = never. DAU FIFO credit flow control (REGSEQ WAIT dau_level ≤ 127 when > 448 records may be queued). Added 2026-12-05, no gateware change |
| `-c` (with pix/fills) | DAU ops as compact op 6 records (20 B) instead of REGSEQ register steps, clipped so they never touch this frame's patches, so no fence. Records sent after the patches (`-C`: before) |
| `-E` (any mode) | Transport: raw EtherType 0x88B5 frames on `end1` (AF_PACKET) instead of UDP to 192.168.0.51:5000; 1484 data bytes per packet instead of 1456 |

## Bitstreams

All at 100 MHz, display-controller flavour, `--with-etherbone --with-video-framebuffer`,
1024×600@60 Hz. "Checks" = DDR3 write/readback + 100 random DAU ops vs the model
(`tools/seed_sweep_test.sh`).

| Label | Content | STA sys / eth_rx (MHz) | Checks |
|---|---|---|---|
| `dispc_nd2_100s1` | DAU, overlay, flip latch, NetDisplayRx v2 (non-blocking FLIP, 3 buffers), 4 KB receive buffer | (not recorded) | clean |
| `dispc_nd3_100s3` | as nd2 with an 8 KB receive buffer | (not recorded) | clean (nd3 s2 also clean; s1 bad DDR3) |
| `dispc_rs_100s2` | + hardware DDC I2C (fix 15b) + REGSEQ op 5 | – | clean |
| `dispc_spi_100s2` | + SPI control plane (SPICtl) | – | clean |
| `dispc_heap_100s1` | + resource heap (buf 3, raw writes) | 72.99 / 92.58 | clean |
| `dispc_dauq_100s1/2` | + op 6 DAU records, 64-deep FIFO, DAU cmd port, FLIP gated on DAU ops | 64.31 / 85.29, 67.27 / 83.07 | both clean |
| `dispc_dauq2_100s1/2` | FIFO 512, op 6 packets counted in FLIP `got` | 69.39 / 82.64, 68.39 / 88.14 | both clean, but **DAU wedges in benchmark** (see invalid runs) |
| `dispc_dauq3_100s1/2` | + DAU debug CSRs | 72.54 / 87.63, 64.77 / 85.72 | s2 clean (s1 DDR3 check inconclusive); still wedges |
| `dispc_dauq4_100s2` | + registered word queue in the DAU writer (fixes the wedge), per-op pixel counters | 75.40 / 74.07 (s1: 70.58 / 77.18) | both clean |
| **`dispc_raw_100s2`** (reference) | + raw EtherType 0x88B5 path (RawEthPort inside the Ethernet core + NetDispFrontMux with UDP 5000), receiver max payload 1500 | **68.85** / 73.19 (s1: 73.04 / 71.52) | both clean (s2's later 100-op re-check: see transport section) |

Resources (nextpnr): `dispc_heap_100s1` 25 274 LUTs (19%), 14 508 FFs, 42 RAMB18 + 8 RAMB36,
15 DSP. `dispc_dauq4_100s2` 27 147 LUTs (21%), 15 275 FFs, 48 RAMB18 + 8 RAMB36, 19 DSP.

DAU alone (2026-12-19, `gateware/dau.py` as of 12-04 + its LiteX CSR bank, synthesized standalone:
yosys `synth_xilinx -flatten -abc9 -arch xc7`, openxc7-py container, 3 native ports 128-bit /
24-bit address; synthesis estimate, not placed): 1 809 LUT2-6 + 204 INV + 92 RAM32M (368 LUTs
as LUT RAM, the reader/writer FIFOs) ≈ 2.0-2.4 k LUTs, 1 510 FFs, 158 CARRY4, 7 DSP48E1,
0 BRAM. The 512-record op 6 FIFO is in NetDisplayRx, not counted here (heap → dauq added
6 RAMB18).

## LVGL benchmark runs

| Run | Date | Bitstream | lvnd mode | Avg FPS | Short frames | FPGA drops | Notes |
|---|---|---|---|---|---|---|---|
| R1 | 12-02 | nd2_100s1 | pix3, no rect merge | 33 | 4 | – | first end-to-end run |
| R2 | 12-02 | nd2_100s1 | pix3 | 51 | 2 | ~3 per run (4 KB buffer) | 3-frame dirty-rect merge (33 → 51) |
| R3 | 12-04 | nd3_100s3 | pix3 | 51 | 0 | 0 | soak run 1 of 3 |
| R4 | 12-04 | nd3_100s3 | pix3 | 52 | 0 | 0 | soak run 2 |
| R5 | 12-04 | nd3_100s3 | pix3 | 50 | 0 | 0 (R3–R5 total: 0 over 12.1 M packets) | soak run 3; RV2 39–42 °C |
| R6 | 12-04 | heap_100s1 | pix3 | 51 | 0 | – | baseline for the DAU modes |
| R7 | 12-04 | heap_100s1 | pix, REGSEQ, fence without reply wait | 38 | 532 | – | **visible tearing**: patches dropped behind DAU waits in the parser |
| R8 | 12-04 | heap_100s1 | fills, REGSEQ, same | 25 | 237 | – | same tearing problem |
| R9 | 12-04 | heap_100s1 | pix, REGSEQ + fence (wait for REGSEQ reply) | 51 | 0 | – | fence wait 4.8 s total |
| R10 | 12-04 | heap_100s1 | fills, REGSEQ + fence | 42 | 3 | – | fence wait 17.1 s total; text/overlay/arcs scenes slow |
| R11 | 12-04 | dauq_100s2 | pix -C (op 6, records first) | 54 | 0 | (R11+R12: 463) | cmd 0.16 MB vs 1.15 MB (R9) |
| R12 | 12-04 | dauq_100s2 | fills -C (records first) | 53 | 18 | (see R11) | drops = parser waiting on the full 64-deep DAU FIFO |
| R13 | 12-04 | dauq_100s2 | fills -c (records last) | 52 | 0 | 7 | max 105 records/frame; the 7 drops are probably op 6 packets (not counted in FLIP `got` yet), hence 512 FIFO + counting |
| R14 | 12-04 | **dauq4_100s2** | pix -c | 53 | 0 | 0 (R14+R15) | records max 28/frame; `-R` logging on |
| R15 | 12-04 | **dauq4_100s2** | fills -c | 53 | 0 | 0 | 67 819 DAU stream ops all completed; records max 113/frame; `-R` logging on |
| R16 | 12-04 | dauq4_100s2 | fills -c -8 (XRGB8888) | 50 | 0 | – | wire 2× pixel bytes |
| R17 | 12-04 | **raw_100s2** | pix -c (UDP) | 51 | 4 | 0 (R17–R20 total, 12.0 M packets, 0 mux collisions) | same-session UDP baseline for R18 |
| R18 | 12-04 | **raw_100s2** | pix -c **-E** (raw EtherType) | **55** | 2 | 0 | flush 11 → 9 ms vs R17 |
| R19 | 12-04 | **raw_100s2** | fills -c (UDP) | 49 | 0 | 0 | same-session UDP baseline for R20 |
| R20 | 12-04 | **raw_100s2** | fills -c **-E** (raw EtherType) | **55** | 0 | 0 | flush 12 → 7 ms vs R19; all 127 776 DAU ops of R17–R20 completed |
| R21 | 12-05 | raw_100s2 | pix -c (UDP), **reply-fix lvnd** | 53 | 5 | – | first runs with frame-id reply matching; R1–R20 used reply counting (lost reply -> double buffering for the rest of the run) |
| R22 | 12-05 | raw_100s2 | pix -c **-E**, reply-fix lvnd | **55** | 3 | – | |
| R23 | 12-05 | raw_100s2 | fills -c (UDP), reply-fix lvnd | 53 | 1 | – | R19 (same config, old lvnd) was 49: the UDP runs lost replies |
| R24 | 12-05 | raw_100s2 | fills -c **-E**, reply-fix lvnd | **55** | 1 | – | |
| R25 | 12-05 | raw_100s2 | fills -c (UDP), atlas lvnd | 53 | 4 | – | same-session control for R26 |
| R26 | 12-05 | raw_100s2 | **text** -c (UDP), no DAU FIFO flow control | 49 | 32 | – | Screen sized text **13 fps**: up to 1 436 records/frame overflow the 512 FIFO → parser stalls → receive buffer drops incl. the FLIP → 200 ms reply timeouts. Multiple labels 46 → 49 |
| R27 | 12-05 | raw_100s2 | fills -c -E, atlas lvnd | 55 | 1 | – | control for R28 |
| R28 | 12-05 | raw_100s2 | **text** -c -E, no flow control | 52 | 27 | – | Screen sized text 14; Multiple labels 38 → 50 |
| R29 | 12-05 | raw_100s2 | fills -c (UDP), flow-control lvnd | 53 | 0 | – | control for R30 |
| R30 | 12-05 | raw_100s2 | **text** -c (UDP) + **DAU FIFO credit flow control** | 51 | 4 | – | 0 flip timeouts; Screen sized text 31 (flush 52 → 11 ms, render 19 ms); Multiple labels 51 vs 44 |
| R31 | 12-05 | raw_100s2 | fills -c -E, flow-control lvnd | 54 | 1 | – | control for R32 |
| R32 | 12-05 | raw_100s2 | **text** -c -E + credit flow control | 53 | 4 | – | Screen sized text 28 vs 58; Multiple labels 52 vs 30 |
| R33 | 12-05 | raw_100s2 | text -c (UDP), label line hint kept | 51 | 5 | – | Screen sized text 33 (render 16 ms) |
| R34 | 12-05 | raw_100s2 | text -c -E, label line hint kept | 52 | 7 | – | timing run (bm13_text_raw_timing.log): label walk **4.55 ms/frame** in Screen sized text, plan 0.13 ms |
| R35 | 12-05 | raw_100s2 | fills -c (UDP), fallback lvnd | 53 | 3 | – | control for R36 |
| R36 | 12-05 | raw_100s2 | **text -c (UDP) + dense-text fallback** (-G 3000) | 52 | 6 | – | Screen sized text **52** (fills 47); Multiple labels 49 vs 45; 279 text-as-pixels frames |
| R37 | 12-05 | raw_100s2 | fills -c -E, fallback lvnd | **55** | 2 | – | control for R38 |
| R38 | 12-05 | raw_100s2 | **text -c -E + fallback** | 53 | 1 | – | Screen sized text only **28** although mostly falling back (34 fps / 33 MB/s window, 155 pixel frames vs 279 in R36), unexplained, see R39 |
| R39 | 12-05 | raw_100s2 | text -c -E + fallback, repeat of R38 | **54** | – | – | Screen sized text **57**, Multiple labels 49; R38's dip did not reproduce |
| R40 | 12-05 | raw_100s2 | text -c -E **-G 0** (no fallback), calibration | 53 | – | – | predicted glyph DAU time/frame: Screen sized text ~5 400 µs, every other scene ≤ ~1 100 µs → default budget 3 000 µs |

**Current numbers to beat (reference `dispc_raw_100s2`, RGB565, reply-fix lvnd):** raw EtherType
pix -c 55 (R22), fills -c 55 (R24); UDP in the same session pix -c 53 (R21), fills -c 53 (R23).
So raw is worth +2 fps on the LVGL average, not +4/+6 as R17–R20 suggested: the old lvnd lost
replies mostly on UDP and then ran double-buffered. Per scene raw is not uniformly better:
Rotated ARGB 39 vs 28 and Screen sized text 58 vs 49–50 favour raw, Multiple ARGB images
46–47 vs 54 favours UDP (R21–R24; also seen in R17–R20). Before R21: R17 pix -c UDP 51, R18 raw 55,
R19 fills -c UDP 49, R20 raw 55. Earlier
UDP reference on dauq4: pix3 51 (R6), pix -c 53 (R14), fills -c 53 (R15), XRGB8888 fills -c 50 (R16).
Run-to-run spread on the average is about ±2 fps (R14 vs R17 are the same configuration).

### Per-scene results

#### FPS

| Scene | R1 | R2 | R3 | R4 | R5 | R6 | R7 | R8 | R9 | R10 | R11 | R12 | R13 | R14 | R15 | R16 | R17 | R18 | R19 | R20 | R21 | R22 | R23 | R24 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Empty screen | 24 | 53 | 52 | 53 | 53 | 53 | 52 | 11 | 53 | 53 | 54 | 53 | 52 | 53 | 52 | 53 | 53 | 52 | 53 | 53 | 53 | 53 | 52 | 53 |
| Moving wallpaper | 23 | 57 | 58 | 58 | 58 | 59 | 56 | 14 | 59 | 39 | 58 | 57 | 56 | 57 | 58 | 45 | 58 | 60 | 55 | 60 | 56 | 60 | 57 | 61 |
| Single rectangle | 60 | 60 | 60 | 61 | 60 | 60 | 47 | 60 | 61 | 59 | 59 | 60 | 60 | 61 | 60 | 60 | 60 | 59 | 60 | 60 | 60 | 60 | 60 | 60 |
| Multiple rectangles | 25 | 59 | 60 | 60 | 58 | 61 | 29 | 27 | 58 | 61 | 60 | 60 | 60 | 59 | 60 | 60 | 59 | 60 | 60 | 60 | 60 | 61 | 60 | 60 |
| Multiple RGB images | 30 | 37 | 38 | 39 | 33 | 36 | 41 | 45 | 55 | 45 | 59 | 59 | 58 | 59 | 60 | 60 | 48 | 60 | 59 | 59 | 60 | 59 | 59 | 60 |
| Multiple ARGB images | 26 | 32 | 35 | 35 | 36 | 30 | 35 | 37 | 43 | 33 | 53 | 51 | 51 | 53 | 51 | 52 | 56 | 43 | 53 | 46 | 54 | 47 | 54 | 46 |
| Rotated ARGB images | 48 | 49 | 47 | 49 | 44 | 47 | 27 | 20 | 26 | 25 | 27 | 29 | 27 | 28 | 28 | 27 | 27 | 38 | 29 | 38 | 28 | 39 | 31 | 34 |
| Multiple labels | 29 | 55 | 58 | 57 | 55 | 56 | 33 | 47 | 47 | 43 | 54 | 51 | 37 | 56 | 48 | 48 | 37 | 50 | 50 | 44 | 53 | 42 | 43 | 41 |
| Screen sized text | 23 | 53 | 52 | 54 | 53 | 52 | 40 | 14 | 51 | 28 | 53 | 51 | 54 | 50 | 53 | 38 | 52 | 58 | 50 | 59 | 49 | 58 | 50 | 58 |
| Multiple arcs | 25 | 59 | 59 | 59 | 59 | 58 | 50 | 25 | 58 | 35 | 59 | 50 | 53 | 59 | 53 | 45 | 58 | 59 | 49 | 60 | 59 | 60 | 53 | 61 |
| Containers | 52 | 52 | 53 | 53 | 53 | 53 | 28 | 25 | 59 | 58 | 60 | 60 | 61 | 60 | 59 | 59 | 60 | 61 | 58 | 61 | 60 | 61 | 60 | 61 |
| Containers with overlay | 23 | 57 | 56 | 56 | 56 | 56 | 42 | 11 | 51 | 19 | 56 | 59 | 59 | 53 | 57 | 58 | 54 | 58 | 29 | 59 | 52 | 58 | 58 | 58 |
| Containers with opa | 48 | 48 | 50 | 48 | 45 | 49 | 23 | 20 | 56 | 54 | 58 | 59 | 59 | 59 | 59 | 59 | 58 | 60 | 58 | 61 | 59 | 60 | 58 | 61 |
| Containers with opa_layer | 47 | 48 | 48 | 48 | 45 | 46 | 24 | 17 | 52 | 52 | 56 | 56 | 56 | 56 | 55 | 56 | 56 | 60 | 56 | 59 | 54 | 59 | 54 | 59 |
| Containers with scrolling | 24 | 57 | 57 | 58 | 58 | 56 | 46 | 15 | 55 | 37 | 56 | 57 | 57 | 54 | 57 | 52 | 55 | 60 | 29 | 60 | 54 | 60 | 57 | 60 |
| Widgets demo | 26 | 46 | 46 | 47 | 46 | 46 | 39 | 12 | 45 | 33 | 45 | 44 | 46 | 44 | 46 | 34 | 40 | 52 | 38 | 50 | 43 | 55 | 45 | 54 |
| **All scenes avg.** | 33 | 51 | 51 | 52 | 50 | 51 | 38 | 25 | 51 | 42 | 54 | 53 | 52 | 53 | 53 | 50 | 51 | 55 | 49 | 55 | 53 | 55 | 53 | 55 |

#### Render time (ms)

| Scene | R1 | R2 | R3 | R4 | R5 | R6 | R7 | R8 | R9 | R10 | R11 | R12 | R13 | R14 | R15 | R16 | R17 | R18 | R19 | R20 | R21 | R22 | R23 | R24 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Empty screen | 1 | 1 | 1 | 0 | 0 | 1 | 0 | 1 | 1 | 2 | 1 | 2 | 2 | 1 | 1 | 1 | 1 | 1 | 2 | 2 | 1 | 1 | 1 | 2 |
| Moving wallpaper | 3 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 |
| Single rectangle | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Multiple rectangles | 1 | 0 | 0 | 0 | 0 | 0 | 1 | 2 | 1 | 2 | 0 | 2 | 2 | 1 | 2 | 2 | 0 | 1 | 2 | 2 | 0 | 0 | 2 | 2 |
| Multiple RGB images | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 2 | 1 | 2 | 1 | 2 | 1 | 2 |
| Multiple ARGB images | 4 | 3 | 3 | 3 | 3 | 3 | 4 | 5 | 5 | 6 | 4 | 4 | 4 | 4 | 5 | 4 | 3 | 8 | 4 | 7 | 4 | 7 | 4 | 7 |
| Rotated ARGB images | 5 | 5 | 6 | 5 | 7 | 6 | 13 | 15 | 18 | 19 | 19 | 18 | 19 | 18 | 19 | 19 | 19 | 17 | 18 | 17 | 19 | 16 | 18 | 19 |
| Multiple labels | 5 | 5 | 5 | 5 | 6 | 5 | 7 | 6 | 7 | 10 | 6 | 7 | 11 | 5 | 9 | 9 | 8 | 9 | 8 | 12 | 6 | 11 | 10 | 13 |
| Screen sized text | 6 | 5 | 5 | 5 | 5 | 6 | 5 | 9 | 5 | 8 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 6 | 5 | 7 | 5 | 7 | 5 | 7 |
| Multiple arcs | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 |
| Containers | 3 | 3 | 3 | 2 | 2 | 2 | 3 | 4 | 3 | 3 | 3 | 3 | 2 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 |
| Containers with overlay | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 10 | 4 | 11 | 4 | 5 | 5 | 4 | 5 | 4 | 5 | 6 | 9 | 6 | 4 | 5 | 5 | 7 |
| Containers with opa | 4 | 5 | 4 | 4 | 5 | 5 | 5 | 7 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 5 | 5 | 5 | 5 | 5 | 5 |
| Containers with opa_layer | 6 | 6 | 6 | 6 | 6 | 6 | 8 | 9 | 8 | 7 | 7 | 6 | 7 | 7 | 8 | 7 | 6 | 6 | 7 | 7 | 7 | 7 | 7 | 7 |
| Containers with scrolling | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 6 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 |
| Widgets demo | 7 | 6 | 6 | 6 | 6 | 6 | 6 | 8 | 6 | 6 | 7 | 6 | 6 | 6 | 6 | 6 | 7 | 7 | 6 | 8 | 6 | 7 | 7 | 7 |
| **All scenes avg.** | 3 | 3 | 3 | 3 | 3 | 3 | 4 | 5 | 4 | 5 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 4 | 5 | 4 | 4 | 4 | 5 |

#### Flush time (ms, includes network)

| Scene | R1 | R2 | R3 | R4 | R5 | R6 | R7 | R8 | R9 | R10 | R11 | R12 | R13 | R14 | R15 | R16 | R17 | R18 | R19 | R20 | R21 | R22 | R23 | R24 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Empty screen | 33 | 13 | 14 | 13 | 14 | 13 | 14 | 75 | 13 | 13 | 12 | 9 | 12 | 13 | 11 | 11 | 12 | 14 | 9 | 8 | 13 | 12 | 11 | 10 |
| Moving wallpaper | 38 | 12 | 12 | 13 | 12 | 12 | 14 | 64 | 13 | 22 | 13 | 13 | 13 | 13 | 13 | 18 | 12 | 11 | 14 | 9 | 14 | 10 | 13 | 9 |
| Single rectangle | 11 | 8 | 8 | 8 | 8 | 8 | 20 | 7 | 8 | 12 | 13 | 7 | 7 | 6 | 7 | 6 | 8 | 13 | 7 | 10 | 11 | 8 | 7 | 8 |
| Multiple rectangles | 37 | 14 | 13 | 13 | 15 | 13 | 31 | 62 | 14 | 5 | 13 | 6 | 6 | 14 | 7 | 5 | 14 | 12 | 6 | 9 | 14 | 11 | 6 | 8 |
| Multiple RGB images | 29 | 25 | 23 | 22 | 27 | 25 | 24 | 20 | 13 | 21 | 10 | 10 | 11 | 10 | 10 | 10 | 21 | 9 | 10 | 9 | 10 | 9 | 10 | 9 |
| Multiple ARGB images | 32 | 25 | 23 | 23 | 23 | 27 | 21 | 20 | 17 | 22 | 11 | 12 | 12 | 12 | 12 | 12 | 10 | 12 | 12 | 11 | 11 | 11 | 11 | 11 |
| Rotated ARGB images | 13 | 13 | 13 | 13 | 15 | 14 | 22 | 34 | 17 | 17 | 15 | 13 | 15 | 14 | 14 | 15 | 15 | 7 | 13 | 7 | 14 | 6 | 12 | 8 |
| Multiple labels | 26 | 10 | 9 | 10 | 10 | 10 | 20 | 13 | 13 | 14 | 10 | 10 | 12 | 10 | 9 | 11 | 17 | 9 | 9 | 8 | 11 | 11 | 11 | 9 |
| Screen sized text | 35 | 11 | 11 | 11 | 11 | 11 | 17 | 63 | 12 | 26 | 11 | 12 | 11 | 13 | 11 | 19 | 11 | 8 | 13 | 7 | 13 | 8 | 12 | 8 |
| Multiple arcs | 34 | 12 | 12 | 12 | 12 | 13 | 19 | 36 | 13 | 24 | 12 | 15 | 14 | 12 | 14 | 18 | 12 | 12 | 16 | 10 | 13 | 11 | 15 | 10 |
| Containers | 14 | 15 | 14 | 13 | 14 | 14 | 41 | 47 | 8 | 9 | 5 | 6 | 5 | 5 | 6 | 5 | 5 | 3 | 8 | 3 | 5 | 3 | 5 | 3 |
| Containers with overlay | 36 | 11 | 12 | 12 | 11 | 11 | 17 | 75 | 13 | 37 | 11 | 8 | 9 | 13 | 9 | 10 | 12 | 9 | 22 | 7 | 13 | 9 | 9 | 7 |
| Containers with opa | 16 | 15 | 14 | 14 | 17 | 14 | 50 | 56 | 8 | 9 | 5 | 5 | 5 | 5 | 5 | 5 | 6 | 3 | 8 | 3 | 5 | 3 | 6 | 3 |
| Containers with opa_layer | 14 | 14 | 13 | 14 | 15 | 14 | 46 | 62 | 9 | 9 | 6 | 5 | 5 | 6 | 6 | 6 | 6 | 3 | 7 | 3 | 7 | 3 | 6 | 3 |
| Containers with scrolling | 35 | 12 | 12 | 11 | 11 | 12 | 16 | 60 | 12 | 20 | 12 | 12 | 12 | 13 | 11 | 13 | 12 | 10 | 27 | 10 | 13 | 8 | 12 | 9 |
| Widgets demo | 28 | 11 | 11 | 11 | 11 | 11 | 15 | 65 | 12 | 19 | 12 | 12 | 11 | 12 | 11 | 19 | 15 | 9 | 15 | 8 | 13 | 7 | 11 | 8 |
| **All scenes avg.** | 26 | 13 | 13 | 13 | 14 | 13 | 24 | 47 | 12 | 17 | 10 | 9 | 10 | 10 | 9 | 11 | 11 | 9 | 12 | 7 | 11 | 8 | 9 | 7 |

#### CPU (LVGL estimate)

| Scene | R1 | R2 | R3 | R4 | R5 | R6 | R7 | R8 | R9 | R10 | R11 | R12 | R13 | R14 | R15 | R16 | R17 | R18 | R19 | R20 | R21 | R22 | R23 | R24 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Empty screen | 14% | 14% | 12% | 11% | 15% | 13% | 14% | 8% | 12% | 9% | 13% | 10% | 9% | 13% | 10% | 10% | 14% | 14% | 10% | 10% | 16% | 13% | 11% | 10% |
| Moving wallpaper | 17% | 17% | 16% | 17% | 15% | 17% | 18% | 7% | 15% | 13% | 17% | 18% | 16% | 17% | 16% | 18% | 19% | 18% | 20% | 18% | 20% | 16% | 17% | 16% |
| Single rectangle | 11% | 9% | 7% | 8% | 10% | 9% | 9% | 4% | 6% | 5% | 8% | 5% | 4% | 7% | 4% | 4% | 10% | 6% | 5% | 5% | 10% | 8% | 5% | 4% |
| Multiple rectangles | 14% | 13% | 12% | 13% | 14% | 14% | 10% | 7% | 14% | 6% | 13% | 7% | 5% | 13% | 7% | 8% | 15% | 15% | 6% | 6% | 16% | 12% | 7% | 6% |
| Multiple RGB images | 15% | 15% | 15% | 15% | 14% | 15% | 11% | 12% | 11% | 12% | 12% | 12% | 11% | 13% | 11% | 11% | 13% | 13% | 13% | 13% | 13% | 12% | 13% | 13% |
| Multiple ARGB images | 15% | 15% | 15% | 15% | 16% | 14% | 12% | 14% | 13% | 13% | 14% | 14% | 13% | 14% | 13% | 14% | 15% | 16% | 14% | 16% | 15% | 16% | 13% | 15% |
| Rotated ARGB images | 14% | 15% | 13% | 14% | 14% | 14% | 14% | 15% | 15% | 16% | 16% | 15% | 15% | 15% | 15% | 16% | 16% | 16% | 17% | 16% | 17% | 17% | 17% | 16% |
| Multiple labels | 16% | 14% | 17% | 14% | 15% | 14% | 16% | 14% | 17% | 15% | 14% | 15% | 16% | 15% | 15% | 17% | 15% | 16% | 17% | 17% | 18% | 16% | 16% | 16% |
| Screen sized text | 20% | 24% | 23% | 23% | 24% | 23% | 20% | 12% | 22% | 18% | 24% | 25% | 23% | 24% | 23% | 24% | 24% | 24% | 25% | 25% | 26% | 23% | 24% | 24% |
| Multiple arcs | 17% | 18% | 20% | 17% | 16% | 17% | 18% | 12% | 17% | 13% | 18% | 20% | 16% | 19% | 18% | 22% | 20% | 20% | 21% | 17% | 22% | 18% | 21% | 17% |
| Containers | 15% | 14% | 13% | 12% | 13% | 12% | 11% | 10% | 10% | 10% | 9% | 8% | 9% | 9% | 9% | 10% | 11% | 9% | 10% | 8% | 11% | 10% | 10% | 9% |
| Containers with overlay | 16% | 21% | 21% | 21% | 20% | 20% | 19% | 10% | 19% | 16% | 21% | 18% | 20% | 21% | 19% | 21% | 21% | 22% | 19% | 21% | 23% | 21% | 20% | 21% |
| Containers with opa | 12% | 14% | 13% | 13% | 13% | 14% | 10% | 11% | 11% | 11% | 11% | 9% | 12% | 9% | 11% | 11% | 11% | 10% | 11% | 9% | 11% | 11% | 12% | 10% |
| Containers with opa_layer | 14% | 16% | 15% | 16% | 14% | 14% | 12% | 10% | 11% | 12% | 12% | 11% | 11% | 10% | 11% | 11% | 12% | 11% | 13% | 11% | 13% | 12% | 13% | 12% |
| Containers with scrolling | 18% | 22% | 21% | 19% | 21% | 23% | 20% | 12% | 20% | 15% | 21% | 23% | 21% | 22% | 19% | 22% | 22% | 22% | 15% | 20% | 22% | 20% | 21% | 20% |
| Widgets demo | 20% | 22% | 22% | 22% | 22% | 22% | 20% | 9% | 21% | 15% | 21% | 23% | 22% | 22% | 21% | 21% | 20% | 24% | 22% | 26% | 23% | 24% | 22% | 24% |
| **All scenes avg.** | 15% | 16% | 15% | 15% | 16% | 15% | 14% | 10% | 14% | 12% | 15% | 14% | 13% | 15% | 13% | 15% | 16% | 16% | 14% | 14% | 17% | 15% | 15% | 14% |

#### Cumulative lvnd stats per run (last stats line of each log)

- R1 (bench.log) final stats line: `lvnd: 6.6 frames/s sent, 1.0 MB/s, 4 short/lost frame replies`
- R2 (bench2.log) final stats line: `lvnd: 6.6 frames/s sent, 0.7 MB/s, 2 short/lost frame replies`
- R3 (soak1.log) final stats line: `lvnd: 36.4 frames/s sent, 44.5 MB/s, 0 short/lost frame replies`
- R4 (soak2.log) final stats line: `lvnd: 35.0 frames/s sent, 42.7 MB/s, 0 short/lost frame replies`
- R5 (soak3.log) final stats line: `lvnd: 35.4 frames/s sent, 43.5 MB/s, 0 short/lost frame replies`
- R6 (bm_pix3.log) final stats line: `lvnd[pix3]: 36.0 frames/s sent, 44.0 MB/s (cmd 0.00 MB, patch 3239.91 MB total), fill ops 0, copy ops 0, unsupported tasks 0, 0 short/lost frame replies`
- R7 (bm_pix.log) final stats line: `lvnd[pix]: 4.8 frames/s sent, 4.6 MB/s (cmd 0.81 MB, patch 978.21 MB total), fill ops 0, copy ops 5362, unsupported tasks 0, 532 short/lost frame replies`
- R8 (bm_fills.log) final stats line: `lvnd[fills]: 11.5 frames/s sent, 14.1 MB/s (cmd 1.67 MB, patch 243.24 MB total), fill ops 5710, copy ops 5618, unsupported tasks 19483, 237 short/lost frame replies`
- R9 (bm2_pix.log) final stats line: `lvnd[pix]: 33.6 frames/s sent, 40.7 MB/s (cmd 1.15 MB, patch 2861.54 MB total), fill ops 0, copy ops 7201, unsupported tasks 0, fence wait 4825.3 ms total, 0 short/lost frame replies`
- R10 (bm2_fills.log) final stats line: `lvnd[fills]: 26.4 frames/s sent, 32.3 MB/s (cmd 3.87 MB, patch 1495.79 MB total), fill ops 19767, copy ops 6432, unsupported tasks 131944, fence wait 17137.7 ms total, 3 short/lost frame replies`
- R11 (bm3_pix.log) final stats line: `lvnd[pix]: 34.0 frames/s sent, 41.0 MB/s (cmd 0.16 MB, patch 2959.25 MB total), fill ops 0, copy ops 7366, unsupported tasks 0, fence wait 0.0 ms total, 0 short/lost frame replies, compact: records 7393, converted 2`
- R12 (bm3_fills.log) final stats line: `lvnd[fills]: 33.6 frames/s sent, 40.5 MB/s (cmd 1.17 MB, patch 2068.83 MB total), fill ops 24457, copy ops 7251, unsupported tasks 178748, fence wait 0.0 ms total, 18 short/lost frame replies, compact: records 56811, converted 4`
- R13 (bm4_fills.log) final stats line: `lvnd[fills]: 36.0 frames/s sent, 43.5 MB/s (cmd 1.21 MB, patch 2151.83 MB total), fill ops 25363, copy ops 7222, unsupported tasks 185168, fence wait 0.0 ms total, 0 short/lost frame replies, compact: records 58784 (max 105/frame), converted 4`
- R14 (bm7_pix.log) final stats line: `lvnd[pix]: 33.8 frames/s sent, 40.7 MB/s (cmd 0.16 MB, patch 2867.67 MB total), fill ops 0, copy ops 7316, unsupported tasks 0, fence wait 0.0 ms total, 0 short/lost frame replies, compact: records 7348 (max 28/frame), converted 3`
- R15 (bm7_fills.log) final stats line: `lvnd[fills]: 33.8 frames/s sent, 41.5 MB/s (cmd 1.24 MB, patch 2148.13 MB total), fill ops 25731, copy ops 7260, unsupported tasks 184630, fence wait 0.0 ms total, 0 short/lost frame replies, compact: records 60453 (max 113/frame), converted 4`
- R16 (chk.log) final stats line: `lvnd[fills]: 26.8 frames/s sent, 63.7 MB/s (cmd 1.23 MB, patch 3398.77 MB total), fill ops 23055, copy ops 7233, unsupported tasks 147917, fence wait 0.0 ms total, 0 short/lost frame replies, compact: records 59624 (max 113/frame), converted 4`
- R17 (bm8_pixc.log) final stats line: `lvnd[pix]: 31.4 frames/s sent, 38.5 MB/s (cmd 0.15 MB, patch 2778.61 MB total), fill ops 0, copy ops 7003, unsupported tasks 0, fence wait 0.0 ms total, 4 short/lost frame replies, compact: records 7036 (max 25/frame), converted 2`
- R18 (bm8_pixcE.log) final stats line: `lvnd[pix]: 35.0 frames/s sent, 42.7 MB/s (cmd 0.16 MB, patch 3104.43 MB total), fill ops 0, copy ops 7302, unsupported tasks 0, fence wait 0.0 ms total, 2 short/lost frame replies, compact: records 7344 (max 28/frame), converted 2`
- R19 (bm8_fillsc.log) final stats line: `lvnd[fills]: 31.6 frames/s sent, 37.7 MB/s (cmd 1.06 MB, patch 1826.76 MB total), fill ops 22840, copy ops 7270, unsupported tasks 149780, fence wait 0.0 ms total, 0 short/lost frame replies, compact: records 51512 (max 113/frame), converted 4`
- R20 (bm8_fillscE.log) final stats line: `lvnd[fills]: 38.2 frames/s sent, 46.4 MB/s (cmd 1.27 MB, patch 2262.60 MB total), fill ops 26579, copy ops 7320, unsupported tasks 195069, fence wait 0.0 ms total, 0 short/lost frame replies, compact: records 61861 (max 106/frame), converted 3`
- R21 (bm10_pix_udp.log) final stats line: `lvnd[pix]: 6.8 frames/s sent, 0.3 MB/s (cmd 0.16 MB, patch 2822.72 MB total), fill ops 0, copy ops 7410, unsupported tasks 0, fence wait 0.0 ms total, 5 short/lost frame replies, compact: records 7465 (max 27/frame), converted 2, ctl send retries 0`
- R22 (bm10_pix_raw.log) final stats line: `lvnd[pix]: 3.4 frames/s sent, 0.3 MB/s (cmd 0.16 MB, patch 3196.14 MB total), fill ops 0, copy ops 7399, unsupported tasks 0, fence wait 0.0 ms total, 3 short/lost frame replies, compact: records 7435 (max 28/frame), converted 3, ctl send retries 0`
- R23 (bm10_fills_udp.log) final stats line: `lvnd[fills]: 6.6 frames/s sent, 0.3 MB/s (cmd 1.22 MB, patch 2106.89 MB total), fill ops 25247, copy ops 7326, unsupported tasks 182593, fence wait 0.0 ms total, 1 short/lost frame replies, compact: records 59168 (max 105/frame), converted 4, ctl send retries 0`
- R24 (bm10_fills_raw.log) final stats line: `lvnd[fills]: 6.6 frames/s sent, 0.4 MB/s (cmd 1.25 MB, patch 2372.65 MB total), fill ops 27142, copy ops 7335, unsupported tasks 209576, fence wait 0.0 ms total, 1 short/lost frame replies, compact: records 60589 (max 106/frame), converted 2, ctl send retries 0`

### Per-scene results, glyph atlas runs (R23–R40)

`text` mode (glyph atlas + FILL_MASK) vs `fills` in the same sessions; R23/R24 = previous session's fills; R25–R28 (before flow control) are only in the run table and `make_tables.py R25 R26 R27 R28`.
Takeaways:
- **Sparse text gains:** Multiple labels 44–46 → 49–51 fps on UDP and 30–38 → 49–52 on raw, flush → 0–1 ms
  (the label patches disappear).
- **Dense text loses (without the fallback, R30–R34):** Screen sized text 52–58 → 28–33. Two costs serialise on the host:
  - the label walk on the main thread, 4.5 ms/frame for ~1 400 glyphs (R34);
  - flush waits for the DAU. Credit flow control is needed, and 1 400 glyph ops ≈ 7 ms of DAU time
    (see *DAU cost per op*).
  As pixels, that scene's network time overlaps rendering of the next frame (triple buffering).
- **Overall (before the fallback):** text 51–53 vs fills 53–54, inside the ±2 fps run-to-run spread.
- **Dense-text fallback (R36–R40):** a per-frame budget of predicted DAU time (cost model below)
  sends dense frames' labels as pixels and skips the label walk for 30 frames. Screen sized text back to
  52 (UDP) / 57 (raw, R39), Multiple labels keeps its gain (49–55 vs 43–45). Averages: UDP text 52 vs fills 53,
  raw 53–54 vs 55. Still below fills: Widgets demo over raw (47–50 vs 54–55, every text run).
- **Robustness lesson:** a burst of DAU records larger than the hardware FIFO costs not only a
  stall but lost packets, and a lost FLIP means a 200 ms timeout. The host needs a credit scheme
  (REGSEQ `WAIT dau_level <= 127` round trip whenever >448 records may be queued; 717–743 waits per run).

##### FPS

| Scene | R23 | R24 | R29 | R30 | R31 | R32 | R33 | R34 | R35 | R36 | R37 | R38 | R39 | R40 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Empty screen | 52 | 53 | 54 | 54 | 52 | 53 | 54 | 54 | 53 | 44 | 53 | 53 | 53 | 54 |
| Moving wallpaper | 57 | 61 | 56 | 54 | 60 | 60 | 56 | 60 | 57 | 59 | 60 | 60 | 59 | 59 |
| Single rectangle | 60 | 60 | 60 | 59 | 60 | 59 | 60 | 59 | 60 | 59 | 60 | 59 | 59 | 60 |
| Multiple rectangles | 60 | 60 | 60 | 59 | 60 | 59 | 56 | 60 | 60 | 60 | 60 | 59 | 59 | 59 |
| Multiple RGB images | 59 | 60 | 58 | 59 | 58 | 57 | 59 | 59 | 60 | 57 | 58 | 58 | 59 | 58 |
| Multiple ARGB images | 54 | 46 | 51 | 52 | 43 | 44 | 50 | 43 | 52 | 50 | 45 | 44 | 45 | 43 |
| Rotated ARGB images | 31 | 34 | 29 | 27 | 40 | 41 | 28 | 36 | 31 | 29 | 38 | 38 | 41 | 41 |
| Multiple labels | 43 | 41 | 44 | 51 | 30 | 52 | 50 | 49 | 45 | 49 | 43 | 55 | 49 | 55 |
| Screen sized text | 50 | 58 | 52 | 31 | 58 | 28 | 33 | 31 | 47 | 52 | 59 | 28 | 57 | 26 |
| Multiple arcs | 53 | 61 | 52 | 51 | 60 | 54 | 55 | 48 | 49 | 51 | 60 | 61 | 52 | 60 |
| Containers | 60 | 61 | 60 | 60 | 61 | 61 | 61 | 61 | 60 | 60 | 61 | 61 | 61 | 61 |
| Containers with overlay | 58 | 58 | 56 | 54 | 51 | 58 | 49 | 51 | 57 | 54 | 58 | 54 | 56 | 54 |
| Containers with opa | 58 | 61 | 59 | 57 | 60 | 59 | 59 | 60 | 59 | 59 | 61 | 61 | 61 | 60 |
| Containers with opa_layer | 54 | 59 | 57 | 56 | 60 | 60 | 56 | 60 | 56 | 56 | 60 | 60 | 60 | 60 |
| Containers with scrolling | 57 | 60 | 57 | 60 | 60 | 60 | 58 | 60 | 58 | 59 | 60 | 60 | 61 | 61 |
| Widgets demo | 45 | 54 | 46 | 44 | 54 | 48 | 44 | 50 | 44 | 46 | 55 | 50 | 47 | 48 |
| **All scenes avg.** | 53 | 55 | 53 | 51 | 54 | 53 | 51 | 52 | 53 | 52 | 55 | 53 | 54 | 53 |

##### render ms

| Scene | R23 | R24 | R29 | R30 | R31 | R32 | R33 | R34 | R35 | R36 | R37 | R38 | R39 | R40 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Empty screen | 1 | 2 | 2 | 2 | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 2 | 1 | 2 |
| Moving wallpaper | 2 | 2 | 2 | 2 | 2 | 3 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 |
| Single rectangle | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Multiple rectangles | 2 | 2 | 2 | 1 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 | 2 |
| Multiple RGB images | 1 | 2 | 1 | 1 | 2 | 3 | 1 | 2 | 1 | 1 | 2 | 3 | 2 | 2 |
| Multiple ARGB images | 4 | 7 | 4 | 4 | 8 | 9 | 5 | 8 | 4 | 5 | 8 | 8 | 8 | 9 |
| Rotated ARGB images | 18 | 19 | 19 | 20 | 16 | 16 | 19 | 18 | 18 | 19 | 17 | 17 | 16 | 15 |
| Multiple labels | 10 | 13 | 10 | 15 | 19 | 16 | 17 | 17 | 9 | 17 | 12 | 15 | 17 | 15 |
| Screen sized text | 5 | 7 | 5 | 19 | 7 | 22 | 16 | 18 | 5 | 6 | 7 | 14 | 7 | 23 |
| Multiple arcs | 2 | 2 | 2 | 2 | 2 | 3 | 2 | 3 | 2 | 2 | 2 | 2 | 2 | 3 |
| Containers | 3 | 3 | 4 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 3 | 2 |
| Containers with overlay | 5 | 7 | 6 | 7 | 8 | 8 | 7 | 9 | 6 | 7 | 7 | 9 | 9 | 9 |
| Containers with opa | 5 | 5 | 4 | 5 | 4 | 4 | 5 | 5 | 5 | 5 | 4 | 4 | 5 | 4 |
| Containers with opa_layer | 7 | 7 | 6 | 7 | 6 | 6 | 6 | 7 | 7 | 7 | 7 | 6 | 7 | 6 |
| Containers with scrolling | 4 | 4 | 4 | 4 | 4 | 5 | 4 | 5 | 4 | 4 | 4 | 6 | 4 | 5 |
| Widgets demo | 7 | 7 | 6 | 6 | 6 | 10 | 7 | 8 | 6 | 7 | 7 | 9 | 10 | 9 |
| **All scenes avg.** | 4 | 5 | 4 | 6 | 5 | 6 | 6 | 6 | 4 | 5 | 5 | 6 | 5 | 6 |

##### flush ms

| Scene | R23 | R24 | R29 | R30 | R31 | R32 | R33 | R34 | R35 | R36 | R37 | R38 | R39 | R40 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Empty screen | 11 | 10 | 8 | 6 | 10 | 8 | 5 | 7 | 9 | 9 | 9 | 8 | 6 | 6 |
| Moving wallpaper | 13 | 9 | 13 | 14 | 10 | 11 | 13 | 10 | 13 | 13 | 10 | 12 | 11 | 12 |
| Single rectangle | 7 | 8 | 6 | 14 | 9 | 12 | 11 | 12 | 6 | 12 | 7 | 10 | 12 | 11 |
| Multiple rectangles | 6 | 8 | 8 | 13 | 8 | 11 | 8 | 10 | 6 | 9 | 8 | 10 | 12 | 11 |
| Multiple RGB images | 10 | 9 | 12 | 10 | 10 | 10 | 10 | 9 | 10 | 11 | 10 | 9 | 9 | 10 |
| Multiple ARGB images | 11 | 11 | 12 | 12 | 12 | 12 | 12 | 12 | 12 | 13 | 11 | 12 | 12 | 11 |
| Rotated ARGB images | 12 | 8 | 13 | 14 | 6 | 6 | 13 | 8 | 13 | 13 | 7 | 7 | 6 | 6 |
| Multiple labels | 11 | 9 | 10 | 1 | 11 | 0 | 0 | 0 | 11 | 0 | 8 | 0 | 0 | 0 |
| Screen sized text | 12 | 8 | 12 | 11 | 8 | 11 | 11 | 13 | 15 | 11 | 7 | 19 | 8 | 13 |
| Multiple arcs | 15 | 10 | 15 | 15 | 11 | 14 | 14 | 20 | 16 | 15 | 11 | 10 | 14 | 10 |
| Containers | 5 | 3 | 5 | 5 | 3 | 2 | 4 | 3 | 5 | 5 | 3 | 2 | 2 | 2 |
| Containers with overlay | 9 | 7 | 9 | 9 | 11 | 6 | 12 | 10 | 9 | 9 | 7 | 7 | 6 | 7 |
| Containers with opa | 6 | 3 | 5 | 6 | 3 | 3 | 5 | 3 | 5 | 5 | 2 | 2 | 3 | 3 |
| Containers with opa_layer | 6 | 3 | 5 | 5 | 3 | 2 | 5 | 3 | 5 | 5 | 3 | 2 | 3 | 2 |
| Containers with scrolling | 12 | 9 | 11 | 11 | 8 | 8 | 10 | 8 | 12 | 10 | 9 | 8 | 7 | 7 |
| Widgets demo | 11 | 8 | 11 | 12 | 8 | 7 | 12 | 8 | 12 | 11 | 7 | 7 | 7 | 8 |
| **All scenes avg.** | 9 | 7 | 9 | 9 | 8 | 7 | 9 | 8 | 9 | 9 | 7 | 7 | 7 | 7 |

##### CPU (LVGL's estimate)

| Scene | R23 | R24 | R29 | R30 | R31 | R32 | R33 | R34 | R35 | R36 | R37 | R38 | R39 | R40 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Empty screen | 11% | 10% | 10% | 7% | 9% | 8% | 7% | 6% | 12% | 6% | 8% | 7% | 7% | 7% |
| Moving wallpaper | 17% | 16% | 17% | 19% | 16% | 18% | 16% | 15% | 17% | 15% | 14% | 16% | 16% | 18% |
| Single rectangle | 5% | 4% | 4% | 2% | 3% | 5% | 3% | 4% | 4% | 2% | 3% | 4% | 4% | 3% |
| Multiple rectangles | 7% | 6% | 6% | 5% | 7% | 6% | 5% | 7% | 7% | 5% | 6% | 6% | 6% | 5% |
| Multiple RGB images | 13% | 13% | 11% | 11% | 12% | 13% | 11% | 12% | 11% | 11% | 12% | 12% | 12% | 12% |
| Multiple ARGB images | 13% | 15% | 14% | 13% | 15% | 15% | 14% | 15% | 14% | 13% | 16% | 15% | 16% | 15% |
| Rotated ARGB images | 17% | 16% | 16% | 14% | 15% | 15% | 14% | 15% | 16% | 14% | 15% | 15% | 15% | 15% |
| Multiple labels | 16% | 16% | 15% | 16% | 16% | 17% | 16% | 17% | 16% | 15% | 17% | 15% | 17% | 16% |
| Screen sized text | 24% | 24% | 22% | 22% | 24% | 24% | 22% | 21% | 26% | 23% | 23% | 27% | 22% | 23% |
| Multiple arcs | 21% | 17% | 17% | 20% | 18% | 17% | 18% | 16% | 21% | 18% | 15% | 18% | 13% | 18% |
| Containers | 10% | 9% | 9% | 7% | 9% | 8% | 8% | 9% | 10% | 9% | 8% | 6% | 8% | 7% |
| Containers with overlay | 20% | 21% | 18% | 20% | 22% | 26% | 19% | 21% | 19% | 21% | 22% | 26% | 24% | 26% |
| Containers with opa | 12% | 10% | 8% | 9% | 9% | 9% | 9% | 9% | 9% | 10% | 8% | 8% | 8% | 9% |
| Containers with opa_layer | 13% | 12% | 11% | 9% | 11% | 11% | 10% | 11% | 11% | 12% | 10% | 11% | 9% | 10% |
| Containers with scrolling | 21% | 20% | 21% | 18% | 19% | 22% | 18% | 22% | 21% | 18% | 18% | 23% | 19% | 22% |
| Widgets demo | 22% | 24% | 21% | 23% | 22% | 26% | 21% | 26% | 22% | 21% | 23% | 25% | 26% | 25% |
| **All scenes avg.** | 15% | 14% | 13% | 13% | 14% | 15% | 13% | 14% | 14% | 13% | 13% | 14% | 13% | 14% |

- R23 (bm10_fills_udp.log) final stats line: `lvnd[fills]: 6.6 frames/s sent, 0.3 MB/s (cmd 1.22 MB, patch 2106.89 MB total), fill ops 25247, copy ops 7326, unsupported tasks 182593, fence wait 0.0 ms total, 1 short/lost frame replies, compact: records 59168 (max 105/frame), converted 4, ctl send retries 0`
- R24 (bm10_fills_raw.log) final stats line: `lvnd[fills]: 6.6 frames/s sent, 0.4 MB/s (cmd 1.25 MB, patch 2372.65 MB total), fill ops 27142, copy ops 7335, unsupported tasks 209576, fence wait 0.0 ms total, 1 short/lost frame replies, compact: records 60589 (max 106/frame), converted 2, ctl send retries 0`
- R29 (bm12_fills_udp.log) final stats line: `lvnd[fills]: 6.8 frames/s sent, 0.4 MB/s (cmd 1.20 MB, patch 2119.25 MB total), fill ops 25371, copy ops 7262, unsupported tasks 182798, fence wait 27.8 ms total, 0 short/lost frame replies (0 flip timeouts), compact: records 58424 (max 113/frame), converted 2, ctl send retries 0`
- R30 (bm12_text_udp.log) final stats line: `lvnd[text]: 6.8 frames/s sent, 0.1 MB/s (cmd 7.55 MB, patch 1624.62 MB total), fill ops 24673, copy ops 7318, unsupported tasks 130384, fence wait 1919.7 ms total, 4 short/lost frame replies (0 flip timeouts), compact: records 366779 (max 1436/frame), converted 0, ctl send retries 0` / `lvnd[text]: glyph ops 588814, glyphs as pixels 0, atlas 215 glyphs in 96 rows (8 shelves), uploads 84.5 kB, atlas resets 4, credit waits 717`
- R31 (bm12_fills_raw.log) final stats line: `lvnd[fills]: 6.8 frames/s sent, 0.4 MB/s (cmd 1.16 MB, patch 2346.57 MB total), fill ops 25994, copy ops 7285, unsupported tasks 206753, fence wait 261.9 ms total, 1 short/lost frame replies (0 flip timeouts), compact: records 56400 (max 113/frame), converted 2, ctl send retries 0`
- R32 (bm12_text_raw.log) final stats line: `lvnd[text]: 6.8 frames/s sent, 0.1 MB/s (cmd 7.25 MB, patch 1753.06 MB total), fill ops 25618, copy ops 7257, unsupported tasks 138277, fence wait 2060.5 ms total, 4 short/lost frame replies (0 flip timeouts), compact: records 351167 (max 1436/frame), converted 1, ctl send retries 0` / `lvnd[text]: glyph ops 592074, glyphs as pixels 0, atlas 215 glyphs in 65 rows (6 shelves), uploads 100.6 kB, atlas resets 4, credit waits 743`
- R33 (bm13_text_udp.log) final stats line: `lvnd[text]: 5.4 frames/s sent, 0.8 MB/s (cmd 7.85 MB, patch 1640.99 MB total), fill ops 24588, copy ops 7267, unsupported tasks 131009, fence wait 2213.9 ms total, 5 short/lost frame replies (0 flip timeouts), compact: records 380961 (max 1436/frame), converted 2, ctl send retries 0` / `lvnd[text]: glyph ops 600350, glyphs as pixels 0, atlas 215 glyphs in 35 rows (4 shelves), uploads 102.3 kB, atlas resets 5, credit waits 730`
- R34 (bm13_text_raw.log) final stats line: `lvnd[text]: 6.8 frames/s sent, 0.1 MB/s (cmd 7.41 MB, patch 1815.60 MB total), fill ops 25868, copy ops 7356, unsupported tasks 144853, fence wait 2700.5 ms total, 7 short/lost frame replies (0 flip timeouts), compact: records 358213 (max 1436/frame), converted 0, ctl send retries 0` / `lvnd[text]: glyph ops 605165, glyphs as pixels 0, atlas 215 glyphs in 65 rows (6 shelves), uploads 116.7 kB, atlas resets 7, credit waits 721`
- R35 (bm14_fills_udp.log) final stats line: `lvnd[fills]: 6.8 frames/s sent, 0.4 MB/s (cmd 1.22 MB, patch 2044.79 MB total), fill ops 25016, copy ops 7327, unsupported tasks 178508, fence wait 27.9 ms total, 3 short/lost frame replies (1 flip timeouts), compact: records 59181 (max 106/frame), converted 4, ctl send retries 0`
- R36 (bm14_text_udp.log) final stats line: `lvnd[text]: 6.6 frames/s sent, 0.8 MB/s (cmd 3.26 MB, patch 1979.34 MB total), fill ops 25330, copy ops 7261, unsupported tasks 135508, fence wait 541.5 ms total, 6 short/lost frame replies (0 flip timeouts), compact: records 156004 (max 395/frame), converted 2, ctl send retries 0` / `lvnd[text]: glyph ops 380179, glyphs as pixels 0, atlas 215 glyphs in 49 rows (6 shelves), uploads 77.1 kB, atlas resets 6, credit waits 118, label walk 0.22 ms/frame, plan 0.02 ms/frame, glyph DAU est avg 112 max 156 us/frame, text-as-pixels frames 279`
- R37 (bm14_fills_raw.log) final stats line: `lvnd[fills]: 4.4 frames/s sent, 0.4 MB/s (cmd 1.24 MB, patch 2374.13 MB total), fill ops 27185, copy ops 7254, unsupported tasks 209600, fence wait 52.1 ms total, 2 short/lost frame replies (0 flip timeouts), compact: records 60105 (max 113/frame), converted 3, ctl send retries 0`
- R38 (bm14_text_raw.log) final stats line: `lvnd[text]: 6.8 frames/s sent, 0.1 MB/s (cmd 3.51 MB, patch 1968.34 MB total), fill ops 26222, copy ops 7273, unsupported tasks 144958, fence wait 245.2 ms total, 1 short/lost frame replies (0 flip timeouts), compact: records 169482 (max 395/frame), converted 1, ctl send retries 0` / `lvnd[text]: glyph ops 410543, glyphs as pixels 0, atlas 215 glyphs in 111 rows (9 shelves), uploads 48.8 kB, atlas resets 1, credit waits 256, label walk 0.23 ms/frame, plan 0.02 ms/frame, glyph DAU est avg 124 max 145 us/frame, text-as-pixels frames 155`
- R39 (bm14_text_raw2.log) final stats line: `lvnd[text]: 35.8 frames/s sent, 43.2 MB/s (cmd 3.35 MB, patch 2058.36 MB total), fill ops 26089, copy ops 7278, unsupported tasks 139912, fence wait 633.3 ms total, 3 short/lost frame replies (0 flip timeouts), compact: records 161250 (max 395/frame), converted 0, ctl send retries 0` / `lvnd[text]: glyph ops 401800, glyphs as pixels 0, atlas 215 glyphs in 92 rows (7 shelves), uploads 62.2 kB, atlas resets 3, credit waits 220, label walk 0.51 ms/frame, plan 0.06 ms/frame, glyph DAU est avg 541 max 1129 us/frame, text-as-pixels frames 279`
- R40 (bm14_text_raw_G0_calibration.log) final stats line: `lvnd[text]: 32.8 frames/s sent, 39.7 MB/s (cmd 7.01 MB, patch 1771.85 MB total), fill ops 25807, copy ops 7321, unsupported tasks 141110, fence wait 1858.4 ms total, 3 short/lost frame replies (0 flip timeouts), compact: records 340305 (max 1429/frame), converted 0, ctl send retries 0` / `lvnd[text]: glyph ops 581944, glyphs as pixels 0, atlas 215 glyphs in 107 rows (9 shelves), uploads 82.6 kB, atlas resets 3, credit waits 683, label walk 0.54 ms/frame, plan 0.06 ms/frame, glyph DAU est avg 543 max 1101 us/frame, text-as-pixels frames 0`

### Baseline candidate soak S1 (2026-12-05, `text -c -E`, -G 3000, `dispc_raw_100s2`)

30 min of back-to-back benchmark passes (`soak2.sh 30 base -m text -c -E` on the RV2, 25 passes,
logs + summary in `netdisp_results/raw/soak_base/`), FPGA counters over Etherbone before/after.

| Metric | Result |
|---|---|
| Benchmark average per pass | 53–56 fps (20 passes 54–56, 5 passes 53) |
| FPGA receive drops | **0** over 68.4 M packets (`rx_dropped` 377 before and after; the 377 are from R26/R28) |
| Bad packets / mux collisions | 0 / 0 |
| DAU ops | 4 141 607 queued, all completed (`dau_cmds == dau_done`, level 0) |
| FLIP reply timeouts | 0 |
| Short/lost frame replies | 0–7 per pass (77 total). With 0 FPGA drops these are probably replies lost on the way back. Not yet explained |
| RV2 temperature | 42–44 °C |

**Bimodal Screen sized text:** in 5 of 25 passes (and R38) this scene ran at **28–30 fps** instead of
57–58, which is why those passes average 53. Every other scene is the same in slow and fast passes. In the
slow state the scene is almost entirely pixel frames (the fallback is active, label walk 0.1–0.2 ms/frame
= probes only), yet runs at half rate (34 fps / 35 MB/s window vs 53 fps / 57 MB/s; render 14 vs 7 ms,
flush 19 vs 7 ms). 28–30 is half of 58, which looks like locking to every second vsync. Cause open, but **not text mode**:
the fills control soak S2 shows the same thing.

### Control soak S2 (2026-12-05, `fills -c -E`, same lvnd and bitstream)

15 min, 13 passes (`soak2.sh 15 fills -m fills -c -E`, `netdisp_results/raw/soak_fills/`).

| Metric | S2 fills | S1 text (for comparison) |
|---|---|---|
| Average per pass | 52–55, mean 53.7 | 53–56, mean 54.6 |
| Screen sized text slow passes (29–30 fps) | **4 / 13** | 5 / 25 |
| Multiple labels | 29–44 | 49–54 |
| Widgets demo | 46–54 | 46–54 |
| FPGA drops / bad / mux collisions | 0 / 0 / 0 over 37.7 M packets | 0 / 0 / 0 over 68.4 M |
| DAU ops | 762 636, all completed | 4 141 607, all completed |
| FLIP timeouts | 0 | 0 |
| Short/lost replies | 0–8 per pass (38 total) | 0–7 per pass (77 total) |
| RV2 temperature | 43–44 °C | 42–44 °C |

So the half-rate Screen sized text state is a latent pixel-path/flip-timing issue that was already in
fills mode. The five earlier fills raw runs (R22, R24, R27, R31, R37) just all landed in the fast state.
It makes the benchmark average bimodal (±1–2 fps) and is worth understanding before experiments rely on
small differences. Text mode is at least as good as fills on every scene except run-to-run noise, and
clearly better on sparse text.

### Per-frame timeline: bimodal text and lost replies explained (T1/T2, 2026-12-05 night)

`lvnd -T file` now logs per-frame events: render start (LV_EVENT_RENDER_START), render done
(last flush_cb, with CPU number and both clusters' cpufreq), f-2 wait done, FLIP sent (packets,
records, bytes), each FLIP reply, credit waits and timeouts. `tools/lvnd_timeline.py` (in
~/opt/openxc7-build) joins them per frame and summarises per benchmark scene. Scene boundaries
come from the scene timers, so they are accurate to about a frame. Same bitstream (`dispc_raw_100s2`),
`lvnd -m text -c -E` (-G 3000). Raw: [`raw/timeline/`](netdisp_results/raw/timeline/)
(`*.log`, per-scene `*.summary.txt`, `*.bin.xz` timelines, `passes_*.txt`).

| | T1: governor schedutil (as all runs before), 8 passes | T2: governor performance, 5 passes |
|---|---|---|
| All scenes avg per pass | 55 55 53 53 55 56 55 55 | **58 58 58 58 58** |
| Screen sized text per pass | 57 57 **28 30** 58 57 57 58 | 59 60 59 61 61 |
| Cluster clock while rendering | mostly **409 MHz** (lowest step); 1228–1600 only in busy scenes | 1600 MHz always |
| Lost FLIP replies in the benchmark | 3 5 3 2 6 2 2 4 | 4 1 1 5 4 |
| RV2 `end1` rx_errors (rx_crc_errors) per pass | passes 2–8 together: +22 (+19) vs 24 lost | **+4 +1 +1 +5 +4** (crc +1 +1 +1 +5 +3) |

Per-scene medians from the timeline (ms; render = render start to last flush_cb, send = patches +
records + FLIP):

| Scene | T1 fast pass (a_2) | T1 slow pass (a_3) | T2 (perf_1) |
|---|---|---|---|
| Screen sized text: render / send / clock | 8.1 / 8.9 / 1228–1600 MHz | **15.0 / 21.2 / 409 MHz in 102 of 146 frames** | 5.0 / 7.7 / 1600 |
| Multiple labels: render / fps | 17.7 / 53.5 (409–614 MHz) | 15.0 / 55.5 (409–614 MHz) | 5.3 / 59.4 |
| Rotated ARGB images: render / fps | 20.4 / 35.3 (409 MHz) | 16.2 / 38.3 (409 MHz) | 3.4 / 57.8 |

Findings:

- **The bimodal Screen sized text is CPU frequency, not the link.** With `schedutil` the K1's
  clusters sit at 409 MHz through much of the benchmark. LVGL spreads rendering over 4 draw
  threads and the main thread mostly waits, so no single core looks busy. In a slow pass the
  cluster stays at 409 MHz through the full-frame scene: render and the 1.25 MB send (CPU-bound in
  the kernel) both take about twice as long, which gives the half rate. The same effect very likely
  explains two earlier open items: Rotated ARGB images rendering at 13–19 ms, and Multiple labels
  varying 37–56 between equal runs. With `performance`, all 5 passes are identical (58 avg).
- **Lost replies are corrupted FPGA→RV2 frames.** In every one of them the FPGA had received all of
  the frame's packets (`got` never differed from `sent`), and the reply never arrived. Per pass, the
  T2 lost-reply count equals the RV2's `end1` rx_errors increase exactly (15 = 15). Cause, from the
  gateware: LiteEth's GMII PHY drives GTX_CLK with `DDROutput(1, 0)`, in phase with the edge that
  changes TXD, and TXD comes from fabric flip-flops. The PHY (2 ns setup, 0 hold) samples where the
  data switches, so it works only by routing delay. About 1 in 1000 short frames arrives with a bad
  CRC. Fix prepared as wrapper fix 23 (`GMII_TX_FIX`, default on): TXD/TX_EN from IOB ODDRs and
  GTX_CLK inverted, so it rises mid-bit (about 4 ns setup and hold). Not built yet. The RV2→FPGA
  direction is clean (no short frames). Each lost reply costs 3 full-pixel frames, and in
  `text` mode it also forces an atlas reset.
- **Consequence for measurements:** with `performance`, most scenes now run at the 60 fps cap
  (LVGL refresh period 16 ms, and flips at vsync). Benchmark fps therefore mostly stops telling
  encodings apart. Per-frame costs from the timeline (render, send, reply latency, bytes, records)
  and FPGA-side counters become the primary metrics.
- Every LVGL run before T2 (R1–R40, S1, S2) ran under `schedutil`. Their fps include
  governor noise, especially in light scenes.

## Other measurements

### Receiver throughput (tools/netdisp_bench.c on the RV2, sendmmsg, no LVGL)

| Bitstream | Test | Result |
|---|---|---|
| nd_100s1 (receiver v1) | full-screen RGB565, flip-synced | 59.2 fps (60 Hz cap), 0 drops |
| nd_100s1 | full-screen XRGB8888, flip-synced | 29.8 fps |
| nd_100s1 | pipelined, no flow control | 125 MB/s (line rate), but drops: FLIP blocked the parser |
| nd2_100s1 (v2) | full-screen RGB565, triple-buffered (`-3`) | **59.7 fps** (60 Hz cap), 0 drops |
| nd2_100s1 | full-screen XRGB8888, triple-buffered | **47.7 fps**, 118.7 MB/s, 0 drops |
| nd2_100s1 | 100-row partial updates | 60 fps |

### DAU cost per op vs op size (`dispc_raw_100s2`, 2026-12-05)

`tools/dau_opcost.py` (openxc7-build): 400 op 6 records per point sent from the PC into fb1,
cost = delta of the DAU busy-cycle counter (`dau_cycles`) / delta of `dau_ops`, 100 MHz.
Raw table: `netdisp_results/raw/dau_opcost_raw_100s2.txt`.

| w × h (px/op) | FILL cyc/op | FILL_OPA | FILL_MASK | COPY | FILL_MASK px/cycle |
|---|---|---|---|---|---|
| 1×1 (1) | 37 | 57 | 75 | 71 | 0.01 |
| 4×4 (16) | 78 | 105 | 130 | 142 | 0.12 |
| 8×8 (64) | 192 | 226 | 251 | 250 | 0.26 |
| 12×16 (192, ~a 14 px glyph) | 398 | 462 | **505** | 500 | 0.38 |
| 16×24 (384) | 615 | 720 | 782 | 738 | 0.49 |
| 32×32 (1024) | 1125 | 1285 | 1367 | 1282 | 0.75 |
| 64×64 (4096) | 4327 | 4809 | 5058 | 4816 | 0.81 |
| 256×16 (4096) | 4235 | 5021 | 5217 | 5179 | 0.79 |
| 1024×4 (4096) | 4223 | 5151 | 5653 | 5312 | 0.72 |

Fitted cost model (least squares on relative error, max error 16–21 % over all sizes):

| Kind | cycles/op ≈ |
|---|---|
| FILL | 26 + 10.2·h + 0.93·w·h |
| FILL_OPA | 46 + 10.8·h + 1.09·w·h |
| FILL_MASK | 65 + 11.4·h + 1.15·w·h |
| COPY | 63 + 12.0·h + 1.08·w·h |

So each op pays a fixed setup (26–65 cycles), **~11 cycles per row** (a new DRAM burst per row,
not overlapped with the previous row), then ~1 pixel/cycle. A glyph-sized op runs at 0.38 px/cycle,
under 40 % of the large-op rate. 1 400 glyphs (a screen of 14 px text) ≈ 0.7 M cycles ≈ 7 ms of DAU time.
This is the accelerator-side half of the study's granularity question; the per-row term is a
gateware knob (overlap row bursts) worth an experiment.

### Transport: UDP vs raw EtherType (`dispc_raw_100s2`, 2026-12-04)

Same receiver, same bitstream, the host picks the path (`netdisp_bench -E`, `lvnd -E`). Raw
frames: Ethernet header + our 16-byte header, EtherType 0x88B5, up to 1484 data bytes per
packet (UDP 1456). Logs: `raw/bench_raw_vs_udp_*.log`.

**Corrected synthetic full-screen frames, fixed bench (2026-12-05, `raw/bench_replyfix.log`,
unpinned, runs alternated).** The tables further down were measured with a `netdisp_bench` whose
triple-buffer wait counted replies; one lost FLIP reply then made it wait for frame f-1 instead
of f-2 for the rest of the run (double buffering, locked at 2 vsyncs = 29.8 fps). Its XRGB8888
triple numbers are **invalid** (kept for the record); RGB565 at the 60 Hz cap was hardly affected.
See "XRGB8888 47.7 → 30 fps: solved" below.

| Test (400 frames each) | UDP | Raw | Change |
|---|---|---|---|
| XRGB8888 triple-buffered, fps | 47.8 / 47.6 | 48.8 / 48.9 | +2.4%; raw = gigabit line rate (124.7–124.9 MB/s on the wire) |
| XRGB8888 triple, RV2 CPU ms/frame | 17.6 / 17.9 | 13.6 / 13.5 | **−24%** |
| XRGB8888 triple, short frames / lost FLIP replies | 25 / 8, 17 / 12 | 0 / 1, 0 / 0 | UDP drops silently at line rate |
| XRGB8888 triple, FLIP sends refused with ENOBUFS (retried) | 0 / 0 | 0 / 586 | raw: unretried, these were lost FLIPs |
| RGB565 triple-buffered, fps | 59.6 | 59.6 | 60 Hz cap |
| RGB565 triple, RV2 CPU ms/frame | 10.8 | 9.0 | −17% |
| RGB565 triple, lost FLIP replies | 1 | 0 | |

**Original measurement, buggy bench (XRGB8888 rows INVALID), pinned to one core (`taskset -c 2`), runs alternated**
(`raw/bench_raw_vs_udp_3_pinned.log`):

| Test (400 frames each) | UDP | Raw | Change |
|---|---|---|---|
| XRGB8888 triple-buffered, fps | 30.6 / 29.9 / 29.9 | 31.0 / 36.5 / 35.3 | +14% (mean 30.1 → 34.3) |
| XRGB8888 triple, RV2 CPU ms/frame | 19.3 / 19.3 / 19.3 | 16.8 / 15.1 / 15.8 | −18% |
| RGB565 triple-buffered, fps | 59.6 / 59.5 | 56.9 / 59.5 | both at the 60 Hz cap |
| RGB565 triple, RV2 CPU ms/frame | 10.4 / 10.4 | 9.5 / 9.6 | −8% |

**Unpinned matrix** (`raw/bench_raw_vs_udp_1.log`, 600 frames): RGB565 triple UDP 57.8 fps /
10.6 ms CPU, raw 57.7 / 9.6 ms; XRGB8888 triple UDP 36.8 / 19.9 ms (4 short frames), raw 41.3 /
14.4 ms (0 short). Repeats of the XRGB8888 test (`_2.log`): UDP 32.2 and 29.4, raw 30.6 and
29.9. Unpinned runs are noisy because the sender migrates between the RV2's clusters
(schedutil; cpu4 seen at 819 MHz).

**Line rate (pipelined, no flip waits, XRGB8888):**

| Path | Payload MB/s reported | Packets the FPGA received | Lost |
|---|---|---|---|
| UDP | 122.0 (more than gigabit can carry with UDP headers, max 119.6) | 1 058 379 of 1 080 601 | **~22 000 (2%)**, silently: `sendmmsg` reported success; RV2 `UdpSndbufErrors` = 27 313 and `IpOutDiscards` = 27 316 afterwards |
| raw | 121.9 = exactly gigabit line rate for 1500-byte payloads | 1 080 601 of 1 080 601 | 0 |
| raw + `PACKET_QDISC_BYPASS` | 121.8 | 1 080 591 | 10 |

**`PACKET_QDISC_BYPASS` (`-Q`) is harmful here:** triple-buffered runs fell to 46.7 fps (RGB565)
and 24.7 fps (XRGB8888) with 9 and 15 reply timeouts. Without the qdisc, frames (FLIPs among
them) are dropped when the NIC ring is full.

**LVGL benchmark:** with the reply-fix lvnd (R21–R24) raw gives +2 fps over UDP for both pix -c
and fills -c (53 → 55); flush time falls 11 → 8 ms (pix) and 9 → 7 ms (fills). R17–R20 (+4/+6)
overstated it because the old lvnd lost replies mostly on UDP.

**XRGB8888 47.7 → 30 fps: solved (2026-12-05) -- a host-side measurement bug, not the RV2 or
the FPGA.** Reloading `dispc_nd2_100s1` gave 29.3 / 30.8 fps (`raw/bench_nd2_recheck.log`), so not
gateware. The CPU governor was not it either (`raw/bench_governor_check.log`: schedutil vs
performance, pinned to cluster 0 or 1: 28.6–36.3 fps, CPU time falls 19.5 → 16.7 ms but the wait
grows by the same amount). A per-frame timeline (`netdisp_bench -T`, `raw/timeline_*_prefix.txt`)
showed the run at **48 fps for its first 100 frames**; then one FLIP reply was lost and from
there each frame started exactly at the reply of frame f-1 instead of f-2, every 33.6 ms =
2 vsyncs = 29.8 fps. Cause: the triple-buffer wait counted replies (`while (replies < f-1)`),
and a lost reply only got counted by a 300 ms timeout that never fired because later replies kept
arriving. On 12-02 no reply happened to be lost. Fix (both `netdisp_bench` and `lvnd`): match
replies to frames by id (flips complete in order, so a later reply covers a lost earlier one),
and retry control sends refused with ENOBUFS (raw path: 586 refused FLIPs in one run). FPGA flip
logic checked: the reply goes out at the first scanout frame boundary after the FLIP, no extra
vsync. Fixed bench: UDP 47.7, raw 48.8 fps (table above).

### Control plane: DDC writes during streaming (first study data point, `dispc_spi_100s2`)

Full-screen RGB565 triple-buffered stream (`netdisp_bench -3`, 300 frames) with DDC/CI
brightness writes at 10 per second:

| DDC path | Short frames | FPGA drops | Shown fps |
|---|---|---|---|
| none | 0 / 300 | 0 | 59.4–59.5 |
| in-band UDP REGSEQ (op 5) | 43 / 300 | 2184 | 59.4–59.5 |
| SPI out-of-band (SPICtl) | 0 / 300 | 0 | 59.4–59.5 |

The in-band parser is blocked for about 2 ms per DDC write. The bench counts shown frames,
not intact ones. Single DDC brightness set over REGSEQ from the RV2: 7 ms.

### DAU over the network, pixel-exact checks

- `tools/dau_net_test.py` (FILL, FILL_OPA, FILL_MASK from heap, 2× BLEND_ARGB from heap, COPY):
  every pixel matches the sim model, via REGSEQ (heap_100s1, dauq_100s2) and via op 6
  records (dauq_100s2 buffers 1 and 2, dauq2_100s2).
- Encoder vs LVGL frame (`tools/lvnd_check.sh`, XRGB8888): REGSEQ fills mode 614 400 / 614 400
  exact (heap_100s1). Op 6 on dauq4_100s2: 10 / 10 samples exact during fills -c and 5 / 5
  during pix -c. One earlier capture (fills -c, right after a pause/resume) had 2 739 wrong
  pixels at the top-left text (got 0x101010, expected white); not reproduced since.
- **Glyph atlas (`text` mode, 2026-12-05, raw_100s2, widgets demo, XRGB8888 patches):** 613 437 exact,
  963 within ±1 (max channel diff 1), 0 worse, with 736 glyph ops from 110 cached glyphs and 0 lost frames. The ±1 pixels are
  most likely anti-aliased glyph edges (fills-only checks were exact; not yet located per pixel): the DAU's mix rounding ((x + 1 + (x >> 8)) >> 8) differs from LVGL's RVV
  mask blend by 1 LSB for some mask values. Visually identical. Bit-exactness would need the DAU blend
  to copy LVGL's rounding (a gateware change).

### Before the RV2: LVGL on the FPGA's own soft CPU (VexiiRiscv, same panel)

| Configuration | LVGL benchmark avg FPS |
|---|---|
| software rendering | 13 |
| wider L1 caches | 16 |
| + DAU (chunked, flush-before) | 29 |
| + overlay HUD layer with page flip | ~22 |
| Music demo on the FPGA CPU | 2 (RV2: 28) |

### Misc

- RV2 temperature under the benchmark: 36–47 °C (thermal_zone0). CPU ~13–16% (LVGL estimate).
- Receive buffer: 4 KB dropped ~3 packets per benchmark run (4 in a 3-run soak); 8 KB: 0
  over 12.1 M packets (R3–R5).
- DAU op 6 records per frame (benchmark): pix -c max 28, fills -c max 105–113. Candidates turned
  into patches because they fragmented too much: 2–4 per run.
- DAU engine on `dispc_raw_100s2` (2026-12-04, `tools/dau_test.py --ops 100` over Etherbone, no
  timeout): 100/100 random ops match the model, ops counter +100. FILL 1024×60: 62 916 cycles =
  0.98 px/cycle (391 MB/s at 100 MHz); FILL_OPA 1024×60 (read+write): 77 058 cycles = 0.80 px/cycle.
  Log: [`raw/dau_test_raw_100s2.log`](netdisp_results/raw/dau_test_raw_100s2.log).

## Invalid / diagnostic runs (kept for reference)

| Log | Bitstream | What happened |
|---|---|---|
| bm5_fills, bm5_pix | dauq2_100s2 | DAU wedged at stream op #13322 (1×133 FILL, end of "Multiple ARGB images"); every later FLIP stalled. FPS meaningless (23 / 3), 618 508 FPGA drops |
| bm6_1, bm6_2, bm6_3 | dauq3_100s2 | the same wedge reproduced with debug CSRs; writer finished while the input join still had 29 rows; fixed in dauq4 |
| bm9_INVALID_fidbug_{pixc,pixcE,fillsc,fillscE} | raw_100s2 | 12-05, first `lvnd` with frame-id reply matching: a `uint16_t` cast truncated `lfid - rfid + 65535` before the `% 65535`, so every reply was matched to the next-newer frame: 600–790 false "lost" replies -> forced full-frame resends (and the f-2 wait could end early). pix -c 51 / pix -c -E 50 / fills -c 49 / fills -c -E 52 fps, meaningless. Fixed and unit-tested (incl. 16-bit wrap) |
| fills, fills8 | heap_100s1 | short interactive fills-mode tests (widgets), no benchmark summary |
| widgets, music | nd2/nd3 | interactive demo runs (touch), no summary; music averaged 28 fps |

## Open items seen in the data

- ~~**Bimodal Screen sized text**~~ solved 12-05 (T1/T2): the RV2's `schedutil` governor
  left the cluster at 409 MHz. Gone with `performance`.
- ~~**Short/lost frame replies without FPGA drops**~~ explained 12-05 (T1/T2): FPGA→RV2 frames
  with bad CRC (GMII TX timing). Fix prepared (wrapper fix 23), needs a build and a re-check.
- Glyph FILL_MASK vs LVGL blend: ±1 LSB on some anti-aliased pixels (963 of 614 400 in the widgets check).
- ~~XRGB8888 triple-buffered fell from 47.7 fps to about 30~~ solved 12-05: reply-counting bug
  in the host tools (transport section). LVGL runs R1–R20 used an `lvnd` with the same bug; any
  run with lost replies ran partly double-buffered, so their fps are lower bounds (R21+ fixed).
- Etherbone through the RV2 bridge is slower than earlier: `dau_test.py --ops 100` overran the
  sweep script's 240 s limit on `dispc_raw_100s2` (10 ops took 33 s, no retries). Run without the
  limit it completed 100/100 (see Misc), so the DAU is fine; only the bridge path is slow.

- **Rotated ARGB images**: about 47 fps in pix3 (R2–R6) but 20–29 in every mode with FPGA-side
  sync (R7–R16). Render time rises from 5–7 ms to 13–19 ms, although the encoding mode doesn't
  change how LVGL draws. Very likely the governor (T1: rendered at 409 MHz, 16–20 ms; T2 at
  1600 MHz: 3.4 ms, 58 fps). Re-check under `performance`.
- "Multiple labels" varies 37–56 between otherwise equal fills runs (R12 51, R13 37, R15 48).
  Run-to-run noise is about ±5 fps on single scenes; take averages over several runs before
  calling a per-scene difference. Probably also the governor (T2: 59–60 in every pass).

## Reproducing a run

```sh
# FPGA: program the bitstream, wait 30 s, check it
tools/seed_sweep_test.sh dispc_dauq4_100s 2          # in ~/opt/openxc7-build
# RV2 (cross-built lvnd in ~/opt/openxc7-build/builds/lvnd, deployed to /root/lvnd/lvnd)
ssh root@192.168.0.224 'cd /root/lvnd; ./lvnd benchmark -m fills -c -t none > run.log 2>&1 & P=$!;
  for t in $(seq 60); do grep -q "All scenes" run.log && break; sleep 5; done; kill $P'
# FPGA drop counter: netdisp_rx_dropped (Etherbone, csr.csv of the build)
```
