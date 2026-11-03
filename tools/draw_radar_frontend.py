#!/usr/bin/env python3
"""Draw the CDM324 analog front end (docs/radar_frontend.md) as a schematic.

    pip install schemdraw
    python tools/draw_radar_frontend.py          # -> docs/radar_frontend.svg
"""
import os
import schemdraw
import schemdraw.elements as elm

schemdraw.use("svg")
OUT = os.path.join(os.path.dirname(__file__), "..", "docs", "radar_frontend.svg")

with schemdraw.Drawing(file=OUT, show=False) as d:
    d.config(unit=2.5, fontsize=13, font="Helvetica")

    # --- gain stage: LM358 A, non-inverting, referenced to VBIAS ---
    A = elm.Opamp(leads=True, flip=True).label("LM358 A", loc="center", ofst=(-0.3, -1.6))
    d += A
    # + input (top): IF -> 1 uF -> +IN A, 100k to VBIAS
    d += elm.Line().left(1.5).at(A.in2)
    d += (P := elm.Dot())
    d += elm.Capacitor().left().label("1 µF")
    d += elm.Dot(open=True).label("CDM324\nIF", loc="left")
    d += elm.Resistor().down(5).at(P.center).label("100k")
    rail_y = d.here[1]
    d += (R100 := elm.Dot())

    # - input (bottom): Rf 200k from OUT, Rg 10k to VBIAS
    d += elm.Line().left(0.6).at(A.in1)
    d += elm.Line().down(1.25)
    d += (J := elm.Dot())
    d += elm.Resistor().right().tox(A.out).label("200k (2 × 100k)", loc="bottom")
    d += elm.Line().up().toy(A.out)
    d += elm.Resistor().down().at(J.center).toy(rail_y).label("10k", loc="bottom")
    d += (RG := elm.Dot())

    # output: 1k + 22 nF -> MCP3008 CH1
    d += elm.Line().right(0.75).at(A.out)
    d += elm.Dot()
    d += elm.Resistor().right().label("1k")
    d += (C := elm.Dot())
    d += elm.Line().right(1.25)
    d += elm.Dot(open=True).label("MCP3008\nCH1", loc="right")
    d += elm.Capacitor().down().at(C.center).label("22 nF", loc="bottom")
    d += elm.Ground()

    # --- VBIAS rail ---
    d += elm.Line().at(R100.center).to(RG.center)
    xo = R100.center[0] - 2.5
    d += elm.Line().at(R100.center).tox(xo)
    d += (VB := elm.Dot()).label("VBIAS ≈ 1.62 V", loc="top")

    # --- bias: 10k/10k off 3V3, buffered by LM358 B (unity follower) ---
    B = elm.Opamp(leads=True).right().anchor("out").at((xo, rail_y - 3)).label(
        "LM358 B", loc="center", ofst=(0.3, -1.6))
    d += B
    d += elm.Line().at(B.out).toy(rail_y)
    # follower: OUT B tied to -IN B
    d += elm.Line().at(B.in1).up(1)
    d += elm.Line().tox(xo)
    d += elm.Dot()
    # divider into +IN B
    d += elm.Line().at(B.in2).left(1.25)
    d += (M := elm.Dot())
    d += elm.Resistor().up().label("10k")
    d += elm.Vdd().label("3V3")
    d += elm.Resistor().down().at(M.center).label("10k", loc="bottom")
    d += (G := elm.Dot())
    d += elm.Ground()
    d += elm.Line().left(1.75).at(M.center)
    d += elm.Capacitor().down().label("bypass")
    d += elm.Line().tox(G.center)

    note_x = M.center[0] - 1.75
    d += elm.Label().at((note_x, G.center[1] - 1.6)).label(
        "LM358: V+ = 5 V, V− = GND", halign="left")
    d += elm.Label().at((note_x, G.center[1] - 2.3)).label(
        "MCP3008: VDD = VREF = 3V3 (same rail as the bias divider)", halign="left")
    d += elm.Label().at((note_x, G.center[1] - 3.0)).label(
        "G = 1 + 200k/10k = 21  ·  HPF 1.59 Hz (1 µF, 100k)  ·  LPF 7.2 kHz (1k, 22 nF)", halign="left")
