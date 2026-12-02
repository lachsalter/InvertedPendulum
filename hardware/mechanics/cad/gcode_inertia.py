#!/usr/bin/env python3
"""Masse und Trägheitsmoment eines gedruckten Teils aus dem G-Code (PrusaSlicer).

Aufruf:
    python3 gcode_inertia.py <datei.gcode> [--mass <gewogen in g>]

Jede Druckbahn (G1 mit XY-Bewegung und positivem E) wird als gerade Linie mit gleichmäßig
verteilter Masse behandelt:
    m      = E · π·(d/2)² · ρ · Flussfaktor (M221)
    ∫r² dm = m · (|p0|² + p0·p1 + |p1|²) / 3     (exakt für eine Strecke)
Das Trägheitsmoment gilt um die senkrechte Achse (z) durch den Massenschwerpunkt in XY.
Beim flach gedruckten Schwungrad ist das die Drehachse.

Nicht gezählt werden Skirt/Brim, Stützmaterial, Anfangslinie (Custom), Rückzüge und
das Wiedervorschieben (reine E-Bewegungen). Mit --mass wird auf das gewogene Gewicht skaliert.
"""
import argparse, math, re
from collections import defaultdict

EXCLUDE = {"Skirt/Brim", "Support material", "Custom", "Wipe tower"}
NUM = re.compile(r"([XYZEF])(-?\d*\.?\d+)")


def analyse(path):
    density = diameter = None
    flow = 1.0
    flows = set()
    rel_e = True
    x = y = 0.0
    typ = "Custom"
    m = sx = sy = sr2 = 0.0
    per_type = defaultdict(lambda: [0.0, 0.0, 0.0, 0.0])   # m, Σmx, Σmy, Σm r²
    slicer_g = None
    segs = []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith(";"):
                if line.startswith(";TYPE:"):
                    typ = line[6:].strip()
                elif line.startswith("; filament_density ="):
                    density = float(line.split("=")[1].split(",")[0])
                elif line.startswith("; filament_diameter ="):
                    diameter = float(line.split("=")[1].split(",")[0])
                elif line.startswith("; total filament used [g] ="):
                    slicer_g = float(line.split("=")[1])
                continue
            code = line.split(";", 1)[0].strip()
            if not code:
                continue
            if code.startswith("M221"):
                s = re.search(r"S(\d+\.?\d*)", code)
                if s:
                    flow = float(s.group(1)) / 100.0
            elif code.startswith("M82"):
                rel_e = False
            elif code.startswith("M83"):
                rel_e = True
            elif code.startswith(("G0 ", "G1 ")):
                p = dict(NUM.findall(code))
                nx = float(p["X"]) if "X" in p else x
                ny = float(p["Y"]) if "Y" in p else y
                e = float(p["E"]) if "E" in p else 0.0
                if not rel_e and "E" in p:
                    raise SystemExit("Absolute E-Werte (M82) werden nicht unterstützt")
                if e > 0 and (nx != x or ny != y) and typ not in EXCLUDE:
                    segs.append((typ, x, y, nx, ny, e * flow))
                    flows.add(flow)
                x, y = nx, ny
            elif re.match(r"G[23](\s|$)", code):
                raise SystemExit("Kreisbögen (G2/G3) werden nicht unterstützt, Arc Fitting im Slicer aus")
    if density is None or diameter is None:
        raise SystemExit("filament_density/filament_diameter nicht im G-Code gefunden")
    area = math.pi * (diameter / 2) ** 2                  # mm²
    rho = density / 1000.0                                # g/mm³
    for typ, x0, y0, x1, y1, e in segs:
        dm = e * area * rho
        t = per_type[typ]
        t[0] += dm
        t[1] += dm * (x0 + x1) / 2
        t[2] += dm * (y0 + y1) / 2
        t[3] += dm * (x0 * x0 + y0 * y0 + x0 * x1 + y0 * y1 + x1 * x1 + y1 * y1) / 3
    m = sum(t[0] for t in per_type.values())
    cx = sum(t[1] for t in per_type.values()) / m
    cy = sum(t[2] for t in per_type.values()) / m
    return segs, per_type, m, cx, cy, flows, slicer_g, area * rho


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("gcode")
    ap.add_argument("--mass", type=float, help="gewogene Masse in g zum Skalieren")
    a = ap.parse_args()
    segs, per_type, m, cx, cy, flows, slicer_g, g_per_mm = analyse(a.gcode)

    def inertia(t):   # g·mm² um die Achse durch (cx, cy)
        return t[3] - 2 * cx * t[1] - 2 * cy * t[2] + t[0] * (cx * cx + cy * cy)

    total_I = sum(inertia(t) for t in per_type.values())
    print("Fluss (M221) beim Druck: %s" % ", ".join("%.0f %%" % (f * 100) for f in sorted(flows)))
    print("Schwerpunkt XY: (%.2f, %.2f) mm" % (cx, cy))
    print("%-22s %9s %13s" % ("Typ", "Masse g", "I g·cm²"))
    for typ, t in sorted(per_type.items(), key=lambda kv: -inertia(kv[1])):
        print("%-22s %9.2f %13.1f" % (typ, t[0], inertia(t) / 100))
    print("%-22s %9.2f %13.1f" % ("Summe Teil", m, total_I / 100))
    if slicer_g:
        print("Slicer gesamt (inkl. Skirt/Stützen, ohne M221): %.2f g" % slicer_g)

    # radiale Verteilung
    bins = defaultdict(lambda: [0.0, 0.0])
    for typ, x0, y0, x1, y1, e in segs:
        dm = e * g_per_mm
        xm, ym = (x0 + x1) / 2 - cx, (y0 + y1) / 2 - cy
        r = math.hypot(xm, ym)
        b = bins[int(r // 10) * 10]
        b[0] += dm
        b[1] += dm * r * r
    print("\nRadius mm   Masse g   I g·cm²")
    for r0 in sorted(bins):
        print("%3d–%-3d   %8.2f  %8.1f" % (r0, r0 + 10, bins[r0][0], bins[r0][1] / 100))

    if a.mass:
        k = a.mass / m
        print("\nSkaliert auf gewogene %.1f g (Faktor %.3f): I = %.0f g·cm² = %.3e kg·m²"
              % (a.mass, k, total_I * k / 100, total_I * k * 1e-9))
    else:
        print("\nI = %.0f g·cm² = %.3e kg·m²" % (total_I / 100, total_I * 1e-9))


if __name__ == "__main__":
    main()
