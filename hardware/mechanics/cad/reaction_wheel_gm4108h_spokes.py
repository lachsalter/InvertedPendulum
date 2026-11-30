# FreeCAD-Skript: Schwungrad für iPower GM4108H-120T, Varianten mit Speichen
#   reaction_wheel_gm4108h_thin     : 4 gerade, schmale Speichen
#   reaction_wheel_gm4108h_tapered  : 4 Speichen, nach außen breiter werdend
# Aufruf (im Ordner cad/):
#   freecadcmd -c "__file__='<pfad>/reaction_wheel_gm4108h_spokes.py'; exec(open(__file__, encoding='utf-8').read())"
#
# Gleiche Schnittstelle wie reaction_wheel_gm4108h (Nabe, Schrauben, Kranz), aber statt der zwei
# breiten Flügel N schmale, gerade Speichen. Koordinaten: Achse = y, Motor-Anlagefläche bei y = 6,
# Außenseite (Druckbett, alles bündig) bei y = -6.
import os, math, FreeCAD as App, Part, Mesh
V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
OUT_STL = os.path.join(HERE, "..", "stl")

# ---- Schnittstelle Motor (wie Hauptversion) ----
Y_MOTOR     = 6.0                  # Anlagefläche Rotor
SCREW_L, SCREW_IN_MOTOR = 16.0, 4.0
Y_BED       = Y_MOTOR - (SCREW_L - SCREW_IN_MOTOR)   # -6: Kopfoberseite = Außenfläche
PCD         = 30.0                 # 4× M3 auf Lochkreis Ø30
SCREW_ANGLES = [0, 90, 180, 270]
HUB_R       = 20.0                 # Nabe Ø40
CENTER_R    = 7.0                  # Mittelloch Ø14 (Hohlwelle Ø10 frei)
CLEAR_R, CSK_TOP_R = 1.7, 3.5      # Ø3,4 / Senkung Ø7,0 90°

# ---- Kranz (wie Original) ----
RIM_RO = 80.0                      # Kranz außen Ø160 (Innenradius und Höhe je Variante)
MOTOR_H, ARM_GAP_MIN = 23.0, 1.5

# ---- Speichen ----
N_SPOKES    = 4
SPOKE_ANGLES = [45 + i * 360.0 / N_SPOKES for i in range(N_SPOKES)]  # zwischen den Schrauben
VARIANTS    = {                    # Name: (Speichenbreite an der Nabe, am Kranz, Kranz-Innenradius, Kranzhöhe) in mm
    "reaction_wheel_gm4108h_thin":    (6.0, 6.0, 75.0, 30.0),
    "reaction_wheel_gm4108h_tapered": (6.0, 18.0, 72.0, 26.0),   # Kranz 8 mm dick, 4 mm kürzer zum Arm hin
}
SPOKE_T     = 5.0                  # Dicke (axial), wie die Flügel im Original
FILLET_R    = 4.0                  # Ausrundung an Nabe und Kranz

def ycyl(r, y0, h, x=0.0, z=0.0):
    return Part.makeCylinder(r, h, V(x, y0, z), V(0, 1, 0))

def build(name, W_IN, W_OUT, RIM_RI, RIM_H):
    # Nabe, Speichen und Kranz vereinigen, dann Ausrundung der Speichenenden
    r_in, r_out = HUB_R - 1.0, RIM_RI + 1.0
    def spoke(w_in, w_out, a):
        """Trapezförmige Speiche: Breite w_in bei r = HUB_R, w_out bei r = RIM_RI (linear)."""
        k = (w_out - w_in) / (RIM_RI - HUB_R)
        wi = w_in + k * (r_in - HUB_R); wo = w_in + k * (r_out - HUB_R)
        pts = [V(r_in, Y_BED, -wi / 2), V(r_out, Y_BED, -wo / 2), V(r_out, Y_BED, wo / 2), V(r_in, Y_BED, wi / 2)]
        sp = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, SPOKE_T, 0))
        sp.rotate(V(0, 0, 0), V(0, 1, 0), -a)   # Drehung um die Achse
        return sp
    spokes = [spoke(W_IN, W_OUT, a) for a in SPOKE_ANGLES]
    hub  = ycyl(HUB_R, Y_BED, Y_MOTOR - Y_BED)
    rim  = ycyl(RIM_RO, Y_BED, RIM_H).cut(ycyl(RIM_RI, Y_BED - 1, RIM_H + 2))
    wheel = hub.fuse(spokes + [rim]).removeSplitter()

    # Ausrundung der achsparallelen Kanten an den Speichenenden (Übergang Nabe/Kranz)
    edges = []
    for e in wheel.Edges:
        if not isinstance(e.Curve, Part.Line):
            continue
        d = e.Vertexes[1].Point - e.Vertexes[0].Point
        if abs(abs(d.y) - SPOKE_T) > 1e-3 or abs(d.x) > 1e-5 or abs(d.z) > 1e-5:
            continue
        p = e.Vertexes[0].Point; r = math.hypot(p.x, p.z)
        if abs(r - HUB_R) < 0.6 or abs(r - RIM_RI) < 0.6:
            edges.append(e)
    try:
        wheel = wheel.makeFillet(FILLET_R, edges)
        fillet_ok = True
    except Exception as ex:
        fillet_ok = False
        print("Ausrundung nicht möglich:", ex)

    # Bohrungen
    cut = [ycyl(CENTER_R, Y_BED - 1, Y_MOTOR - Y_BED + 2)]
    for a in SCREW_ANGLES:
        x = PCD / 2 * math.cos(math.radians(a)); z = PCD / 2 * math.sin(math.radians(a))
        cut.append(ycyl(CLEAR_R, Y_BED - 1, Y_MOTOR - Y_BED + 2, x, z))
        cut.append(Part.makeCone(CSK_TOP_R + 0.01, CLEAR_R, CSK_TOP_R - CLEAR_R + 0.01, V(x, Y_BED - 0.01, z), V(0, 1, 0)))
    wheel = wheel.cut(cut).removeSplitter()

    assert wheel.isValid() and len(wheel.Solids) == 1
    arm_gap = Y_MOTOR + MOTOR_H - (Y_BED + RIM_H)
    assert arm_gap >= ARM_GAP_MIN
    wheel.exportStep(os.path.join(HERE, name + ".step"))
    m = Mesh.Mesh(); m.addFacets(wheel.tessellate(0.02)); m.write(os.path.join(OUT_STL, name + ".stl"))
    print(name, "Volumen %.0f mm3, Ausrundung %s, Luft zum Arm %.1f mm" % (wheel.Volume, fillet_ok, arm_gap), wheel.BoundBox)
    return wheel

for _n, _v in VARIANTS.items():
    build(_n, *_v)
