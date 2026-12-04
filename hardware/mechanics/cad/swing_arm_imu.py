# FreeCAD-Skript: Pendelarm mit Halterung für das BMX160-Modul (DFRobot SEN0373)
# Aufruf (im Ordner cad/):
#   freecadcmd -c "__file__='<pfad>/swing_arm_imu.py'; exec(open(__file__, encoding='utf-8').read())"
#
# Der Arm ist aus swing_arm.stl nachgebaut (gleiche Maße, aus Schnitten des STL gemessen),
# weil die FreeCAD-Datei swing_arm.FCStd kein gültiges Endobjekt mehr liefert und das STL
# aus überlappenden, offenen Schalen besteht.
#
# Koordinaten: Armebene x-y, Dicke z = 0..12 (z = 0 liegt auf dem Druckbett).
#   Motorachse bei (0, 0). Motor auf der Seite z = 0, Encoder AMT103 auf der Seite z = 12.
#   Pendelachse bei (100, 0). Steht das Pendel aufrecht, zeigt -x nach oben.
# Die BMX160-Halterung sitzt oben über dem Motor (-x), das Modul liegt auf der Encoderseite (z = 12).
import os, math, FreeCAD as App, Part, Mesh
V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
OUT_STL = os.path.join(HERE, "..", "stl")

# ---- Arm (wie swing_arm.stl) ----
T            = 12.0     # Armdicke
DISC_R       = 23.5     # Motorscheibe Ø47
CENTER_R     = 7.5      # Durchgang Motorwelle Ø15
NOTCH_C, NOTCH_R = (16.62, -16.62), 7.5    # Kabelaussparung am Scheibenrand
MOTOR_SCREWS = [(19, 0), (0, 19), (-19, 0), (0, -19)]   # M3 in den Stator, Kopf auf der Encoderseite
SCREW_R, CB_R, CB_Z = 1.55, 3.05, 7.0      # Ø3,1, Senkung Ø6,1 ab z = 7
ENC_HOLE_PCD = 19.05      # AMT103: 2 Löcher auf Lochkreis Ø19,05, quer zur Steckerrichtung
ENC_PLUG_DIR = 0.0        # Steckerrichtung des Encoders in Grad (0 = +x, zum Steg). Im alten Arm -45°
                          # (Löcher auf der Diagonalen); dann verdeckt der Encoder 2 der 4 Motorschrauben,
                          # bei 0° nur noch die Schraube bei +x.
ENC_HOLES    = [(ENC_HOLE_PCD / 2 * math.cos(math.radians(ENC_PLUG_DIR + s)),
                 ENC_HOLE_PCD / 2 * math.sin(math.radians(ENC_PLUG_DIR + s))) for s in (90, -90)]
ENC_POCKET_R, ENC_POCKET_Z = 3.55, 6.0          # Taschen Ø7,1 auf der Motorseite (z 0..6)
BEAM_W, BEAM_X0  = 12.0, 22.72             # Steg 12 × 12 mm
PIVOT_X, HUB_R, PIVOT_R = 100.0, 9.0, 3.0  # Klemmnabe Ø18, Bohrung Ø6 (Messingrohr 1/4")
SLIT_W, SLIT_X0  = 1.0, 86.65              # Klemmschlitz
SLIT_FILLET_R, NOTCH_FILLET_R = 1.5, 1.0   # Verrundung Schlitz/Bohrung und Kabelaussparung
ENC_POCKET_FILLET_R = 1.0                  # Verrundung Encodertaschen/Mittelbohrung (Motorseite)
CLAMP_X, CLAMP_Z = 106.0, 6.0              # Klemmschraube M3 quer (entlang y)
CLAMP_CB_Y0      = 4.5                     # Senkung Ø6,1 ab |y| = 4,5

# ---- BMX160-Modul SEN0373 (DFRobot: 20 × 12,5 mm, Löcher Ø2 im Abstand 15 mm) ----
PCB_W, PCB_D, PCB_T = 20.0, 12.5, 1.0      # Breite (entlang y), Tiefe (entlang x), Dicke
PCB_HOLE_PITCH  = 15.0
PCB_HOLE_EDGE   = 2.5      # Lochmitte bis Platinenkante (Kante gegenüber der Stiftleiste)
PCB_HEADER_EDGE = 1.69     # Stiftleiste (7 × 2,54 mm) bis zur gegenüberliegenden Kante
PCB_GAP     = 1.0          # Luft zwischen Scheibenrand und Platine
STANDOFF_H  = 0.0          # Platine liegt direkt auf der Armoberseite (Unterseite des Moduls ist glatt)
STANDOFF_R  = 2.5          # Ø5, nur bei STANDOFF_H > 0
SCREW_PILOT_R = 0.5        # Kernloch Ø1,0 (druckt ca. 0,8–0,9): Schraube direkt ins Plastik
SCREW_PILOT_DEPTH = 8.0    # Sackloch ab Auflagefläche der Platine (M1 × 4 greift 3 mm)
TAB_MARGIN  = 4.0          # Lasche endet 4 mm hinter den Löchern; Stiftleiste ragt frei darüber
TAB_HALF_W  = 12.0
TAB_CORNER_R = 3.0

def zcyl(r, x, y, z0=0.0, h=T + 2):
    return Part.makeCylinder(r, h, V(x, y, z0), V(0, 0, 1))

def ycyl(r, x, z, y0, h):
    return Part.makeCylinder(r, h, V(x, y0, z), V(0, 1, 0))

# ---------- Arm ----------
arm = zcyl(DISC_R, 0, 0, 0, T)
arm = arm.fuse(Part.makeBox(PIVOT_X - BEAM_X0, BEAM_W, T, V(BEAM_X0, -BEAM_W / 2, 0)))
arm = arm.fuse(zcyl(HUB_R, PIVOT_X, 0, 0, T))

# ---------- BMX160-Lasche ----------
x_pcb_in  = -(DISC_R + PCB_GAP)                 # Platinenkante zum Motor (Lochseite)
x_holes   = x_pcb_in - PCB_HOLE_EDGE
x_pcb_out = x_pcb_in - PCB_D                    # Kante mit Stiftleiste
x_header  = x_pcb_out + PCB_HEADER_EDGE
x_tab_end = x_holes - TAB_MARGIN
holes = [(x_holes, -PCB_HOLE_PITCH / 2), (x_holes, PCB_HOLE_PITCH / 2)]
assert x_tab_end > x_header + 1.5, "Lasche reicht unter die Stiftleiste"

tab = Part.makeBox(-x_tab_end - 10, 2 * TAB_HALF_W, T, V(x_tab_end, -TAB_HALF_W, 0))
edges = [e for e in tab.Edges if isinstance(e.Curve, Part.Line) and abs(e.Vertexes[0].Point.x - x_tab_end) < 1e-6
         and abs(e.Vertexes[0].Point.x - e.Vertexes[1].Point.x) < 1e-6 and abs(e.Vertexes[0].Point.y - e.Vertexes[1].Point.y) < 1e-6]
tab = tab.makeFillet(TAB_CORNER_R, edges)
arm = arm.fuse(tab)
if STANDOFF_H > 0:
    arm = arm.fuse([zcyl(STANDOFF_R, x, y, T - 0.01, STANDOFF_H + 0.01) for x, y in holes])

# ---------- Bohrungen und Aussparungen ----------
cut = [zcyl(CENTER_R, 0, 0, -1), zcyl(NOTCH_R, *NOTCH_C, -1)]
for x, y in MOTOR_SCREWS:
    cut += [zcyl(SCREW_R, x, y, -1), zcyl(CB_R, x, y, CB_Z)]
for x, y in ENC_HOLES:
    cut += [zcyl(SCREW_R, x, y, -1), zcyl(ENC_POCKET_R, x, y, -1, ENC_POCKET_Z + 1)]
cut += [zcyl(PIVOT_R, PIVOT_X, 0, -1),
        Part.makeBox(PIVOT_X + HUB_R + 1 - SLIT_X0, SLIT_W, T + 2, V(SLIT_X0, -SLIT_W / 2, -1)),
        ycyl(SCREW_R, CLAMP_X, CLAMP_Z, -20, 40),
        ycyl(CB_R, CLAMP_X, CLAMP_Z, CLAMP_CB_Y0, 10), ycyl(CB_R, CLAMP_X, CLAMP_Z, -CLAMP_CB_Y0 - 10, 10)]
for x, y in holes:
    cut.append(zcyl(SCREW_PILOT_R, x, y, T + STANDOFF_H - SCREW_PILOT_DEPTH, SCREW_PILOT_DEPTH + 1))
arm = arm.cut(cut).removeSplitter()

# Verrundung der senkrechten Kanten: Schlitz/Bohrung, Kabelaussparung, Encodertaschen/Mittelbohrung
def vertical_edges_near(shape, pts, length=T, tol=0.3):
    res = []
    for e in shape.Edges:
        if not isinstance(e.Curve, Part.Line) or len(e.Vertexes) != 2:
            continue
        a, b = e.Vertexes[0].Point, e.Vertexes[1].Point
        if abs(a.x - b.x) > 1e-6 or abs(a.y - b.y) > 1e-6 or abs(abs(a.z - b.z) - length) > 1e-6:
            continue
        if any(math.hypot(a.x - x, a.y - y) < tol for x, y in pts):
            res.append(e)
    return res
xs = PIVOT_X - math.sqrt(PIVOT_R ** 2 - (SLIT_W / 2) ** 2)
def circle_intersections(r1, c2, r2):
    # Schnittpunkte Kreis (0, 0, r1) mit Kreis (c2, r2)
    cx, cy = c2; d = math.hypot(cx, cy)
    a = (r1 ** 2 - r2 ** 2 + d ** 2) / (2 * d); h = math.sqrt(r1 ** 2 - a ** 2)
    ux, uy = cx / d, cy / d
    return [(a * ux - h * uy, a * uy + h * ux), (a * ux + h * uy, a * uy - h * ux)]
pocket_corners = [p for c in ENC_HOLES for p in circle_intersections(CENTER_R, c, ENC_POCKET_R)]
for r, pts, length, n in ((SLIT_FILLET_R, [(xs, SLIT_W / 2), (xs, -SLIT_W / 2)], T, 2),
                          (NOTCH_FILLET_R, circle_intersections(DISC_R, NOTCH_C, NOTCH_R), T, 2),
                          (ENC_POCKET_FILLET_R, pocket_corners, ENC_POCKET_Z, 4)):
    fe = vertical_edges_near(arm, pts, length)
    assert len(fe) == n, "Kanten fuer Verrundung: %d statt %d" % (len(fe), n)
    arm = arm.makeFillet(r, fe)

assert arm.isValid() and len(arm.Solids) == 1
name = "swing_arm_imu"
arm.exportStep(os.path.join(HERE, name + ".step"))
m = Mesh.Mesh(); m.addFacets(arm.tessellate(0.02)); m.write(os.path.join(OUT_STL, name + ".stl"))

# Platine als Referenzkörper für die Ansicht (wird nicht gedruckt): Pfad über PCB_REF_STL
if os.environ.get("PCB_REF_STL"):
    pcb = Part.makeBox(PCB_D, PCB_W, PCB_T, V(x_pcb_out, -PCB_W / 2, T + STANDOFF_H))
    pcb = pcb.cut([zcyl(1.0, x, y, T, 10) for x, y in holes])
    pcb = pcb.fuse([Part.makeBox(0.64, 0.64, 8.5, V(x_header - 0.32, (i - 3) * 2.54 - 0.32, T + STANDOFF_H - 3))
                    for i in range(7)])
    pm = Mesh.Mesh(); pm.addFacets(pcb.tessellate(0.05)); pm.write(os.environ["PCB_REF_STL"])

print(name, "Volumen %.0f mm3" % arm.Volume, arm.BoundBox)
print("Platine x %.2f..%.2f, Loecher x=%.2f y=+-%.2f, Stiftleiste x=%.2f, Lasche bis x=%.2f" % (x_pcb_out, x_pcb_in, x_holes, PCB_HOLE_PITCH / 2, x_header, x_tab_end))
print("Abstand Pendelachse - Platinenmitte: %.1f mm" % (PIVOT_X - (x_pcb_in + x_pcb_out) / 2))
