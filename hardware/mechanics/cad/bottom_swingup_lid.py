# FreeCAD-Skript: Basis bottom_swingup mit Lagerdeckel (Pendelseite)
# Aufruf:  freecadcmd -c "exec(open('bottom_swingup_lid.py').read())"  (im Ordner cad/)
#
# Koordinaten (wie in der Original-STEP): Lagerachse = y, Lagerbohrung offen bei y = 15 (Pendelseite),
# Encoderseite bei y = -2. x-Achse = 12/6-Uhr-Richtung (-x = 12 Uhr, vom Arm weg; +x = 6 Uhr, Richtung Arm).
import os, math, FreeCAD as App, Part, Mesh
V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
OUT_STL = os.path.join(HERE, "..", "stl")

# ---- Parameter ----
R_HOUSING   = 15.0   # Gehäuseradius Original
R_BORE_ORIG = 8.1    # Lagersitz Original (Ø16,2, für 688 mit AD 16)
R_BORE      = 8.0    # Lagersitz Ø16,0 für R4-2RS (AD 15,875): spielfrei, leichter Presssitz
R_THRU      = 5.0    # Durchgang hinter dem Lagersitz (Ø10)
Y_BACK, Y_SHOULDER, Y_FRONT = -2.0, 0.0, 15.0
ENC_HOLES   = [(0.0, 9.53), (0.0, -9.53)]  # AMT-Befestigungslöcher (x,z), Ø3, y -2..8
R_ENC_HOLE, Y_ENC_END = 1.5, 8.0

LID_T       = 1.0    # Deckeldicke
LID_HOLE_R  = 5.5    # Deckelöffnung Ø11 (Innenring bleibt frei)
SCREW_R     = 12.5   # Lochkreisradius der Schrauben
SCREW_X     = [-SCREW_R, SCREW_R]   # 12 Uhr, 6 Uhr
LUG_R       = 4.5    # Radius der Laschen um die Schrauben
CLEAR_R     = 1.7    # Durchgang Ø3,4
NUT_S       = 5.8    # Mutter-Schlüsselweite 5,5 + 0,3 Spiel
NUT_FLOOR_Y = 3.0    # Taschenboden (Mutter liegt bei y 0,6..3,0, Schraubenende bei y 0)

def hull2(r1, c1, r2, c2, y0, h):
    """Konvexe Hülle zweier Kreise in der x-z-Ebene, extrudiert entlang y."""
    d = (c1 - c2).Length
    u = (c1 - c2); u.normalize()
    w = V(-u.z, 0, u.x)                 # senkrecht zu u in der x-z-Ebene
    ct = (r2 - r1) / d                  # Normale n: n·(c1-c2) = r2-r1
    st = math.sqrt(1 - ct * ct)
    pts = []
    for s in (1, -1):
        n = u * ct + w * (s * st)
        pts.append((c1 + n * r1, c2 + n * r2))
    poly = [pts[0][0], pts[0][1], pts[1][1], pts[1][0], pts[0][0]]
    poly = [V(p.x, y0, p.z) for p in poly]
    quad = Part.Face(Part.makePolygon(poly)).extrude(V(0, h, 0))
    a = Part.makeCylinder(r1, h, V(c1.x, y0, c1.z), V(0, 1, 0))
    b = Part.makeCylinder(r2, h, V(c2.x, y0, c2.z), V(0, 1, 0))
    return quad.fuse([a, b]).removeSplitter()

def screw_cutters(x):
    """Durchgang Ø3,4 (ohne Senkung, Kopf liegt auf dem Deckel auf) und Muttertasche."""
    hole = Part.makeCylinder(CLEAR_R, Y_FRONT + LID_T - Y_BACK + 2, V(x, Y_BACK - 1, 0), V(0, 1, 0))
    rc = NUT_S / math.sqrt(3)            # Umkreis Sechskant, Schlüsselflächen zeigen in ±x (radial)
    hexpts = [V(x + rc * math.cos(math.radians(a)), Y_BACK - 1, rc * math.sin(math.radians(a)))
              for a in (30, 90, 150, 210, 270, 330, 30)]
    nut = Part.Face(Part.makePolygon(hexpts)).extrude(V(0, NUT_FLOOR_Y - Y_BACK + 1, 0))
    return hole, nut

# ---- Basis ----
src = Part.read(os.path.join(HERE, "bottom_swingup.STEP"))
base = src.Solids[0]
c0 = V(0, 0, 0)
boss = hull2(R_HOUSING, c0, LUG_R, V(SCREW_X[0], 0, 0), Y_BACK, Y_FRONT - Y_BACK)  # Lasche 12 Uhr
base = base.fuse(boss)
# Original-Lagersitz zufüllen, damit er unten kleiner neu gebohrt werden kann
base = base.fuse(Part.makeCylinder(R_BORE_ORIG + 0.05, Y_FRONT - Y_SHOULDER, V(0, Y_SHOULDER, 0), V(0, 1, 0)))
# vom Hüllkörper zugefüllte Originalbohrungen wieder herstellen
recut = [Part.makeCylinder(R_BORE, Y_FRONT - Y_SHOULDER + 1, V(0, Y_SHOULDER, 0), V(0, 1, 0)),
         Part.makeCylinder(R_THRU, Y_SHOULDER - Y_BACK + 2, V(0, Y_BACK - 1, 0), V(0, 1, 0))]
recut += [Part.makeCylinder(R_ENC_HOLE, Y_ENC_END - Y_BACK + 1, V(x, Y_BACK - 1, z), V(0, 1, 0))
          for x, z in ENC_HOLES]
cutters = []
for x in SCREW_X:
    cutters += list(screw_cutters(x))
base = base.cut(recut + cutters).removeSplitter()

# ---- Lagerdeckel ----
lid = hull2(R_HOUSING, c0, LUG_R, V(SCREW_X[0], 0, 0), Y_FRONT, LID_T)
lid = lid.fuse(hull2(R_HOUSING, c0, LUG_R, V(SCREW_X[1], 0, 0), Y_FRONT, LID_T))
lid = lid.cut([Part.makeCylinder(LID_HOLE_R, LID_T + 2, V(0, Y_FRONT - 1, 0), V(0, 1, 0))] + cutters).removeSplitter()

# ---- Testring für den Lagersitz (gleiche Bohrung, eine Lagerbreite + 1 mm hoch) ----
TEST_RING_H, TEST_RING_WALL = 6.0, 3.0
ring = Part.makeCylinder(R_BORE + TEST_RING_WALL, TEST_RING_H, V(0, 0, 0), V(0, 0, 1)).cut(
       Part.makeCylinder(R_BORE, TEST_RING_H + 2, V(0, 0, -1), V(0, 0, 1)))

for name, shp in (("bottom_swingup_lid", base), ("bearing_lid", lid), ("bearing_seat_test_ring", ring)):
    assert shp.isValid() and len(shp.Solids) == 1, name
    shp.exportStep(os.path.join(HERE, name + ".step"))
    m = Mesh.Mesh(); m.addFacets(shp.tessellate(0.02)); m.write(os.path.join(OUT_STL, name + ".stl"))
    print(name, "Volumen %.1f mm3" % shp.Volume, shp.BoundBox)
