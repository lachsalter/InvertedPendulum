# FreeCAD-Skript: Schwungrad für iPower GM4108H-120T
# Aufruf (im Ordner cad/):
#   freecadcmd -c "__file__='<pfad>/reaction_wheel_gm4108h.py'; exec(open(__file__, encoding='utf-8').read())"
#
# Koordinaten wie Original-STEP: Achse = y. Motor-Anlagefläche (Nabe Ø40) bei y = 6.
# Außenseite (Schraubenköpfe, Speichen, Kranz bündig) bei y = -6 = Druckbett.
import os, math, FreeCAD as App, Part, Mesh
V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
OUT_STL = os.path.join(HERE, "..", "stl")

# ---- Parameter ----
Y_OUT, Y_MOTOR = 0.0, 6.0          # Außenfläche Speichen / Anlagefläche Rotor im Original

PCD         = 30.0                 # Lochkreis Rotor GM4108H: 4× M3, 90° versetzt
ANGLES      = [0, 90, 180, 270]
SCREW_L     = 16.0                 # M3×16 Senkkopf, Länge inkl. Kopf (ISO 10642)
SCREW_IN_MOTOR = 4.0               # gewünschte Einschraubtiefe im Rotor
GRIP        = SCREW_L - SCREW_IN_MOTOR      # 12 mm: Kopfoberseite bis Anlagefläche
Y_HEAD      = Y_MOTOR - GRIP       # -6: Oberseite des Senkkopfs = Oberseite Ring
RING_R      = 20.0                 # Nabe Ø40 (Original)
CENTER_R    = 7.0                  # Mittelloch Ø14: Hohlwelle Ø10 bleibt frei (2 mm Luft radial)
CLEAR_R     = 1.7                  # Durchgang Ø3,4
CSK_TOP_R   = 3.5                  # Senkung Ø7,0, 90°

MOTOR_H     = 23.0                 # Rotoroberseite bis Anlagefläche am Schwingarm (gemessen)
ARM_GAP_MIN = 1.5                  # Mindestluft zwischen Kranz und Schwingarm
RIM_Y_ORIG  = 30.0                 # Kranzende Original (armseitig)
# Speichen und Kranz werden so weit nach außen versetzt, dass ihre Außenfläche bündig
# mit der Oberseite des Schraubenrings liegt. Die Außenseite ist damit eine Ebene (Druckbett).
OUTER_SHIFT = Y_OUT - Y_HEAD       # 6 mm

src = Part.read(os.path.join(HERE, "reaction_wheel.STEP")).Solids[0]
# Außenteil (Speichen + Kranz) ohne Nabe, versetzt nach außen
hub_cut = Part.makeCylinder(RING_R, RIM_Y_ORIG + 2, V(0, Y_OUT - 1, 0), V(0, 1, 0))
outer = src.cut(hub_cut)
outer.translate(V(0, -OUTER_SHIFT, 0))
# Nabe: Vollzylinder von der Ringoberseite bis zur Motor-Anlagefläche
hub = Part.makeCylinder(RING_R, Y_MOTOR - Y_HEAD, V(0, Y_HEAD, 0), V(0, 1, 0))
wheel = outer.fuse(hub)
Y_RIM_END = RIM_Y_ORIG - OUTER_SHIFT
arm_gap = Y_MOTOR + MOTOR_H - Y_RIM_END
assert arm_gap >= ARM_GAP_MIN, "Kranz zu nah am Schwingarm"

cut = [Part.makeCylinder(CENTER_R, Y_MOTOR - Y_HEAD + 2, V(0, Y_HEAD - 1, 0), V(0, 1, 0))]
for a in ANGLES:
    x = PCD / 2 * math.cos(math.radians(a)); z = PCD / 2 * math.sin(math.radians(a))
    cut.append(Part.makeCylinder(CLEAR_R, Y_MOTOR - Y_HEAD + 2, V(x, Y_HEAD - 1, z), V(0, 1, 0)))
    d = CSK_TOP_R - CLEAR_R
    cut.append(Part.makeCone(CSK_TOP_R + 0.01, CLEAR_R, d + 0.01, V(x, Y_HEAD - 0.01, z), V(0, 1, 0)))
wheel = wheel.cut(cut).removeSplitter()

assert wheel.isValid() and len(wheel.Solids) == 1
name = "reaction_wheel_gm4108h"
wheel.exportStep(os.path.join(HERE, name + ".step"))
m = Mesh.Mesh(); m.addFacets(wheel.tessellate(0.02)); m.write(os.path.join(OUT_STL, name + ".stl"))
print(name, "Volumen %.0f mm3 (Original %.0f)" % (wheel.Volume, src.Volume), wheel.BoundBox)
print("Schraube: Kopf bei y=%.1f, Anlage y=%.1f, Spitze y=%.1f -> %.1f mm im Rotor" % (Y_HEAD, Y_MOTOR, Y_HEAD + SCREW_L, Y_HEAD + SCREW_L - Y_MOTOR))
print("Kranz: y %.1f..%.1f, Luft zum Schwingarm %.1f mm" % (-OUTER_SHIFT, Y_RIM_END, arm_gap))
