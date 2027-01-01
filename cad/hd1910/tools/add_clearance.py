"""Add fit clearance to every printed part.

The original Microban CAD models every pocket at exactly the size of the purchased part (servo case
20.0 x 34.0 mm, battery, charger board, bearing shims, Ø2.0 screw holes), so FDM prints come out too
tight. This script widens those places only:

- servo case: 0.25 mm per side on the 20 x 34 sides (case z -19.5..3.5 in the motor frame)
- battery: 0.3 mm on every side, charger board: 0.2 mm in x/y
- POM / steel bearing shims: +0.15 mm on the radius
- screw holes on the servo screw axes (horn PCD12 holes and case fixing holes): Ø2.0/2.2 -> Ø2.4
- trunk_top power-switch hole: 12 x 17.4 -> 13.1 x 19.4 mm for NKK JW-S11RKK, panel thinned to 1.5 mm

usage: python add_clearance.py cad/microban.step cad/step cad/hd1910/step OUT_DIR
Parts already in cad/hd1910/step (HD-1910 modifications) are used as the starting shape.
"""
import sys, os; sys.path.insert(0, os.path.dirname(__file__))
from asmlib import *
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Trsf, gp_Vec
from OCP.TopLoc import TopLoc_Location
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.BRepCheck import BRepCheck_Analyzer

C_SERVO, C_BATT, C_CHG, C_SHIM, HOLE_R = 0.25, 0.3, 0.2, 0.15, 1.2
ASM, SRC, HD, OUT = sys.argv[1:5]
PRINTED = ["ankle_dbl_block", "arm_bearing_support", "chest", "femur_left", "femur_right", "foot", "head", "hip",
           "hip_dbl_block_left", "hip_dbl_block_right", "humerus", "pelvis", "radius", "shoulder", "spacer",
           "tibia_left", "tibia_right", "trunk_top"]

def box(x0, y0, z0, x1, y1, z1): return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()
def cyl(r, z0, z1, x=0.0, y=0.0): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1)), r, z1 - z0).Shape()
def moved(sh, t): return sh.Moved(TopLoc_Location(t))
def shift(dx, dy, dz): t = gp_Trsf(); t.SetTranslation(gp_Vec(dx, dy, dz)); return t
def dist(a, b): d = BRepExtrema_DistShapeShape(a, b); d.Perform(); return d.Value()

leaves, _ = load_asm(ASM)
for l in leaves: l["W"] = l["shape"].Moved(l["loc"])
motors = [l for l in leaves if l["name"].startswith("XL330")]
bought = []  # (leaf, cutter in the leaf frame)
SERVO_BOX = box(-10 - C_SERVO, -24.5 - C_SERVO, -19.5, 10 + C_SERVO, 9.5 + C_SERVO, 3.5)
for m in motors: bought.append((m, SERVO_BOX))
for l in leaves:
    if l["name"] == "battery":
        b = bbl(l["shape"]); bought.append((l, box(b[0] - C_BATT, b[2] - C_BATT, b[4] - C_BATT, b[1] + C_BATT, b[3] + C_BATT, b[5] + C_BATT)))
    elif l["name"] == "charger":
        s = l["shape"]; cs = [s] + [moved(s, shift(dx, dy, 0)) for dx, dy in ((C_CHG, 0), (-C_CHG, 0), (0, C_CHG), (0, -C_CHG))]
        f = cs[0]
        for c in cs[1:]:
            u = BRepAlgoAPI_Fuse(f, c); u.Build(); f = u.Shape()
        bought.append((l, f))
    elif l["name"] in ("pom_shim", "steel_shim"):
        # widen only the outer wall of the shim seat (the shims are rings; keep the bosses inside them)
        b = bbl(l["shape"]); ring = BRepAlgoAPI_Cut(cyl(15.0 + C_SHIM, b[4], b[5]), cyl(14.9, b[4] - 1, b[5] + 1)); ring.Build()
        bought.append((l, ring.Shape()))

# screw axes in the motor frame: horn PCD12 holes and case fixing holes
AXES = [(6, 0), (-6, 0), (0, 6), (0, -6), (8, -22.5), (-8, -22.5), (8, 7.5), (-8, 7.5)]

def unify(s):
    u = ShapeUpgrade_UnifySameDomain(s, True, True, False); u.Build(); return u.Shape()

os.makedirs(OUT + "/step", exist_ok=True); os.makedirs(OUT + "/stl", exist_ok=True)
report = {}
for part in PRINTED:
    orig = read_step(f"{SRC}/{part}.step")
    src = f"{HD}/{part}.step" if os.path.exists(f"{HD}/{part}.step") else f"{SRC}/{part}.step"
    shape = read_step(src); v0 = vol(shape)
    ob = bbl(orig); ov = vol(orig)
    # assembly instances of this part: same volume, same size; local frame may be shifted
    insts = []
    for l in leaves:
        b = bbl(l["shape"])
        if abs(vol(l["shape"]) - ov) < 0.5 and all(abs((b[2*i+1] - b[2*i]) - (ob[2*i+1] - ob[2*i])) < 0.02 for i in range(3)):
            t = shift(ob[0] - b[0], ob[2] - b[2], ob[4] - b[4])
            if part.endswith("_left") or part.endswith("_right"):
                if max(abs(ob[i] - b[i]) for i in range(6)) > 0.02: continue
            insts.append((l, t))
    cuts = []; notes = []
    for inst, t in insts:
        toLocal = TopLoc_Location(t).Multiplied(inst["loc"].Inverted())
        for b, cutter in bought:
            if bb(inst["W"]).Distance(bb(b["W"])) > 0.5 or dist(inst["W"], b["W"]) > 0.3: continue
            cuts.append(cutter.Moved(toLocal.Multiplied(b["loc"]))); notes.append(b["name"])
            if b["name"].startswith("XL330"):
                # enlarge existing Ø2.0-2.3 holes on the servo screw axes
                Lm = b["loc"].Inverted().Multiplied(inst["loc"]).Multiplied(TopLoc_Location(t).Inverted())  # part-local -> motor
                ex = TopExp_Explorer(shape, TopAbs_FACE); spans = {}
                while ex.More():
                    f = TopoDS.Face(ex.Current()); ex.Next()
                    a = BRepAdaptor_Surface(f)
                    if a.GetType() != GeomAbs_Cylinder or not (0.95 <= a.Cylinder().Radius() <= 1.16): continue
                    fm = f.Moved(Lm); am = BRepAdaptor_Surface(TopoDS.Face(fm)); c = am.Cylinder()
                    d = c.Axis().Direction(); p = c.Axis().Location()
                    if abs(abs(d.Z()) - 1) > 1e-3: continue
                    for ax in AXES:
                        if abs(p.X() - ax[0]) < 0.1 and abs(p.Y() - ax[1]) < 0.1:
                            fb = bbl(fm); z0, z1 = spans.get(ax, (1e9, -1e9)); spans[ax] = (min(z0, fb[4]), max(z1, fb[5]))
                for ax, (z0, z1) in spans.items():
                    cuts.append(cyl(HOLE_R, z0 - 0.01, z1 + 0.01, *ax).Moved(toLocal.Multiplied(b["loc"]))); notes.append("hole")
    if part == "trunk_top":
        # NKK JW-S11RKK: panel cutout 12.9 x 19.2, panel 0.75-2 mm -> 13.1 x 19.4 hole, 1.5 mm panel
        cuts.append(box(56 - 6.55, 19.75 - 9.7, 150.0, 56 + 6.55, 19.75 + 9.7, 157.0)); notes.append("switch hole")
        cuts.append(box(48.6, 9.5, 153.3, 63.6, 30.6, 154.4)); notes.append("switch panel 1.5 mm")
    for c in cuts:
        k = BRepAlgoAPI_Cut(shape, c); k.Build(); assert k.IsDone(), part; shape = k.Shape()
    shape = unify(shape); v1 = vol(shape)
    from collections import Counter
    report[part] = dict(instances=len(insts), removed_mm3=round(v0 - v1, 1), solids=len(solids(shape)),
                        valid=BRepCheck_Analyzer(shape).IsValid(), cuts=dict(Counter(notes)))
    print(part, report[part], flush=True)
    w = STEPControl_Writer(); w.Transfer(shape, STEPControl_AsIs); w.Write(f"{OUT}/step/{part}.step")
    BRepMesh_IncrementalMesh(shape, 0.02, False, 0.2, True)
    sw = StlAPI_Writer(); sw.ASCIIMode = False; sw.Write(shape, f"{OUT}/stl/{part}.stl")
import json; json.dump(report, open(f"{OUT}/clearance_report.json", "w"), indent=1)
