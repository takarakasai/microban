import sys, os, math; sys.path.insert(0, os.path.dirname(__file__))
from asmlib import *
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Common, BRepAlgoAPI_Fuse
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir, gp_Trsf
from OCP.TopLoc import TopLoc_Location
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.BRepCheck import BRepCheck_Analyzer

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")); ASM = os.path.join(ROOT, "microban.step")
HD = sys.argv[1]  # HD-1910 STEP, e.g. JoyandAI/OpenMicroDuck cad/HD-1910-C001-20260902.stp
SRC = os.path.join(ROOT, "step")
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "hd1910")
leaves, _ = load_asm(ASM)
motors = [l for l in leaves if l["name"].startswith("XL330")]
hd = solids(read_step(HD))
BODY = [hd[i] for i in (0, 1, 2, 3, 4, 5, 8, 9, 10, 11)]

def cyl(r, z0, z1, x=0.0, y=0.0):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1)), r, z1 - z0).Shape()

def fuse_all(shs):
    s = shs[0]
    for t in shs[1:]:
        f = BRepAlgoAPI_Fuse(s, t); f.Build(); s = f.Shape()
    return s

# cutters in the motor frame (HD-1910 STEP frame == XL330 frame; output horn face at z=+6.5)
STATIC_IDLE = BODY + [cyl(9.3, -23.0, -19.0), cyl(3.2, -23.4, -19.0)]
OUT_SCREW = BODY + [cyl(3.1, 6.3, 7.9)]
# radius is driven by the rear (idle) horn: seat on horn face z=-22.5, bolt with 4x M2 on PCD12
# radius (elbow): the outer face of the rear ear sits ~0 mm from the torso when the arm hangs down,
# so nothing may be added outside. The ear rests on the HD-1910 rear horn face (z=-22.5), the horn's
# centre screw head locates in a 6.2 mm hole (like the original DC15 idle cap pin); the arm is driven by the
# front horn as in the original design, so no extra screws are needed.
RADIUS_ADD = []
RADIUS_IDLE = BODY + [cyl(9.7, -22.5, -19.0), cyl(3.1, -30, -19.0)]
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
# spacer: the rotating rear horn passes through its middle -> two clean blocks
SPACER_GAP = [BRepPrimAPI_MakeBox(gp_Pnt(-6.8, 4.0, -24.0), gp_Pnt(6.8, 11.0, -15.0)).Shape()]

# space for the cable plug: the HD-1910 sockets open on the +x/-x side faces (y -12..-5.5, z -19.3..-15)
def box(x0, y0, z0, x1, y1, z1):
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()
PLUG_PX = [box(9.9, -13.5, -20.5, 20.5, -4.0, -13.8)]

# rear horn removed on these servos: only the 5 mm output stub (to z=-22.0) needs clearance
STUB = BODY + [cyl(3.2, -22.6, -19.0)]

PLAN = {
    "spacer": ([1, 3, 8, 12], STUB),
    "chest": ([14, 15], STUB),
    "trunk_top": ([16], STUB + PLUG_PX),
    "head": ([16], OUT_SCREW),
    "shoulder": ([17, 18], OUT_SCREW),
    "radius": ([5, 7], RADIUS_IDLE),
}

def unify(s):
    u = ShapeUpgrade_UnifySameDomain(s, True, True, False); u.Build(); return u.Shape()

report = {}
os.makedirs(OUT + "/step", exist_ok=True); os.makedirs(OUT + "/stl", exist_ok=True)
for part, (mids, cutter_parts) in PLAN.items():
    shape = read_step(f"{SRC}/{part}.step")
    v0 = vol(shape)
    cutter = fuse_all(cutter_parts)
    insts = [l for l in leaves if l["name"] == part]
    for mi in mids:
        m = motors[mi]
        if part == "radius" and RADIUS_ADD:
            best = min(insts, key=lambda l: bb(l["shape"].Moved(l["loc"])).Distance(bb(m["shape"].Moved(m["loc"]))))
            rel0 = best["loc"].Inverted().Multiplied(m["loc"])
            f = BRepAlgoAPI_Fuse(shape, fuse_all(RADIUS_ADD).Moved(rel0)); f.Build(); shape = f.Shape()
        # instance of this part closest to the motor
        best = min(insts, key=lambda l: bb(l["shape"].Moved(l["loc"])).Distance(bb(m["shape"].Moved(m["loc"]))))
        rel = best["loc"].Inverted().Multiplied(m["loc"])
        c = BRepAlgoAPI_Cut(shape, cutter.Moved(rel)); c.Build()
        assert c.IsDone(), (part, mi)
        shape = c.Shape()
    shape = unify(shape)
    ok = BRepCheck_Analyzer(shape).IsValid()
    v1 = vol(shape)
    report[part] = dict(vol_before=round(v0, 1), vol_after=round(v1, 1), removed=round(v0 - v1, 1), solids=len(solids(shape)), valid=ok)
    print(part, report[part], flush=True)
    w = STEPControl_Writer(); w.Transfer(shape, STEPControl_AsIs); w.Write(f"{OUT}/step/{part}.step")
    BRepMesh_IncrementalMesh(shape, 0.02, False, 0.2, True)
    sw = StlAPI_Writer(); sw.ASCIIMode = False; sw.Write(shape, f"{OUT}/stl/{part}.stl")
import json; json.dump(report, open(f"{OUT}/report.json", "w"), indent=1)
