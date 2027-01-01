"""Small fit-test print (about 3 g): servo pocket 20.5 x 34.5 (0.25 mm per side), NKK JW-S11RKK switch hole
13.1 x 19.4 in a 1.5 mm panel, and two Ø2.4 screw holes. Same clearances as add_clearance.py.
usage: python make_fit_test.py OUT_DIR"""
import sys, os
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.gp import gp_Pnt, gp_Ax2, gp_Dir
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
def box(x0, y0, z0, x1, y1, z1): return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()
def cyl(r, x, y, z0, z1): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z0), gp_Dir(0, 0, 1)), r, z1 - z0).Shape()
def op(a, b, f): o = f(a, b); o.Build(); return o.Shape()
cut = lambda a, b: op(a, b, BRepAlgoAPI_Cut); fuse = lambda a, b: op(a, b, BRepAlgoAPI_Fuse)
s = cut(box(-12.25, -19.25, 0, 12.25, 19.25, 6), box(-10.25, -17.25, -1, 10.25, 17.25, 7))       # servo pocket
s = fuse(s, cut(box(12.0, -13, 0, 32.0, 13, 1.5), box(22 - 6.55, -9.7, -1, 22 + 6.55, 9.7, 3)))  # switch panel
blk = box(-20.5, -8, 0, -12.0, 8, 3)
for y in (-4, 4): blk = cut(blk, cyl(1.2, -16.25, y, -1, 4))                                       # Ø2.4 holes
s = fuse(s, blk)
u = ShapeUpgrade_UnifySameDomain(s, True, True, False); u.Build(); s = u.Shape()
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
w = STEPControl_Writer(); w.Transfer(s, STEPControl_AsIs); w.Write(os.path.join(out, "fit_test.step"))
BRepMesh_IncrementalMesh(s, 0.02, False, 0.2, True); sw = StlAPI_Writer(); sw.ASCIIMode = False; sw.Write(s, os.path.join(out, "fit_test.stl"))
