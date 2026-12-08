from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label, TDF_ChildIterator
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID, TopAbs_FACE
from OCP.TopoDS import TopoDS_Compound, TopoDS
from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder

def load_asm(path):
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    r = STEPCAFControl_Reader(); r.SetNameMode(True); r.ReadFile(path); r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    def name(l):
        a = TDataStd_Name()
        return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"
    leaves = []
    def walk(label, loc, path):
        if st.IsReference_s(label):
            ref = TDF_Label(); st.GetReferredShape_s(label, ref)
            walk(ref, loc.Multiplied(st.GetLocation_s(label)), path + [name(label)]); return
        if st.IsAssembly_s(label):
            it = TDF_ChildIterator(label, False)
            while it.More():
                c = it.Value()
                if st.IsComponent_s(c): walk(c, loc, path)
                it.Next()
            return
        leaves.append(dict(inst=path[-1] if path else name(label), name=name(label), shape=st.GetShape_s(label), loc=loc, path=path))
    it = TDF_ChildIterator(st.BaseLabel(), False)
    while it.More():
        c = it.Value()
        if st.IsFree_s(c) and st.IsShape_s(c): walk(c, TopLoc_Location(), [])
        it.Next()
    return leaves, doc

def read_step(path):
    r = STEPControl_Reader(); r.ReadFile(path); r.TransferRoots(); return r.OneShape()

def solids(sh):
    out = []; ex = TopExp_Explorer(sh, TopAbs_SOLID)
    while ex.More(): out.append(ex.Current()); ex.Next()
    return out

def compound(shs):
    c = TopoDS_Compound(); B = BRep_Builder(); B.MakeCompound(c)
    for s in shs: B.Add(c, s)
    return c

def bb(sh, tol=0.0):
    b = Bnd_Box(); BRepBndLib.Add_s(sh, b); b.Enlarge(tol); return b
def bbl(sh):
    b = bb(sh); m, M = b.CornerMin(), b.CornerMax(); return [round(v, 2) for v in (m.X(), M.X(), m.Y(), M.Y(), m.Z(), M.Z())]
def vol(sh):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(sh, g); return g.Mass()

def cyl_faces(sh, rmax=9):
    out = []; ex = TopExp_Explorer(sh, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current()); a = BRepAdaptor_Surface(f)
        if a.GetType() == GeomAbs_Cylinder:
            c = a.Cylinder(); R = c.Radius()
            if R < rmax:
                ax = c.Axis(); p = ax.Location(); d = ax.Direction()
                out.append((R, (p.X(), p.Y(), p.Z()), (d.X(), d.Y(), d.Z()), bbl(f)))
        ex.Next()
    return out
