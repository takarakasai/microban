import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # usage: build_assembly.py cad/microban.step <HD-1910.stp> cad/hd1910/step cad/hd1910/microban_hd1910.step
from asmlib import *
from OCP.STEPCAFControl import STEPCAFControl_Reader, STEPCAFControl_Writer
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label, TDF_ChildIterator
from OCP.TDataStd import TDataStd_Name
from OCP.STEPControl import STEPControl_AsIs
from OCP.Interface import Interface_Static
asm, hdpath, moddir, out = sys.argv[1:5]
doc = TDocStd_Document(TCollection_ExtendedString("doc"))
r = STEPCAFControl_Reader(); r.SetNameMode(True); r.SetColorMode(True); r.ReadFile(asm); r.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
def name(l):
    a = TDataStd_Name(); return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"
hd = read_step(hdpath)
# HD-1910 without its rear (idle) horn and horn screw: used where the XL330 had no rear horn,
# except at the elbows, where the forearm (radius) is fixed on the rear horn.
_sol = solids(hd)
hd_norear = compound([s for i, s in enumerate(_sol) if i not in (6, 13)])
mods = {p[:-5]: read_step(os.path.join(moddir, p)) for p in os.listdir(moddir) if p.endswith(".step")}
# walk all labels in the shape tree
def all_labels(l, acc):
    acc.append(l); it = TDF_ChildIterator(l, False)
    while it.More(): all_labels(it.Value(), acc); it.Next()
    return acc
labels = all_labels(st.BaseLabel(), [])
replaced = {}
for l in labels:
    if not st.IsShape_s(l) or st.IsAssembly_s(l) or st.IsReference_s(l) or st.IsComponent_s(l) or st.IsSubShape_s(l): continue
    n = name(l)
    new = (hd_norear if n == "XL330_without_horn" else hd) if n.startswith("XL330") else mods.get(n)
    if new is not None:
        st.SetShape(l, new); replaced[n] = replaced.get(n, 0) + 1
        TDataStd_Name.Set_s(l, TCollection_ExtendedString(("HD-1910_no_rear_horn" if n == "XL330_without_horn" else "HD-1910") if n.startswith("XL330") else n + "_hd1910"))
# elbows: give the servo inside the humerus sub-assembly the full HD-1910 (with rear horn)
elbow_label = st.AddShape(hd, False)
TDataStd_Name.Set_s(elbow_label, TCollection_ExtendedString("HD-1910"))
n_elbow = 0
for l in all_labels(st.BaseLabel(), []):
    if st.IsComponent_s(l):
        ref = TDF_Label(); st.GetReferredShape_s(l, ref)
        if name(ref) == "HD-1910_no_rear_horn" and name(l.Father()).lower().startswith("humerus"):
            loc = st.GetLocation_s(l); father = l.Father()
            st.RemoveComponent(l); st.AddComponent(father, elbow_label, loc); n_elbow += 1
print("elbow servos with rear horn", n_elbow)
print("replaced", replaced)
# drop elbow DC15 idle caps (components under radius sub-assemblies)
removed = 0
for l in labels:
    if st.IsComponent_s(l):
        ref = TDF_Label(); st.GetReferredShape_s(l, ref)
        if name(ref) in ("DC15_A01_IDLE_CAP_DUMMY", "BTS2_M2_6X8"):
            father = l.Father()
            # father is the assembly containing it; check that assembly's referred name via its own label
            if "radius" in name(father).lower():
                st.RemoveComponent(l); removed += 1
print("removed elbow caps", removed)
st.UpdateAssemblies()
Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
w = STEPCAFControl_Writer(); w.SetNameMode(True); w.SetColorMode(True)
w.Transfer(doc, STEPControl_AsIs); w.Write(out)
print("wrote", out, os.path.getsize(out))
