import sys, os; sys.path.insert(0, os.path.dirname(__file__))
from asmlib import *
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.gp import gp_Pnt
leaves,_=load_asm(sys.argv[1])
hds=[l for l in leaves if l["name"]=="HD-1910" or l["name"].startswith("XL330")]
SK=("STP39","BTS2","HD-1910","XL330","battery","charger","switch","BMS","hat","raspberry")
parts=[(l["name"], l["shape"].Moved(l["loc"])) for l in leaves if not l["name"].startswith(SK)]
# plug + cable bend envelope, socket at y -12..-5.5, z -19.3..-15, opening on +x and -x faces
def env(side, ext):
    x0,x1=(9.9,10+ext) if side>0 else (-10-ext,-9.9)
    return BRepPrimAPI_MakeBox(gp_Pnt(x0,-13.0,-20.0),gp_Pnt(x1,-4.5,-14.3)).Shape()
for mi,h in enumerate(hds):
    res=[]
    for side in (+1,-1):
        for ext,label in ((4,"plug"),(10,"plug+cable")):
            e=env(side,ext).Moved(h["loc"]); hit=[]
            for n,p in parts:
                if bb(p).IsOut(bb(e)): continue
                c=BRepAlgoAPI_Common(p,e); c.Build(); v=vol(c.Shape())
                if v>0.5: hit.append(f"{n}:{v:.0f}")
            res.append(f"{'+x' if side>0 else '-x'} {label}: {'OK' if not hit else ','.join(hit)}")
    print(mi, h["path"][0], " | ".join(res), flush=True)
