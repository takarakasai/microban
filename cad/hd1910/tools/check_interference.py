import sys, os; sys.path.insert(0, os.path.dirname(__file__))
from asmlib import *
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
leaves,_=load_asm(os.path.join(os.path.dirname(__file__), "..", "..", "microban.step"))
motors=[l for l in leaves if l["name"].startswith("XL330")]
hd=solids(read_step(sys.argv[1]))
mod={p: read_step(os.path.join(os.path.dirname(__file__), "..", "step", f"{p}.step")) for p in ["spacer","chest","trunk_top","head","shoulder","radius"]}
SK=("STP39","BTS2","XL330","battery","charger","switch","BMS","hat","raspberry","DC15")
parts=[]
for l in leaves:
    if l["name"].startswith(SK): continue
    s=mod.get(l["name"], l["shape"]); parts.append((l["name"], s.Moved(l["loc"])))
bad=[]
for mi,m in enumerate(motors):
    mb=bb(m["shape"].Moved(m["loc"]),1)
    for nm,ps in parts:
        if bb(ps).IsOut(mb): continue
        tot=0; per={}
        for si,s in enumerate(hd):
            c=BRepAlgoAPI_Common(ps,s.Moved(m["loc"])); c.Build(); v=vol(c.Shape())
            if v>0.05: per[si]=round(v,2); tot+=v
        if tot>0.05: bad.append((mi,nm,per)); print(mi,nm,per,flush=True)
print("DONE", len(bad))
