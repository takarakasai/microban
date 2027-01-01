import trimesh, numpy as np, os, json, sys
from trimesh.transformations import rotation_matrix as rm
R=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")  # usage: make_print_plates.py cad/hd1910/print
OR={"+z":rm(0,[1,0,0]),"-z":rm(np.pi,[1,0,0]),"+y":rm(np.pi/2,[1,0,0]),"-y":rm(-np.pi/2,[1,0,0]),"+x":rm(-np.pi/2,[0,1,0]),"-x":rm(np.pi/2,[0,1,0])}
# keep the orientations used before the fit-clearance change (the clearance cuts shift the auto score slightly)
OVERRIDE={"trunk_top":"-z","ankle_dbl_block":"-x","spacer":"-y","humerus":"+x"}
# lay the double blocks on their side so the cable clip and the pivot ear are printed with their
# length inside each layer (printed upright, the clip snapped across the layer lines)
# tibia/femur: on their edge (ears standing, ear length horizontal). Lying flat needed ~35 mm tall
# supports under the upper ear, which came loose during printing; this way needs little support and
# the ears' length still lies inside each layer.
# (kept lying flat at the user's choice, 2026-12-11: use Tree Strong supports under the upper ear)
ALLOW={"hip_dbl_block_left":("+x","-x"),"hip_dbl_block_right":("+x","-x"),"ankle_dbl_block":("+x","-x")}
# hd1910/fit/stl = HD-1910 changes + fit clearance (tools/add_clearance.py); idle_horn/idle_cap/board_spacer are unchanged
F="hd1910/fit/stl/"
GROUPS=[("legs",[(F+"foot.stl",2),(F+"tibia_left.stl",1),(F+"tibia_right.stl",1),(F+"femur_left.stl",1),(F+"femur_right.stl",1),
                 (F+"ankle_dbl_block.stl",2),(F+"hip_dbl_block_left.stl",1),(F+"hip_dbl_block_right.stl",1),(F+"hip.stl",2),(F+"spacer.stl",4)]),
        ("torso",[(F+"pelvis.stl",1),(F+"chest.stl",1),(F+"trunk_top.stl",1)]),
        ("arms_head",[(F+"head.stl",1),(F+"shoulder.stl",2),(F+"humerus.stl",2),(F+"radius.stl",2),(F+"arm_bearing_support.stl",2),
                 ("stl/idle_horn.stl",4),("stl/idle_cap.stl",4),("stl/board_spacer.stl",4)])]
# orientations from the official docs/printing.md "Part Orientation" image: bearing faces up,
# radius lying with the elbow axis vertical (horn-side ear up). Vector = part-frame direction that must point up.
UP={"idle_cap":[0,0,1],"hip":[0,0,1],"pelvis":[0,0,-1],"arm_bearing_support":[-1,0,0],"shoulder":[1,0,0],"radius":[-1,0,0]}
def orient(m,name):
    if name in UP:
        from trimesh.geometry import align_vectors
        g=m.copy(); g.apply_transform(align_vectors(UP[name],[0,0,1])); g.apply_translation(-g.bounds[0]); return g,"up"+str(UP[name])
    best=None
    for k,t in OR.items():
        if name in ALLOW and k not in ALLOW[name]: continue
        g=m.copy(); g.apply_transform(t); z0=g.bounds[0][2]; n=g.face_normals; c=g.triangles_center; a=g.area_faces
        on=(n[:,2]<-0.99)&(abs(c[:,2]-z0)<0.05); ov=(n[:,2]<-0.7)&~on
        s=a[on].sum()-a[ov].sum()
        if OVERRIDE.get(name)==k: s=1e9
        if best is None or s>best[0]: best=(s,k,g)
    g=best[2]; g.apply_translation(-g.bounds[0]); return g,best[1]
W=H=300; G=8
def pack(items):
    items=sorted(items,key=lambda it:-it[1].extents[1]); plates=[]
    for it in items:
        name,g=it; w,h=g.extents[0],g.extents[1]
        if w<h and h<=W: g=g.copy(); g.apply_transform(rm(np.pi/2,[0,0,1])); g.apply_translation(-g.bounds[0]); w,h=h,w
        done=False
        for pl in plates:
            for sh in pl["sh"]:
                if h<=sh["h"] and sh["x"]+w<=W: pl["o"].append((name,g,sh["x"],sh["y"])); sh["x"]+=w+G; done=True; break
            if done: break
            if pl["top"]+h<=H: pl["sh"].append({"y":pl["top"],"h":h,"x":w+G}); pl["o"].append((name,g,0,pl["top"])); pl["top"]+=h+G; done=True; break
        if not done: plates.append({"sh":[{"y":0,"h":h,"x":w+G}],"top":h+G,"o":[(name,g,0,0)]})
    return plates
out=sys.argv[1]; os.makedirs(out,exist_ok=True); summ=[]; parts={}; n=0
for gname,lst in GROUPS:
    items=[]
    for f,q in lst:
        name=os.path.basename(f)[:-4]
        g,k=orient(trimesh.load(os.path.join(R,f)),name); parts[name]=dict(qty=q,down=k,size=[round(v,1) for v in g.extents])
        items+= [(name,g)]*q
    for pl in pack(items):
        n+=1; sc=trimesh.Scene(); cnt={}
        xs=max(x+g.extents[0] for _,g,x,y in pl["o"]); ys=max(y+g.extents[1] for _,g,x,y in pl["o"])
        for j,(name,g,x,y) in enumerate(pl["o"]):
            gg=g.copy(); gg.apply_translation([x+(320-xs)/2, y+(320-ys)/2, 0]); sc.add_geometry(gg,geom_name=f"{name}_{j}",node_name=f"{name}_{j}"); cnt[name]=cnt.get(name,0)+1
        fn=f"plate{n}_{gname}.3mf"; sc.export(os.path.join(out,fn))
        summ.append(dict(file=fn,parts=cnt,footprint=[round(xs),round(ys)],height=round(max(g.extents[2] for _,g,_,_ in pl["o"]),1)))
json.dump(dict(plates=summ,parts=parts),open(os.path.join(out,"plates.json"),"w"),indent=1)
for s in summ: print(s)
for k,v in parts.items(): print(k,v)
