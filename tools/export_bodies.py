"""Tessellate the Rev B workcell into one mesh per moving body for viewer/.

    TOL=1.0 ATOL=0.5 python tools/export_bodies.py <folder with the CAD's model.py> viewer/meshes <scratch dir>

Needs cadquery and trimesh. Writes <body>.glb (metres, workcell datum, zero
pose) and also <body>.json, the same GLB as base64 in JSON, which is what
viewer/index.html loads (so the page works where .glb files are not served).
"""
import sys, os, json
sys.path.insert(0, sys.argv[1])
os.environ["MTM_OUTPUT"] = sys.argv[3]
import numpy as np, trimesh
import model as M
out = sys.argv[2]; os.makedirs(out, exist_ok=True)
mods, arm, bed, work, pa, pb, tool, feet = M.assembly()
groups = {}
for it, T, name, owner in work.inst:
    groups.setdefault(owner, []).append((it, T, name))
names = {-1: "base", 0: "arm0", 1: "arm1", 2: "arm2", 3: "arm3", 4: "arm4", 5: "arm5", 6: "arm6", 7: "bed0", 8: "bed1", 9: "bed2"}
cache = {}
summary = {}
for owner, items in sorted(groups.items()):
    by_color = {}
    for it, T, name in items:
        if 'screw' in name.lower() or 'Foot_M6' in name or 'fastener' in name.lower() or 'dowel' in name.lower(): continue
        key = id(it)
        if key not in cache:
            try:
                v, t = it.s.tessellate(float(os.environ.get("TOL", "0.5")), float(os.environ.get("ATOL", "0.5")))
            except Exception as e:
                print('skip', name, e); continue
            cache[key] = (np.array([p.toTuple() for p in v]), np.array(t))
        v, t = cache[key]
        if len(t) == 0: continue
        vw = (T[:3, :3] @ v.T).T + T[:3, 3]
        by_color.setdefault(M.materials[it.mat][1], []).append(trimesh.Trimesh(vw / 1000.0, t, process=False))
    sc = trimesh.Scene()
    for rgb, ms in by_color.items():
        m = trimesh.util.concatenate(ms)
        m.merge_vertices()
        c = [int(rgb[i:i+2], 16) / 255 for i in (0, 2, 4)] + [1.0]
        m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(baseColorFactor=c, metallicFactor=0.2, roughnessFactor=0.6))
        sc.add_geometry(m, geom_name=f"{names[owner]}_{rgb}")
    sc.export(f"{out}/{names[owner]}.glb")
    summary[names[owner]] = len(by_color)
    print(names[owner], len(by_color), flush=True)
json.dump(dict(arm=pa, bed=pb, tool=tool.tolist(), parts=summary), open(f"{out}/frames.json", "w"), default=float)

# viewer copies: GLB as base64 inside JSON
import base64
for n in names.values():
    p = f"{out}/{n}.glb"
    if os.path.exists(p):
        json.dump({"glb": base64.b64encode(open(p, "rb").read()).decode()}, open(f"{out}/{n}.json", "w"))
