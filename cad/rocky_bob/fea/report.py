"""Run the yaw stress test on the stock parts and both redesigns, print a table, and write stress-map meshes
(fea/out/<design>_<part>.glb, coloured by von Mises stress in the walk case, 0-15 MPa) for rendering."""

import pathlib
import sys

import numpy as np
import trimesh
from matplotlib import colormaps

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import leg as L  # noqa: E402
import yaw_test as Y  # noqa: E402
import yaw_variants as YV  # noqa: E402

VMAX = 15.0


def stress_glb(res, path, vmax=VMAX):
    m = res.mesh
    bf = m.boundary_facets()
    tri = m.facets[:, bf].T
    el = m.f2t[0, bf]
    cols = (colormaps["turbo"](np.clip(res.vm[el] / vmax, 0, 1)) * 255).astype(np.uint8)
    # orient each face outward
    cen = m.p[:, m.t[:, el]].mean(axis=1)
    a, b, c = (m.p[:, tri[:, i]] for i in range(3))
    n = np.cross((b - a).T, (c - a).T)
    flip = np.einsum("ij,ij->i", n, (a - cen).T) < 0
    tri[flip] = tri[flip][:, [0, 2, 1]]
    tm = trimesh.Trimesh(m.p.T, tri, process=False)
    tm.visual = trimesh.visual.ColorVisuals(tm, face_colors=cols)
    trimesh.Scene(tm).export(path)


if __name__ == "__main__":
    out = HERE / "out"
    out.mkdir(exist_ok=True)
    parts, _ = L.build()
    designs = {"stock": (parts["coxa"][1], parts["hip_pod"][1], False, None)}
    for k in ("bearing", "journal"):
        designs[f"yaw_{k}"] = (YV.coxa(k), YV.hip_pod(), True, Y.new_selectors(k))
    rows = []
    for name, (c, h, idl, sel) in designs.items():
        res, _ = Y.run(c, h, h=3.0, idler=idl, sel=sel, label=name)
        for case, (rc, rh) in res.items():
            rows.append((name, case, rc.peak(), rc.peak(rc.snn(Y.UP["coxa"])), rh.peak(), Y.spline_moment(rc)))
        stress_glb(res["walk"][0], out / f"{name}_coxa.glb")
        stress_glb(res["walk"][1], out / f"{name}_hip_pod.glb")
        hot = res["walk"][0].hot(k=1)[0]
        print(f"  {name} coxa walk hot spot {hot[0]:.1f} MPa at {np.round(hot[1]).tolist()}", flush=True)
        del res
    with open(out / "results.csv", "w") as f:
        f.write("design,case,coxa_vm_MPa,coxa_across_layers_MPa,hip_pod_vm_MPa,spline_bending_Nm\n")
        for r in rows:
            f.write(f"{r[0]},{r[1]},{r[2]:.1f},{r[3]:.1f},{r[4]:.1f},{r[5]:.2f}\n")
