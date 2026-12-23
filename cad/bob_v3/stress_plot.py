"""docs/stress.png: von Mises stress in the fall case, from the last stress.py run."""
import pathlib

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

H = pathlib.Path(__file__).resolve().parent
fig = plt.figure(figsize=(13, 4.6))
for k, (n, title, el, az) in enumerate((("coxa", "Coxa", 20, -60), ("femur", "Femur pair", 25, -70), ("knuckle", "Knuckle", 25, 60), ("deck_top", "Top deck, rear quarter", 45, -60))):
    z = np.load(H / "stress" / f"{n}.npz")
    p, t, vm = z["p"].T, z["t"].T, z["vm"]
    f = np.concatenate([t[:, c] for c in ((0, 1, 2), (0, 1, 3), (0, 2, 3), (1, 2, 3))])
    own = np.tile(np.arange(len(t)), 4)
    _, i, c = np.unique(np.sort(f, 1), axis=0, return_index=True, return_counts=True)
    i = i[c == 1]                                       # faces that belong to one tetrahedron: the surface
    ax = fig.add_subplot(1, 4, k + 1, projection="3d")
    tri = p[f[i]]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    shade = .75 + .25 * np.abs(nrm[:, 2]) / (np.linalg.norm(nrm, axis=1) + 1e-9)
    col = plt.cm.viridis(np.clip(vm[own[i]] / 140, 0, 1))
    col[:, :3] *= shade[:, None]
    ax.add_collection3d(Poly3DCollection(tri, facecolors=col, edgecolors="none"))
    lo, hi = p.min(0), p.max(0)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(hi - lo); ax.view_init(el, az); ax.set_axis_off(); ax.set_title(title)
fig.colorbar(plt.cm.ScalarMappable(plt.Normalize(0, 140), "viridis"), ax=fig.axes, shrink=.6, label="MPa in a fall (6061 yields at 276)")
fig.savefig(H / "docs" / "stress.png", dpi=130, bbox_inches="tight")
