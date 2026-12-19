"""Section drawings for joint_variants.py: each hip-pitch joint (stock, A, B) cut through the joint axis.
Writes variants/<name>_section.png and variants/compare.png (the 3D views were rendered separately with three.js).  Needs: pip install trimesh matplotlib shapely"""

import io
import math

import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from matplotlib.patches import Polygon as MplPoly
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: F401

import joint_variants as J
import leg as L

COL = {"coxa": (0.34, 0.31, 0.28), "femur": (0.62, 0.56, 0.48), "servo": (0.12, 0.12, 0.14),
       "horn": (0.80, 0.80, 0.82), "hw": (0.20, 0.45, 0.85)}
Q = math.radians(35)   # femur pitched down a little, like standing


def mesh(shape):
    vs, fs = shape.tessellate(0.15, 0.3)
    return trimesh.Trimesh(np.array([v.toTuple() for v in vs]), np.array(fs), process=True)


def scene(v, q=Q):
    s_body, s_horn = L.servo_model()
    if v is None:
        coxa, femur = J.stock()
        hw = []
    else:
        coxa, femur = J.coxa(), J.femur(v)
        hw = J.hardware(v)
    fl = cq.Location(cq.Vector(L.L1, 0, 0)) * cq.Location(cq.Vector(), cq.Vector(0, 1, 0), math.degrees(q))
    parts = [("coxa", coxa), ("servo", L.place(s_body, L.PITCH, (L.L1, 0, 0))),
             ("femur", femur.moved(fl)), ("horn", L.place(s_horn, L.PITCH).moved(fl))]
    # the nut stays with the coxa; the bolt/bearing turn with the femur but are round, so one pose does
    parts += [("hw", L.place(h, L.PITCH, (L.L1, 0, 0))) for h in hw]
    return [(k, mesh(s)) for k, s in parts]


def _draw3d_unused(ax, items, elev=22, azim=-120):
    light = np.array([-0.4, -0.7, 0.6]); light /= np.linalg.norm(light)
    for k, m in items:
        tri = m.vertices[m.faces]
        shade = 0.45 + 0.55 * np.clip(m.face_normals @ light, 0, 1)
        cols = np.clip(np.array(COL[k])[None, :] * shade[:, None] * 1.25, 0, 1)
        ax.add_collection3d(Poly3DCollection(tri, facecolors=cols, edgecolor="none"))
    ax.set_xlim(40, 200); ax.set_ylim(-80, 80); ax.set_zlim(-80, 80)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(elev, azim); ax.set_axis_off()


def draw_section(ax, items, title):
    order = ["coxa", "femur", "servo", "horn", "hw"]
    for k in order:
        for kk, m in items:
            if kk != k:
                continue
            sec = m.section(plane_origin=(0, 0, 0), plane_normal=(0, 0, 1))
            if sec is None:
                continue
            p2, _ = sec.to_2D(to_2D=np.eye(4))
            for poly in p2.polygons_full:
                ax.add_patch(MplPoly(np.array(poly.exterior.coords), closed=True, fc=COL[k], ec="k", lw=0.4))
                for hole in poly.interiors:
                    ax.add_patch(MplPoly(np.array(hole.coords), closed=True, fc="white", ec="k", lw=0.3))
    ax.axhline(0, color="r", lw=0.6, ls="--")
    ax.plot([L.L1, L.L1], [-60, 45], color="r", lw=0.6, ls="-.")
    ax.set_xlim(60, 175); ax.set_ylim(-55, 45); ax.set_aspect("equal")
    ax.set_title(title, fontsize=10); ax.set_xticks([]); ax.set_yticks([])


TITLES = {None: "Stock: M3 pivot, 5 mm cheeks",
          "A_bearing": "A: 625 bearing + M5, 7/8 mm cheeks",
          "B_journal": "B: 6 mm shoulder-bolt journal, captured arm"}


def main():
    out = J.HERE / "variants"
    out.mkdir(exist_ok=True)
    scenes = {}
    for v in (None, J.A, J.B):
        name = v.name if v else "stock"
        scenes[name] = (scene(v, 0.0), TITLES[v.name if v else None])
        fig, ax = plt.subplots(figsize=(6, 5.2), dpi=130)
        draw_section(ax, scenes[name][0], "Section through the joint axis")
        fig.tight_layout(); fig.savefig(out / f"{name}_section.png"); plt.close(fig)
    fig, axs = plt.subplots(1, 3, figsize=(15, 5.2), dpi=130)
    for ax, (name, (items, title)) in zip(axs, scenes.items()):
        draw_section(ax, items, title)
    fig.suptitle("Hip-pitch joint, section through the axis. Coxa dark, femur light, servo black, arm grey, new hardware blue")
    fig.tight_layout(); fig.savefig(out / "compare.png"); plt.close(fig)


if __name__ == "__main__":
    main()
