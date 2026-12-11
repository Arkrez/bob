"""Small linear-elastic FEA for Bob's printed parts: gmsh tets + scikit-fem quadratic elements.

Units: mm, N, MPa.  Needs: pip install gmsh scikit-fem pyamg  (and libGLU on Linux for gmsh).

    mesh = mesh_shape(cadquery_shape, h=2.5)
    res = solve(mesh, fixed=[pred, ...], loads=[(pred, F, M, ref), ...])
    res.vm (per element, max over quadrature points), res.snn(print_up) etc.

A `pred` takes facet midpoints x (3, n) and returns a bool mask. Loads are spread over the selected faces as a
linear traction field whose resultant is force F and moment M about point `ref` (like an RBE3 / remote load), so a
servo case pressing on its pocket can be modelled without the servo.
"""

import os
import tempfile
from dataclasses import dataclass

import numpy as np
import skfem
from skfem import Basis, ElementTetP2, ElementVector, FacetBasis, asm, condense
from skfem.helpers import dot
from skfem.models.elasticity import lame_parameters, linear_elasticity

PLA = dict(E=3500.0, nu=0.36)


def mesh_shape(shape, h=2.5, hmin=None):
    import gmsh
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "part.brep")
        shape.exportBrep(path)
        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.occ.importShapes(path)
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMax", h)
        gmsh.option.setNumber("Mesh.MeshSizeMin", hmin or h / 3)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 10)
        gmsh.option.setNumber("Mesh.Algorithm3D", 10)
        gmsh.model.mesh.generate(3)
        tags, xyz, _ = gmsh.model.mesh.getNodes()
        et, en = gmsh.model.mesh.getElementsByType(4)
        gmsh.finalize()
    idx = np.zeros(int(tags.max()) + 1, dtype=np.int64)
    idx[tags.astype(np.int64)] = np.arange(len(tags))
    p = xyz.reshape(-1, 3).T
    t = idx[en.astype(np.int64)].reshape(-1, 4).T
    used = np.unique(t)
    remap = -np.ones(p.shape[1], dtype=np.int64)
    remap[used] = np.arange(len(used))
    return skfem.MeshTet(p[:, used], remap[t])


@dataclass
class Result:
    mesh: object
    basis: object
    u: np.ndarray
    sig: np.ndarray          # (3, 3, nelem, nqp)
    vm: np.ndarray           # per element, max over quadrature points
    reactions: dict          # name -> (force, moment about origin)
    excluded: np.ndarray     # elements touching supports / loads (stress there is a BC artefact)

    def snn(self, n):
        """Normal stress along unit vector n (e.g. the print's up axis = tension across layers), max per element."""
        n = np.asarray(n, float) / np.linalg.norm(n)
        s = np.einsum("i,ijkq,j->kq", n, self.sig, n)
        return s.max(axis=1)

    def hot(self, field=None, k=1, min_sep=6.0):
        """Top-k element centroids by field, ignoring excluded elements and keeping them min_sep apart."""
        f = self.vm if field is None else field
        c = self.mesh.p[:, self.mesh.t].mean(axis=1)
        order = np.argsort(-np.where(self.excluded, -np.inf, f))
        out = []
        for e in order:
            if self.excluded[e]:
                break
            if all(np.linalg.norm(c[:, e] - c[:, o]) > min_sep for o in out):
                out.append(e)
            if len(out) >= k:
                break
        return [(f[e], c[:, e]) for e in out]

    def peak(self, field=None, q=99.9):
        f = self.vm if field is None else field
        return float(np.percentile(f[~self.excluded], q))


def _remote_load(mesh, facets, F, M, ref):
    fb = FacetBasis(mesh, ElementVector(ElementTetP2()), facets=facets)
    one = skfem.Functional(lambda w: 1.0 + 0 * w.x[0])
    A = one.assemble(fb)
    c = np.array([skfem.Functional(lambda w, i=i: w.x[i]).assemble(fb) for i in range(3)]) / A
    J = np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            J[i, j] = skfem.Functional(
                lambda w, i=i, j=j: (sum((w.x[k] - c[k]) ** 2 for k in range(3)) * (i == j))
                - (w.x[i] - c[i]) * (w.x[j] - c[j])).assemble(fb)
    F = np.asarray(F, float)
    Mc = np.asarray(M, float) + np.cross(np.asarray(ref, float) - c, F)   # moment about the face centroid
    om = np.linalg.solve(J, Mc)
    t0 = F / A

    @skfem.LinearForm
    def traction(v, w):
        r = [w.x[k] - c[k] for k in range(3)]
        t = [t0[0] + om[1] * r[2] - om[2] * r[1],
             t0[1] + om[2] * r[0] - om[0] * r[2],
             t0[2] + om[0] * r[1] - om[1] * r[0]]
        return dot(t, v)
    return asm(traction, fb)


class Model:
    """A meshed part. Assembles the stiffness once; `solve` factorises once per support set and runs every
    load case against it."""

    def __init__(self, mesh, mat=PLA):
        self.mesh = mesh
        self.basis = Basis(mesh, ElementVector(ElementTetP2()), intorder=2)
        self.lam, self.mu = lame_parameters(mat["E"], mat["nu"])
        self.K = asm(linear_elasticity(self.lam, self.mu), self.basis)
        self.cen = mesh.p[:, mesh.t].mean(axis=1)

    def solve(self, fixed, cases, exclude_r=2.5):
        """fixed: {name: pred}. cases: list of load lists [(pred, F, M, ref), ...]. Returns [Result]."""
        import pypardiso
        from scipy.spatial import cKDTree
        mesh, basis, K = self.mesh, self.basis, self.K
        groups, touched = {}, []
        for name, pred in fixed.items():
            fac = mesh.facets_satisfying(pred, boundaries_only=True)
            assert len(fac), f"support {name} selected no faces"
            groups[name] = basis.get_dofs(facets=fac).all()
            touched.append(fac)
        D = np.unique(np.concatenate(list(groups.values())))
        I = np.setdiff1d(np.arange(K.shape[0]), D)
        Kc = K[I][:, I].tocsr()
        solver = pypardiso.PyPardisoSolver()
        comps = basis.split_indices()
        out = []
        for loads in cases:
            f = np.zeros(K.shape[0])
            tch = list(touched)
            for pred, F, M, ref in loads:
                fac = mesh.facets_satisfying(pred, boundaries_only=True)
                assert len(fac), "load selected no faces"
                f += _remote_load(mesh, fac, F, M, ref)
                tch.append(fac)
            u = np.zeros(K.shape[0])
            u[I] = solver.solve(Kc, f[I])
            r = K @ u - f
            reactions = {}
            for name, d in groups.items():
                Fv, Mv = np.zeros(3), np.zeros(3)
                for k in range(3):
                    sel = d[np.isin(d, comps[k])]
                    Fv[k] = r[sel].sum()
                    fk = np.zeros((len(sel), 3))
                    fk[:, k] = r[sel]
                    Mv += np.cross(basis.doflocs[:, sel].T, fk).sum(axis=0)
                reactions[name] = (Fv, Mv)
            gu = basis.interpolate(u).grad
            eps = 0.5 * (gu + np.transpose(gu, (1, 0, 2, 3)))
            tr = eps[0, 0] + eps[1, 1] + eps[2, 2]
            sig = 2 * self.mu * eps
            for i in range(3):
                sig[i, i] += self.lam * tr
            s_ = sig
            vm = np.sqrt(0.5 * ((s_[0, 0] - s_[1, 1]) ** 2 + (s_[1, 1] - s_[2, 2]) ** 2 + (s_[2, 2] - s_[0, 0]) ** 2)
                         + 3 * (s_[0, 1] ** 2 + s_[1, 2] ** 2 + s_[0, 2] ** 2)).max(axis=1)
            fpts = np.concatenate([mesh.p[:, mesh.facets[:, fa]].mean(axis=1) for fa in tch], axis=1)
            dist, _ = cKDTree(fpts.T).query(self.cen.T)
            out.append(Result(mesh, basis, u, sig, vm, reactions, dist < exclude_r))
        solver.free_memory(everything=True)
        return out


def solve(mesh, fixed, loads, mat=PLA, exclude_r=2.5):
    return Model(mesh, mat).solve(fixed, [loads], exclude_r)[0]


_COMP_CACHE = {}


def _component_dofs(basis, k):
    key = (id(basis), k)
    if key not in _COMP_CACHE:
        _COMP_CACHE[key] = basis.split_indices()[k]
    return _COMP_CACHE[key]
