"""Hull-set solid for the generator's mesh mode (CPU, exact, no mesh winding used).

A part given as a set of convex hulls (folder of hull_NNN.obj, vertices in the part body frame, metres) is the UNION
of the hulls, as the simulator collides it (each hull is one convex mesh geom). Everything here is exact:
  * outward facet planes come from scipy's ConvexHull of each hull's own vertices (never from the file's face winding,
    and never from the raw scan, whose visual normals are inverted);
  * inside(P): point in ANY hull (all facet half-spaces of one hull satisfied);
  * surface_samples(): area-weighted points on the exposed hull facets (a facet point whose outward offset lies
    outside every hull);
  * chord(S, D): for a ray from a boundary point S into the solid along unit D, the exact length T of the solid
    interval that starts at S and the outward facet normal where that interval ends. Per hull the ray interval is
    the slab intersection of its facet half-spaces; the connected chain of intervals starting at 0 gives T.
"""
import glob, json, os
import numpy as np
from scipy.spatial import ConvexHull

TOL = 1e-9
EPS_PAR = 1e-12


def read_obj_vertices(path):
    rows = []
    with open(path) as f:
        for line in f:
            if line.startswith('v '):
                rows.append([float(t) for t in line.split()[1:4]])
    return np.array(rows, float)


class HullSet:
    def __init__(self, folder):
        self.folder = folder
        files = sorted(glob.glob(os.path.join(folder, 'hull_*.obj')))
        if not files:
            raise FileNotFoundError(f'no hull_*.obj in {folder}')
        self.files = files
        self.names = [os.path.splitext(os.path.basename(f))[0] for f in files]
        Fn, Fo, Fh, tris = [], [], [], []
        starts = []
        self.hull_verts = []
        for h, f in enumerate(files):
            V = read_obj_vertices(f)
            self.hull_verts.append(V)
            hull = ConvexHull(V)
            eq = hull.equations
            if len(eq) != len(hull.simplices):
                raise RuntimeError(f'{f}: facet / simplex count mismatch')
            tri = V[hull.simplices]                       # (F, 3, 3)
            # each simplex plane must be the equation row for that simplex (same facet)
            n_tri = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            nn = np.linalg.norm(n_tri, axis=1)
            if np.any(nn < 1e-15):
                raise RuntimeError(f'{f}: degenerate triangle')
            if np.min(np.abs(np.einsum('ij,ij->i', n_tri / nn[:, None], eq[:, :3]))) < 0.999:
                raise RuntimeError(f'{f}: facet normals do not match simplices')
            starts.append(sum(len(x) for x in Fo))          # facet offset of this hull (not the hull index)
            Fn.append(eq[:, :3]); Fo.append(eq[:, 3]); Fh.append(np.full(len(eq), h)); tris.append(tri)
        self.Fn = np.concatenate(Fn); self.Fo = np.concatenate(Fo); self.Fh = np.concatenate(Fh)
        self.tri = np.concatenate(tris)
        self.starts = np.array(starts)
        self.H = len(files)
        self.area = 0.5 * np.linalg.norm(np.cross(self.tri[:, 1] - self.tri[:, 0], self.tri[:, 2] - self.tri[:, 0]), axis=1)
        allv = np.concatenate(self.hull_verts)
        self.lo = allv.min(0); self.hi = allv.max(0)

    # ---- masses from the pipeline's mass.json (per hull, same key names) ------------------------------------------
    def masses(self):
        with open(os.path.join(self.folder, 'mass.json')) as f:
            mj = json.load(f)
        return np.array([float(mj[n]) for n in self.names])

    # ---- membership ----------------------------------------------------------------------------------------------
    def hull_inside(self, P, chunk=1000):
        """(K, H) bool: P inside hull h (all of its facets)."""
        P = np.asarray(P, float).reshape(-1, 3)
        out = np.zeros((len(P), self.H), bool)
        for c0 in range(0, len(P), chunk):
            Pc = P[c0:c0 + chunk]
            B = Pc @ self.Fn.T + self.Fo                       # (k, M)
            seg = np.maximum.reduceat(B, self.starts, axis=1)  # (k, H)
            out[c0:c0 + chunk] = seg <= TOL
        return out

    def inside(self, P):
        """(...,3) -> bool (...): point in ANY hull."""
        P = np.asarray(P, float)
        shp = P.shape[:-1]
        return self.hull_inside(P.reshape(-1, 3)).any(1).reshape(shp)

    def bounds(self):
        return self.lo.copy(), self.hi.copy()

    # ---- surface -------------------------------------------------------------------------------------------------
    def surface_samples(self, n, rng, offset=1.5e-3, max_draws=None):
        """n exposed surface points (area-weighted over facets) and their outward normals."""
        p_f = self.area / self.area.sum()
        pts, nrm = [], []
        got = 0
        draws = max_draws or 8 * n
        while got < n:
            f = rng.choice(len(p_f), size=draws, p=p_f)
            u = rng.random(draws); v = rng.random(draws)
            s = np.sqrt(u)
            bary = np.stack([1 - s, s * (1 - v), s * v], 1)
            p = np.einsum('kj,kjd->kd', bary, self.tri[f])
            nr = self.Fn[f]
            ext = p + offset * nr
            # exposed: the outward offset is outside every hull, and the point itself is not buried in a neighbour
            keep = ~self.inside(ext) & ~self.inside(p + 1e-5 * nr)
            pts.append(p[keep]); nrm.append(nr[keep]); got += int(keep.sum())
        P = np.concatenate(pts)[:n]; N = np.concatenate(nrm)[:n]
        return P, N

    # ---- chords --------------------------------------------------------------------------------------------------
    def chord(self, S, D, chunk=200):
        """S (N,3) boundary points with the solid on the +D side, D (N,3) unit directions.
        Returns T (N,) length of the solid interval starting at S, nE (N,3) outward normal of the facet where it
        ends (exact plane), and hE (N,) the hull index that ends it. T = inf-safe: rays with no valid chain get T = 0."""
        S = np.asarray(S, float); D = np.asarray(D, float)
        N = len(S)
        T = np.zeros(N); nE = np.zeros((N, 3)); hE = -np.ones(N, int)
        for c0 in range(0, N, chunk):
            s = S[c0:c0 + chunk]; d = D[c0:c0 + chunk]; k = len(s)
            A = d @ self.Fn.T                                  # (k, M)
            B = s @ self.Fn.T + self.Fo                        # (k, M)
            with np.errstate(divide='ignore', invalid='ignore'):
                t = -B / A
            lo_c = np.where(A < -EPS_PAR, t, -np.inf)          # a t + b <= 0 with a<0 : t >= -b/a
            up_c = np.where(A > EPS_PAR, t, np.inf)            #                     a>0 : t <= -b/a
            par_bad = (np.abs(A) <= EPS_PAR) & (B > TOL)
            lower = np.maximum.reduceat(lo_c, self.starts, axis=1)
            upper = np.minimum.reduceat(up_c, self.starts, axis=1)
            bad = np.logical_or.reduceat(par_bad, self.starts, axis=1)
            valid = (~bad) & (lower <= upper + TOL)
            L = np.where(valid, lower, np.inf); U = np.where(valid, upper, -np.inf)
            order = np.argsort(L, axis=1)
            rows = np.arange(k)
            cur = np.zeros(k); ex = -np.ones(k, int)
            for j in range(self.H):
                h = order[:, j]
                Lh = L[rows, h]; Uh = U[rows, h]
                cont = Lh <= cur + TOL                        # inf (invalid hull) never continues the chain
                upd = cont & (Uh > cur)
                cur = np.where(upd, Uh, cur)
                ex = np.where(upd, h, ex)
            # exit facet: the facet of the ending hull that gives the exit distance
            has = ex >= 0
            if np.any(has):
                mask = (self.Fh[None, :] == ex[:, None]) & (A > EPS_PAR)
                tt = np.where(mask, t, np.inf)
                fi = tt.argmin(1)
                nE[c0:c0 + chunk][has] = self.Fn[fi[has]]
            T[c0:c0 + chunk] = np.where(has, cur, 0.)
            hE[c0:c0 + chunk] = ex
        return T, nE, hE
