"""Static grip study for pinch candidates (notes 55.21c, 2026-12-22). Offline, scratch-level.

Two questions per candidate, from the contact records of a grasp library:
1. Holding: is there a set of contact wrenches (normal force <= nmax, friction pyramid mu,
   torsion |tau| <= tors * N) that balances a load of LOAD_F * m * g applied at the COM?
2. Offset: the largest extra offset L of the load point from the COM (the load is applied at
   COM + L*e, worst of 60 directions), by bisection on the same LP. L is NOT the grip lever:
   the distance from the grip to the COM is reported separately as grip_to_com_mm.

Gravity: DOWN is the unit vector of gravity in the part frame (R_world_part.T @ [0,0,-1]).
Parts 2 and 3 seated give (0,0,-1); part1 at slot S13 gives (0,-1,0). Pass it explicitly.

Limits of the model: point contacts (one per digit), no contact patch, no soft contact,
friction pyramid inscribed (4 facets, diagonal friction 0.46 mu). Conservative, not a bench.

Usage: python grip_static_20261222.py LIBRARY.json MASS_KG OUT.json DOWN_X,DOWN_Y,DOWN_Z [nmax ...]
The library needs candidates[].contacts (point_part_m, normal_part) and com_m.
"""

import json
import sys

import numpy as np
from scipy.optimize import linprog

MU = 0.65  # friction coefficient of the bench pad setting (spec default)
TORS = 0.002  # torsional friction coefficient, m (bench pad setting, condim 4)
LOAD_F = 1.5  # load factor on the part weight
G = 9.81
DOWN = np.array([0.0, 0.0, -1.0])  # gravity direction in the part frame, set in main


def sphere(n):
    i = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * i / n)
    th = np.pi * (1 + 5**0.5) * i
    return np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], 1)


DIRS = sphere(60)


def _columns(contacts, com):
    cols = []
    for x in contacts:
        P = np.array(x["point_part_m"]) - com
        n = np.array(x["normal_part"], dtype=float)
        n /= np.linalg.norm(n)
        a = np.cross(n, [1.0, 0, 0]) if abs(n[0]) < 0.9 else np.cross(n, [0, 1.0, 0])
        a /= np.linalg.norm(a)
        b = np.cross(n, a)
        dirs = [a, b, -a, -b]
        cols.append(
            np.column_stack(
                [np.concatenate([n, np.cross(P, n)])]
                + [np.concatenate([d, np.cross(P, d)]) for d in dirs]
                + [np.concatenate([np.zeros(3), n]), np.concatenate([np.zeros(3), -n])]
            )
        )
    return np.hstack(cols)


def feasible(contacts, com, weight, L, e, nmax):
    A = _columns(contacts, com)
    nv = A.shape[1]
    F = LOAD_F * weight * DOWN
    b = -np.concatenate([F, L * np.cross(e, F)])
    rows, rhs = [], []
    for i in range(len(contacts)):
        k = i * 7
        r = np.zeros(nv)
        r[k] = 1
        rows.append(r)
        rhs.append(nmax)
        r = np.zeros(nv)
        r[k + 1 : k + 5] = 1
        r[k] = -MU
        rows.append(r)
        rhs.append(0)
        for t in (5, 6):
            r = np.zeros(nv)
            r[k + t] = 1
            r[k] = -TORS
            rows.append(r)
            rhs.append(0)
    res = linprog(
        np.zeros(nv),
        A_ub=np.array(rows),
        b_ub=rhs,
        A_eq=A,
        b_eq=b,
        bounds=[(0, None)] * nv,
        method="highs",
    )
    if res.status == 0:
        return True
    if res.status == 2:
        return False
    raise RuntimeError(f"LP solver status {res.status}: {res.message}")


def max_lever(contacts, com, weight, nmax, hi=0.5):
    worst = hi
    for e in DIRS:
        if not feasible(contacts, com, weight, 0.0, e, nmax):
            return 0.0
        if feasible(contacts, com, weight, hi, e, nmax):
            continue
        lo, up = 0.0, hi
        for _ in range(30):
            mid = (lo + up) / 2
            if feasible(contacts, com, weight, mid, e, nmax):
                lo = mid
            else:
                up = mid
        worst = min(worst, lo)
    return worst


def main(argv):
    global DOWN
    lib = json.load(open(argv[1]))
    mass = float(argv[2])
    weight = mass * G
    DOWN = np.array([float(x) for x in argv[4].split(",")])
    DOWN = DOWN / np.linalg.norm(DOWN)
    com = np.array(lib["com_m"])
    nmaxes = [float(x) for x in argv[5:]] or [20.0, 80.0]
    out = {"mu": MU, "tors": TORS, "load_factor": LOAD_F, "mass_kg": mass, "down_part": DOWN.round(4).tolist(), "rows": {}}
    for c in lib["candidates"]:
        grip = [np.linalg.norm(np.array(x["point_part_m"]) - com) for x in c["contacts"]]
        row = {"digits": [x["digit"] for x in c["contacts"]], "grip_to_com_mm": round(1000 * float(np.mean(grip)), 1)}
        for nmax in nmaxes:
            row[f"holds_at_L0_nmax{nmax:g}"] = feasible(c["contacts"], com, weight, 0.0, DIRS[0], nmax)
            row[f"lever_mm_nmax{nmax:g}"] = round(1000 * max_lever(c["contacts"], com, weight, nmax), 1)
        out["rows"][c["id"]] = row
        print(c["id"], row, flush=True)
    json.dump(out, open(argv[3], "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv)
