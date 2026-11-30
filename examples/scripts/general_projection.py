"""
General polytope projection with the compiled backend
-----------------------------------------------------

``pycapacity_cpp.project_polytope`` computes the projection

    P = {E x + f | A x <= b, C x = d}

in any output dimension (same arguments and result as ``pypoman.project_polytope``),
with the iterative convex hull method: an inner approximation within ``tol``
of the exact projection (exact for small ``tol``).

Example: the forces a human arm (7 joints, 30 muscles, random model) can apply in the
horizontal plane, written as a general projection over (f, F) of
    J^T f = N F,   0 <= F <= F_max
and the same in 3D. If pypoman is installed, the 2D result is compared with its
Bretl-Lall projection.
"""
import time
import numpy as np
import pycapacity_cpp as cpp

rng = np.random.default_rng(0)
nq, nm = 7, 30
J = rng.standard_normal((3, nq))                  # hand jacobian
N = rng.standard_normal((nq, nm))                 # moment arms
F_max = rng.uniform(100, 1000, nm)

# variables w = (f, F) in R^(3 + nm)
C = np.hstack((J.T, -N))                          # J^T f - N F = 0
d = np.zeros(nq)
A = np.vstack((np.hstack((np.zeros((nm, 3)), np.eye(nm))),     # F <= F_max
               np.hstack((np.zeros((nm, 3)), -np.eye(nm)))))   # -F <= 0
b = np.concatenate((F_max, np.zeros(nm)))

for k, name in ((2, "horizontal forces (f_x, f_y)"), (3, "forces in 3D")):
    E = np.hstack((np.eye(k, 3), np.zeros((k, nm))))
    t0 = time.perf_counter()
    V, H, h, info = cpp.project_polytope((E, np.zeros(k)), (A, b), (C, d), tol=1.0,
                                         return_info=True)   # tol = 1 N
    t = 1e3 * (time.perf_counter() - t0)
    print("%s: %d vertices, %d LPs, %.1f ms (within %.1e N of the exact set)"
          % (name, len(V), info["n_lp"], t, info["max_delta"]))

try:
    import pypoman
    E = np.hstack((np.eye(2, 3), np.zeros((2, nm))))
    t0 = time.perf_counter()
    Vp = pypoman.project_polytope((E, np.zeros(2)), (A, b), (C, d), method="bretl")
    t = 1e3 * (time.perf_counter() - t0)
    V = cpp.project_polytope((E, np.zeros(2)), (A, b), (C, d), tol=1e-6)
    from scipy.spatial import ConvexHull
    print("pypoman (Bretl-Lall): %d vertices, %.1f ms; area %.1f vs %.1f (ICHM, tol 1e-6)"
          % (len(Vp), t, ConvexHull(np.array(Vp)).volume, ConvexHull(np.array(V)).volume))
except ImportError:
    print("pypoman not installed: skipping the comparison")
