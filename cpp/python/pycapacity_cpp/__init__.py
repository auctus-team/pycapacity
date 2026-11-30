"""
Compiled polytope algorithms for pycapacity.

The functions below have the same signatures and return values as their
counterparts in :mod:`pycapacity.algorithms`, which calls them automatically
when this package is installed (set the environment variable
``PYCAPACITY_BACKEND=python`` to disable that).

* :func:`hyper_plane_shift_method`
* :func:`vertex_enumeration_vepoli2`
* :func:`iterative_convex_hull_method`
* :func:`halfspace_intersection` (used by :func:`pycapacity.algorithms.hspace_to_vertex` in 2D and 3D)

and a general polytope projection, :func:`project_polytope`.
"""
import numpy as np

from . import _core

__all__ = ["hyper_plane_shift_method", "vertex_enumeration_vepoli2",
           "iterative_convex_hull_method", "project_polytope", "convex_hull",
           "halfspace_intersection"]


def _vec(v, n=None):
    if v is None:
        return np.zeros(0)
    v = np.asarray(v, dtype=float).reshape(-1)
    if n is not None and v.size != n:
        raise ValueError("expected {} entries, got {}".format(n, v.size))
    return v


def _mat(M):
    if M is None:
        return np.zeros((0, 0))
    return np.atleast_2d(np.asarray(M, dtype=float))


def hyper_plane_shift_method(A, x_min, x_max, tol=1e-12):
    """Same as :func:`pycapacity.algorithms.hyper_plane_shift_method`.

    Returns ``H, d`` with ``H x <= d``.
    """
    A = _mat(A)
    H, d = _core.hyper_plane_shift_method(A, _vec(x_min, A.shape[1]),
                                          _vec(x_max, A.shape[1]), tol)
    return H, d


def vertex_enumeration_vepoli2(A, b_max, b_min, b_bias=None):
    """Same as :func:`pycapacity.algorithms.vertex_enumeration_vepoli2`.

    Vertices of ``{x | A x = b - b_bias, b_min <= b <= b_max}``; returns
    ``x_vertex, b_vertex`` (``b_vertex = A x_vertex``).
    """
    A = _mat(A)
    n = A.shape[0]
    return _core.vertex_enumeration_vepoli2(A, _vec(b_min, n), _vec(b_max, n),
                                            _vec(b_bias, n) if b_bias is not None
                                            else np.zeros(0))


def iterative_convex_hull_method(A, B, y_min, y_max, tol, P=None, bias=None,
                                 G_in=None, h_in=None, G_eq=None, h_eq=None,
                                 max_iter=1000, verbose=False,
                                 return_info=False, lp_solver="auto"):
    """Same as :func:`pycapacity.algorithms.iterative_convex_hull_method`.

    Returns ``x_vert, H, d, faces, y_vert, z_vert``; with ``return_info=True``
    also a dict with the number of LPs solved, the final maximal error and
    whether the tolerance was reached.

    ``lp_solver``: ``"auto"`` (a small dense simplex warm-started from the
    previous basis, HiGHS as fallback), ``"simplex"`` or ``"highs"``.

    The vertices returned are the vertices of the final hull (the Python
    implementation returns every point found, which can include points that
    are not extreme).
    """
    A, B = _mat(A), _mat(B)
    L = B.shape[1]
    b = _vec(bias, A.shape[0]) if bias is not None else np.zeros(0)
    r = _core.iterative_convex_hull_method(
        A, B, _vec(y_min, L), _vec(y_max, L), float(tol), _mat(P), b,
        _mat(G_in), _vec(h_in), _mat(G_eq), _vec(h_eq), int(max_iter),
        {"auto": 0, "simplex": 1, "highs": 2}[lp_solver])
    if verbose and not r.converged:
        print("ICHM: stopped with max error {} > tol {} after {} LPs"
              .format(r.max_delta, tol, r.n_lp))
    z_vert = B @ r.y_vert + (b.reshape(-1, 1) if b.size else 0)
    out = (r.x_vert, r.H, r.d, r.faces, r.y_vert, z_vert)
    if return_info:
        return out + ({"n_lp": r.n_lp, "max_delta": r.max_delta,
                       "converged": r.converged, "t_lp_ms": r.t_lp_ms,
                       "n_lp_fallback": r.n_lp_fallback,
                       "t_hull_ms": r.t_hull_ms},)
    return out


def _split_bounds(A, b):
    """Rows of A x <= b with a single nonzero are variable bounds: return
    (lo, hi) from them and the remaining rows."""
    n = A.shape[1]
    lo, hi = np.full(n, -np.inf), np.full(n, np.inf)
    nnz = np.count_nonzero(A, axis=1)
    keep = nnz != 1
    for i in np.where(nnz == 1)[0]:
        j = np.flatnonzero(A[i])[0]
        v = b[i] / A[i, j]
        if A[i, j] > 0:
            hi[j] = min(hi[j], v)
        else:
            lo[j] = max(lo[j], v)
    if np.all(nnz == 0) and A.shape[0]:
        keep[:] = True
    return lo, hi, A[keep], b[keep]


def _bound_variables(lo, hi, A, b, C, d):
    """Finite bounds for the variables still unbounded, by linear programs
    over {A x <= b, C x = d, lo <= x <= hi}."""
    n = lo.size
    # fast path: warm-started dense simplex in C++, inside a large box
    if A.shape[0] + (0 if C is None else C.shape[0]) <= 200:
        scale = max(1.0, float(np.max(np.abs(b))) if b.size else 1.0,
                    float(np.max(np.abs(d))) if d is not None and d.size else 1.0,
                    float(np.max(np.abs(lo[np.isfinite(lo)]), initial=0)),
                    float(np.max(np.abs(hi[np.isfinite(hi)]), initial=0)))
        rn = np.linalg.norm(A, axis=1) if A.shape[0] else np.ones(1)
        big = 1e4 * scale / max(float(np.min(rn[rn > 0], initial=1.0)), 1e-12)
        ok, l, h = _core.bound_variables(
            A, b, _mat(C) if C is not None else np.zeros((0, n)),
            d if d is not None else np.zeros(0), lo, hi, big)
        if ok:
            return l, h
    # robust path (also detects unbounded/empty sets): scipy's HiGHS
    from scipy.optimize import linprog
    bounds = [(None if np.isinf(l) else l, None if np.isinf(h) else h)
              for l, h in zip(lo, hi)]
    kw = dict(A_ub=A if A.shape[0] else None, b_ub=b if A.shape[0] else None,
              A_eq=C if C is not None and C.shape[0] else None,
              b_eq=d if C is not None and C.shape[0] else None,
              bounds=bounds, method="highs")
    lo, hi = lo.copy(), hi.copy()
    for j in range(n):
        for sign in (1.0, -1.0):
            if (sign > 0 and np.isfinite(lo[j])) or (sign < 0 and np.isfinite(hi[j])):
                continue
            c = np.zeros(n)
            c[j] = sign
            r = linprog(c, **kw)
            if r.status == 3:
                raise ValueError("the polytope is unbounded (variable {})"
                                 .format(j))
            if r.status != 0:
                raise ValueError("the polytope is empty or the LP failed: "
                                 + r.message)
            if sign > 0:
                lo[j] = r.fun
            else:
                hi[j] = -r.fun
    return lo, hi


def project_polytope(proj, ineq, eq=None, tol=None, max_iter=100000,
                     return_info=False):
    """Projection ``{E x + f | A x <= b, C x = d}`` of a polytope, in any
    output dimension, with the iterative convex hull method.

    Same arguments as :func:`pypoman.project_polytope` (``proj = (E, f)``,
    ``ineq = (A, b)``, ``eq = (C, d)``) and the same result: the list of the
    vertices of the projection.

    Args:
        tol: largest distance between the facets of the result and the exact
            projection, in output units (the result is an inner
            approximation; below ``1e-8`` times the size of the projection,
            the precision of the LP solutions, it is raised to that).
            Default: ``1e-7`` times the size of the projection.
        return_info: also return ``H, d`` of the result (``H y <= d``) and a
            dict with the number of LPs, the variable bounds and the
            achieved error

    Inequality rows with a single nonzero are used as variable bounds; the
    other variables get a large artificial box (the polytope must be
    bounded: a vertex on the artificial box raises ``ValueError``). The LPs of the ICHM are fast when the remaining
    constraints have few rows (up to 40); with more rows they are solved by
    HiGHS.
    """
    E, f = np.atleast_2d(np.asarray(proj[0], float)), np.asarray(proj[1], float).reshape(-1)
    A, b = np.atleast_2d(np.asarray(ineq[0], float)), np.asarray(ineq[1], float).reshape(-1)
    n = A.shape[1]
    C = dvec = None
    if eq is not None:
        C = np.atleast_2d(np.asarray(eq[0], float))
        dvec = np.asarray(eq[1], float).reshape(-1)
    lo, hi, A_r, b_r = _split_bounds(A, b)
    if np.any(lo > hi):
        raise ValueError("the polytope is empty")
    k = E.shape[0]
    big = None
    if not (np.all(np.isfinite(lo)) and np.all(np.isfinite(hi))):
        n_rows = A_r.shape[0] + (0 if C is None else C.shape[0])
        if n_rows <= 200:
            # no bounding LPs: an artificial box much larger than the
            # polytope, checked at the end (a vertex on it = unbounded)
            fin = np.concatenate((np.abs(b_r), np.abs(lo[np.isfinite(lo)]),
                                  np.abs(hi[np.isfinite(hi)]),
                                  np.abs(dvec) if dvec is not None else []))
            rn = np.linalg.norm(A_r, axis=1) if A_r.shape[0] else np.ones(1)
            big = 1e4 * max(1.0, float(np.max(fin, initial=1.0))) / \
                max(float(np.min(rn[rn > 0], initial=1.0)), 1e-12)
            lo, hi = np.maximum(lo, -big), np.minimum(hi, big)
        else:
            lo, hi = _bound_variables(lo, hi, A_r, b_r, C, dvec)
    size = float(np.max(np.abs(E) @ np.maximum(np.abs(lo), np.abs(hi))))
    if tol is None:
        tol = 1e-7 * max(1.0, size)
    out = iterative_convex_hull_method(
        np.eye(k), E, lo, hi, tol, bias=-f,
        G_in=A_r if A_r.shape[0] else None, h_in=b_r if A_r.shape[0] else None,
        G_eq=C, h_eq=dvec, max_iter=max_iter, return_info=True)
    X, H, d, info = out[0], out[1], out[2], out[-1]
    if big is not None:
        Y = out[4]
        if Y.size and np.max(np.abs(Y)) >= 0.5 * big:
            raise ValueError("the polytope is unbounded")
    vertices = [X[:, i].copy() for i in range(X.shape[1])]
    if return_info:
        info = dict(info, lo=lo, hi=hi, tol=tol)
        return vertices, H, d, info
    return vertices


def convex_hull(X, options="Qt"):
    """Convex hull of the columns of X with Qhull: ``ok, normals, offsets,
    simplices``."""
    return _core.convex_hull(_mat(X), options)


def halfspace_intersection(H, d, c):
    """Vertices of ``{x | H x <= d}`` (dimension >= 2) given a point ``c``
    strictly inside, with Qhull (convex hull of the dual points): ``ok, V,
    faces`` with each vertex once (columns of ``V``) and the triangulated
    faces (edges in 2D) as indices into ``V``. ``ok`` is False if ``c`` is not
    strictly inside or the set is unbounded."""
    H = _mat(H)
    return _core.halfspace_intersection(H, _vec(d, H.shape[0]), _vec(c, H.shape[1]))
