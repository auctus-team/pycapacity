"""pycapacity_cpp must give the same polytopes as pycapacity's Python code."""
import numpy as np
import pytest

cpp = pytest.importorskip("pycapacity_cpp")
import pycapacity.algorithms as al


def _canon(H, d):
    d = np.asarray(d).reshape(-1)
    n = np.linalg.norm(H, axis=1)
    R = np.hstack((H / n[:, None], (d / n)[:, None]))
    return np.unique(np.round(R, 6), axis=0)


def _contains(H, d, X, tol):
    return np.all(H @ X <= np.asarray(d).reshape(-1, 1) + tol)


@pytest.mark.parametrize("m,n", [(2, 4), (3, 7), (3, 20), (6, 12), (4, 9)])
def test_hpsm(m, n):
    for r in range(10):
        rng = np.random.default_rng(7 * n + m + r)
        B = rng.standard_normal((m, n))
        lo, hi = -rng.uniform(.5, 2, n), rng.uniform(.5, 2, n)
        a = _canon(*cpp.hyper_plane_shift_method(B, lo, hi))
        b = _canon(*al.hyper_plane_shift_method(B, lo, hi))
        assert a.shape == b.shape and np.allclose(a, b, atol=1e-5)


@pytest.mark.parametrize("n,m", [(3, 2), (4, 3), (6, 3), (7, 6), (9, 3), (5, 5)])
def test_vepoli2(n, m):
    for r in range(10):
        rng = np.random.default_rng(1000 * n + 10 * m + r)
        A = rng.standard_normal((n, m))
        hi, lo = rng.uniform(.5, 2, n), -rng.uniform(.5, 2, n)
        bias = .2 * rng.standard_normal(n)
        Xc, Yc = cpp.vertex_enumeration_vepoli2(A, hi, lo, bias)
        Xp, _ = al.vertex_enumeration_vepoli2(A, hi, lo, bias)
        D = np.linalg.norm(Xc[:, :, None] - Xp[:, None, :], axis=0)
        assert Xc.shape == Xp.shape
        assert D.min(1).max() < 1e-6 and D.min(0).max() < 1e-6
        assert np.allclose(A @ Xc, Yc, atol=1e-6)


def _ichm_cases():
    rng = np.random.default_rng(0)
    for r in range(3):
        for (k, m, L) in [(3, 3, 7), (7, 3, 20), (7, 2, 30), (6, 3, 10)]:
            A = np.eye(k) if (k == m and r % 2 == 0) else rng.standard_normal((k, m))
            B = rng.standard_normal((k, L))
            y0, y1 = np.zeros(L), rng.uniform(.5, 2, L)
            s = (np.abs(np.linalg.pinv(A) @ B) @ y1).max()
            yield (A, B, y0, y1), {}, 1e-3 * s
            yield (A, B, y0, y1), {"bias": .01 * s * rng.standard_normal(k)}, 1e-3 * s
            yield ((A, B, y0, y1), {"G_in": np.ones((1, L)),
                                    "h_in": np.array([y1.sum() / 3])}, 1e-3 * s)
        A, B = rng.standard_normal((6, 4)), rng.standard_normal((6, 12))
        y0, y1 = -np.ones(12), np.ones(12)
        yield (A, B, y0, y1), {"P": rng.standard_normal((2, 4))}, 1e-3
        yield ((A, B, y0, y1), {"G_eq": np.ones((1, 12)),
                                "h_eq": np.array([.5])}, 1e-3)


@pytest.mark.parametrize("args,kw,tol", list(_ichm_cases()))
def test_ichm(args, kw, tol):
    Xc, Hc, dc, Fc, Yc, Zc, info = cpp.iterative_convex_hull_method(
        *args, tol, **kw, max_iter=10**6, return_info=True)
    Xp, Hp, dp, *_ = al.iterative_convex_hull_method(*args, tol, **kw,
                                                     max_iter=10**6)
    assert info["converged"]
    s = max(1, np.abs(Xp).max())
    # two inner approximations of the same polytope, each within tol
    assert _contains(Hp, dp, Xc, tol + 1e-7 * s)
    assert _contains(Hc, dc, Xp, tol + 1e-7 * s)
    # every vertex is reproduced by its input through the unified form
    A, B = args[0], args[1]
    b = kw.get("bias", np.zeros(A.shape[0]))
    x = np.linalg.pinv(A) @ (B @ Yc - b.reshape(-1, 1))
    if "P" in kw:
        x = kw["P"] @ x
    assert np.allclose(x, Xc, atol=1e-6 * s)
    assert np.all(Yc >= args[2].reshape(-1, 1) - 1e-7)
    assert np.all(Yc <= args[3].reshape(-1, 1) + 1e-7)


# ------------------------------------------------- project_polytope
def _hull_dist(V, W):
    """largest distance between the convex hulls of two point sets."""
    from scipy.spatial import ConvexHull
    h1, h2 = ConvexHull(V), ConvexHull(W)
    return max(np.max(W @ h1.equations[:, :-1].T + h1.equations[:, -1]),
               np.max(V @ h2.equations[:, :-1].T + h2.equations[:, -1]), 0.0)


def _cdd_projection(proj, ineq, eq):
    pypoman = pytest.importorskip("pypoman")
    pytest.importorskip("cdd")
    from scipy.linalg import null_space
    (E, f), (A, b) = proj, ineq
    if eq is not None:  # pypoman 3 drops equalities with pycddlib 3
        C, d = eq
        x0 = np.linalg.lstsq(C, d, rcond=None)[0]
        N = null_space(C)
        A, b, E, f = A @ N, b - A @ x0, E @ N, f + E @ x0
    return np.array(pypoman.project_polytope((E, f), (A, b), None, method="cdd"))


@pytest.mark.parametrize("k", [2, 3])
@pytest.mark.parametrize("kind", ["general", "box+rows+eq"])
def test_project_polytope_vs_cdd(k, kind):
    for r in range(3):
        rng = np.random.default_rng(10 * r + k)
        n = 5
        if kind == "general":
            A = rng.standard_normal((4 * n, n))
            b = np.ones(4 * n)
            eq = None
        else:
            A = np.vstack((np.eye(n), -np.eye(n), rng.standard_normal((3, n))))
            b = np.concatenate((np.ones(n), np.ones(n), 0.5 * np.ones(3)))
            C = rng.standard_normal((1, n))
            eq = (C, np.zeros(1))
        proj = (rng.standard_normal((k, n)), rng.standard_normal(k))
        V = np.array(cpp.project_polytope(proj, (A, b), eq, tol=1e-9))
        W = _cdd_projection(proj, (A, b), eq)
        assert _hull_dist(V, W) < 1e-6 * max(1, np.ptp(W, axis=0).max())


def test_project_polytope_box_only():
    # unit cube projected to its first two coordinates, shifted
    A = np.vstack((np.eye(3), -np.eye(3)))
    V = np.array(cpp.project_polytope((np.eye(3)[:2], np.array([1., 2.])),
                                      (A, np.ones(6))))
    assert V.shape == (4, 2)
    assert np.allclose(np.sort(V[:, 0]), [0, 0, 2, 2])
    assert np.allclose(np.sort(V[:, 1]), [1, 1, 3, 3])


@pytest.mark.parametrize("A", [np.array([[1., 0], [0, 1], [-1, 0]]),
                               np.array([[1., 1], [-1, -1], [1, -1]])])
def test_project_polytope_unbounded(A):
    with pytest.raises(ValueError):
        cpp.project_polytope((np.eye(2), np.zeros(2)), (A, np.ones(3)))


@pytest.mark.parametrize("m,n", [(2, 5), (2, 30), (3, 7), (3, 20)])
def test_halfspace_intersection_matches_scipy(m, n):
    from scipy.spatial import HalfspaceIntersection, ConvexHull
    rng = np.random.default_rng(10 * m + n)
    J = rng.standard_normal((m, n))
    H, d = al.hyper_plane_shift_method(J, -np.ones(n), np.ones(n))
    H = np.vstack((H, H[:2]))            # redundant rows
    d = np.concatenate((d.ravel(), d.ravel()[:2] + 1))
    c, _ = al.chebyshev_ball(H, d)
    ok, V, F = cpp._core.halfspace_intersection(H, d, c)
    assert ok
    X = HalfspaceIntersection(np.hstack((H, -d[:, None])), c).intersections
    ref = X[ConvexHull(X).vertices]
    assert V.shape[1] == len(ref)
    assert np.allclose(np.sort(np.round(V.T, 7), axis=0), np.sort(np.round(ref, 7), axis=0))
    # the faces cover the boundary: same area (perimeter in 2D) as the hull
    h = ConvexHull(V.T)
    if m == 2:
        a = sum(np.linalg.norm(V[:, i] - V[:, j]) for i, j in F)
    else:
        a = sum(0.5 * np.linalg.norm(np.cross(V[:, j] - V[:, i], V[:, k] - V[:, i])) for i, j, k in F)
    assert np.isclose(a, h.area)
