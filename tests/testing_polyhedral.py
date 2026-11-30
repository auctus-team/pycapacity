import numpy as np
import pytest

pytest.importorskip("pypoman")
pytest.importorskip("cdd")

import pycapacity.algorithms as algos
import pycapacity.polyhedral as poly


def same_polytope(V1, V2, tol=1e-5):
    """Each vertex set lies inside the convex hull of the other."""
    H1, d1 = poly._vertices_to_hspace(V1)
    H2, d2 = poly._vertices_to_hspace(V2)
    scale = max(1.0, np.abs(V1).max(), np.abs(V2).max())
    return (np.all(H1 @ V2 <= d1.reshape(-1, 1) + tol * scale) and
            np.all(H2 @ V1 <= d2.reshape(-1, 1) + tol * scale))


@pytest.mark.parametrize("n,m", [(4, 2), (6, 3), (7, 3), (7, 6)])
def test_intersection_dd_matches_vepoli2(n, m):
    np.random.seed(n * 10 + m)
    A = np.random.randn(n, m)
    y_max, y_min = np.ones(n), -np.ones(n)
    bias = 0.1 * np.random.randn(n)
    X_dd, H, d, Y_dd = poly.intersection_polytope_dd(A, y_min, y_max, bias)
    X_v, _ = algos.vertex_enumeration_vepoli2(A, y_max, y_min, -bias)  # Ax = y - b_bias
    assert X_dd.shape[1] == X_v.shape[1]
    assert same_polytope(X_dd, X_v)
    assert np.all(H @ X_dd <= d.reshape(-1, 1) + 1e-9)
    assert np.all(Y_dd >= y_min.reshape(-1, 1) - 1e-9)
    assert np.all(Y_dd <= y_max.reshape(-1, 1) + 1e-9)


def test_vertex_enumeration_dd_cube():
    H = np.vstack((np.eye(3), -np.eye(3)))
    V = poly.vertex_enumeration_dd(H, np.ones(6))
    assert V.shape == (3, 8)


def test_unified_dd_projection_matches_hpsm():
    np.random.seed(1)
    B = np.random.randn(3, 6)
    y_min, y_max = -np.ones(6), np.ones(6)
    X, H, d = poly.unified_polytope_dd(np.eye(3), B, y_min, y_max)
    H_h, d_h = algos.hyper_plane_shift_method(B, y_min, y_max)
    X_h, _ = algos.hspace_to_vertex(H_h, d_h)
    assert same_polytope(X, X_h)


@pytest.mark.parametrize("m", [2, 3])
def test_unified_dd_matches_ichm(m):
    np.random.seed(2 + m)
    k, n = 5, 8
    A = np.random.randn(k, m)
    B = np.random.randn(k, n)
    y_min, y_max = np.zeros(n), np.ones(n)
    X, H, d = poly.unified_polytope_dd(A, B, y_min, y_max)
    X_i, H_i, d_i, *_ = algos.iterative_convex_hull_method(
        A, B, y_min, y_max, 1e-6)
    assert same_polytope(X, X_i, tol=1e-4)


@pytest.mark.parametrize("seed", [5, 12])
@pytest.mark.parametrize("unit", [1e-3, 1.0, 1e3])
def test_unified_bretl_matches_dd(seed, unit):
    # Bretl-Lall must be exact regardless of the output's units
    np.random.seed(seed)
    k, n = 4, 10
    A = np.random.randn(k, 2)
    B = np.random.randn(k, n) * unit
    y_min, y_max = np.zeros(n), np.ones(n)
    bias = 0.1 * np.random.randn(k) * unit
    X_b, H_b, d_b = poly.unified_polytope_bretl(A, B, y_min, y_max,
                                                bias=bias)
    X_d, _, _ = poly.unified_polytope_dd(A, B, y_min, y_max, bias=bias)
    assert X_b.shape[1] == X_d.shape[1]
    assert same_polytope(X_b, X_d, tol=1e-9)


def test_unified_with_projection_and_inequalities():
    # projection-intersection form x = P z, A z = B y, plus G_in y <= h_in
    np.random.seed(6)
    k, mz, n = 6, 4, 9
    A = np.random.randn(k, mz)
    B = np.random.randn(k, n)
    P = np.random.randn(2, mz)
    y_min, y_max = -np.ones(n), np.ones(n)
    G_in, h_in = np.ones((1, n)), np.array([2.0])
    X_d, _, _ = poly.unified_polytope_dd(A, B, y_min, y_max, P=P,
                                         G_in=G_in, h_in=h_in)
    X_b, _, _ = poly.unified_polytope_bretl(A, B, y_min, y_max, P=P,
                                            G_in=G_in, h_in=h_in)
    assert same_polytope(X_b, X_d, tol=1e-4)
