import numpy as np
import pytest

import pycapacity._lp as lpmod
from pycapacity._lp import LinearProgram, set_lp_solver, get_lp_solver
import pycapacity.algorithms as algos

SOLVERS = [s for s, ok in (("glpk", lpmod._HAS_GLPK), ("highs", lpmod._HAS_HIGHS)) if ok]


@pytest.fixture(params=SOLVERS)
def solver(request):
    old = lpmod._solver
    set_lp_solver(request.param)
    yield request.param
    lpmod._solver = old


def test_box_and_general_rows(solver):
    # min -x - 2y  s.t. 0 <= x <= 1, -1 <= y <= 3 (bound rows, one with a negative
    # coefficient), x + y <= 2 (general row)
    G = np.array([[1, 0], [-1, 0], [0, 2], [0, -1], [1, 1]], dtype=float)
    h = np.array([1, 0, 6, 1, 2], dtype=float)
    lp = LinearProgram(G, h)
    assert lp.solver == solver
    x = lp.solve([-1, -2])
    assert np.allclose(x.ravel(), [0, 2])
    # the same LP object with another cost
    x = lp.solve([1, 1])
    assert np.allclose(x.ravel(), [0, -1])


def test_equality_constraints(solver):
    # min x + y  s.t. x - y = 1, 0 <= x, y <= 5
    G = np.vstack((np.eye(2), -np.eye(2)))
    h = np.array([5, 5, 0, 0], dtype=float)
    x = LinearProgram(G, h, np.array([[1.0, -1.0]]), np.array([1.0])).solve([1, 1])
    assert np.allclose(x.ravel(), [1, 0])


def test_infeasible_returns_none(solver):
    G = np.array([[1.0], [-1.0]])
    h = np.array([-1.0, -1.0])  # x <= -1 and x >= 1
    assert LinearProgram(G, h).solve([1.0]) is None


def test_ichm_same_polytope_with_each_solver():
    if len(SOLVERS) < 2:
        pytest.skip("needs both cvxopt and highspy")
    rng = np.random.default_rng(3)
    A = rng.standard_normal((7, 3))   # like J^T f = N F of a 7-joint, 20-muscle model
    B = rng.standard_normal((7, 20))
    old_backend, old_lp = algos._backend, lpmod._solver
    algos.set_backend("python")
    try:
        volumes = []
        for s in SOLVERS:
            set_lp_solver(s)
            x_vert, H, d, faces, _, _ = algos.iterative_convex_hull_method(
                A, B, np.zeros(20), np.ones(20), tol=1e-6)
            from scipy.spatial import ConvexHull
            volumes.append(ConvexHull(x_vert.T).volume)
        assert np.isclose(volumes[0], volumes[1], rtol=1e-5)
    finally:
        algos._backend, lpmod._solver = old_backend, old_lp


def test_auto_choice_by_size():
    if len(SOLVERS) < 2:
        pytest.skip("needs both cvxopt and highspy")
    old = lpmod._solver
    try:
        set_lp_solver("auto")
        assert get_lp_solver(10) == "glpk"
        assert get_lp_solver(200) == "highs"
    finally:
        lpmod._solver = old


def test_invalid_solver_name():
    with pytest.raises(ValueError):
        set_lp_solver("mosek")
