"""
Overview
---------

Generic polyhedral methods for capacity polytopes, built on
`pycddlib <https://pypi.org/project/pycddlib/>`_ (double description) and
`pypoman <https://github.com/stephane-caron/pypoman>`_ (Bretl-Lall
projection). Both are optional dependencies: ``pip install pycddlib pypoman``.

They complement the capacity-specific algorithms of
:mod:`pycapacity.algorithms` with standard, general-purpose methods:

* `vertex_enumeration_dd <#pycapacity\\.polyhedral\\.vertex_enumeration_dd>`_:
  H- to V-representation with the double description method (cdd).
* `intersection_polytope_dd <#pycapacity\\.polyhedral\\.intersection_polytope_dd>`_:
  vertices of :math:`\\{x~|~Ax = y + b,~ y_{min} \\leq y \\leq y_{max}\\}`
  (e.g. robot force polytopes) via direct H-representation and cdd.
* `lifted_polytope <#pycapacity\\.polyhedral\\.lifted_polytope>`_:
  the unified form :math:`\\{x~|~Ax = By + b,~ y \\in P_y\\}` written as a
  polytope in the lifted space of :math:`(x, y)`.
* `unified_polytope_dd <#pycapacity\\.polyhedral\\.unified_polytope_dd>`_:
  exact projection of the lifted polytope with cdd (any output dimension;
  cost grows with the input dimension).
* `unified_polytope_bretl <#pycapacity\\.polyhedral\\.unified_polytope_bretl>`_:
  exact polygon (2D outputs) with the incremental projection of Bretl and
  Lall; cost grows with the size of the output polygon.

All functions accept the same arguments as
:func:`pycapacity.algorithms.iterative_convex_hull_method`
(``A, B, y_min, y_max``, optional ``P, bias, G_in, h_in, G_eq, h_eq``).
"""

import numpy as np
from scipy.spatial import ConvexHull


def _import_pypoman():
    try:
        import pypoman
    except ImportError as e:  # pragma: no cover
        raise ImportError(
            "pycapacity.polyhedral needs pypoman and pycddlib: "
            "pip install pypoman pycddlib") from e
    return pypoman


def _vertices_to_hspace(vertices):
    """Facet description H x <= d of conv(vertices) (vertices as columns)."""
    m, k = vertices.shape
    if m == 1:
        H = np.array([[1.0], [-1.0]])
        d = np.array([vertices.max(), -vertices.min()])
        return H, d
    hull = ConvexHull(vertices.T)
    H = hull.equations[:, :-1]
    d = -hull.equations[:, -1]
    return H, d


def _import_cdd():
    try:
        import cdd
    except ImportError as e:  # pragma: no cover
        raise ImportError("pycapacity.polyhedral needs pycddlib: "
                          "pip install pycddlib") from e
    return cdd


def _cdd_vertices(C_in, c_in, C_eq=None, c_eq=None):
    """Vertices (as columns) of {w | C_in w <= c_in, C_eq w = c_eq} with cdd.

    Equalities are passed to cdd as a linearity set. (pypoman 3.0.0's
    ``project_polyhedron`` appends them as plain inequalities with
    pycddlib >= 3, which makes bounded polytopes look unbounded.)
    """
    cdd = _import_cdd()
    rows = [np.hstack((np.reshape(c_in, (-1, 1)), -C_in))]
    lin = set()
    if C_eq is not None and len(c_eq):
        start = C_in.shape[0]
        rows.append(np.hstack((np.reshape(c_eq, (-1, 1)), -C_eq)))
        lin = set(range(start, start + C_eq.shape[0]))
    try:
        M = cdd.matrix_from_array(np.vstack(rows), lin_set=lin,
                                  rep_type=cdd.RepType.INEQUALITY)
        cdd.matrix_canonicalize(M)
        G = np.array(cdd.copy_generators(cdd.polyhedron_from_matrix(M)).array)
    except RuntimeError:
        # floating-point cdd reports a numerical inconsistency: redo the
        # computation in exact rational arithmetic (cdd.gmp, slower)
        import cdd.gmp
        from fractions import Fraction
        R = [[Fraction(float(v)) for v in row] for row in np.vstack(rows)]
        M = cdd.gmp.matrix_from_array(R, lin_set=lin,
                                      rep_type=cdd.RepType.INEQUALITY)
        cdd.gmp.matrix_canonicalize(M)
        G = np.array(cdd.gmp.copy_generators(
            cdd.gmp.polyhedron_from_matrix(M)).array, dtype=float)
    if G.size == 0:
        raise ValueError("The polytope is empty")
    if np.any(np.abs(G[:, 0]) < 0.5):
        raise ValueError("The set is unbounded (cdd returned rays)")
    return (G[:, 1:] / G[:, :1]).T


def vertex_enumeration_dd(H, d):
    """
    Vertices of the polytope :math:`\\{x~|~Hx \\leq d\\}` with the double
    description method (pycddlib directly).

    Args:
        H: matrix (k x m)
        d: vector (k)

    Returns
    ---------
        vertices(array): m x n_v matrix, one vertex per column
    """
    return _cdd_vertices(np.asarray(H, float), np.asarray(d, float))


def intersection_polytope_dd(A, y_min, y_max, bias=None):
    """
    Vertices and half-spaces of the intersection-class polytope

    .. math:: P_x = \\{x~ |~ Ax = y + b,\\quad y_{min} \\leq y \\leq y_{max}\\}

    using the direct H-representation (substitution) and the double
    description method. Same problem as
    :func:`pycapacity.algorithms.vertex_enumeration_vepoli2`.

    Args:
        A: matrix (n x m), full column rank, n >= m
        y_min, y_max: input limits (n)
        bias: optional vector b (n)

    Returns
    ---------
        x_vert(array): m x n_v vertices
        H(array), d(array): half-space representation H x <= d
        y_vert(array): n x n_v inputs producing each vertex, y = A x - b
    """
    A = np.asarray(A, float)
    n, m = A.shape
    b = np.zeros(n) if bias is None else np.asarray(bias, float).reshape(-1)
    y_min = np.asarray(y_min, float).reshape(-1)
    y_max = np.asarray(y_max, float).reshape(-1)
    H = np.vstack((A, -A))
    d = np.hstack((y_max + b, -y_min - b))
    x_vert = vertex_enumeration_dd(H, d)
    y_vert = A @ x_vert - b.reshape(-1, 1)
    return x_vert, H, d, y_vert


def lifted_polytope(A, B, y_min, y_max, P=None, bias=None,
                    G_in=None, h_in=None, G_eq=None, h_eq=None):
    """
    The unified form

    .. math:: P_x = \\{x~ |~Pz = x,~~ Az = By + b,~~ G_{in} y \\leq h_{in},~~ G_{eq} y = h_{eq},~~ y_{min} \\leq y \\leq y_{max}\\}

    as an affine projection of a polytope in the lifted variable
    :math:`w = (z, y)`, in the format used by
    :func:`pypoman.project_polytope`.

    Returns
    ---------
        proj: pair (E, f), x = E w + f
        ineq: pair (C_in, c_in), C_in w <= c_in
        eq: pair (C_eq, c_eq), C_eq w = c_eq
    """
    A = np.asarray(A, float)
    B = np.asarray(B, float)
    k, m = A.shape
    kB, n = B.shape
    if k != kB:
        raise ValueError("A and B must have the same number of rows")
    b = np.zeros(k) if bias is None else np.asarray(bias, float).reshape(-1)
    y_min = np.asarray(y_min, float).reshape(-1)
    y_max = np.asarray(y_max, float).reshape(-1)
    Pm = np.eye(m) if P is None else np.asarray(P, float)

    Z = np.zeros
    # inequalities on y only
    C_in = [np.hstack((Z((n, m)), np.eye(n))),
            np.hstack((Z((n, m)), -np.eye(n)))]
    c_in = [y_max, -y_min]
    if G_in is not None:
        G_in = np.asarray(G_in, float)
        C_in.append(np.hstack((Z((G_in.shape[0], m)), G_in)))
        c_in.append(np.asarray(h_in, float).reshape(-1))
    # equalities: A z - B y = b (and G_eq y = h_eq)
    C_eq = [np.hstack((A, -B))]
    c_eq = [b]
    if G_eq is not None:
        G_eq = np.asarray(G_eq, float)
        C_eq.append(np.hstack((Z((G_eq.shape[0], m)), G_eq)))
        c_eq.append(np.asarray(h_eq, float).reshape(-1))
    E = np.hstack((Pm, Z((Pm.shape[0], n))))
    f = np.zeros(Pm.shape[0])
    return ((E, f), (np.vstack(C_in), np.hstack(c_in)),
            (np.vstack(C_eq), np.hstack(c_eq)))


def unified_polytope_dd(A, B, y_min, y_max, P=None, bias=None,
                        G_in=None, h_in=None, G_eq=None, h_eq=None):
    """
    Exact vertices and half-spaces of the unified form (see
    :func:`lifted_polytope`) by vertex enumeration of the lifted polytope with
    the double description method, followed by projection and a convex hull.

    Exact for any output dimension, but the cost grows with the number of
    vertices of the lifted polytope, i.e. with the input dimension: use it for
    small problems or as a reference.

    Returns
    ---------
        x_vert(array): m x n_v vertices
        H(array), d(array): half-space representation H x <= d
    """
    (E, f), (C_in, c_in), (C_eq, c_eq) = lifted_polytope(
        A, B, y_min, y_max, P, bias, G_in, h_in, G_eq, h_eq)
    W = _cdd_vertices(C_in, c_in, C_eq, c_eq)
    V = E @ W + f.reshape(-1, 1)
    if V.shape[0] == 1:
        x_vert = np.array([[V.min(), V.max()]])
    else:
        hull = ConvexHull(V.T)
        x_vert = V[:, hull.vertices]
    H, d = _vertices_to_hspace(x_vert)
    return x_vert, H, d


def _output_bounds(E, f, ineq, eq):
    """Bounding box of {E w + f | C_in w <= c_in, C_eq w = c_eq} (LPs)."""
    from scipy.optimize import linprog
    (C_in, c_in), (C_eq, c_eq) = ineq, eq
    lo, hi = np.zeros(E.shape[0]), np.zeros(E.shape[0])
    for i in range(E.shape[0]):
        for sign in (1.0, -1.0):
            res = linprog(sign * E[i], A_ub=C_in, b_ub=c_in, A_eq=C_eq,
                          b_eq=c_eq, bounds=(None, None), method="highs")
            if res.status != 0:
                raise ValueError("LP failed: " + res.message)
            val = sign * res.fun + f[i]
            if sign > 0:
                lo[i] = val
            else:
                hi[i] = val
    return lo, hi


def unified_polytope_bretl(A, B, y_min, y_max, P=None, bias=None,
                           G_in=None, h_in=None, G_eq=None, h_eq=None,
                           max_iter=1000, size=1e3):
    """
    Exact polygon of the unified form (see :func:`lifted_polytope`) for
    two-dimensional outputs, with the incremental projection method of
    Bretl and Lall (through pypoman). Each iteration solves one LP in the
    lifted space; the number of iterations grows with the number of vertices
    of the output polygon, not with the input dimension.

    Note:
        pypoman's implementation uses absolute tolerances (it stops refining
        an edge when the new triangle has an area below 1e-4, and merges
        output vertices closer than 1e-2). To make the result independent of
        the units, the output is first bounded with four LPs, then centred
        and scaled internally so that its bounding box has side ``size``.

    Returns
    ---------
        x_vert(array): 2 x n_v vertices
        H(array), d(array): half-space representation H x <= d
    """
    pypoman = _import_pypoman()
    proj, ineq, eq = lifted_polytope(A, B, y_min, y_max, P, bias,
                                     G_in, h_in, G_eq, h_eq)
    if proj[0].shape[0] != 2:
        raise ValueError("Bretl-Lall projection needs a 2D output "
                         "(m = 2, or a 2-row projection matrix P)")
    E, f = proj
    lo, hi = _output_bounds(E, f, ineq, eq)
    centre = (lo + hi) / 2
    scale = size / max(np.max(hi - lo), 1e-12)
    V = pypoman.project_polytope((scale * E, scale * (f - centre)), ineq, eq,
                                 method="bretl", max_iter=max_iter,
                                 max_radius=10 * size)
    x_vert = np.array(V).T / scale + centre.reshape(-1, 1)
    x_vert = x_vert[:, ConvexHull(x_vert.T).vertices]  # drop duplicates
    H, d = _vertices_to_hspace(x_vert)
    return x_vert, H, d
