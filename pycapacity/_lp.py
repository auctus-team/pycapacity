"""
Linear programs of the Python implementation (ICHM, Chebyshev ball, muscle forces).

Solved with HiGHS through ``highspy``, or with GLPK through ``cvxopt`` when it is installed
(for small problems, where it is faster). A :class:`LinearProgram` keeps its constraints and only the cost changes
between solves, as in the ICHM (one LP per facet): with HiGHS the model is built once
and every solve starts from the previous optimal basis.

The solver can be chosen with :func:`set_lp_solver` or the environment variable
``PYCAPACITY_LP_SOLVER`` (``auto``, ``glpk`` or ``highs``).
"""
import os

import numpy as np

try:
    import cvxopt
    import cvxopt.glpk
    _HAS_GLPK = True
except ImportError:  # optional dependency
    _HAS_GLPK = False

try:
    import highspy
    _HAS_HIGHS = True
except ImportError:
    _HAS_HIGHS = False

_GLPK_OPTIONS = {'tm_lim': 100000, 'msg_lev': 'GLP_MSG_OFF', 'it_lim': 10000}
_solver = os.environ.get("PYCAPACITY_LP_SOLVER", "auto")


def set_lp_solver(name):
    """
    Select the LP solver of the Python implementation.

    Args:
        name(str): ``"auto"`` (default: GLPK for up to 64 variables if ``cvxopt`` is installed, else HiGHS), ``"glpk"`` or ``"highs"``
    """
    global _solver
    if name not in ("auto", "glpk", "highs"):
        raise ValueError("LP solver must be 'auto', 'glpk' or 'highs'")
    _solver = name
    get_lp_solver()  # check that it is available


# With both solvers installed, "auto" uses GLPK up to this number of variables and HiGHS
# above: GLPK has a smaller cost per call (~50 us vs ~220 us for 20 variables), HiGHS
# scales better (~0.3 ms vs ~3.6 ms for 200 variables), measured on ICHM problems.
_AUTO_GLPK_MAX_VARIABLES = 64


def get_lp_solver(n_variables=None):
    """
    Name of the LP solver used for a problem with ``n_variables`` variables: ``"glpk"`` or ``"highs"``.

    In the ``"auto"`` mode, GLPK is used for problems up to 64 variables when ``cvxopt`` is
    installed, and HiGHS otherwise.
    """
    if _solver == "glpk":
        if not _HAS_GLPK:
            raise ImportError("the GLPK LP solver needs cvxopt: pip install cvxopt")
        return "glpk"
    if _solver == "highs" or not _HAS_GLPK:
        if not _HAS_HIGHS:
            raise ImportError("pycapacity needs an LP solver: pip install highspy (or cvxopt)")
        return "highs"
    # auto, GLPK available
    if _HAS_HIGHS and n_variables is not None and n_variables > _AUTO_GLPK_MAX_VARIABLES:
        return "highs"
    return "glpk"


class LinearProgram:
    """
    ``min c^T x  s.t.  G x <= h,  A x = b`` for a fixed set of constraints and
    changing costs ``c``.

    Args:
        G, h: inequality constraints (``h`` of size ``G.shape[0]``)
        A, b: equality constraints, optional
    """

    def __init__(self, G, h, A=None, b=None):
        G = np.atleast_2d(np.asarray(G, dtype=float))
        h = np.asarray(h, dtype=float).reshape(-1)
        if A is not None:
            A = np.atleast_2d(np.asarray(A, dtype=float))
            b = np.asarray(b, dtype=float).reshape(-1)
        self.n = G.shape[1]
        self.solver = get_lp_solver(self.n)
        if self.solver == "glpk":
            self._G, self._h = cvxopt.matrix(G), cvxopt.matrix(h)
            self._A = cvxopt.matrix(A) if A is not None else None
            self._b = cvxopt.matrix(b) if A is not None else None
        else:
            self._init_highs(G, h, A, b)

    def _init_highs(self, G, h, A, b):
        inf = highspy.kHighsInf
        n = self.n
        lower, upper = np.full(n, -inf), np.full(n, inf)
        # rows with a single nonzero are variable bounds
        nnz = np.count_nonzero(G, axis=1)
        single = nnz == 1
        for i in np.where(single)[0]:
            j = int(np.flatnonzero(G[i])[0])
            v = h[i] / G[i, j]
            if G[i, j] > 0:
                upper[j] = min(upper[j], v)
            else:
                lower[j] = max(lower[j], v)
        rows = [G[~single & (nnz > 0)]]
        row_lo = [np.full(rows[0].shape[0], -inf)]
        row_up = [h[~single & (nnz > 0)]]
        if A is not None:
            rows.append(A)
            row_lo.append(b)
            row_up.append(b)
        R = np.vstack(rows)
        self._highs = highspy.Highs()
        self._highs.silent()
        self._highs.setOptionValue("presolve", "off")
        self._highs.addVars(n, lower, upper)
        if R.shape[0] > 0:
            starts, index, value = [], [], []
            for r in R:
                starts.append(len(index))
                nz = np.flatnonzero(r)
                index.extend(nz.tolist())
                value.extend(r[nz].tolist())
            self._highs.addRows(R.shape[0], np.concatenate(row_lo), np.concatenate(row_up), len(index),
                                np.array(starts, dtype=np.int32), np.array(index, dtype=np.int32),
                                np.array(value, dtype=float))
        self._cols = np.arange(n, dtype=np.int32)

    def solve(self, c):
        """
        Minimise ``c^T x``.

        Returns:
            x(array): optimal solution of shape ``(n, 1)``, or ``None`` if the LP has no optimal solution
        """
        c = np.asarray(c, dtype=float).reshape(-1)
        if self.solver == "glpk":
            res = cvxopt.glpk.lp(c=cvxopt.matrix(c), G=self._G, h=self._h, A=self._A, b=self._b,
                                 options=_GLPK_OPTIONS)
            return None if res[1] is None else np.array(res[1])
        self._highs.changeColsCost(self.n, self._cols, c)
        self._highs.run()
        if self._highs.getModelStatus() != highspy.HighsModelStatus.kOptimal:
            return None
        return np.array(self._highs.getSolution().col_value).reshape(-1, 1)
