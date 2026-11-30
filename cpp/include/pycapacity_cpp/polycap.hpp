// pycapacity_cpp: compiled implementations of the polytope algorithms of
// pycapacity (HPSM, VEPOLI2, ICHM). Same problem definitions and conventions
// as pycapacity.algorithms.
#pragma once

#include <Eigen/Dense>

namespace pycapacity_cpp {

/**
Hyper-plane shifting method (Gouttefarde and Krut, 2010).

Half-space representation H x <= d of the zonotope
    P = {x | x = A y,  y_min <= y <= y_max},   A of shape (m, n), n >= m >= 2.

@param H, d   output, one pair of parallel facets per independent set of m-1
              columns of A (rows c and -c are stored consecutively)
@param tol    a group of m-1 columns is used if its rank is m-1 (singular
              values above tol * largest) and its normal is new (up to tol)
*/
void hyper_plane_shift_method(Eigen::MatrixXd &H, Eigen::VectorXd &d,
                              const Eigen::MatrixXd &A,
                              const Eigen::VectorXd &y_min,
                              const Eigen::VectorXd &y_max,
                              double tol = 1e-12);

/**
VEPOLI2 vertex enumeration (Skuric, Padois and Daney, ICRA 2021).

Vertices of P = {x | A x = y - y_bias,  y_min <= y <= y_max},
A of shape (n, m), n >= m, full column rank.

@param x_vert  output (m, k) vertices
@param y_vert  output (n, k) values y - y_bias = A x of each vertex
@param y_bias  bias (n), or an empty vector
*/
void vertex_enumeration_vepoli2(Eigen::MatrixXd &x_vert,
                                Eigen::MatrixXd &y_vert,
                                const Eigen::MatrixXd &A,
                                const Eigen::VectorXd &y_min,
                                const Eigen::VectorXd &y_max,
                                const Eigen::VectorXd &y_bias,
                                double tol = 1e-7);

/** Result of the iterative convex hull method. */
struct IchmResult {
  Eigen::MatrixXd x_vert; // (dim, k) vertices of the final hull
  Eigen::MatrixXd y_vert; // (L, k) inputs producing each vertex
  Eigen::MatrixXd H;      // (f, dim) facet normals, H x <= d
  Eigen::VectorXd d;      // (f)
  Eigen::MatrixXi faces;  // (f, dim) vertex indices (into x_vert) per facet
  int n_lp = 0;           // number of linear programs solved
  double max_delta = 0;   // largest facet-to-polytope distance at the end
  bool converged = false; // max_delta <= tol
  int n_lp_fallback = 0;  // LPs that were solved by HiGHS
  double t_lp_ms = 0;     // time spent in the LP solver
  double t_hull_ms = 0;   // time spent in Qhull
};

/**
Iterative convex hull method (Skuric, Padois, Rezzoug and Daney, RA-L 2022).

    P_x = {x | x = P z,  A z = B y - bias,  G_in y <= h_in,  G_eq y = h_eq,
                                             y_min <= y <= y_max}

(the projection P, bias and extra constraints are optional: pass empty
matrices/vectors). Inner approximation whose facets are within tol of the
true polytope (tol below 1e-8 x the size of the polytope, the precision of
the LP solutions, is raised to that value). The linear programs (only their cost
changes) are solved by a small dense bounded-variable simplex warm-started
from the previous basis, with HiGHS as fallback (lp_solver: 0 auto, 1 dense
simplex only, 2 HiGHS only). Qhull computes the convex hulls.

Bias convention: identical to pycapacity.algorithms.iterative_convex_hull_method.
*/
IchmResult iterative_convex_hull_method(
    const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
    const Eigen::VectorXd &y_min, const Eigen::VectorXd &y_max, double tol,
    const Eigen::MatrixXd &P, const Eigen::VectorXd &bias,
    const Eigen::MatrixXd &G_in, const Eigen::VectorXd &h_in,
    const Eigen::MatrixXd &G_eq, const Eigen::VectorXd &h_eq,
    int max_iter = 1000, int lp_solver = 0);

/**
Bounds lo <= x <= hi of every variable over {G x <= g, E x = e,
lo0 <= x <= hi0}, where the given bounds lo0/hi0 may be infinite (replaced by
+-big). Returns false if the set is empty or a bound reaches +-big
(unbounded), or on numerical failure.
*/
bool bound_variables(Eigen::VectorXd &lo, Eigen::VectorXd &hi,
                     const Eigen::MatrixXd &G, const Eigen::VectorXd &g,
                     const Eigen::MatrixXd &E, const Eigen::VectorXd &e,
                     const Eigen::VectorXd &lo0, const Eigen::VectorXd &hi0,
                     double big);

/** Convex hull of the columns of X (dim, N) with Qhull. */
struct Hull {
  Eigen::MatrixXd normals; // (f, dim), outward, unit
  Eigen::VectorXd offsets; // (f), normal . x + offset = 0 on the facet
  Eigen::MatrixXi simplices; // (f, dim) point indices (columns of X)
  bool ok = false;
};
Hull convex_hull(const Eigen::MatrixXd &X, const char *options = "Qt");

/** Vertices of {x | H x <= d} given a point c strictly inside (dim >= 2),
 * each vertex once, and the triangulated faces (indices into V's columns).
 * ok = false if c is not strictly inside or the set is unbounded. */
struct HtoV {
  Eigen::MatrixXd V;     // (dim, nv)
  Eigen::MatrixXi faces; // (nfaces, dim)
  bool ok = false;
};
HtoV halfspace_intersection(const Eigen::MatrixXd &H, const Eigen::VectorXd &d,
                            const Eigen::VectorXd &c);

} // namespace pycapacity_cpp
