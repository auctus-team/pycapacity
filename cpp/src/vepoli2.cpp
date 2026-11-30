// VEPOLI2 vertex enumeration, C++ port of
// pycapacity.algorithms.vertex_enumeration_vepoli2.
#include "pycapacity_cpp/polycap.hpp"

#include <algorithm>
#include <stdexcept>
#include <vector>

#include "pycapacity_cpp/combinations.hpp"

namespace pycapacity_cpp {

/**
VEPOLI2 vertex enumeration (see polycap.hpp for the problem definition).

Every vertex of the slice {y in box} cap Im(A) lies on an (n-m)-dimensional
face of the box. A face is given by m fixed coordinates (each at its min or
max, 2^m choices) and n-m free ones. Writing y = s + T.alpha, alpha in [0,1],
with s the face corner and T the free box edges, the condition
y - y_bias in Im(A), i.e. V2^T (y - y_bias) = 0 with V2 a basis of the null
space of A^T, gives the (n-m)x(n-m) system Z.alpha = V2^T s with Z = -V2^T T.
Faces sharing the same free coordinates share Z, so Z is inverted once per
combination of fixed coordinates, and a bounding test on Z.alpha discards
faces that cannot contain a vertex before solving.
*/
void vertex_enumeration_vepoli2(Eigen::MatrixXd &x_vert,
                                Eigen::MatrixXd &y_vert,
                                const Eigen::MatrixXd &A,
                                const Eigen::VectorXd &y_min,
                                const Eigen::VectorXd &y_max,
                                const Eigen::VectorXd &y_bias, double tol) {
  const int n = A.rows();
  const int m = A.cols();
  if (m > n || y_min.size() != n || y_max.size() != n ||
      (y_bias.size() != 0 && y_bias.size() != n)) {
    throw std::invalid_argument("vepoli2: A must be (n,m) with n >= m and "
                                "y_min, y_max, y_bias of size n");
  }
  const Eigen::VectorXd bias =
      y_bias.size() ? y_bias : Eigen::VectorXd::Zero(n);
  const Eigen::VectorXd lo = y_min - bias; // shifted limits: y - bias
  const Eigen::VectorXd hi = y_max - bias;
  const Eigen::VectorXd range = y_max - y_min;
  const Eigen::MatrixXd A_inv =
      A.completeOrthogonalDecomposition().pseudoInverse();

  std::vector<Eigen::VectorXd> found;

  if (n == m) {
    // square A: the polytope is the image of the box by A^-1, all 2^n
    // corners are vertices
    for (long p = 0; p < (1L << n); ++p) {
      Eigen::VectorXd y = lo;
      for (int i = 0; i < n; ++i)
        if (p & (1L << i))
          y(i) = hi(i);
      found.push_back(y);
    }
  } else {
    // basis of the null space of A^T
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A.transpose(), Eigen::ComputeFullV);
    const Eigen::MatrixXd V2t = svd.matrixV().rightCols(n - m).transpose();
    const int k = n - m;

    std::vector<std::vector<int>> combinations;
    CombinationRepetition(combinations, n, m);
    std::vector<char> is_fixed(n);
    std::vector<int> free_idx(k);
    Eigen::MatrixXd Z(k, k);
    Eigen::VectorXd s(n), s_v2(k), alpha(k), y(n);

    for (auto const &fixed : combinations) {
      std::fill(is_fixed.begin(), is_fixed.end(), 0);
      for (int f : fixed)
        is_fixed[f] = 1;
      for (int i = 0, j = 0; i < n; ++i)
        if (!is_fixed[i])
          free_idx[j++] = i;

      // Z = -V2^T T, T = free box edges
      for (int j = 0; j < k; ++j)
        Z.col(j) = -V2t.col(free_idx[j]) * range(free_idx[j]);
      // bounds of Z.alpha for alpha in [0,1]
      const Eigen::VectorXd Z_lo = Z.cwiseMin(0.0).rowwise().sum();
      const Eigen::VectorXd Z_hi = Z.cwiseMax(0.0).rowwise().sum();

      bool inverted = false;
      Eigen::MatrixXd Z_inv;
      // the 2^m faces parallel to this combination
      for (long p = 0; p < (1L << m); ++p) {
        s = lo;
        for (int i = 0; i < m; ++i)
          if (p & (1L << i))
            s(fixed[i]) = hi(fixed[i]);
        s_v2.noalias() = V2t * s;
        // cheap rejection: Z.alpha = s_v2 has no solution in [0,1]^k
        if (((s_v2 - Z_lo).array() < -tol).any() ||
            ((s_v2 - Z_hi).array() > tol).any())
          continue;
        if (!inverted) {
          Z_inv = Z.completeOrthogonalDecomposition().pseudoInverse();
          inverted = true;
        }
        alpha.noalias() = Z_inv * s_v2;
        if (((s_v2 - Z * alpha).array().abs() > tol).any())
          continue; // no exact solution (singular Z)
        if ((alpha.array() < -tol).any() || (alpha.array() > 1 + tol).any())
          continue; // intersection outside of the face
        y = s;
        for (int j = 0; j < k; ++j)
          y(free_idx[j]) += range(free_idx[j]) * alpha(j);
        found.push_back(y);
      }
    }
  }

  // unique vertices (rounded to 1e-7, as in pycapacity)
  for (auto &v : found)
    v = (v.array() * 1e7).round() / 1e7;
  std::sort(found.begin(), found.end(),
            [](const Eigen::VectorXd &a, const Eigen::VectorXd &b) {
              return std::lexicographical_compare(a.data(), a.data() + a.size(),
                                                  b.data(), b.data() + b.size());
            });
  found.erase(std::unique(found.begin(), found.end(),
                          [](const Eigen::VectorXd &a, const Eigen::VectorXd &b) {
                            return a == b;
                          }),
              found.end());

  y_vert.resize(n, found.size());
  for (size_t i = 0; i < found.size(); ++i)
    y_vert.col(i) = found[i];
  x_vert = A_inv * y_vert;
}

} // namespace pycapacity_cpp
