// Hyper-plane shifting method. Ported from polytope_cpp (A. Skuric and
// N. Torres, 2022), with preallocated storage and a hashed duplicate check
// (the original grew H row by row and compared each normal with all previous
// rows, which is quadratic in the number of facets).
#include "pycapacity_cpp/polycap.hpp"

#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <vector>

#include "pycapacity_cpp/combinations.hpp"

namespace pycapacity_cpp {

namespace {
struct VecHash {
  size_t operator()(const std::vector<long long> &v) const {
    size_t h = 0;
    for (auto x : v)
      h ^= std::hash<long long>()(x) + 0x9e3779b97f4a7c15ULL + (h << 6) +
           (h >> 2);
    return h;
  }
};
} // namespace

void hyper_plane_shift_method(Eigen::MatrixXd &H, Eigen::VectorXd &d,
                              const Eigen::MatrixXd &A,
                              const Eigen::VectorXd &y_min,
                              const Eigen::VectorXd &y_max, double tol) {
  const int m = A.rows();
  const int n = A.cols();
  if (y_min.size() != n || y_max.size() != n)
    throw std::invalid_argument("hpsm: y_min and y_max must have A.cols() "
                                "entries");
  if (m < 2 || n < m)
    throw std::invalid_argument("hpsm: A must be (m, n) with n >= m >= 2");

  // as in the Python version, the bounds may be given in either order
  const Eigen::VectorXd lo = y_min.cwiseMin(y_max);
  const Eigen::VectorXd hi = y_min.cwiseMax(y_max);

  std::vector<std::vector<int>> combinations;
  CombinationRepetition(combinations, n, m - 1);

  H.resize(2 * combinations.size(), m);
  d.resize(2 * combinations.size());
  int rows = 0;

  // normals already used, rounded; c and -c describe the same pair of facets
  std::unordered_set<std::vector<long long>, VecHash> seen;
  std::vector<long long> key(m);
  const double scale = 1.0 / std::max(tol, 1e-12);

  Eigen::MatrixXd W(m, m - 1);
  for (auto const &comb : combinations) {
    for (int i = 0; i < m - 1; ++i)
      W.col(i) = A.col(comb[i]);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(W, Eigen::ComputeFullU);
    const Eigen::VectorXd &s = svd.singularValues();
    if (s(s.size() - 1) <= tol * std::max(1.0, s(0)))
      continue; // rank deficient: no unique normal
    // normal: orthogonal to the m-1 columns (last left singular vector)
    Eigen::VectorXd c = svd.matrixU().col(m - 1);
    // canonical sign so that c and -c give the same key
    int k0 = 0;
    while (k0 < m && std::abs(c(k0)) < 1e-12)
      ++k0;
    if (k0 < m && c(k0) < 0)
      c = -c;
    for (int i = 0; i < m; ++i)
      key[i] = std::llround(c(i) * scale);
    if (!seen.insert(key).second)
      continue;

    const Eigen::VectorXd I = A.transpose() * c;
    double d_pos = 0, d_neg = 0; // max of c.x and max of -c.x
    for (int i = 0; i < n; ++i) {
      if (I(i) > 0) {
        d_pos += I(i) * hi(i);
        d_neg -= I(i) * lo(i);
      } else {
        d_pos += I(i) * lo(i);
        d_neg -= I(i) * hi(i);
      }
    }
    H.row(rows) = c.transpose();
    d(rows++) = d_pos;
    H.row(rows) = -c.transpose();
    d(rows++) = d_neg;
  }
  H.conservativeResize(rows, m);
  d.conservativeResize(rows);
}

} // namespace pycapacity_cpp
