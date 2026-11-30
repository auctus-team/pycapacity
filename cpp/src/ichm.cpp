// Iterative convex hull method, C++ port of
// pycapacity.algorithms.iterative_convex_hull_method.
//
// Differences from the Python version (results are the same polytope):
//  - the LPs are solved with HiGHS; the model is built once and only the
//    objective changes, so every LP is warm-started from the previous basis;
//  - the hull is recomputed with Qhull at each iteration (instead of being
//    updated incrementally);
//  - the returned vertices are the vertices of the final hull (the Python
//    version returns every point found, including non-extreme ones).
#include "pycapacity_cpp/polycap.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

#include "box_lp.hpp"
#ifdef PYCAPACITY_CPP_HAVE_HIGHS
#include "Highs.h"
#endif

namespace pycapacity_cpp {

namespace {

// largest number of constraint rows for the dense simplex (O(R^2) per pivot)
constexpr int kMaxDenseRows = 200;

// LP  max c^T y  s.t.  y_min <= y <= y_max, equality rows, inequality rows.
// solver: 0 = auto (dense warm-started simplex, HiGHS if it fails or if
// there are many rows), 1 = dense simplex only, 2 = HiGHS only
class Lp {
public:
  Lp(const Eigen::MatrixXd &Eq, const Eigen::VectorXd &eq,
     const Eigen::MatrixXd &Gi, const Eigen::VectorXd &gi,
     const Eigen::VectorXd &y_min, const Eigen::VectorXd &y_max, int solver)
      : Eq_(Eq), eq_(eq), Gi_(Gi), gi_(gi), lo_(y_min), hi_(y_max),
        solver_(solver) {
    if (solver_ != 2 && (solver_ == 1 || Eq.rows() + Gi.rows() <= kMaxDenseRows))
      box_.emplace(Eq, eq, Gi, gi, y_min, y_max);
  }

  std::optional<Eigen::VectorXd> solve(const Eigen::VectorXd &cost) {
    const auto t0 = std::chrono::steady_clock::now();
    struct Tic {
      std::chrono::steady_clock::time_point t0;
      double &acc;
      ~Tic() {
        acc += std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - t0)
                   .count();
      }
    } tic{t0, ms};
    ++count;
    if (box_ && box_->feasible()) {
      Eigen::VectorXd y;
      if (box_->solve(cost, y))
        return y;
    }
    if (solver_ == 1)
      return std::nullopt;
#ifdef PYCAPACITY_CPP_HAVE_HIGHS
    ++n_fallback;
    return highs_solve(cost);
#else
    if (solver_ == 2)
      throw std::runtime_error("pycapacity_cpp was built without HiGHS");
    return std::nullopt;
#endif
  }

  int count = 0;
  int n_fallback = 0; // solves done by HiGHS
  double ms = 0;

private:
#ifdef PYCAPACITY_CPP_HAVE_HIGHS
  std::optional<Eigen::VectorXd> highs_solve(const Eigen::VectorXd &cost) {
    const int L = lo_.size();
    if (!highs_) {
      const double inf = std::numeric_limits<double>::infinity();
      const int R = Eq_.rows() + Gi_.rows();
      HighsLp lp;
      lp.num_col_ = L;
      lp.num_row_ = R;
      lp.sense_ = ObjSense::kMaximize;
      lp.col_cost_.assign(L, 0.0);
      lp.col_lower_.assign(lo_.data(), lo_.data() + L);
      lp.col_upper_.assign(hi_.data(), hi_.data() + L);
      for (int i = 0; i < Eq_.rows(); ++i) {
        lp.row_lower_.push_back(eq_(i));
        lp.row_upper_.push_back(eq_(i));
      }
      for (int i = 0; i < Gi_.rows(); ++i) {
        lp.row_lower_.push_back(-inf);
        lp.row_upper_.push_back(gi_(i));
      }
      auto &a = lp.a_matrix_;
      a.format_ = MatrixFormat::kColwise;
      a.num_col_ = L;
      a.num_row_ = R;
      a.start_.assign(1, 0);
      for (int j = 0; j < L; ++j) {
        for (int i = 0; i < R; ++i) {
          const double v = i < Eq_.rows() ? Eq_(i, j) : Gi_(i - Eq_.rows(), j);
          if (v != 0.0) {
            a.index_.push_back(i);
            a.value_.push_back(v);
          }
        }
        a.start_.push_back(static_cast<HighsInt>(a.index_.size()));
      }
      highs_ = std::make_unique<Highs>();
      highs_->setOptionValue("output_flag", false);
      highs_->setOptionValue("presolve", "off"); // keep the basis
      highs_->setOptionValue("threads", 1);
      highs_->passModel(lp);
    }
    highs_->changeColsCost(0, L - 1, cost.data());
    highs_->run();
    if (highs_->getModelStatus() != HighsModelStatus::kOptimal)
      return std::nullopt;
    const auto &v = highs_->getSolution().col_value;
    return Eigen::Map<const Eigen::VectorXd>(v.data(), L);
  }
  std::unique_ptr<Highs> highs_;
#endif

  Eigen::MatrixXd Eq_;
  Eigen::VectorXd eq_;
  Eigen::MatrixXd Gi_;
  Eigen::VectorXd gi_, lo_, hi_;
  int solver_;
  std::optional<BoxLp> box_;
};

std::vector<long long> facet_key(const Eigen::RowVectorXd &normal,
                                 double offset, double scale) {
  std::vector<long long> k(normal.size() + 1);
  for (int i = 0; i < normal.size(); ++i)
    k[i] = std::llround(normal(i) * 1e8);
  k.back() = std::llround(offset / scale * 1e8);
  return k;
}

Hull timed_hull(const Eigen::MatrixXd &X, double &ms) {
  const auto t0 = std::chrono::steady_clock::now();
  Hull h = convex_hull(X, "Qt");
  if (!h.ok)
    h = convex_hull(X, "QJ");
  ms += std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0)
            .count();
  return h;
}

} // namespace

IchmResult iterative_convex_hull_method(
    const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
    const Eigen::VectorXd &y_min, const Eigen::VectorXd &y_max, double tol,
    const Eigen::MatrixXd &P, const Eigen::VectorXd &bias_in,
    const Eigen::MatrixXd &G_in, const Eigen::VectorXd &h_in,
    const Eigen::MatrixXd &G_eq, const Eigen::VectorXd &h_eq, int max_iter,
    int lp_solver) {
  const int k = A.rows(), m = A.cols(), L = B.cols();
  if (B.rows() != k)
    throw std::invalid_argument("ichm: A and B must have the same rows");
  if (m > k || k > L)
    throw std::invalid_argument("ichm: dimensions must satisfy "
                                "B.cols() >= rows >= A.cols()");
  if (y_min.size() != L || y_max.size() != L)
    throw std::invalid_argument("ichm: y_min, y_max must have B.cols() "
                                "entries");
  if (((y_max - y_min).array() < 0).any())
    throw std::invalid_argument("ichm: y_min > y_max");
  if (G_in.size() && (G_in.cols() != L || G_in.rows() != h_in.size()))
    throw std::invalid_argument("ichm: G_in/h_in dimensions");
  if (G_eq.size() && (G_eq.cols() != L || G_eq.rows() != h_eq.size()))
    throw std::invalid_argument("ichm: G_eq/h_eq dimensions");
  if (P.size() && P.cols() != m)
    throw std::invalid_argument("ichm: P must have A.cols() columns");
  const Eigen::VectorXd bias =
      bias_in.size() ? bias_in : Eigen::VectorXd::Zero(k);
  if (bias.size() != k)
    throw std::invalid_argument("ichm: bias must have A.rows() entries");

  // x = M y + x_bias on the set where B y - bias is in Im(A)
  Eigen::JacobiSVD<Eigen::MatrixXd> svdA(A.transpose(),
                                         Eigen::ComputeFullU |
                                             Eigen::ComputeFullV);
  const Eigen::MatrixXd A_pinv =
      A.completeOrthogonalDecomposition().pseudoInverse();
  Eigen::MatrixXd M = A_pinv * B;
  Eigen::VectorXd x_bias = -A_pinv * bias;
  // initial search directions: left singular vectors of A^T
  Eigen::MatrixXd U = svdA.matrixU();
  if (k == m && A.isIdentity()) {
    Eigen::JacobiSVD<Eigen::MatrixXd> svdB(B, Eigen::ComputeFullU);
    U = svdB.matrixU();
  }
  if (m == 1)
    U = Eigen::MatrixXd::Ones(1, 1);
  if (P.size()) {
    M = P * M;
    x_bias = P * x_bias;
    U = P * U;
  }
  const int dim = M.rows();

  // equality rows V2^T B y = V2^T bias and G_eq y = h_eq; G_in y <= h_in
  const int n_v2 = k - m;
  Eigen::MatrixXd Eq(n_v2 + G_eq.rows(), L);
  Eigen::VectorXd eq(n_v2 + G_eq.rows());
  if (n_v2 > 0) {
    const Eigen::MatrixXd V2t = svdA.matrixV().rightCols(n_v2).transpose();
    Eq.topRows(n_v2) = V2t * B;
    eq.head(n_v2) = V2t * bias;
  }
  if (G_eq.size()) {
    Eq.bottomRows(G_eq.rows()) = G_eq;
    eq.tail(G_eq.rows()) = h_eq;
  }
  const Eigen::MatrixXd Gi = G_in.size() ? G_in : Eigen::MatrixXd(0, L);
  const Eigen::VectorXd gi = G_in.size() ? h_in : Eigen::VectorXd(0);
  Lp lp(Eq, eq, Gi, gi, y_min, y_max, lp_solver);

  IchmResult res;
  std::vector<Eigen::VectorXd> Y;
  auto add = [&](const std::optional<Eigen::VectorXd> &y) {
    if (y)
      Y.push_back(*y);
  };
  for (int i = 0; i < U.cols(); ++i) {
    const Eigen::VectorXd c = M.transpose() * U.col(i);
    add(lp.solve(c));
    add(lp.solve(-c));
  }
  auto points = [&]() {
    Eigen::MatrixXd Ym(L, Y.size());
    for (size_t i = 0; i < Y.size(); ++i)
      Ym.col(i) = Y[i];
    return Ym;
  };

  if (Y.empty()) { // infeasible
    res.n_lp = lp.count;
    return res;
  }

  if (dim == 1) {
    const Eigen::MatrixXd Ym = points();
    const Eigen::RowVectorXd x = (M * Ym).row(0).array() + x_bias(0);
    Eigen::Index imin, imax;
    const double xmin = x.minCoeff(&imin), xmax = x.maxCoeff(&imax);
    res.x_vert.resize(1, 2);
    res.x_vert << xmin, xmax;
    res.y_vert.resize(L, 2);
    res.y_vert.col(0) = Ym.col(imin);
    res.y_vert.col(1) = Ym.col(imax);
    res.H.resize(2, 1);
    res.H << 1, -1;
    res.d.resize(2);
    res.d << xmax, -xmin;
    res.faces.resize(0, 1);
    res.n_lp = lp.count;
    res.n_lp_fallback = lp.n_fallback;
    res.converged = true;
    return res;
  }

  std::set<std::vector<long long>> final_facets;
  double max_delta = std::numeric_limits<double>::infinity();
  Hull hull;
  bool hull_current = false;
  // facet distances below the precision of the LP solutions cannot be
  // reduced further: the effective tolerance is never below 1e-8 x size
  double tol_eff = tol;
  while (max_delta > tol_eff && lp.count <= max_iter) {
    const Eigen::MatrixXd X = (M * points()).colwise() + x_bias;
    hull = timed_hull(X, res.t_hull_ms);
    if (!hull.ok)
      break; // degenerate (e.g. flat) set
    hull_current = true;
    const Eigen::VectorXd centre = X.rowwise().mean();
    const double scale = std::max(1.0, X.cwiseAbs().maxCoeff());
    tol_eff = std::max(tol, 1e-8 * scale);

    std::vector<Eigen::VectorXd> Y_new;
    max_delta = 0;
    // solve the facet LPs in an order where consecutive normals are close,
    // so that each LP starts near its optimum (warm start)
    std::vector<int> order(hull.normals.rows());
    {
      const int nf = order.size();
      std::vector<double> key1(nf), key2(nf, 0.0);
      const int bands = std::max(1, static_cast<int>(std::sqrt(nf / 2.0)));
      for (int f = 0; f < nf; ++f) {
        const auto nr = hull.normals.row(f);
        const double phi = std::atan2(nr(1), nr(0));
        if (dim == 2) {
          key1[f] = phi;
        } else { // latitude band of the last coordinate, then longitude
          const double z = std::max(-1.0, std::min(1.0, nr(dim - 1)));
          const int band = std::min(
              bands - 1, static_cast<int>((z + 1.0) / 2.0 * bands));
          key1[f] = band;
          key2[f] = band % 2 ? -phi : phi; // boustrophedon
        }
      }
      for (int f = 0; f < nf; ++f)
        order[f] = f;
      std::sort(order.begin(), order.end(), [&](int a, int b) {
        return key1[a] < key1[b] || (key1[a] == key1[b] && key2[a] < key2[b]);
      });
    }
    // as in the Python version, max_iter is checked between sweeps only
    for (int f : order) {
      auto key = facet_key(hull.normals.row(f), hull.offsets(f), scale);
      if (final_facets.count(key))
        continue;
      Eigen::VectorXd normal = hull.normals.row(f).transpose();
      const Eigen::VectorXd x0 = X.col(hull.simplices(f, 0));
      if (normal.dot(x0 - centre) < 0)
        normal = -normal;
      auto y = lp.solve(M.transpose() * normal);
      if (!y) {
        final_facets.insert(key);
        continue;
      }
      const double delta =
          std::abs(normal.dot(M * (*y) + x_bias) - normal.dot(x0));
      if (delta > tol_eff)
        Y_new.push_back(*y);
      else
        final_facets.insert(key);
      max_delta = std::max(max_delta, delta);
    }
    if (!Y_new.empty()) {
      Y.insert(Y.end(), Y_new.begin(), Y_new.end());
      hull_current = false;
    } else if (max_delta > tol_eff) {
      break; // stuck: no progress possible at this precision
    }
  }

  const Eigen::MatrixXd Ym = points();
  const Eigen::MatrixXd X = (M * Ym).colwise() + x_bias;
  if (!hull_current)
    hull = timed_hull(X, res.t_hull_ms);
  res.n_lp = lp.count;
  res.t_lp_ms = lp.ms;
  res.n_lp_fallback = lp.n_fallback;
  res.max_delta = max_delta;
  res.converged = max_delta <= tol_eff;
  if (!hull.ok) { // return the points found
    res.x_vert = X;
    res.y_vert = Ym;
    return res;
  }
  // keep only the points that are hull vertices, re-index the faces
  std::vector<int> remap(X.cols(), -1);
  std::vector<int> used;
  for (int f = 0; f < hull.simplices.rows(); ++f)
    for (int j = 0; j < hull.simplices.cols(); ++j) {
      const int p = hull.simplices(f, j);
      if (remap[p] < 0) {
        remap[p] = used.size();
        used.push_back(p);
      }
    }
  res.x_vert.resize(dim, used.size());
  res.y_vert.resize(L, used.size());
  for (size_t i = 0; i < used.size(); ++i) {
    res.x_vert.col(i) = X.col(used[i]);
    res.y_vert.col(i) = Ym.col(used[i]);
  }
  res.faces.resize(hull.simplices.rows(), hull.simplices.cols());
  for (int f = 0; f < hull.simplices.rows(); ++f)
    for (int j = 0; j < hull.simplices.cols(); ++j)
      res.faces(f, j) = remap[hull.simplices(f, j)];
  res.H = hull.normals;
  res.d = -hull.offsets;
  return res;
}

} // namespace pycapacity_cpp
