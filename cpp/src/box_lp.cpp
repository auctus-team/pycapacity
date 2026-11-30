#include "box_lp.hpp"
#include "pycapacity_cpp/polycap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace pycapacity_cpp {

namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr int kRefactorEvery = 50;
}

BoxLp::BoxLp(const Eigen::MatrixXd &E, const Eigen::VectorXd &e,
             const Eigen::MatrixXd &G, const Eigen::VectorXd &g,
             const Eigen::VectorXd &lo, const Eigen::VectorXd &hi) {
  L_ = lo.size();
  const int re = E.rows(), rg = G.rows();
  R_ = re + rg;
  N_ = L_ + rg + R_; // y, slacks of G, artificials
  A_ = Eigen::MatrixXd::Zero(R_, N_);
  b_.resize(R_);
  if (re) {
    A_.block(0, 0, re, L_) = E;
    b_.head(re) = e;
  }
  if (rg) {
    A_.block(re, 0, rg, L_) = G;
    A_.block(re, L_, rg, rg).setIdentity();
    b_.tail(rg) = g;
  }
  lb_ = Eigen::VectorXd::Zero(N_);
  ub_ = Eigen::VectorXd::Constant(N_, kInf);
  lb_.head(L_) = lo;
  ub_.head(L_) = hi;
  scale_ = std::max({1.0, lo.cwiseAbs().maxCoeff(), hi.cwiseAbs().maxCoeff(),
                     R_ ? b_.cwiseAbs().maxCoeff() : 0.0});

  // start: y at its lower bound, slacks at 0, artificials take the residual
  x_ = lb_;
  st_.assign(N_, AtLower);
  const Eigen::VectorXd r = b_ - A_.leftCols(L_ + rg) * x_.head(L_ + rg);
  basis_.resize(R_);
  for (int i = 0; i < R_; ++i) {
    const int a = L_ + rg + i;
    A_(i, a) = r(i) >= 0 ? 1.0 : -1.0;
    x_(a) = std::abs(r(i));
    basis_[i] = a;
    st_[a] = Basic;
  }
  // phase 1: max -sum(artificials)
  Eigen::VectorXd c1 = Eigen::VectorXd::Zero(N_);
  c1.tail(R_).setConstant(-1.0);
  if (!simplex(c1, 50 * (N_ + R_) + 100))
    return;
  if (x_.tail(R_).sum() > 1e-8 * scale_)
    return; // infeasible
  // artificials are fixed at 0 from now on
  for (int i = 0; i < R_; ++i) {
    const int a = L_ + rg + i;
    ub_(a) = 0.0;
    if (st_[a] != Basic) {
      x_(a) = 0.0;
      st_[a] = AtLower;
    }
  }
  feasible_ = true;
}

void BoxLp::refactor() {
  if (!R_)
    return;
  Eigen::MatrixXd B(R_, R_);
  for (int i = 0; i < R_; ++i)
    B.col(i) = A_.col(basis_[i]);
  Binv_ = B.partialPivLu().inverse();
  since_refactor_ = 0;
  // recompute the basic values from the nonbasic ones (limits drift)
  Eigen::VectorXd rhs = b_;
  for (int j = 0; j < N_; ++j)
    if (st_[j] != Basic && x_(j) != 0.0)
      rhs -= A_.col(j) * x_(j);
  const Eigen::VectorXd xb = Binv_ * rhs;
  for (int i = 0; i < R_; ++i)
    x_(basis_[i]) = xb(i);
}

bool BoxLp::simplex(const Eigen::VectorXd &cost, int max_pivots) {
  const double dtol = 1e-10 * std::max(1.0, cost.cwiseAbs().maxCoeff());
  const double ptol = 1e-11 * scale_;
  int degenerate = 0;
  if (since_refactor_ >= kRefactorEvery)
    refactor();
  for (int it = 0; it < max_pivots; ++it) {
    // reduced costs
    Eigen::VectorXd pi(R_);
    for (int i = 0; i < R_; ++i)
      pi(i) = cost(basis_[i]);
    if (R_)
      pi = Binv_.transpose() * pi;
    const bool bland = degenerate > 20;
    int q = -1, dir = 0;
    double best = 0;
    for (int j = 0; j < N_; ++j) {
      if (st_[j] == Basic || ub_(j) <= lb_(j))
        continue;
      const double d = cost(j) - (R_ ? pi.dot(A_.col(j)) : 0.0);
      int dj = 0;
      if (st_[j] == AtLower && d > dtol)
        dj = 1;
      else if (st_[j] == AtUpper && d < -dtol)
        dj = -1;
      if (!dj)
        continue;
      if (bland) {
        q = j;
        dir = dj;
        break;
      }
      if (std::abs(d) > best) {
        best = std::abs(d);
        q = j;
        dir = dj;
      }
    }
    if (q < 0)
      return true; // optimal

    // ratio test: x_q moves by dir * t, basic x_B moves by -dir * t * w
    Eigen::VectorXd w = R_ ? Eigen::VectorXd(Binv_ * A_.col(q))
                           : Eigen::VectorXd();
    double t = ub_(q) - lb_(q); // bound flip
    int leave = -1;
    double leave_piv = 0;
    for (int i = 0; i < R_; ++i) {
      const double dx = -dir * w(i);
      const int v = basis_[i];
      double ti;
      if (dx < -1e-12)
        ti = (x_(v) - lb_(v)) / (-dx);
      else if (dx > 1e-12 && ub_(v) < kInf)
        ti = (ub_(v) - x_(v)) / dx;
      else
        continue;
      ti = std::max(ti, 0.0);
      // smallest step; among ties, the largest pivot (numerically safest)
      if (ti < t - ptol || (ti <= t + ptol && std::abs(dx) > leave_piv)) {
        t = std::min(t, ti);
        leave = i;
        leave_piv = std::abs(dx);
      }
    }
    if (!std::isfinite(t))
      return false; // unbounded (cannot happen with a finite box)
    degenerate = t <= ptol ? degenerate + 1 : 0;

    x_(q) += dir * t;
    for (int i = 0; i < R_; ++i)
      x_(basis_[i]) -= dir * t * w(i);
    if (leave < 0) { // bound flip
      st_[q] = dir > 0 ? AtUpper : AtLower;
      x_(q) = dir > 0 ? ub_(q) : lb_(q);
      continue;
    }
    const int v = basis_[leave];
    const double dx = -dir * w(leave);
    st_[v] = dx < 0 ? AtLower : AtUpper;
    x_(v) = dx < 0 ? lb_(v) : ub_(v);
    basis_[leave] = q;
    st_[q] = Basic;
    // rank-1 (eta) update of the basis inverse, LU from scratch now and then
    if (++since_refactor_ >= kRefactorEvery) {
      refactor();
    } else {
      const double wp = w(leave);
      Binv_.row(leave) /= wp;
      for (int i = 0; i < R_; ++i)
        if (i != leave && w(i) != 0.0)
          Binv_.row(i) -= w(i) * Binv_.row(leave);
    }
  }
  return false; // pivot limit
}

// Move every nonbasic variable whose reduced cost has the wrong sign to its
// other bound at once, if the basic variables stay within their bounds (a
// new cost often differs from the previous one in many variables; doing the
// flips one by one costs one pricing pass each).
void BoxLp::batch_flip(const Eigen::VectorXd &cost) {
  if (since_refactor_ >= kRefactorEvery)
    refactor();
  Eigen::VectorXd pi(R_);
  for (int i = 0; i < R_; ++i)
    pi(i) = cost(basis_[i]);
  if (R_)
    pi = Binv_.transpose() * pi;
  const double dtol = 1e-10 * std::max(1.0, cost.cwiseAbs().maxCoeff());
  std::vector<int> flip;
  Eigen::VectorXd delta = Eigen::VectorXd::Zero(R_); // change of A_N x_N
  for (int j = 0; j < N_; ++j) {
    if (st_[j] == Basic || !(ub_(j) < kInf) || ub_(j) <= lb_(j))
      continue;
    const double d = cost(j) - (R_ ? pi.dot(A_.col(j)) : 0.0);
    if ((st_[j] == AtLower && d > dtol) || (st_[j] == AtUpper && d < -dtol)) {
      flip.push_back(j);
      const double step = st_[j] == AtLower ? ub_(j) - lb_(j) : lb_(j) - ub_(j);
      if (R_)
        delta += A_.col(j) * step;
    }
  }
  if (flip.empty())
    return;
  Eigen::VectorXd xb_new(R_);
  if (R_) {
    for (int i = 0; i < R_; ++i)
      xb_new(i) = x_(basis_[i]);
    xb_new -= Binv_ * delta;
    const double ptol = 1e-11 * scale_;
    for (int i = 0; i < R_; ++i) {
      const int v = basis_[i];
      if (xb_new(i) < lb_(v) - ptol || xb_new(i) > ub_(v) + ptol)
        return; // would leave the feasible region: pivot normally
    }
  }
  for (int j : flip) {
    st_[j] = st_[j] == AtLower ? AtUpper : AtLower;
    x_(j) = st_[j] == AtLower ? lb_(j) : ub_(j);
  }
  for (int i = 0; i < R_; ++i)
    x_(basis_[i]) = xb_new(i);
}

bool BoxLp::solve(const Eigen::VectorXd &c, Eigen::VectorXd &y) {
  if (!feasible_)
    return false;
  Eigen::VectorXd cost = Eigen::VectorXd::Zero(N_);
  cost.head(L_) = c;
  batch_flip(cost);
  if (!simplex(cost, 50 * (N_ + R_) + 100))
    return false;
  y = x_.head(L_);
  // safety: feasibility of the returned point
  if (((y - lb_.head(L_)).array() < -1e-9 * scale_).any() ||
      ((y - ub_.head(L_)).array() > 1e-9 * scale_).any())
    return false;
  if (R_) {
    const Eigen::VectorXd r = A_.leftCols(N_ - R_) * x_.head(N_ - R_) - b_;
    if (r.cwiseAbs().maxCoeff() > 1e-8 * scale_)
      return false;
  }
  return true;
}

bool bound_variables(Eigen::VectorXd &lo, Eigen::VectorXd &hi,
                     const Eigen::MatrixXd &G, const Eigen::VectorXd &g,
                     const Eigen::MatrixXd &E, const Eigen::VectorXd &e,
                     const Eigen::VectorXd &lo0, const Eigen::VectorXd &hi0,
                     double big) {
  const int n = lo0.size();
  const Eigen::VectorXd l = lo0.cwiseMax(-big), h = hi0.cwiseMin(big);
  BoxLp lp(E.size() ? E : Eigen::MatrixXd(0, n),
           E.size() ? e : Eigen::VectorXd(0), G.size() ? G : Eigen::MatrixXd(0, n),
           G.size() ? g : Eigen::VectorXd(0), l, h);
  if (!lp.feasible())
    return false;
  lo = lo0;
  hi = hi0;
  Eigen::VectorXd c = Eigen::VectorXd::Zero(n), y;
  for (int j = 0; j < n; ++j) {
    for (int s = -1; s <= 1; s += 2) {
      if ((s < 0 && std::isfinite(lo0(j))) || (s > 0 && std::isfinite(hi0(j))))
        continue;
      c(j) = s; // maximise x_j (s = 1) or -x_j (s = -1)
      if (!lp.solve(c, y))
        return false;
      c(j) = 0;
      if (std::abs(y(j)) >= 0.5 * big)
        return false; // reaches the artificial box: unbounded
      (s > 0 ? hi : lo)(j) = y(j);
    }
  }
  return true;
}

} // namespace pycapacity_cpp
