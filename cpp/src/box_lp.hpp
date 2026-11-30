// Small dense bounded-variable primal simplex for the ICHM linear programs
//     max c^T y   s.t.  lo <= y <= hi,  E y = e,  G y <= g
// with few rows (E and G together). Only the cost changes between solves,
// so each solve starts from the previous optimal basis (still primal
// feasible): typically a handful of pivots. Infeasibility is detected once,
// by the phase 1 in the constructor.
#pragma once

#include <Eigen/Dense>
#include <vector>

namespace pycapacity_cpp {

class BoxLp {
public:
  BoxLp(const Eigen::MatrixXd &E, const Eigen::VectorXd &e,
        const Eigen::MatrixXd &G, const Eigen::VectorXd &g,
        const Eigen::VectorXd &lo, const Eigen::VectorXd &hi);

  bool feasible() const { return feasible_; }
  /** optimal y (size L), or false on failure (numerical trouble). */
  bool solve(const Eigen::VectorXd &c, Eigen::VectorXd &y);

private:
  enum Status { Basic, AtLower, AtUpper };
  bool simplex(const Eigen::VectorXd &cost, int max_pivots);
  void refactor();
  void batch_flip(const Eigen::VectorXd &cost);

  int L_, R_, N_;           // y variables, rows, all variables
  Eigen::MatrixXd A_;       // R x N: [E 0 | G I] plus artificial columns
  Eigen::VectorXd b_, lb_, ub_, x_;
  std::vector<int> basis_;  // R basic variable indices
  std::vector<Status> st_;
  Eigen::MatrixXd Binv_;
  double scale_ = 1;
  int since_refactor_ = 1 << 30; // pivots since the last LU refactorisation
  bool feasible_ = false;
};

} // namespace pycapacity_cpp
