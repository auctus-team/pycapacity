// H -> V conversion: intersection of half-spaces H x <= d around a point c
// strictly inside, through the convex hull of the dual points (Qhull).
#include "pycapacity_cpp/polycap.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace pycapacity_cpp {

HtoV halfspace_intersection(const Eigen::MatrixXd &H, const Eigen::VectorXd &d,
                            const Eigen::VectorXd &c) {
  HtoV out;
  const int m = H.rows(), n = H.cols();
  if (n < 2 || m < n + 1 || d.size() != m || c.size() != n)
    return out;
  // dual points p_i = h_i / (d_i - h_i c): the polytope (shifted by c) is
  // {x | p_i . x <= 1}, its vertices are the facets of the hull of the p_i
  Eigen::MatrixXd P(n, m);
  for (int i = 0; i < m; ++i) {
    const double s = d(i) - H.row(i).dot(c);
    if (!(s > 0))
      return out; // c is not strictly inside
    P.col(i) = H.row(i).transpose() / s;
  }
  Hull dual = convex_hull(P, "Qt");
  if (!dual.ok)
    return out;
  // dual facet a . p + b = 0 (b < 0, the origin is inside): vertex c - a / b.
  // The triangles of a non-simplicial dual facet (a vertex where more than
  // n half-spaces meet) share its hyperplane: the same vertex, kept once
  // (hash of the rounded coordinates)
  const int nf = dual.normals.rows();
  Eigen::MatrixXd X(n, nf);
  double scale = 1.0;
  for (int f = 0; f < nf; ++f)
    if (!(dual.offsets(f) < 0))
      return out; // unbounded (the origin is on the dual hull)
  int k = 0;
  std::unordered_map<std::uint64_t, std::vector<int>> seen;
  std::vector<int> vid(nf); // dual facet -> primal vertex
  Eigen::VectorXd x(n);
  for (int f = 0; f < nf; ++f) {
    x = c - dual.normals.row(f).transpose() / dual.offsets(f);
    scale = std::max(scale, x.cwiseAbs().maxCoeff());
  }
  const double q = 1e-10 * scale;
  for (int f = 0; f < nf; ++f) {
    x = c - dual.normals.row(f).transpose() / dual.offsets(f);
    std::uint64_t h = 1469598103934665603ull;
    for (int j = 0; j < n; ++j) {
      const std::int64_t v = std::llround(x(j) / q);
      h = (h ^ static_cast<std::uint64_t>(v)) * 1099511628211ull;
    }
    int found = -1;
    for (int i : seen[h])
      if ((X.col(i) - x).cwiseAbs().maxCoeff() <= q) {
        found = i;
        break;
      }
    if (found < 0) {
      seen[h].push_back(k);
      X.col(k) = x;
      found = k++;
    }
    vid[f] = found;
  }
  X.conservativeResize(n, k);

  if (n <= 3) {
    // faces without a second hull: the facet of half-space i has as
    // vertices the dual facets that contain the dual point i
    std::vector<std::vector<int>> fv(m);
    for (int f = 0; f < nf; ++f)
      for (int j = 0; j < n; ++j) {
        auto &l = fv[dual.simplices(f, j)];
        if (std::find(l.begin(), l.end(), vid[f]) == l.end())
          l.push_back(vid[f]);
      }
    std::vector<Eigen::Vector3i> tri;
    std::vector<Eigen::Vector2i> edges;
    for (int i = 0; i < m; ++i) {
      auto &l = fv[i];
      if (static_cast<int>(l.size()) < n)
        continue; // redundant half-space (or a lower dimensional face)
      if (n == 2) {
        edges.emplace_back(l[0], l[1]);
        continue;
      }
      // order the facet's vertices by angle around their centroid
      Eigen::Vector3d nrm = H.row(i).transpose().normalized();
      Eigen::Vector3d ctr = Eigen::Vector3d::Zero();
      for (int v : l)
        ctr += X.col(v);
      ctr /= l.size();
      Eigen::Vector3d e1 = (X.col(l[0]) - ctr);
      e1 -= nrm * nrm.dot(e1);
      e1.normalize();
      Eigen::Vector3d e2 = nrm.cross(e1);
      std::vector<std::pair<double, int>> ang;
      for (int v : l) {
        Eigen::Vector3d r = X.col(v) - ctr;
        ang.emplace_back(std::atan2(r.dot(e2), r.dot(e1)), v);
      }
      std::sort(ang.begin(), ang.end());
      for (size_t t = 1; t + 1 < ang.size(); ++t)
        tri.emplace_back(ang[0].second, ang[t].second, ang[t + 1].second);
    }
    out.V = X;
    if (n == 2) {
      out.faces.resize(edges.size(), 2);
      for (size_t t = 0; t < edges.size(); ++t)
        out.faces.row(t) = edges[t].transpose();
    } else {
      out.faces.resize(tri.size(), 3);
      for (size_t t = 0; t < tri.size(); ++t)
        out.faces.row(t) = tri[t].transpose();
    }
    out.ok = true;
    return out;
  }

  // the extreme points of the primal hull (near duplicates the rounding
  // missed are not vertices of it), which also gives the faces
  const int nx = k;
  Hull primal = convex_hull(X, "Qt");
  if (!primal.ok)
    return out;
  std::vector<int> remap(nx, -1);
  int nv = 0;
  for (int f = 0; f < primal.simplices.rows(); ++f)
    for (int j = 0; j < n; ++j) {
      int &r = remap[primal.simplices(f, j)];
      if (r < 0)
        r = nv++;
    }
  out.V.resize(n, nv);
  for (int i = 0; i < nx; ++i)
    if (remap[i] >= 0)
      out.V.col(remap[i]) = X.col(i);
  out.faces.resize(primal.simplices.rows(), n);
  for (int f = 0; f < primal.simplices.rows(); ++f)
    for (int j = 0; j < n; ++j)
      out.faces(f, j) = remap[primal.simplices(f, j)];
  out.ok = true;
  return out;
}

} // namespace pycapacity_cpp
