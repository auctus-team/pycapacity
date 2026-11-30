// Convex hull with the reentrant Qhull C library.
#include "pycapacity_cpp/polycap.hpp"

#include <cstdio>
#include <string>
#include <vector>

extern "C" {
#include "libqhull_r/qhull_ra.h"
}

namespace pycapacity_cpp {

namespace {
// Qhull writes its error messages to this file: the null device, opened once
// (std::tmpfile() on every call cost ~30 us, more than a small hull)
FILE *qhull_errfile() {
#ifdef _WIN32
  static FILE *f = std::fopen("NUL", "w");
#else
  static FILE *f = std::fopen("/dev/null", "w");
#endif
  return f;
}
} // namespace

Hull convex_hull(const Eigen::MatrixXd &X, const char *options) {
  Hull out;
  const int dim = X.rows();
  const int n = X.cols();
  if (dim < 2 || n < dim + 1)
    return out;

  // Qhull may modify its input: give it a copy (point-major, as Eigen's
  // column-major storage of X already is)
  std::vector<coordT> pts(X.data(), X.data() + static_cast<size_t>(dim) * n);
  std::string flags = std::string("qhull ") + options;

  qhT qh_qh;
  qhT *qh = &qh_qh;
  FILE *errfile = qhull_errfile(); // silence Qhull's error messages
  qh_zero(qh, errfile);
  int exitcode = qh_new_qhull(qh, dim, n, pts.data(), False,
                              const_cast<char *>(flags.c_str()), nullptr,
                              errfile);
  if (!exitcode) {
    facetT *facet;
    vertexT *vertex, **vertexp;
    int nf = 0;
    FORALLfacets { ++nf; }
    out.normals.resize(nf, dim);
    out.offsets.resize(nf);
    out.simplices.resize(nf, dim);
    int f = 0;
    FORALLfacets {
      for (int j = 0; j < dim; ++j)
        out.normals(f, j) = facet->normal[j];
      out.offsets(f) = facet->offset;
      int j = 0;
      FOREACHvertex_(facet->vertices) {
        if (j < dim)
          out.simplices(f, j) = qh_pointid(qh, vertex->point);
        ++j;
      }
      for (; j < dim; ++j) // non-simplicial facet without Qt: pad
        out.simplices(f, j) = out.simplices(f, 0);
      ++f;
    }
    out.ok = true;
  }
  qh_freeqhull(qh, !qh_ALL);
  int curlong, totlong;
  qh_memfreeshort(qh, &curlong, &totlong);
  return out;
}

} // namespace pycapacity_cpp
