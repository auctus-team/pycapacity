// pybind11 bindings: pycapacity_cpp._core
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "pycapacity_cpp/polycap.hpp"

namespace py = pybind11;
using namespace pycapacity_cpp;

PYBIND11_MODULE(_core, m) {
  m.doc() = "Compiled polytope algorithms for pycapacity (HPSM, VEPOLI2, "
            "ICHM). Use through pycapacity_cpp or pycapacity.algorithms.";

  m.def(
      "hyper_plane_shift_method",
      [](const Eigen::MatrixXd &A, const Eigen::VectorXd &y_min,
         const Eigen::VectorXd &y_max, double tol) {
        Eigen::MatrixXd H;
        Eigen::VectorXd d;
        {
          py::gil_scoped_release release;
          hyper_plane_shift_method(H, d, A, y_min, y_max, tol);
        }
        return py::make_tuple(H, d);
      },
      py::arg("A"), py::arg("y_min"), py::arg("y_max"),
      py::arg("tol") = 1e-12);

  m.def(
      "vertex_enumeration_vepoli2",
      [](const Eigen::MatrixXd &A, const Eigen::VectorXd &y_min,
         const Eigen::VectorXd &y_max, const Eigen::VectorXd &y_bias,
         double tol) {
        Eigen::MatrixXd X, Y;
        {
          py::gil_scoped_release release;
          vertex_enumeration_vepoli2(X, Y, A, y_min, y_max, y_bias, tol);
        }
        return py::make_tuple(X, Y);
      },
      py::arg("A"), py::arg("y_min"), py::arg("y_max"),
      py::arg("y_bias") = Eigen::VectorXd(), py::arg("tol") = 1e-7);

  py::class_<IchmResult>(m, "IchmResult")
      .def_readonly("x_vert", &IchmResult::x_vert)
      .def_readonly("y_vert", &IchmResult::y_vert)
      .def_readonly("H", &IchmResult::H)
      .def_readonly("d", &IchmResult::d)
      .def_readonly("faces", &IchmResult::faces)
      .def_readonly("n_lp", &IchmResult::n_lp)
      .def_readonly("max_delta", &IchmResult::max_delta)
      .def_readonly("converged", &IchmResult::converged)
      .def_readonly("n_lp_fallback", &IchmResult::n_lp_fallback)
      .def_readonly("t_lp_ms", &IchmResult::t_lp_ms)
      .def_readonly("t_hull_ms", &IchmResult::t_hull_ms);

  m.def(
      "iterative_convex_hull_method",
      [](const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
         const Eigen::VectorXd &y_min, const Eigen::VectorXd &y_max,
         double tol, const Eigen::MatrixXd &P, const Eigen::VectorXd &bias,
         const Eigen::MatrixXd &G_in, const Eigen::VectorXd &h_in,
         const Eigen::MatrixXd &G_eq, const Eigen::VectorXd &h_eq,
         int max_iter, int lp_solver) {
        py::gil_scoped_release release;
        return iterative_convex_hull_method(A, B, y_min, y_max, tol, P, bias,
                                            G_in, h_in, G_eq, h_eq, max_iter,
                                            lp_solver);
      },
      py::arg("A"), py::arg("B"), py::arg("y_min"), py::arg("y_max"),
      py::arg("tol"), py::arg("P") = Eigen::MatrixXd(),
      py::arg("bias") = Eigen::VectorXd(), py::arg("G_in") = Eigen::MatrixXd(),
      py::arg("h_in") = Eigen::VectorXd(), py::arg("G_eq") = Eigen::MatrixXd(),
      py::arg("h_eq") = Eigen::VectorXd(), py::arg("max_iter") = 1000,
      py::arg("lp_solver") = 0);

  m.def(
      "convex_hull",
      [](const Eigen::MatrixXd &X, const std::string &options) {
        Hull h = convex_hull(X, options.c_str());
        return py::make_tuple(h.ok, h.normals, h.offsets, h.simplices);
      },
      py::arg("X"), py::arg("options") = "Qt");

  m.def(
      "halfspace_intersection",
      [](const Eigen::MatrixXd &H, const Eigen::VectorXd &d,
         const Eigen::VectorXd &c) {
        HtoV r;
        {
          py::gil_scoped_release release;
          r = halfspace_intersection(H, d, c);
        }
        return py::make_tuple(r.ok, r.V, r.faces);
      },
      py::arg("H"), py::arg("d"), py::arg("c"));

  m.def(
      "bound_variables",
      [](const Eigen::MatrixXd &G, const Eigen::VectorXd &g,
         const Eigen::MatrixXd &E, const Eigen::VectorXd &e,
         const Eigen::VectorXd &lo0, const Eigen::VectorXd &hi0, double big) {
        Eigen::VectorXd lo, hi;
        bool ok;
        {
          py::gil_scoped_release release;
          ok = bound_variables(lo, hi, G, g, E, e, lo0, hi0, big);
        }
        return py::make_tuple(ok, lo, hi);
      },
      py::arg("G"), py::arg("g"), py::arg("E"), py::arg("e"), py::arg("lo0"),
      py::arg("hi0"), py::arg("big"));

#ifdef PYCAPACITY_CPP_HAVE_HIGHS
  m.attr("has_highs") = true;
#else
  m.attr("has_highs") = false;
#endif
}
