# Minimal: a human and a robot hold a box; the robot helps as little as possible
import numpy as np
from qpsolvers import solve_qp
from pycapacity.robot import force_polytope

np.random.seed(0)
# two force polytopes  H f <= d  (here two random arms; in the example: pycapacity.human.force_polytope for the human)
P_h = force_polytope(np.random.randn(3, 7), np.full(7, 20.0), -np.full(7, 20.0))
P_r = force_polytope(np.random.randn(3, 7), np.full(7, 50.0), -np.full(7, 50.0))
P_h.find_halfplanes()
P_r.find_halfplanes()

f_box = np.array([0, 0, 3 * 9.81])                     # a 3 kg box
# QP in (f_h, f_r):  min ||f_r||^2   s.t.   f_h + f_r = f_box,   H_h f_h <= d_h,   H_r f_r <= d_r
P = np.diag([1e-6] * 3 + [1.0] * 3)
A = np.hstack([np.eye(3), np.eye(3)])
G = np.block([[P_h.H, np.zeros((len(P_h.H), 3))], [np.zeros((len(P_r.H), 3)), P_r.H]])
h = np.r_[P_h.d.ravel(), P_r.d.ravel()]
f = solve_qp(P, np.zeros(6), G, h, A, f_box, solver="proxqp")
print("human", f[:3].round(1), "N, robot", f[3:].round(1), "N")
