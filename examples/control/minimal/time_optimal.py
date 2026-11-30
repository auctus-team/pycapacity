# Minimal: fastest motion along a straight line with the acceleration and velocity polytopes (LP in b = sd^2)
import numpy as np
from scipy.optimize import linprog
from pycapacity.robot import acceleration_polytope, velocity_polytope

np.random.seed(0)
# one robot posture for the whole path, to keep it short (in the example: one per point of the path)
J = np.random.randn(3, 7)
M = np.eye(7) + 0.1 * np.ones((7, 7))                  # mass matrix
t_max, dq_max = np.full(7, 10.0), np.ones(7)
A = acceleration_polytope(J, M, t_max, -t_max)          # H xdd <= d
V = velocity_polytope(J, dq_max, -dq_max)
V.find_halfplanes()                                     # Hv xd <= dv

dx = np.array([0.0, 0.5, 0.3])                          # path x(s) = x0 + s dx, s in [0, 1]
N = 50
ds = 1 / N
# on the path  xdd = dx sdd = dx (b_{i+1} - b_i) / (2 ds),   xd = dx sd
A_ub, b_ub = [], []
for i in range(N):
    for h, d in zip(A.H, A.d.ravel()):
        row = np.zeros(N + 1)
        row[i], row[i + 1] = -h @ dx / (2 * ds), h @ dx / (2 * ds)
        A_ub.append(row)
        b_ub.append(d)
up = V.H @ dx > 0
b_max = np.min(V.d.ravel()[up] / (V.H @ dx)[up]) ** 2   # velocity polytope:  sd <= dv / (Hv dx)
bounds = [(0, 0)] + [(0, b_max)] * (N - 1) + [(0, 0)]  # start and stop at rest
b = linprog(-np.ones(N + 1), np.array(A_ub), np.array(b_ub), bounds=bounds).x

sd = np.sqrt(np.maximum(b, 0))
print("motion time: %.3f s" % np.sum(2 * ds / (sd[1:] + sd[:-1])))
