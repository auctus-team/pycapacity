# Minimal: robot A moves towards a target but stays out of the space robot B can reach within 0.2 s
import numpy as np
from qpsolvers import solve_qp
from pycapacity.robot import velocity_polytope

np.random.seed(0)
dt, horizon, margin = 0.02, 0.2, 0.05

# robot B: everything its end-effector can reach within the horizon,  x_b + horizon * V,  as H x <= d
J_b, x_b, dq_max_b = np.random.randn(3, 6), np.array([1.0, 0.0, 0.5]), np.ones(6)
V = velocity_polytope(J_b, dq_max_b, -dq_max_b)
V.find_halfplanes()
n = np.linalg.norm(V.H, axis=1)
H, d = V.H / n[:, None], (horizon * V.d.ravel() + V.H @ x_b) / n     # normalised rows

# robot A: end-effector x_a, Jacobian J_a, wants to go to x_target
J_a, x_a, x_target, dq_max_a = np.random.randn(3, 7), np.array([0.3, 0.0, 0.5]), np.array([1.0, 0.0, 0.5]), np.ones(7)

# being outside one face is enough to be outside the polytope: take the face A is the most outside of
k = np.argmax(H @ x_a - d)
# QP in dq:  min ||J_a dq - v||^2   s.t.   h_k (x_a + J_a dq dt) >= d_k + margin,   |dq| <= dq_max
v = 5 * (x_target - x_a)
dq = solve_qp(J_a.T @ J_a + 1e-6 * np.eye(7), -J_a.T @ v,
              -dt * H[k:k+1] @ J_a, np.array([H[k] @ x_a - d[k] - margin]),
              lb=-dq_max_a, ub=dq_max_a, solver="proxqp")
print("next position", (x_a + J_a @ dq * dt).round(3), "outside B's reach:", np.any(H @ (x_a + J_a @ dq * dt) > d))
