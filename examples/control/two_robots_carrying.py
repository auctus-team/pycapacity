"""
Two robots carrying a box: heaviest box and load sharing
========================================================

Two Panda robots, facing each other, carry a box between their end-effectors.
Their force capacities are force polytopes H_i f_i <= d_i (joint torque
limits, gravity included).

1. Heaviest box they can carry: a linear program
       max   m
       s.t.  f_1 + f_2 = m g          (g = [0, 0, 9.81])
             H_1 f_1 <= d_1,  H_2 f_2 <= d_2

2. Load sharing for a given box: a QP, both robots push as equally as possible
       min   ||f_1 - f_2||^2
       s.t.  f_1 + f_2 = m (g + a)    (a: acceleration of the box)
             H_1 f_1 <= d_1,  H_2 f_2 <= d_2

The animation carries the box around a horizontal square and solves both problems at every pose.

Dependencies:
    pip install pycapacity mujoco robot_descriptions qpsolvers scipy matplotlib
"""
import os

import matplotlib.pyplot as plt
import mujoco
import numpy as np
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from qpsolvers import solve_qp
from robot_descriptions import panda_mj_description
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

from pycapacity.robot import force_polytope
from pycapacity.visual import plot_polytope

import warnings
warnings.filterwarnings("ignore", module="qpsolvers")   # HiGHS: dense matrices converted to sparse

path = os.path.join(os.path.dirname(panda_mj_description.MJCF_PATH), "panda_nohand.xml")
model = mujoco.MjModel.from_xml_path(path)
data = mujoco.MjData(model)
site = model.site("attachment_site").id
t_max = model.actuator_forcerange[:, 1]
g = np.array([0, 0, 9.81])

# robot 1 at the origin, robot 2 at x = 1.2 m facing it (base rotated by 180 deg)
base1, R1 = np.zeros(3), np.eye(3)
base2, R2 = np.array([1.2, 0, 0]), np.diag([-1, -1, 1])
R_ee = np.diag([-1, 1, -1])                            # end-effector orientation (base frame): z down, fixed

# robot meshes for the plot, simplified to be fast: each collision mesh as the convex hull of 60 of its points
meshes = []
for gi in range(model.ngeom):
    if model.geom_type[gi] == mujoco.mjtGeom.mjGEOM_MESH and model.geom_contype[gi]:
        i = model.geom_dataid[gi]
        v = model.mesh_vert[model.mesh_vertadr[i]:model.mesh_vertadr[i] + model.mesh_vertnum[i]]
        v = v[np.linspace(0, len(v) - 1, min(60, len(v))).astype(int)]
        hull = ConvexHull(v)
        f = hull.simplices                             # triangles turned to face outwards (for the shading)
        flip = np.einsum("ij,ij->i", np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), hull.equations[:, :3]) < 0
        f[flip] = f[flip][:, ::-1]
        meshes.append((gi, v, f))


def force_polytope_at(x_target, base, R):
    """Force polytope (world frame) of a Panda with its base at `base`, rotated by R, and its
    end-effector at x_target (world frame) and pointing down, found by inverse kinematics.
    Also returns the triangles of its meshes in the world frame, for the plot."""
    data.qpos[:] = [0, 0, 0, -1.57, 0, 1.57, 0.785]
    x_local = R.T @ (x_target - base)                  # target in the robot's base frame
    J, Jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    for _ in range(100):                               # damped least squares IK, position and orientation
        mujoco.mj_forward(model, data)
        mujoco.mj_jacSite(model, data, J, Jr, site)
        Rs = data.site_xmat[site].reshape(3, 3)
        e = np.r_[x_local - data.site_xpos[site], 0.5 * np.cross(Rs, R_ee, axis=0).sum(axis=1)]
        J6 = np.r_[J, Jr]
        data.qpos[:] += J6.T @ np.linalg.solve(J6 @ J6.T + 1e-4 * np.eye(6), e)
        data.qpos[:] = np.clip(data.qpos, model.jnt_range[:, 0], model.jnt_range[:, 1])
    mujoco.mj_forward(model, data)
    mujoco.mj_jacSite(model, data, J, None, site)
    P = force_polytope(R @ J, t_max, -t_max, t_bias=data.qfrc_bias)   # Jacobian in the world frame
    P.find_halfplanes()
    triangles = [base + ((data.geom_xpos[gi] + v @ data.geom_xmat[gi].reshape(3, 3).T) @ R.T)[f]   # world frame
                 for gi, v, f in meshes]
    return P, np.concatenate(triangles)


def heaviest_box(P1, P2):
    """LP with variables (f_1, f_2, m)."""
    c = np.r_[np.zeros(6), -1]                                 # maximise m
    A_eq = np.hstack([np.eye(3), np.eye(3), -g[:, None]])      # f_1 + f_2 - m g = 0
    A_ub = np.block([[P1.H, np.zeros((len(P1.H), 4))],
                     [np.zeros((len(P2.H), 3)), P2.H, np.zeros((len(P2.H), 1))]])
    b_ub = np.r_[P1.d.ravel(), P2.d.ravel()]
    return linprog(c, A_ub, b_ub, A_eq, np.zeros(3), bounds=[(None, None)] * 7).x[6]


def share(P1, P2, f_box):
    """QP with variables (f_1, f_2); None if the robots cannot apply f_box together."""
    P = np.block([[np.eye(3), -np.eye(3)], [-np.eye(3), np.eye(3)]]) + 1e-6 * np.eye(6)   # ||f_1 - f_2||^2
    A = np.hstack([np.eye(3), np.eye(3)])                                                  # f_1 + f_2 = f_box
    G = np.block([[P1.H, np.zeros((len(P1.H), 3))], [np.zeros((len(P2.H), 3)), P2.H]])
    h = np.r_[P1.d.ravel(), P2.d.ravel()]
    return solve_qp(P, np.zeros(6), G, h, A, f_box, solver="highs")


# ---- the box between x = 0.4 and 0.6 m: robot 1 is 0.4 m from it, robot 2 0.6 m
P1, _ = force_polytope_at(np.array([0.4, 0.0, 0.4]), base1, R1)
P2, _ = force_polytope_at(np.array([0.6, 0.0, 0.4]), base2, R2)
m_max = heaviest_box(P1, P2)
print("heaviest box: %.1f kg" % m_max)
for mass, a in [(5, [0, 0, 0]), (10, [0, 0, 0]), (10, [2, 0, 0]), (0.9 * m_max, [0, 0, 0])]:
    f = share(P1, P2, mass * (g + a))
    if f is None:
        print("%5.1f kg, acceleration %s m/s^2: not possible" % (mass, a))
    else:
        print("%5.1f kg, acceleration %s m/s^2: robot 1 %s N, robot 2 %s N"
              % (mass, a, np.round(f[:3], 1), np.round(f[3:], 1)))

# ---- animation: a 20 kg box carried slowly around a horizontal square (8 s per lap, accelerations
# neglected). When the box is closer to one robot, that robot is stronger and carries more.
# At every pose: the force polytopes at the end-effectors, their sum P1 + P2 (Minkowski sum: all
# the forces the two robots can apply on the box together) and the forces of the QP (1 m = 1000 N)
mass, period, scale = 20.0, 8.0, 1e-3
corners = np.array([[0.4, -0.2], [0.8, -0.2], [0.8, 0.2], [0.4, 0.2], [0.4, -0.2]])
fig = plt.figure(figsize=(12, 5))
ax = fig.add_subplot(1, 2, 1, projection="3d")
ax_f = fig.add_subplot(1, 2, 2)
history = []


def update(t):
    if t == 0:                                         # new lap: restart the force history
        history.clear()
    k, u = divmod(4 * t / period, 1)                   # edge of the square and position along it
    box = np.r_[corners[int(k)] + u * (corners[int(k) + 1] - corners[int(k)]), 0.4]
    x1, x2 = box - [0.1, 0, 0], box + [0.1, 0, 0]          # the two end-effectors
    P1, robot1 = force_polytope_at(x1, base1, R1)
    P2, robot2 = force_polytope_at(x2, base2, R2)
    f = share(P1, P2, mass * g)
    history.append([t, f[2], f[5]])
    ax.cla()
    ax.computed_zorder = False                         # draw in the order below: the force arrows on top
    ax.plot(*np.c_[corners, 0.4 * np.ones(5)].T, "k--", linewidth=1)
    ax.add_collection3d(Poly3DCollection(robot1, facecolors="lightsteelblue", shade=True, alpha=0.3))
    ax.add_collection3d(Poly3DCollection(robot2, facecolors="navajowhite", shade=True, alpha=0.3))
    ax.plot(*np.array([x1, x2]).T, color="k", linewidth=12, alpha=0.5)
    plot_polytope(P1, plot=ax, center=x1, scale=scale, color="tab:blue", alpha=0.2, show_vertices=False,
                  label="force polytope robot 1")
    plot_polytope(P2, plot=ax, center=x2, scale=scale, color="tab:orange", alpha=0.2, show_vertices=False,
                  label="force polytope robot 2")
    plot_polytope(P1 + P2, plot=ax, center=box, scale=scale, face_color="gray", edge_color="none",
                  alpha=0.1, show_vertices=False, label="sum P1 + P2")
    ax.quiver(*x1, *(scale * f[:3]), color="tab:blue", linewidth=4, label="force of robot 1")
    ax.quiver(*x2, *(scale * f[3:]), color="tab:orange", linewidth=4, label="force of robot 2")
    ax.quiver(*box, *(scale * (f[:3] + f[3:])), color="k", linewidth=2, label="sum (holds the box)")
    ax.legend(loc="lower left", fontsize="small")
    ax.set(xlim=(0, 1.2), ylim=(-0.6, 0.6), zlim=(0, 0.9))
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title("%.0f kg box, heaviest box here: %.1f kg" % (mass, heaviest_box(P1, P2)))
    h = np.array(history)
    ax_f.cla()
    ax_f.plot(h[:, 0], h[:, 1], color="tab:blue", label="robot 1")
    ax_f.plot(h[:, 0], h[:, 2], color="tab:orange", label="robot 2")
    ax_f.set(xlim=(0, period), ylim=(0, mass * 9.81), xlabel="time [s]",
             ylabel="vertical force carried [N]", title="load sharing (QP), the sum is the box weight")
    ax_f.legend()


animation = FuncAnimation(fig, update, frames=np.arange(0, period, 0.2), interval=100)
plt.show()
