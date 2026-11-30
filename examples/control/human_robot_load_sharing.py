"""
Human-robot collaboration: share the load between a human and a robot
=====================================================================

A human and a Panda robot lift a box together. The human should not exceed
30% of their maximal muscle forces (comfort), the robot its joint torques.
We want the robot to help as little as possible: the human does what they
can comfortably do, the robot the rest.

Both capacities are force polytopes in the H-representation  H f <= d,
which go directly into a QP:

    min   ||f_r||^2
    s.t.  f_h + f_r = f_box          (together they hold the box)
          H_h f_h <= d_h             (human force polytope, 30% muscle forces)
          H_r f_r <= d_r             (robot force polytope)

The animation moves the box up and down: the human's capacity changes with
the posture of the arm, and the robot's help with it.

Dependencies:
    pip install pycapacity mujoco robot_descriptions qpsolvers matplotlib
    conda install -c conda-forge biorbd
    git clone https://gitlab.inria.fr/auctus-team/components/modelisation/humanmodels/pyomeca_models.git
"""
import os

import biorbd
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from qpsolvers import solve_qp
from robot_descriptions import panda_mj_description
from scipy.spatial import ConvexHull

from pycapacity.human import force_polytope as human_force_polytope
from pycapacity.robot import force_polytope as robot_force_polytope
from pycapacity.visual import plot_polytope

import warnings
warnings.filterwarnings("ignore", module="qpsolvers")   # HiGHS: dense matrices converted to sparse

# ---- human: MOBL-ARMS arm model (biorbd), placed 0.35 m higher, force at the hand
human = biorbd.Model("pyomeca_models/MOBL_ARMS_fixed_33.bioMod")
F_max = np.array([human.muscle(i).characteristics().forceIsoMax() for i in range(human.nbMuscles())])
human_pos = np.array([0, 0, 0.35])
q_low = np.array([0.0, 0.602, -1.256, 2.198, 0.0, 0.0, 0.0])    # hand 0.40 m in front, box low
q_high = np.array([0.0, 1.740, -1.256, 1.467, 0.0, 0.0, 0.0])   # box 0.30 m higher


def human_at(q):
    """Force polytope at the hand (30% of the maximal muscle forces, gravity included),
    hand position and bone meshes of the human in posture q."""
    human.updateMuscles(q, True)
    J = human.markersJacobian(q, False, False)[-1].to_array()           # hand Jacobian
    N = -human.musclesLengthJacobian(q).to_array().T                     # moment arms
    g = human.InverseDynamics(q, np.zeros(7), np.zeros(7)).to_array()     # gravity torques
    P = human_force_polytope(J, N, np.zeros_like(F_max), 0.3 * F_max, 1.0, torque_bias=-g)
    points, faces = human.meshPoints(q), human.meshFaces()
    bones = [np.array([p.to_array() for p in points[i]])[np.array([f.faceAsDouble().to_array() for f in faces[i]]).astype(int)]
             for i in range(len(points)) if len(points[i])]
    return P, human_pos + human.markers(q)[-1].to_array(), human_pos + np.concatenate(bones)


# ---- robot: Panda (MuJoCo) on the floor facing the human (base rotated by 180 deg)
path = os.path.join(os.path.dirname(panda_mj_description.MJCF_PATH), "panda_nohand.xml")
model = mujoco.MjModel.from_xml_path(path)
data = mujoco.MjData(model)
site = model.site("attachment_site").id
t_max = model.actuator_forcerange[:, 1]
base, R = np.array([1.0, 0.06, 0.0]), np.diag([-1, -1, 1])
data.qpos[:] = [0.0, 0.212, 0.0, -1.201, 0.0, 1.414, 0.785]
mujoco.mj_forward(model, data)
R_ee = data.site_xmat[site].reshape(3, 3).copy()                     # end-effector orientation, kept fixed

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


def robot_at(x_target):
    """Force polytope (world frame) of the robot with its end-effector at x_target (inverse
    kinematics, orientation kept fixed), and its meshes."""
    x_local = R.T @ (x_target - base)                  # target in the robot's base frame
    J, Jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    for _ in range(100):                               # damped least squares IK, from the previous posture
        mujoco.mj_forward(model, data)
        mujoco.mj_jacSite(model, data, J, Jr, site)
        Rs = data.site_xmat[site].reshape(3, 3)
        e = np.r_[x_local - data.site_xpos[site], 0.5 * np.cross(Rs, R_ee, axis=0).sum(axis=1)]
        J6 = np.r_[J, Jr]
        data.qpos[:] += J6.T @ np.linalg.solve(J6 @ J6.T + 1e-4 * np.eye(6), e)
        data.qpos[:] = np.clip(data.qpos, model.jnt_range[:, 0], model.jnt_range[:, 1])
    mujoco.mj_forward(model, data)
    mujoco.mj_jacSite(model, data, J, None, site)
    P = robot_force_polytope(R @ J, t_max, -t_max, t_bias=data.qfrc_bias)   # Jacobian in the world frame
    P.find_halfplanes()                                                     # H_r, d_r from the vertices
    triangles = [base + ((data.geom_xpos[gi] + v @ data.geom_xmat[gi].reshape(3, 3).T) @ R.T)[f]
                 for gi, v, f in meshes]
    return P, np.concatenate(triangles)


def share(P_h, P_r, f_box):
    """QP with variables (f_h, f_r): the robot helps as little as possible. None if too heavy."""
    P = np.diag([1e-6] * 3 + [1.0] * 3)                                     # min ||f_r||^2
    A = np.hstack([np.eye(3), np.eye(3)])                                   # f_h + f_r = f_box
    G = np.block([[P_h.H, np.zeros((len(P_h.H), 3))], [np.zeros((len(P_r.H), 3)), P_r.H]])
    h = np.r_[P_h.d.ravel(), P_r.d.ravel()]
    return solve_qp(P, np.zeros(6), G, h, A, f_box, solver="highs")


# ---- boxes of different masses, in the middle of the motion
P_h, x_hand, _ = human_at((q_low + q_high) / 2)
P_r, _ = robot_at(x_hand)
print("box mass | human force [N]          | robot force [N]")
for mass in [1, 2, 5, 10, 20, 50]:
    f = share(P_h, P_r, np.array([0, 0, mass * 9.81]))
    if f is None:
        print("%5d kg  | too heavy for the two together" % mass)
    else:
        print("%5d kg  | %-24s | %s" % (mass, np.round(f[:3], 1), np.round(f[3:], 1)))

# ---- animation: a 15 kg box lifted by 0.30 m and lowered again, 4 s per cycle; at every
# posture the force polytopes and the forces at the hand (1 m = 1000 N), and the forces over time
mass, period, scale = 15.0, 4.0, 1e-3
fig = plt.figure(figsize=(12, 5))
ax = fig.add_subplot(1, 2, 1, projection="3d")
ax_f = fig.add_subplot(1, 2, 2)
history = []


def update(t):
    if t == 0:                                         # new cycle: restart the force history
        history.clear()
    q = q_low + 0.5 * (1 - np.cos(2 * np.pi * t / period)) * (q_high - q_low)
    P_h, x_hand, bones = human_at(q)
    P_r, robot = robot_at(x_hand)
    f = share(P_h, P_r, np.array([0, 0, mass * 9.81]))
    history.append([t, f[2], f[5]])
    ax.cla()
    ax.computed_zorder = False                         # draw in the order below: the force arrows on top
    ax.add_collection3d(Poly3DCollection(bones, facecolors="wheat", shade=True))
    ax.add_collection3d(Poly3DCollection(robot, facecolors="lightgray", shade=True, alpha=0.3))
    plot_polytope(P_h, plot=ax, center=x_hand, scale=scale, color="tab:blue", alpha=0.3, show_vertices=False,
                  label="human force polytope (30% muscle forces)")
    plot_polytope(P_r, plot=ax, center=x_hand, scale=scale, color="tab:orange", alpha=0.1, show_vertices=False,
                  label="robot force polytope")
    ax.quiver(*x_hand, *(scale * f[:3]), color="tab:blue", linewidth=4, label="human force")
    ax.quiver(*x_hand, *(scale * f[3:]), color="tab:orange", linewidth=4, label="robot force")
    ax.set(xlim=(-0.3, 1.1), ylim=(-0.5, 0.5), zlim=(0, 1.0))
    ax.view_init(elev=15, azim=-105)
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.legend(loc="lower left", fontsize="small")
    ax.set_title("%.0f kg box: human %.0f N, robot %.0f N" % (mass, np.linalg.norm(f[:3]), np.linalg.norm(f[3:])))
    h = np.array(history)
    ax_f.cla()
    ax_f.plot(h[:, 0], h[:, 1], color="tab:blue", label="human")
    ax_f.plot(h[:, 0], h[:, 2], color="tab:orange", label="robot")
    ax_f.set(xlim=(0, period), ylim=(0, mass * 9.81), xlabel="time [s]",
             ylabel="vertical force carried [N]", title="load sharing (QP), the sum is the box weight")
    ax_f.legend()


animation = FuncAnimation(fig, update, frames=np.arange(0, period, 0.1), interval=100)
plt.show()
