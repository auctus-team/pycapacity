"""
Time-optimal motion along a path with the velocity and acceleration polytopes
=============================================================================

A Panda moves its end-effector along a straight line from x_start to x_end,
as fast as its joint torques and velocities allow.

The path is x(s), s in [0, 1]. On a straight line the end-effector
acceleration is  xdd = x'(s) sdd,  and with b = sd^2:  sdd = db/ds / 2.
At each point s_i of the path, the acceleration polytope  H_i xdd <= d_i
(joint torque limits, gravity included) gives linear constraints on b, and
the velocity polytope  Hv_i xd <= dv_i  (joint velocity limits) with
xd = x' sd  gives an upper bound on b. The fastest motion is a linear program:

    max   sum_i b_i
    s.t.  H_i x' (b_{i+1} - b_i) / (2 ds) <= d_i     (acceleration polytope)
          0 <= b_i <= b_max,i                        (velocity polytope)
          b_0 = b_N = 0                              (start and stop at rest)

Both polytopes use the redundancy of the 7 joints freely. The acceleration
polytope neglects the velocity-dependent terms (Coriolis, Jdot qdot); at the
end, the motion is checked with them.

Dependencies:
    pip install pycapacity mujoco robot_descriptions scipy matplotlib
"""
import os

import matplotlib.pyplot as plt
import mujoco
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from robot_descriptions import panda_mj_description
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

from pycapacity.robot import acceleration_polytope, velocity_polytope
from pycapacity.visual import plot_polytope

path = os.path.join(os.path.dirname(panda_mj_description.MJCF_PATH), "panda_nohand.xml")
model = mujoco.MjModel.from_xml_path(path)
data = mujoco.MjData(model)
site = model.site("attachment_site").id
t_max = model.actuator_forcerange[:, 1]
dq_max = np.array([2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61])

# robot meshes for the plot, simplified to be fast: each collision mesh as the convex hull of 60 of its points
robot_meshes = []
for gi in range(model.ngeom):
    if model.geom_type[gi] == mujoco.mjtGeom.mjGEOM_MESH and model.geom_contype[gi]:
        k = model.geom_dataid[gi]
        v = model.mesh_vert[model.mesh_vertadr[k]:model.mesh_vertadr[k] + model.mesh_vertnum[k]]
        v = v[np.linspace(0, len(v) - 1, min(60, len(v))).astype(int)]
        hull = ConvexHull(v)
        f = hull.simplices                             # triangles turned to face outwards (for the shading)
        flip = np.einsum("ij,ij->i", np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), hull.equations[:, :3]) < 0
        f[flip] = f[flip][:, ::-1]
        robot_meshes.append((gi, v, f))

x_start, x_end = np.array([0.5, -0.3, 0.3]), np.array([0.5, 0.3, 0.6])
N = 50
s = np.linspace(0, 1, N + 1)
ds = s[1]
dx = x_end - x_start                                       # x'(s)

# ---- joint path by inverse kinematics, and the acceleration polytope at each point
q = np.array([0, 0, 0, -1.57, 0, 1.57, 0.785])
J = np.zeros((3, model.nv))
qs, polytopes, vel_polytopes, meshes = [], [], [], []
for si in s:
    for _ in range(50):                                    # damped least squares IK
        data.qpos[:] = q
        mujoco.mj_forward(model, data)
        mujoco.mj_jacSite(model, data, J, None, site)
        q = q + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(3), x_start + si * dx - data.site_xpos[site])
    M = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, M)
    polytopes.append(acceleration_polytope(J.copy(), M, t_max, -t_max, t_bias=data.qfrc_bias.copy()))
    vel_polytopes.append(velocity_polytope(J.copy(), dq_max, -dq_max))
    qs.append(q.copy())
    meshes.append(np.concatenate([(data.geom_xpos[gi] + v @ data.geom_xmat[gi].reshape(3, 3).T)[f]   # for the plot
                                  for gi, v, f in robot_meshes]))
qs = np.array(qs)

# ---- LP in b = sd^2
c = -np.ones(N + 1)                                        # maximise sum(b)
A_ub, b_ub = [], []
for i in range(N):
    for h, d in zip(polytopes[i].H, polytopes[i].d.ravel()):
        row = np.zeros(N + 1)
        row[i], row[i + 1] = -h @ dx / (2 * ds), h @ dx / (2 * ds)
        A_ub.append(row)
        b_ub.append(d)
# velocity polytope: Hv x' sd <= dv  ->  sd <= dv / (Hv x')  for the rows with Hv x' > 0
b_max = np.array([np.min(P.d.ravel()[P.H @ dx > 0] / (P.H @ dx)[P.H @ dx > 0]) ** 2 for P in vel_polytopes])
bounds = [(0, bm) for bm in b_max]
bounds[0] = bounds[-1] = (0, 0)
b = linprog(c, np.array(A_ub), np.array(b_ub), bounds=bounds).x

# ---- time along the path
sd = np.sqrt(np.maximum(b, 0))
t = np.r_[0, np.cumsum(2 * ds / (sd[1:] + sd[:-1]))]
sdd = np.r_[np.diff(b) / (2 * ds), 0]
print("motion time: %.3f s" % t[-1])

# ---- check with the velocity terms: smallest r such that some torque |tau| <= r t_max gives
# the end-effector acceleration  x' sdd = J M^-1 (tau - bias(q, qd)) + Jdot qd
Jdot = np.zeros((3, model.nv))
r = []
for i in range(N + 1):
    # a joint velocity within the limits giving the end-effector velocity x' sd (it exists, since
    # x' sd is in the velocity polytope): LP  min r  s.t.  J qd = x' sd,  -r dq_max <= qd <= r dq_max
    data.qpos[:] = qs[i]
    mujoco.mj_forward(model, data)
    mujoco.mj_jacSite(model, data, J, None, site)
    A_ub = np.block([[np.eye(7), -dq_max[:, None]], [-np.eye(7), -dq_max[:, None]]])
    qd = linprog(np.r_[np.zeros(7), 1], A_ub, np.zeros(14), np.hstack([J, np.zeros((3, 1))]), dx * sd[i],
                 bounds=[(None, None)] * 8).x[:7]
    for velocity_terms in (False, True):
        data.qpos[:], data.qvel[:] = qs[i], qd * velocity_terms
        mujoco.mj_forward(model, data)
        mujoco.mj_jacSite(model, data, J, None, site)
        mujoco.mj_jacDot(model, data, Jdot, None, data.site_xpos[site], model.site_bodyid[site])
        M = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, data, M)
        B = J @ np.linalg.inv(M)
        # LP in (tau, r): min r  s.t.  B tau = x' sdd + B bias - Jdot qd,  -r t_max <= tau <= r t_max
        A_eq = np.hstack([B, np.zeros((3, 1))])
        b_eq = dx * sdd[i] + B @ data.qfrc_bias - Jdot @ data.qvel
        A_ub = np.block([[np.eye(7), -t_max[:, None]], [-np.eye(7), -t_max[:, None]]])
        r.append(linprog(np.r_[np.zeros(7), 1], A_ub, np.zeros(14), A_eq, b_eq,
                         bounds=[(None, None)] * 8).x[-1])
r = np.array(r).reshape(-1, 2)
print("torque needed / torque limit, max: %.2f without, %.2f with the velocity terms" % tuple(r.max(axis=0)))

# ---- animation: the robot along the path with its velocity polytope and its velocity (blue arrow),
# drawn at 1 m = 10 m/s, 10 times slower than real time, and the speed and torque profiles
from matplotlib.animation import FuncAnimation

fig = plt.figure(figsize=(11, 5))
ax3d = fig.add_subplot(1, 2, 1, projection="3d")
ax = [fig.add_subplot(2, 2, 2), fig.add_subplot(2, 2, 4)]
ax[0].plot(t, sd * np.linalg.norm(dx))
ax[0].set_ylabel("end-effector speed [m/s]")
ax[1].plot(t, r[:, 0], label="acceleration polytope")
ax[1].plot(t, r[:, 1], label="with Coriolis and Jdot qdot")
ax[1].axhline(1, color="k", linestyle="--")
ax[1].set_ylabel("torque needed / limit")
ax[1].set_xlabel("time [s]")
ax[1].legend()
cursors = [a.axvline(0, color="tab:red") for a in ax]
plt.tight_layout()
fig.subplots_adjust(top=0.9)                          # room for the title of the 3D view

slow_down, fps = 10, 25
frame_times = np.arange(0, t[-1] * slow_down, 1 / fps) / slow_down


def update(time):
    i = min(np.searchsorted(t, time), N)              # path point reached at this time
    ax3d.cla()
    ax3d.plot(*np.array([x_start, x_end]).T, color="tab:gray", linewidth=2, alpha=0.4)
    ax3d.computed_zorder = False                           # draw in this order: the velocity arrow on top
    ax3d.add_collection3d(Poly3DCollection(meshes[i], facecolors="lightgray", shade=True, alpha=0.25))
    x = x_start + s[i] * dx                                # end-effector
    plot_polytope(vel_polytopes[i], plot=ax3d, center=x, scale=0.1, color="tab:blue",
                  alpha=0.2, show_vertices=False)
    ax3d.quiver(*x, *(0.1 * dx * sd[i]), color="tab:blue", linewidth=4)   # velocity, inside the polytope
    ax3d.set(xlim=(-0.1, 0.7), ylim=(-0.4, 0.4), zlim=(0, 0.8))
    ax3d.set_aspect("equal")
    ax3d.set_axis_off()
    ax3d.set_title("t = %.3f s (10x slower)" % time)
    for c in cursors:
        c.set_xdata([time, time])


animation = FuncAnimation(fig, update, frames=frame_times, interval=1000 / fps)
plt.show()
