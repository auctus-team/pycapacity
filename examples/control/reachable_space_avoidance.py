"""
Two robots sharing a workspace: stay out of the other robot's 200 ms reach
==========================================================================

Robot A holds its end-effector at a point. Robot B is moved with sliders
(or, with --headless, reaches towards A and back).

Every control step:
1. the reachable space of B's end-effector within 200 ms is computed with
   ``pycapacity.robot.reachable_space_nonlinear`` (ray shooting), as H x <= d;
2. A's joint velocities come from a QP that holds A's point, with the z axis
   down, and keeps A outside one face h^T x <= b of B's reachable space:

       min   ||J dq - v||^2 + ||Jo dq - wo||^2 + w s^2
       s.t.  h^T (x + J dq dt) >= b + margin - s,  joint limits,  s >= 0

Dependencies:
    pip install pycapacity mujoco robot_descriptions "qpsolvers[proxqp]"
"""
import os
import sys
import time

import mujoco
import numpy as np
from qpsolvers import solve_qp
from robot_descriptions import panda_mj_description

from pycapacity.robot import reachable_space_nonlinear
from pycapacity.visual import mj_makeTriangle

HORIZON = 0.2     # [s] reach horizon of robot B
MARGIN = 0.05     # [m]
DT = 0.02         # [s] control step
DQ_MAX = np.array([2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61])
X_A = np.array([0.45, 0.15, 0.45])     # A's point
X_B = np.array([0.80, 0.15, 0.40])     # B's start


def build_scene():
    """Two Pandas facing each other, 1 m apart (A: no prefix, B: prefix "b_")."""
    path = os.path.join(os.path.dirname(panda_mj_description.MJCF_PATH), "panda_nohand.xml")
    world = mujoco.MjSpec.from_file(path)
    world.worldbody.add_light(pos=[0.5, 0, 3], dir=[0, 0, -1])
    world.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.1])
    frame = world.worldbody.add_frame(pos=[1, 0, 0], quat=[0, 0, 0, 1])
    frame.attach_body(mujoco.MjSpec.from_file(path).body("link0"), "b_", "")
    return world.compile()


class Robot:
    def __init__(self, model, prefix, first_dof):
        self.model = model
        self.idx = np.arange(first_dof, first_dof + 7)
        self.site = model.site(prefix + "attachment_site").id
        self.q_min, self.q_max = model.jnt_range[self.idx].T
        self.fk = mujoco.MjData(model)     # scratch data for the ray shooting

    def x(self, data):
        return data.site_xpos[self.site].copy()

    def jacobians(self, data):
        """Position Jacobian J, and Jo, wo turning the z axis down (rotation about z free)."""
        jp, jr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        mujoco.mj_jacSite(self.model, data, jp, jr, self.site)
        z = data.site_xmat[self.site].reshape(3, 3)[:, 2]
        S = np.eye(3) - np.outer(z, z)
        return jp[:, self.idx], S @ jr[:, self.idx], S @ (5 * np.cross(z, [0, 0, -1]))

    def move(self, data, dq):
        dq = dq * min(1.0, np.min(DQ_MAX / np.maximum(np.abs(dq), 1e-9)))
        data.qpos[self.idx] = np.clip(data.qpos[self.idx] + dq * DT, self.q_min, self.q_max)

    def reachable_space(self, data):
        self.fk.qpos[:] = data.qpos

        def forward(q):
            self.fk.qpos[self.idx] = q
            mujoco.mj_kinematics(self.model, self.fk)
            return self.x(self.fk)

        def jacobian(q):
            forward(q)
            mujoco.mj_comPos(self.model, self.fk)
            return self.jacobians(self.fk)[0]

        P = reachable_space_nonlinear(forward, data.qpos[self.idx], HORIZON, self.q_max, self.q_min,
                                      DQ_MAX, -DQ_MAX, jacobian_func=jacobian,
                                      options={"n_samples": 100, "n_steps": 5, "calculate_faces": True})
        P.find_halfplanes()
        return P


def go_to(robot, data, x_target):
    """Robot B: end-effector towards x_target, z axis down (damped least squares)."""
    J, Jo, wo = robot.jacobians(data)
    J6, v6 = np.r_[J, Jo], np.r_[5 * (x_target - robot.x(data)), wo]
    robot.move(data, J6.T @ np.linalg.solve(J6 @ J6.T + 1e-2 * np.eye(6), v6))


def avoid(robot, data, P):
    """Robot A: QP holding X_A, z axis down, outside B's reachable space P."""
    q, x = data.qpos[robot.idx], robot.x(data)
    J, Jo, wo = robot.jacobians(data)
    n = np.linalg.norm(P.H, axis=1)
    H, d = P.H / n[:, None], P.d.ravel() / n
    # the face: among those A is outside of, the one on whose outer side X_A is the most
    out = np.flatnonzero(H @ x > d)
    k = out[np.argmax(H[out] @ X_A - d[out])] if len(out) else np.argmax(H @ x - d)
    # variables (dq, s)
    Pm = np.diag([1e-4] * 7 + [1e6])
    Pm[:7, :7] += J.T @ J + Jo.T @ Jo
    qv = np.r_[-J.T @ (10 * (X_A - x)) - Jo.T @ wo, 0]
    G = np.r_[-DT * H[k] @ J, -1][None, :]
    h = np.array([H[k] @ x - d[k] - MARGIN])
    lb = np.r_[np.maximum(-DQ_MAX, (robot.q_min - q) / DT), 0]
    ub = np.r_[np.minimum(DQ_MAX, (robot.q_max - q) / DT), np.inf]
    robot.move(data, solve_qp(Pm, qv, G, h, lb=lb, ub=ub, solver="proxqp")[:7])


def draw(scene, P, points):
    scene.ngeom = 0
    c = P.vertices.mean(axis=1)
    for p1, p2, p3 in (f.T for f in P.faces):
        size, mat = mj_makeTriangle(p1, p2, p3, c)
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_TRIANGLE,
                            size, p1, mat.flatten(), np.array([1, 0, 0, 0.25]))
        scene.ngeom += 1
    for x, rgba in points:
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                            np.array([0.015, 0, 0]), x, np.eye(3).flatten(), np.array(rgba))
        scene.ngeom += 1


def setup():
    model = build_scene()
    data = mujoco.MjData(model)
    A, B = Robot(model, "", 0), Robot(model, "b_", 7)
    data.qpos[A.idx] = [0, 0, 0, -1.571, 0, 1.571, -0.785]
    data.qpos[B.idx] = [-0.433, -1.032, -0.208, -2.953, -0.19, 1.922, -0.785]
    mujoco.mj_forward(model, data)
    return model, data, A, B


def step(model, data, A, B, x_b):
    P = B.reachable_space(data)
    go_to(B, data, x_b)
    avoid(A, data, P)
    mujoco.mj_forward(model, data)
    return P


def run_interactive():
    import tkinter as tk
    import mujoco.viewer
    model, data, A, B = setup()
    root = tk.Tk()
    root.title("robot B target")
    sliders = [tk.DoubleVar(value=v) for v in X_B]
    for var, name, lo, hi in zip(sliders, "xyz", (0.15, -0.5, 0.05), (0.85, 0.5, 0.9)):
        tk.Scale(root, label=name, variable=var, from_=lo, to=hi, resolution=0.005,
                 orient=tk.HORIZONTAL, length=320).pack()
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:], viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = [0.5, 0.15, 0.4], 2, 90, 0
        while viewer.is_running():
            t0 = time.time()
            root.update()
            x_b = np.array([s.get() for s in sliders])
            P = step(model, data, A, B, x_b)
            with viewer.lock():
                draw(viewer.user_scn, P, [(X_A, (0, 0.6, 0, 1)), (x_b, (0, 0, 1, 0.6))])
            viewer.sync()
            time.sleep(max(0.0, DT - (time.time() - t0)))


def run_headless(duration=20.0):
    """B reaches towards A's point and back every 6 s; A must never be inside B's reachable space."""
    model, data, A, B = setup()
    inside = []
    for i in range(int(duration / DT)):
        x_b = X_B - [0.15 * (1 - np.cos(2 * np.pi * i * DT / 6)), 0, 0]
        x_a = A.x(data)
        inside.append(step(model, data, A, B, x_b).contains(x_a))
    print("A inside B's 200 ms reachable space: %d of %d steps" % (sum(inside), len(inside)))
    assert not any(inside)


if __name__ == "__main__":
    run_headless() if "--headless" in sys.argv else run_interactive()
