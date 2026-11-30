"""
Python and C++ backends of pycapacity
-------------------------------------

When the optional package ``pycapacity-cpp`` is installed, ``pycapacity.algorithms``
runs HPSM, VEPOLI2, the ICHM and the H->V conversion in C++, with the same inputs
and outputs. This script times the robot and human capacity functions with both
backends on random models (``set_backend("python" | "cpp" | "auto")``).
"""
import time
import numpy as np
import pycapacity.algorithms as al
from pycapacity import robot, human

if al._cpp is None:
    raise SystemExit("pycapacity-cpp is not installed: pip install ./cpp (see cpp/README.md)")

rng = np.random.default_rng(0)
J = rng.standard_normal((3, 7))
Q = rng.standard_normal((7, 7))
M = Q @ Q.T + 7 * np.eye(7)
t, dq = 50 * np.ones(7), np.ones(7)
N = rng.standard_normal((7, 50))                       # 50 muscles
F_max = rng.uniform(100, 1000, 50)
F_min = np.zeros(50)

cases = {
    "robot velocity (HPSM)": lambda: robot.velocity_polytope(J, dq, -dq),
    "robot acceleration (HPSM)": lambda: robot.acceleration_polytope(J, M, t, -t),
    "robot force (VEPOLI2)": lambda: robot.force_polytope(J, t, -t),
    "robot reachable space (ICHM)": lambda: robot.reachable_space_approximation(
        M, J, np.zeros(7), 0.2, t, -t, q_max=2 * dq, q_min=-2 * dq, dq_max=dq, dq_min=-dq),
    "human force, 50 muscles (ICHM 10 N)": lambda: human.force_polytope(J, N, F_min, F_max, 10),
    "human velocity, 50 muscles (ICHM)": lambda: human.velocity_polytope(J, N, -F_max / 1000, F_max / 1000, tol=1e-2),
}


def timeit(f, reps=10):
    f()
    ts = []
    for _ in range(reps):
        t0 = time.perf_counter()
        f()
        ts.append(time.perf_counter() - t0)
    return 1e3 * np.median(ts)


print("%-38s %10s %10s %8s" % ("", "python", "C++", "speed-up"))
for name, f in cases.items():
    al.set_backend("python")
    tp = timeit(f, reps=3)
    al.set_backend("cpp")
    tc = timeit(f)
    print("%-38s %8.2f ms %7.3f ms %7.0fx" % (name, tp, tc, tp / tc))
al.set_backend("auto")
