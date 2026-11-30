"""
Polytope operations with pycapacity
-----------------------------------

Two 7-joint arms hold the same object. With the force polytopes of the two arms:

* ``P1 + P2``  (Minkowski sum): the forces the two arms can apply on the object together
* ``P1 & P2``  (intersection): the forces that each arm can apply on its own
* ``R @ P``    (linear map): the same polytope expressed in another frame
* ``P + x``    (translation): e.g. shift by a force that is already applied (a weight)
* ``P.contains(f)``, ``P.volume()``: check task forces, compare capacities
* flat polytopes: the velocity polytope of a planar arm seen in 3D is a polygon

Run with ``--plot`` to show the polytopes.
"""
import sys
import numpy as np

from pycapacity.robot import force_polytope, velocity_polytope
from pycapacity.objects import Polytope

rng = np.random.default_rng(1)

# two random 7-joint arms (position jacobians) with the same torque limits
J1, J2 = rng.standard_normal((3, 7)), rng.standard_normal((3, 7))
t_max = 30 * np.ones(7)
P1 = force_polytope(J1, t_max, -t_max)
P2 = force_polytope(J2, t_max, -t_max)

both = P1 + P2      # forces the two arms can apply together
common = P1 & P2    # forces each of them can apply alone
common.find_vertices()

print("arm 1:", P1)
print("arm 2:", P2)
print("together (P1 + P2):", both)
print("each alone (P1 & P2):", common)
print("volumes [N^3]: arm 1 %.0f, arm 2 %.0f, together %.0f, each alone %.0f"
      % (P1.volume(), P2.volume(), both.volume(), common.volume()))

# can they carry an object of 3 kg, with a 20 N push in x?
f_task = np.array([[0, 0, -3 * 9.81], [20, 0, -3 * 9.81]]).T
print("task forces feasible together:", both.contains(f_task),
      " for arm 1 alone:", P1.contains(f_task))

# holding the object takes f_hold = -weight; what is left for other tasks is
# the polytope shifted by -f_hold (it contains 0 iff f_hold is feasible)
f_hold = np.array([0, 0, 3 * 9.81])
remaining = both - f_hold
print("remaining capacity contains the origin:", remaining.contains(np.zeros(3)),
      "| still feasible: 50 N up?", remaining.contains(np.array([0, 0, 50.])))

# express the polytope in a tool frame rotated by 30 degrees around z
a = np.deg2rad(30)
R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
P1_tool = R.T @ P1
assert np.isclose(P1_tool.volume(), P1.volume())

# a planar 3-joint arm: its velocity polytope seen in 3D is a polygon
J_planar = np.vstack((rng.standard_normal((2, 3)), np.zeros((1, 3))))
V_planar = velocity_polytope(J_planar, np.ones(3), -np.ones(3))
print("planar arm velocity polytope:", V_planar, "z of the vertices:", np.abs(V_planar.vertices[2]).max())

# minimal representations: one inequality per facet, only extreme points
print("intersection before reduce():", common.H.shape[0], "inequalities;", end=" ")
common.reduce()
print("after:", common.H.shape[0])

if "--plot" in sys.argv:
    import matplotlib.pyplot as plt
    from pycapacity.visual import plot_polytope
    fig = plt.figure(figsize=(6, 6))
    ax = fig.add_subplot(projection="3d")
    plot_polytope(plot=ax, polytope=P1, label="arm 1", face_color="tab:blue", alpha=0.15, show_vertices=False)
    plot_polytope(plot=ax, polytope=P2, label="arm 2", face_color="tab:red", alpha=0.15, show_vertices=False)
    plot_polytope(plot=ax, polytope=both, label="together $P_1\\oplus P_2$", face_color="tab:olive", alpha=0.1, show_vertices=False)
    plot_polytope(plot=ax, polytope=common, label="each alone $P_1\\cap P_2$", face_color="tab:green", alpha=0.6, show_vertices=False)
    ax.set_xlabel("$f_x$ [N]"); ax.set_ylabel("$f_y$ [N]"); ax.set_zlabel("$f_z$ [N]")
    ax.legend()
    if "--save" in sys.argv:
        plt.savefig(sys.argv[sys.argv.index("--save") + 1], dpi=120, bbox_inches="tight")
    else:
        plt.show()
