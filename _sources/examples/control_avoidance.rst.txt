Two robots sharing a workspace
==============================

.. image:: ../images/control_reachable_space_avoidance.gif
  :width: 60%
  :alt: Robot A backs away from the 200 ms reachable space of robot B (red)

Two Franka Emika Panda robots work in the same space. Robot A holds its end-effector at a point, with its z axis pointing down. Robot B is moved by you with three sliders that set the target of its end-effector. Robot A must never put its end-effector where robot B's end-effector could be within the next 200 ms.

At every control step:

1. the reachable space of B's end-effector within 200 ms (red) is computed with the nonlinear ray shooting method, :func:`pycapacity.robot.reachable_space_nonlinear`, from B's forward kinematics and its joint position and velocity limits, and then its half-space representation :math:`Hx \leq d`;
2. robot A's joint velocities :math:`\dot{q}` come from a QP that holds A's point and keeps A's end-effector outside B's reachable space by a margin of 5 cm:

.. math::

    \min_{\dot{q}, s} ~\|J\dot{q} - v\|^2 + \|J_o\dot{q} - \omega\|^2 + w s^2
    \quad \text{s.t.} \quad
    h_k^T(x + J\dot{q}\,\Delta t) \geq b_k + \text{margin} - s, \quad
    \text{joint limits}, \quad s \geq 0

where :math:`v = k_p(x_{ref} - x)`, the second term turns the end-effector's z axis down, and :math:`h_k^T x \leq b_k` is one row of :math:`Hx \leq d`, normalised.

"Outside a convex set" is not a convex constraint, but being on the outer side of one of its faces is enough to be outside. Each step, among the faces A is outside of, the QP uses the one whose outer side contains A's point the most. This keeps the problem a small QP (8 variables, 1 inequality), at the price of being conservative. Only the end-effector points are considered, not the whole arms.

.. code-block:: shell

    python examples/control/reachable_space_avoidance.py              # move robot B with sliders
    python examples/control/reachable_space_avoidance.py --headless   # B reaches towards A and back; A must never be inside its reach

`See the script on Github <https://github.com/auctus-team/pycapacity/blob/master/examples/control/reachable_space_avoidance.py>`_.

The same idea in a few lines, with random Jacobians and the reachable space of B approximated as :math:`x_B + T\,\mathcal{V}` (velocity polytope :math:`\mathcal{V}`, horizon :math:`T`), ``examples/control/minimal/avoid_reachable_space.py``:

.. literalinclude:: ../../../examples/control/minimal/avoid_reachable_space.py
   :language: python
