Time-optimal motion along a path
================================

.. image:: ../images/control_time_optimal_path.gif
  :width: 100%
  :alt: Robot moving along a line with its velocity polytope and velocity, speed and torque profiles

A Panda moves its end-effector along a straight line as fast as possible. With :math:`b = \dot{s}^2`, the end-effector acceleration on a straight line is :math:`\ddot{x} = x'(s) \, b'(s)/2`, so the acceleration polytope :math:`H_i \ddot{x} \leq d_i` at each point of the path (:func:`pycapacity.robot.acceleration_polytope`) gives linear constraints on :math:`b`, and the fastest motion is a linear program:

.. math::

    \max_{b} ~\sum_i b_i
    \quad \text{s.t.} \quad
    H_i x' \frac{b_{i+1} - b_i}{2 \Delta s} \leq d_i, \quad
    0 \leq b_i \leq b_{max,i}, \quad
    b_0 = b_N = 0

where :math:`b_{max,i}` comes from the velocity polytope :math:`H_{v,i}\, x'\dot{s} \leq d_{v,i}` (:func:`pycapacity.robot.velocity_polytope`, joint velocity limits). Both polytopes use the redundancy of the 7 joints freely. The acceleration polytope neglects the velocity-dependent terms (Coriolis, :math:`\dot{J}\dot{q}`); the script checks the resulting motion with them. The animation shows the robot along the path with its velocity polytope and its end-effector velocity, which touches the polytope wherever the joint velocity limits are active.

.. code-block:: shell

    python examples/control/time_optimal_path.py

Minimal version, with one random posture for the whole path, ``examples/control/minimal/time_optimal.py``:

.. literalinclude:: ../../../examples/control/minimal/time_optimal.py
   :language: python
