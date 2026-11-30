Two robots carrying a box
=========================

.. image:: ../images/control_two_robots_carrying.gif
  :width: 100%
  :alt: Two robots carrying a box around a square, their force polytopes and the vertical forces over time

Two Pandas facing each other hold a box between their end-effectors. The heaviest box they can carry is a linear program on their force polytopes, and the load sharing for a given box is a QP:

.. math::

    \max_{f_1, f_2, m} ~m
    \quad \text{s.t.} \quad
    f_1 + f_2 = m g, \quad H_1 f_1 \leq d_1, \quad H_2 f_2 \leq d_2

.. math::

    \min_{f_1, f_2} ~\|f_1 - f_2\|^2
    \quad \text{s.t.} \quad
    f_1 + f_2 = m (g + a), \quad H_1 f_1 \leq d_1, \quad H_2 f_2 \leq d_2

Light boxes are shared equally; close to the heaviest box (26.8 kg here), the robot that is closer to the box carries more.

.. code-block:: shell

    python examples/control/two_robots_carrying.py

Minimal version, with two random arms, ``examples/control/minimal/two_robots_box.py``:

.. literalinclude:: ../../../examples/control/minimal/two_robots_box.py
   :language: python
