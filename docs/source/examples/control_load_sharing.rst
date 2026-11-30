Human-robot load sharing
========================

.. image:: ../images/control_human_robot_load_sharing.gif
  :width: 100%
  :alt: Human skeleton and Panda robot lifting a box, with their force polytopes at the hand

A human and a Panda robot lift a box together. The human should stay below 30 % of their maximal muscle forces (MOBL-ARMS model, ``biorbd``), the robot within its joint torques, and the robot should help as little as possible. Both force polytopes (:func:`pycapacity.human.force_polytope`, :func:`pycapacity.robot.force_polytope`) go into one QP:

.. math::

    \min_{f_h, f_r} ~\|f_r\|^2
    \quad \text{s.t.} \quad
    f_h + f_r = f_{box}, \quad
    H_h f_h \leq d_h, \quad
    H_r f_r \leq d_r

The human lifts boxes up to 5 kg alone; from 10 kg the robot helps, and at 50 kg the two together cannot hold the box. In the animation, the human raises a 15 kg box by 30 cm and lowers it again, the robot following the hand: the human's force polytope changes with the posture of the arm, and the robot gives 30 N when the arm is high and up to 48 N when it is low.

.. code-block:: shell

    python examples/control/human_robot_load_sharing.py   # run from the folder containing pyomeca_models

Minimal version, with two random arms instead of the human and the Panda, ``examples/control/minimal/load_sharing.py``:

.. literalinclude:: ../../../examples/control/minimal/load_sharing.py
   :language: python
