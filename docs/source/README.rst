Capacity metrics
################

This package implements polytope and ellipsoid based physical ability metrics for robotic manipulators and human musculoskeletal models.

All the metrics at a glance
---------------------------

.. list-table::
   :header-rows: 1
   :widths: 22 30 28 20

   * - Metric
     - Robot (``pycapacity.robot``)
     - Human (``pycapacity.human``)
     - Algorithm
   * - Velocity ellipsoid
     - :func:`robot.velocity_ellipsoid <pycapacity.robot.velocity_ellipsoid>`
     - :func:`human.velocity_ellipsoid <pycapacity.human.velocity_ellipsoid>`
     - SVD
   * - Acceleration ellipsoid
     - :func:`robot.acceleration_ellipsoid <pycapacity.robot.acceleration_ellipsoid>`
     - :func:`human.acceleration_ellipsoid <pycapacity.human.acceleration_ellipsoid>`
     - SVD
   * - Force ellipsoid
     - :func:`robot.force_ellipsoid <pycapacity.robot.force_ellipsoid>`
     - :func:`human.force_ellipsoid <pycapacity.human.force_ellipsoid>`
     - SVD
   * - Velocity polytope
     - :func:`robot.velocity_polytope <pycapacity.robot.velocity_polytope>`
     - :func:`human.velocity_polytope <pycapacity.human.velocity_polytope>`
     - HPSM (robot), ICHM (human)
   * - Acceleration polytope
     - :func:`robot.acceleration_polytope <pycapacity.robot.acceleration_polytope>`
     - :func:`human.acceleration_polytope <pycapacity.human.acceleration_polytope>`
     - HPSM (or ICHM for the human)
   * - Force polytope
     - :func:`robot.force_polytope <pycapacity.robot.force_polytope>`
     - :func:`human.force_polytope <pycapacity.human.force_polytope>`
     - VEPOLI\ :sup:`2` (robot), ICHM (human)
   * - Force polytope sum
     - :func:`robot.force_polytope_sum <pycapacity.robot.force_polytope_sum>`
     - -
     - VEPOLI\ :sup:`2` + convex hull
   * - Force polytope intersection
     - :func:`robot.force_polytope_intersection <pycapacity.robot.force_polytope_intersection>`
     - -
     - VEPOLI\ :sup:`2`
   * - Reachable space (convex approximation)
     - :func:`robot.reachable_space_approximation <pycapacity.robot.reachable_space_approximation>`
     - -
     - ICHM
   * - Reachable space (non-convex)
     - :func:`robot.reachable_space_nonlinear <pycapacity.robot.reachable_space_nonlinear>` (:func:`robot.reachable_space_cube_sampling <pycapacity.robot.reachable_space_cube_sampling>`, :func:`robot.reachable_space_ray_steering <pycapacity.robot.reachable_space_ray_steering>`)
     - -
     - sampling + convex hull or alpha shape
   * - Joint torque polytope
     - -
     - :func:`human.joint_torques_polytope <pycapacity.human.joint_torques_polytope>`
     - HPSM
   * - Muscle forces for given joint torques
     - -
     - :func:`human.torque_to_muscle_force <pycapacity.human.torque_to_muscle_force>`
     - LP or QP

Every polytope function returns a :class:`~pycapacity.objects.Polytope` (see :doc:`polytopes`) and every ellipsoid function an :class:`~pycapacity.objects.Ellipsoid`. The algorithms are described in :doc:`algorithms`. The formulas of each metric are given below.



Robotic manipulator capacity metrics
------------------------------------

.. image:: https://raw.githubusercontent.com/auctus-team/pycapacity/master/images/robot.png
  :height: 250px
  :alt: Capacity metrics of a robotic manipulator

For the robotic manipulators the package integrates several velocity, force and acceleration capacity calculation functions based on ellipsoids:

- Velocity (manipulability) ellipsoid  

    .. math:: E_{v} = \{\dot{x} ~| \dot{x} = J\dot{q},~ ||W^{-1}\dot{q}||\leq1 \}, \qquad W = diag(\dot{q}_{max})
- Acceleration (dynamic manipulability) ellipsoid  

    .. math:: E_{a} = \{\ddot{x} ~| \ddot{x} = JM^{-1}\tau,~ ||W^{-1}\tau||\leq1 \}, \qquad W = diag(\tau_{max})
- Force ellipsoid 

    .. math:: E_{f} = \{{f} ~| J^{T}f = \tau,~ ||W^{-1}\tau||\leq1 \}, \qquad W = diag(\tau_{max})

And polytopes: 

- Velocity polytope  

    .. math:: P_{v} = \{\dot{x} ~| \dot{x} = J\dot{q},~ \dot{q}_{min}\leq\dot{q}\leq\dot{q}_{max} \}
- Acceleration polytope 

    .. math:: P_{a} = \{\ddot{x} ~| \ddot{x} = JM^{-1}\tau,~ \tau_{min}\leq\tau\leq\tau_{max} \}
- Force polytope  

    .. math:: P_{f} = \{f ~| J^{T}f = \tau,~ \tau_{min}\leq\tau\leq\tau_{max} \}
- Force polytopes *Minkowski sum and intersection*  

    .. math::  P_{\cap} = \mathcal{P}_{f1} \cap \mathcal{P}_{f1} \qquad P_{\oplus} = \mathcal{P}_{f1} \oplus \mathcal{P}_{f1} 

Where :math:`J` is the robot jacobian matrix, :math:`f` is the vector of cartesian forces, :math:`\dot{x}` and :math:`\ddot{x}` are vectors of cartesian velocities and accelerations, :math:`\dot{q}` is the vector of the joint velocities and :math:`\tau` is the vector of joint torques.

- Reachable space approximation of in the desired horizon of interest :math:`\Delta t_{h}` using the convex polytope formulation:

    .. math::  P_x = \{\Delta x~ |~ \Delta{x} = JM^{-1}\tau \Delta t_{h}^2/2,
    .. math:: {\tau}_{min} \leq \tau \leq {\tau}_{max},
    .. math::  \dot{q}_{min} \leq M^{-1}\tau \Delta t_{h}  \leq \dot{q}_{max},
    .. math::  {q}_{min} \leq M^{-1}\tau \Delta t_{h}^2/2  \leq {q}_{max} \}

  | Based on the paper:
  | `Approximating robot reachable space using convex polytopes. <https://arxiv.org/pdf/2211.17054.pdf>`_
  | by Skuric, Antun, Vincent Padois, and David Daney. 
  | In: Human-Friendly Robotics 2022: HFR: 15th International Workshop on Human-Friendly Robotics. Cham: Springer International Publishing, 2023.

  See the full formulaiton in the `api docs <pycapacity.robot.html#pycapacity.robot.reachable_space_approximation>`_.

- Reachable space non-linear approximation in the desired horizon of interest :math:`\Delta t_{h}`:

  .. math:: C_x = \{ x~ |~ x = f_{fk}(q_0 + \dot{q}\Delta t), 
  .. math::  \dot{q}_{min} \leq \dot{q}  \leq \dot{q}_{max},\quad {q}_{min} \leq q_0 + \dot{q}\Delta t  \leq {q}_{max} \}

  | See an example of how its used in the `tutorials <examples/reachable_workspace.html>`_.



Human musculoskeletal models capacity metrics
---------------------------------------------

.. image:: https://raw.githubusercontent.com/auctus-team/pycapacity/master/images/force.png
  :height: 250px
  :alt: Capacity metrics of a human musculoskeletal model


For the robotic manipulators the package integrates velocity, force and acceleration capacity calculation functions based on ellipsoids:

- Velocity (manipulability) ellipsoid  

    .. math:: E_v = \{\dot{x}~ |~ J\dot{q} = \dot{x},~ L\dot{q} = \dot{l} \quad ||W^{-1}\dot{l}|| \leq 1\}, \qquad W = diag(\dot{l}_{max})
- Acceleration (dynamic manipulability) ellipsoid  

    .. math:: E_{a} = \{\ddot{x}~ |~ \ddot{x} = JM^{-1}NF, \quad ||W^{-1}F|| \leq 1\}, \qquad W = diag(F_{max})
- Force ellipsoid 

    .. math:: E_{f} = \{f~ |~ NF  = J^Tf,\quad ||W^{-1}F|| \leq 1\}, \qquad W = diag(F_{max})


And polytopes:

- Velocity polytope  

    .. math:: P_{v} = \{\dot{x} ~| \dot{l} = L\dot{q},~ \dot{x} = J\dot{q},~ \dot{l}_{min}\leq\dot{l}\leq\dot{l}_{max} \}
- Acceleration polytope   

    .. math:: P_{a} = \{\ddot{x} ~| \ddot{x} = JM^{-1}NF,~ F_{min}\leq F\leq F_{max} \}
- Force polytope   

    .. math:: P_{f} = \{f ~| J^Tf = NF,~ F_{min}\leq F\leq F_{max} \}

Where :math:`J` is the model's jacobian matrix, :math:`L` is the muscle length jacobian matrix, :math:`N= -L^T` is the moment arm matrix, :math:`f` is the vector of cartesian forces, :math:`\dot{x}` and :math:`\ddot{x}` are vectors of cartesian velocities and accelerations, :math:`\dot{q}` is the vector of the joint velocities, :math:`\tau` is the vector of joint torques, :math:`\dot{l}` is the vector of the muscle stretching velocities and :math:`F` is the vector of muscular forces. 


Algorithms and performance
---------------------------------------------

The algorithms used for each metric, with their execution times, are described in :doc:`algorithms`; the optional C++ implementation, which makes them 6 to 50 times faster, in :doc:`backend`.


Compatible libraries
---------------------------------------------

The package is compatible with the following libraries:

.. list-table::
    :widths: 25 30
    :header-rows: 1

    * - Library
      - Example
    * - `OpenSim <https://github.com/opensim-org/opensim-core>`_
      - `Tutorial <examples/opensim.html>`_
    * - `pyomeca biorbd <https://github.com/pyomeca/biorbd>`_
      - `Tutorial <examples/pyomeca.html>`_
    * - `pinocchio <https://github.com/stack-of-tasks/pinocchio>`_
      - `Tutorial <examples/pinocchio.html>`_
    * - `Robotics toolbox <https://github.com/petercorke/robotics-toolbox-python>`_
      - `Tutorial <examples/robotics_toolbox.html>`_
    * - `Robot Operating System (ROS) <https://ros.org/>`_
      - `Tutorial <examples/ROS.html>`_
    * - `MuJoCo <https://mujoco.org>`_
      - `Tutorial <examples/mujoco.html>`_
