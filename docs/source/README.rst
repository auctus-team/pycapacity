Capacity metrics
################

This package implements polytope and ellipsoid based physical ability metrics for robotic manipulators and human musculoskeletal models.


Robotic manipulator capacity metrics
------------------------------------

.. image:: https://raw.githubusercontent.com/auctus-team/pycapacity/master/images/robot.png
  :height: 250
  :alt: Alternative text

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

Where :math:`J` is the robot jacobian matrix, :math:`f` is the vector of cartesian forces, :math:`\dot{x}` and :math:`\ddot{x}` are vectors fo cartesian velocities and accretions, :math:`\dot{q}` is the vector of the joint velocities and :math:`\tau` is the vector of joint torques.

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

- New 📢 : Reachable space non-linear approximation in the desired horizon of interest :math:`\Delta t_{h}`:

  .. math:: C_x = \{ x~ |~ x = f_{fk}(q_0 + \dot{q}\Delta t), 
  .. math::  \dot{q}_{min} \leq \dot{q}  \leq \dot{q}_{max},\quad {q}_{min} \leq q_0 + \dot{q}\Delta t  \leq {q}_{max} \}

  | See an example of how its used in the `tutorials <examples/reachable_workspace.html>`_.



Human musculoskeletal models capacity metrics
---------------------------------------------

.. image:: https://raw.githubusercontent.com/auctus-team/pycapacity/master/images/force.png
  :height: 250
  :alt: Alternative text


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

Where :math:`J` is the model's jacobian matrix, :math:`L` si the muscle length jacobian matrix, :math:`N= -L^T` is the moment arm matrix, :math:`f` is the vector of cartesian forces, :math:`$\dot{x}` and :math:`\ddot{x}` are vectors fo cartesian velocities and accretions, :math:`\dot{q}` is the vector of the joint velocities, :math:`\tau` is the vector of joint torques, :math:`\dot{l}` is the vector of the muscle stretching velocities and :math:`F` is the vector of muscular forces. 


Algorithms and performance
---------------------------------------------

The algorithms used for each metric, with their execution times, are described in :doc:`algorithms`; the optional compiled backend, which makes them 6 to 47 times faster, in :doc:`backend`.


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
