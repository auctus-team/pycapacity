
Polytope evaluation algorithms
------------------------------
There are three methods implemented in this paper to resolve all the polytope calculations:

* Hyper-plane shifting method (HPSM)
* Iterative convex hull method (ICHM)
* Vertex enumeration (VEPOLI\ :sup:`2`)

All of the methods are implemented in the module ``pycapacity.algorithms`` and can be used as standalone functions, see :doc:`pycapacity.algorithms`. All of them also have a C++ implementation in the optional compiled backend, see :doc:`backend`. The page :doc:`comparison` compares them with the usual alternatives (Qhull, DDM, Bretl and Lall).

Hyper-plane shifting method (HPSM)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
| Based on the paper:
| `Characterization of Parallel Manipulator Available Wrench Set Facets <http://www.lirmm.fr/krut/pdf/2010_gouttefarde_ark-0602650368/2010_gouttefarde_ark.pdf>`_
| by Gouttefarde M., Krut S. 
| In: Lenarcic J., Stanisic M. Advances in Robot Kinematics: Motion in Man and Machine. Springer, Dordrecht (2010)

This method finds the half-space representation of the polytope of a class:

.. math:: P = \{ x ~|~ x = By, \quad y_{min}\leq y \leq y_{max} \}

To find the vertices of the polytope after finding the half-space representation :math:`Hx \leq d` an convex-hull algorithm is used. 

The method is a part of the ``pycapacity.algorithms`` module ``hyper_plane_shift_method``, See in `docs for more info <pycapacity.algorithms.html#pycapacity.algorithms.hyper_plane_shift_method>`_ 

Iterative convex-hull method (ICHM)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

| Based on the paper:
| `On-line feasible wrench polytope evaluation based on human musculoskeletal models: an iterative convex hull method <https://hal.inria.fr/hal-03369576>`_ 
| by A.Skuric, V.Padois, N.Rezzoug and D.Daney
| Published in RAL & ICRA2022 

This method finds both vertex and half-space representation of the class of polytopes:


.. math:: P = \{ x ~|~ Ax = By, \quad y_{min}\leq y \leq y_{max} \}


And it can be additionally extended to the case where there is an additional projection matrix $P$ making a class of problems:

.. math:: P = \{ x ~|~ x= Pz, Az = By, \quad y_{min}\leq y \leq y_{max} \}


The method is a part of the ``pycapacity.algorithms`` module ``iterative_convex_hull_method``. See the `docs for more info <pycapacity.algorithms.html#pycapacity.algorithms.iterative_convex_hull_method>`_

Vertex enumeration algorithm (VEPOLI\ :sup:`2`)
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

| Based on the paper:
| `On-line force capability evaluation based on efficient polytope vertex search <https://arxiv.org/abs/2011.05226>`_ 
| by A.Skuric, V.Padois and D.Daney
| Published on ICRA2021

This method finds vertex representation of the class of polytopes:

.. math:: P = \{ x ~|~ Ax = y, \quad y_{min}\leq y \leq y_{max} \}


To find the half-space representation (faces) of the polytope after finding the vertex representation  an convex-hull algorithm is used. 

The method is a part of the ``pycapacity.algorithms`` module ``vertex_enumeration_vepoli2``. See the `docs for more info <pycapacity.algorithms.html#pycapacity.algorithms.vertex_enumeration_vepoli2>`_


Performance evaluation of polytope metrics
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The applicable methods to evaluate different polytope based metrics depend on the family of problems they correspond to. 
Therefore this section brings the information about which algorithm is used for which polytope 
metric and provides a brief performance evaluation their execution times.

The C++ column is the optional compiled backend ``pycapacity-cpp`` (see :doc:`backend`); ``pycapacity`` uses it automatically when it is installed, with the same functions and results.

.. list-table:: Robot polytopes: execution time, mean :math:`\pm` std. (max)
    :widths: 20 15 35 15 15
    :header-rows: 1

    * - Polytope metric
      - Algorithm
      - Problem type
      - Python [ms]
      - C++ [ms]
    * - Velocity
      - HPSM
      - :math:`x=By,~ y \in [y_{min}, y_{max}]`
      - 1.43 :math:`\pm` 0.06 (2.7)
      - 0.20 :math:`\pm` 0.20 (6.4)
    * - Acceleration
      - HPSM
      - :math:`x=By,~ y \in [y_{min}, y_{max}]`
      - 2.24 :math:`\pm` 0.08 (2.5)
      - 0.38 :math:`\pm` 0.01 (0.60)
    * - Force
      - VEPOLI\ :sup:`2`
      - :math:`Ax=b,~ b \in [b_{min}, b_{max}]`
      - 2.39 :math:`\pm` 0.28 (9.1)
      - 0.046 :math:`\pm` 0.006 (0.12)
    * - Force intersection
      - VEPOLI\ :sup:`2`
      - :math:`Ax=b,~ b \in [b_{min}, b_{max}]`
      - 27.5 :math:`\pm` 2.5 (31.0)
      - 1.39 :math:`\pm` 0.22 (1.71)
    * - Force sum
      - VEPOLI\ :sup:`2`
      - :math:`Ax=b,~ b \in [b_{min}, b_{max}]`
      - 5.04 :math:`\pm` 0.35 (10.0)
      - 0.35 :math:`\pm` 0.08 (0.73)
    * - Reachable space
      - ICHM
      - :math:`x=By,~  y \in P_{y}`
      - 4.57 :math:`\pm` 5.08 (117.8)
      - 0.69 :math:`\pm` 0.07 (1.33)

The execution times are calculated using the 7 dof Franka Emika Panda robot (``pinocchio`` and ``robot_descriptions``), over 1000 random configurations (100 for the force intersection),
with the benchmarking script provided in the ``examples`` folder, `script link <https://github.com/auctus-team/pycapacity/blob/master/examples/scripts/benchmarking/polytope_robot_performance_analysis_pinocchio.py>`_.

In case of human musculoskeletal models the methods used are given in the table below.

.. list-table:: Human polytopes: execution time, mean :math:`\pm` std. (max)
    :widths: 20 15 35 15 15
    :header-rows: 1

    * - Polytope metric
      - Algorithm
      - Problem type
      - Python [ms]
      - C++ [ms]
    * - Force
      - ICHM
      - :math:`Ax=By,~ y \in [y_{min}, y_{max}]`
      - 31.7 :math:`\pm` 9.8 (51.4)
      - 1.20 :math:`\pm` 0.98 (7.8)
    * - Acceleration
      - HPSM (or ICHM)
      - :math:`x=By,~ y \in [y_{min}, y_{max}]`
      - 96.2 :math:`\pm` 2.5 (110.8)
      - 10.4 :math:`\pm` 0.9 (16.5)
    * - Velocity
      - ICHM
      - :math:`x=By,~ y \in P_{y}`
      - 53.3 :math:`\pm` 16.3 (94.4)
      - 1.81 :math:`\pm` 0.53 (3.9)

The execution times are calculated using the 50 muscle 7 dof musculoskeletal model introduced by Holzbaur (MOBL-ARMS) with the ``biorbd`` biomechanics software, over 50 random configurations,
with the benchmarking script provided in the ``examples`` folder, `script link <https://github.com/auctus-team/pycapacity/blob/master/examples/scripts/benchmarking/polytope_human_performance_analysis_biorbd.py>`_.

All the times are measured on a computer with an Intel i7-12850HX processor, Python 3.11 and the default settings (the times of the human acceleration polytope are with HPSM).

As these times can vary significantly depending on the complexity of the model used and the hardware it is run on, 
the users are encouraged to run the benchmark scripts themselves to get the most accurate results. 
This package provides several benchmarking scripts in the ``examples`` folder, see link for more 
details: `link <https://github.com/auctus-team/pycapacity/tree/master/examples/scripts/benchmarking>`_.

