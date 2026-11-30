Comparison with other methods
=============================

Each polytope metric of ``pycapacity`` belongs to one of three families of problems, and each family has a dedicated algorithm. This page compares them with the general methods that are usually used instead: the convex hull (Qhull), the double description method (DDM, ``pycddlib``) and the Bretl and Lall projection (``pypoman``).

.. list-table::
   :header-rows: 1
   :widths: 30 25 15 30

   * - Problem
     - Metrics
     - ``pycapacity``
     - Usual alternatives
   * - :math:`P=\{x ~|~ x=By,~ y_{min} \leq y \leq y_{max}\}`
     - robot velocity and acceleration, human acceleration
     - HPSM
     - convex hull of the images of the :math:`2^n` vertices of the box
   * - :math:`P=\{x ~|~ y_{min} \leq Ax \leq y_{max}\}`
     - robot force, force sum and intersection
     - VEPOLI\ :sup:`2`
     - :math:`\mathcal{H}`-representation, then vertex enumeration (Qhull or DDM)
   * - :math:`P=\{x ~|~ Ax=By,~ y_{min} \leq y \leq y_{max}\}`
     - human force and velocity, robot reachable space
     - ICHM
     - projection: Bretl and Lall (2D only), DDM on the lifted polytope

All the methods were checked to return the same polytopes (the ICHM within its tolerance). Times are in ms, measured on an Intel i7-12850HX with Python 3.11, wall clock including the Python call. The C++ column is the optional compiled package ``pycapacity-cpp`` (see :doc:`backend`).

HPSM
----

Random :math:`B \in \mathbb{R}^{m \times n}`, median time. The convex hull computes the images of all the :math:`2^n` vertices of the box and their hull with Qhull.

.. list-table::
   :header-rows: 1

   * - :math:`(m, n)`
     - facets
     - HPSM (Python)
     - HPSM (C++)
     - :math:`2^n` vertices + Qhull
   * - (3, 7)
     - 42
     - 1.03
     - 0.024
     - 0.17
   * - (3, 12)
     - 132
     - 3.24
     - 0.053
     - 2.49
   * - (3, 16)
     - 240
     - 6.10
     - 0.090
     - 41.0
   * - (3, 20)
     - 380
     - 9.84
     - 0.146
     - 786
   * - (6, 7)
     - 42
     - 1.13
     - 0.075
     - 13.5
   * - (6, 12)
     - 1584
     - 56.6
     - 2.30
     - 1187

The number of vertices of the box grows as :math:`2^n`, while the HPSM only looks at the combinations of :math:`m-1` columns of :math:`B`.

VEPOLI\ :sup:`2`
----------------

Random :math:`A \in \mathbb{R}^{n \times m}` on the sizes of the original VEPOLI\ :sup:`2` paper, mean :math:`\pm` std. (max) over 1000 systems per size. The alternatives first build the :math:`\mathcal{H}`-representation and then enumerate its vertices with Qhull (halfspace intersection) or with the DDM (``pycddlib``). :math:`\bar N_v` is the mean number of vertices.

.. list-table::
   :header-rows: 1

   * - :math:`(n, m)`
     - :math:`\bar N_v`
     - VEPOLI\ :sup:`2` (Python)
     - VEPOLI\ :sup:`2` (C++)
     - :math:`\mathcal{H}` + Qhull
     - :math:`\mathcal{H}` + DDM
   * - (4, 2)
     - 5.0
     - 0.50 :math:`\pm` 0.07 (1.06)
     - 0.025 :math:`\pm` 0.002 (0.045)
     - 0.22 :math:`\pm` 0.01 (0.37)
     - 0.11 :math:`\pm` 0.04 (1.35)
   * - (4, 3)
     - 10.3
     - 0.45 :math:`\pm` 0.06 (0.55)
     - 0.026 :math:`\pm` 0.001 (0.032)
     - 0.28 :math:`\pm` 0.01 (0.31)
     - 0.13 :math:`\pm` 0.01 (0.16)
   * - (6, 3)
     - 13.8
     - 1.30 :math:`\pm` 0.21 (1.70)
     - 0.051 :math:`\pm` 0.006 (0.067)
     - 0.31 :math:`\pm` 0.02 (0.36)
     - 0.19 :math:`\pm` 0.02 (0.26)
   * - (6, 6)
     - 64.0
     - 0.44 :math:`\pm` 0.02 (0.54)
     - 0.043 :math:`\pm` 0.004 (0.058)
     - 4.66 :math:`\pm` 0.31 (5.70)
     - 0.35 :math:`\pm` 0.01 (0.44)
   * - (7, 3)
     - 14.7
     - 2.11 :math:`\pm` 0.38 (2.73)
     - 0.068 :math:`\pm` 0.011 (0.093)
     - 0.31 :math:`\pm` 0.02 (0.38)
     - 0.21 :math:`\pm` 0.02 (0.29)
   * - (7, 6)
     - 105.4
     - 0.91 :math:`\pm` 0.07 (1.07)
     - 0.085 :math:`\pm` 0.010 (0.113)
     - 10.4 :math:`\pm` 4.8 (97.9)
     - 0.61 :math:`\pm` 0.06 (0.77)

On these small problems the DDM is faster than the Python VEPOLI\ :sup:`2`, and the C++ VEPOLI\ :sup:`2` is 3 to 8 times faster than the DDM.

ICHM
----

Human-like models: :math:`m` output dimensions, 7 joints and :math:`n` muscles in antagonist pairs, 5 models per size, median time. The ICHM tolerance is relative to the size of the polytope; at :math:`10^{-6}` the result is exact up to the precision of the linear programs.

**2D** (the only case ``pypoman``'s Bretl and Lall projection supports), tolerance :math:`10^{-6}`:

.. list-table::
   :header-rows: 1

   * - :math:`n`
     - vertices
     - ICHM (Python)
     - ICHM (C++)
     - Bretl and Lall
   * - 10
     - 14
     - 2.0
     - 0.15
     - 7.9
   * - 20
     - 56
     - 12.3
     - 0.48
     - 23.2
   * - 50
     - 174
     - 120
     - 2.1
     - 159
   * - 100
     - 354
     - 754
     - 6.3
     - 923
   * - 200
     - 637
     - 4878
     - 19.2
     - 6303

**3D**, tolerance :math:`10^{-3}` and :math:`10^{-6}`:

.. list-table::
   :header-rows: 1

   * - :math:`n`
     - ICHM (Python), :math:`10^{-3}`
     - ICHM (C++), :math:`10^{-3}`
     - ICHM (Python), :math:`10^{-6}`
     - ICHM (C++), :math:`10^{-6}`
   * - 10
     - 4.8
     - 0.41
     - 6.7
     - 0.93
   * - 20
     - 68.6
     - 3.3
     - 143
     - 13.6
   * - 50
     - 795
     - 17.8
     - 5095
     - 198
   * - 100
     - 3350
     - 41.6
     - 72186
     - 1131
   * - 200
     - 18451
     - 123
     - not run
     - 5688

The DDM on the lifted polytope (exact) takes 6 ms in 2D and 7 ms in 3D at :math:`n=10`, 0.9 s and 2.5 s at :math:`n=16`, and more than 60 s from :math:`n=20`.

The linear programs of the ICHM all share the same constraints, so the C++ version solves them with a small simplex that keeps its basis from one to the next; this is where most of its speed comes from. See :doc:`backend` for details, and :doc:`algorithms` for the description of the three algorithms.
