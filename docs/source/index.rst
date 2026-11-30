An efficient task-space capacity calculation package for robotics and biomechanics
##############################################################################################

.. Note::

  ``pycapacity`` **v3.0** is out: polytope operations, exact conversions between representations and an optional compiled backend - `see what's new <changelog.html>`_

.. image:: https://img.shields.io/pypi/v/pycapacity

.. image:: https://github.com/auctus-team/pycapacity/actions/workflows/python-app.yml/badge.svg

.. image:: https://img.shields.io/pypi/dm/pycapacity?color=blue&label=pip%20downloads

.. image:: https://github.com/auctus-team/pycapacity/actions/workflows/main.yml/badge.svg

|

.. image:: https://raw.githubusercontent.com/auctus-team/pycapacity/master/images/comparison.gif
  :height: 200px
  :width: 200px
  :alt: Robot force polytopes

.. image:: https://raw.githubusercontent.com/auctus-team/pycapacity/refs/heads/master/images/human_poly.gif
  :height: 200px
  :width: 200px
  :alt: Human force polytope

.. image:: images/output2.gif
  :height: 200px
  :width: 200px
  :alt: Polytopes in a robot simulation

.. image:: images/reachable.gif
  :height: 200px
  :width: 200px
  :alt: Reachable space of a robot

What is ``pycapacity``?
------------------------------------

Python package ``pycapacity`` provides a set of tools for evaluating task space physical ability metrics for humans and robots, based on polytopes and ellipsoids.
The aim of ``pycapacity`` is to provide a set of efficient tools for their evaluation in an easy to use framework that can be easily integrated with standard robotics
and biomechanics libraries. The package implements several state of the art algorithms for polytope evaluation that bring many of the
polytope metrics to the few milliseconds evaluation time, making it possible to use them in online and interactive applications.

The package can be easily interfaced with standard libraries for robotic manipulator rigid body simulation such as ``robotics-toolbox``,
``pinocchio`` or ``mujoco``, as well as human musculoskeletal model biomechanics
softwares ``opensim`` and ``biorbd``. The package can also be used with the Robot Operating System (``ROS``).

The package additionally implements a set of visualization tools for polytopes and ellipsoids based on the
Python package ``matplotlib`` intended for fast prototyping and quick and interactive visualization.

.. code-block:: shell

    pip install pycapacity          # or pycapacity[fast] for the compiled backend

New in version 3.0
------------------

* **Polytope operations**: ``P1 + P2``, ``P1 & P2``, ``A @ P``, ``P + x``, ``a * P``, ``P.contains(x)``, ``P.volume()``, ``P.reduce()`` - see :doc:`polytopes`
* **Exact conversions** between the vertex and half-space representations, with one inequality per facet and support for flat (lower dimensional) polytopes
* **Optional compiled backend** ``pycapacity-cpp``: the same functions, 6 to 50 times faster - see :doc:`backend`
* ``cvxopt`` is now optional: the linear programs use HiGHS, or GLPK when ``cvxopt`` is installed

See the :doc:`changelog` for the details and for upgrading from v2.

.. toctree::
   :maxdepth: 1
   :caption: Getting started

   Capacity metrics <README>
   Installation <install>

.. toctree::
   :maxdepth: 1
   :caption: User guide

   Working with polytopes <polytopes>
   Polytope algorithms <algorithms>
   Comparison with other methods <comparison>
   C++ acceleration <backend>

.. toctree::
   :maxdepth: 1
   :caption: Tutorials

   Robots <examples/robots>
   Human musculoskeletal models <examples/human>
   Polytopes <examples/polytopes>
   Polytopes as constraints in control <examples/control>

.. toctree::
   :maxdepth: 1
   :caption: Reference

   API documentation <pycapacity>
   Changelog <changelog>
   Citing <citing>
   Contributing and issues <contirbuting>
