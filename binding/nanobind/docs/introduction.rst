Introduction
============

The nanobind module is imported as ``rbdyn``. Eigen values are exposed as
NumPy-compatible arrays, while RBDyn vectors and vectors of vectors are mutable
Python containers:

.. code-block:: python

   import rbdyn

   mbc = rbdyn.MultiBodyConfig()
   mbc.q.resize(1)
   mbc.q[0].append(0.25)
   mbc.q[0][0] = 0.5

The complete runnable examples are in
``binding/nanobind/examples``:

* ``basic_model.py`` builds a model from ``Body`` and ``Joint`` objects and
  inspects masses and generalized coordinates.
* ``kinematics_dynamics.py`` runs forward kinematics, a Jacobian, center of
  mass, and inverse dynamics computations.
* ``inspect_urdf.py`` is a command-line URDF inspector. It accepts any URDF
  path and reports the robot name, body names and masses, joint types and
  topology, limits, total mass, and visual/collision geometry paths or shapes.

From a checkout, run the examples in the project development environment:

.. code-block:: console

   $ nix develop
   $ python binding/nanobind/examples/basic_model.py
   $ python binding/nanobind/examples/kinematics_dynamics.py
   $ python binding/nanobind/examples/inspect_urdf.py /path/to/robot.urdf

The URDF inspector exits with an error when the path does not exist or the
file cannot be parsed.
