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

Numeric one-dimensional vectors also provide an explicit zero-copy NumPy view:

.. code-block:: python

   q_view = mbc.q[0].numpy()
   q_view[0] = 1.0             # writes through to ``mbc.q[0]``

The view keeps its vector alive, but it borrows the vector's storage. Do not
keep a view across ``append()``, ``resize()``, or another operation that may
reallocate the vector. Element assignment without changing its size is safe.
Nested vectors such as ``mbc.q`` are not one contiguous two-dimensional array;
request a view for each row instead. Topology arrays returned by
``MultiBody.predecessors()``, ``successors()``, and ``parents()`` expose the
same ``.numpy()`` view method.

Flat outputs from conversion helpers are already NumPy arrays:

.. code-block:: python

   parameters = rbdyn.paramToVector(model, mbc.q)
   inertial_parameters = rbdyn.inertiaToVector(body.inertia())
   dof_values = rbdyn.dofToVector(model, mbc.alpha)

These arrays are convenient to pass to NumPy code. They represent the result
of each conversion call and are independent of later changes to the input
containers.

The complete runnable examples are in
``binding/nanobind/examples``:

* ``basic_model.py`` builds a model from ``Body`` and ``Joint`` objects and
  inspects masses and generalized coordinates.
* ``kinematics_dynamics.py`` runs forward kinematics, a Jacobian, center of
  mass, inverse dynamics computations, and a zero-copy generalized-coordinate
  view alongside flat NumPy conversion results.
* ``numpy_coordinates.py`` initializes bounded joint coordinates with a seeded
  random generator, mixes direct sequence edits with NumPy view edits, and
  transforms the flattened result with ``paramToVector`` and ``vectorToParam``.
* ``inspect_urdf.py`` is a command-line URDF inspector. It accepts any URDF
  path and reports the robot name, body names and masses, joint types and
  topology, limits, total mass, and visual/collision geometry paths or shapes.

From a checkout, run the examples in the project development environment:

.. code-block:: console

   $ nix develop
   $ python binding/nanobind/examples/basic_model.py
   $ python binding/nanobind/examples/kinematics_dynamics.py
   $ python binding/nanobind/examples/numpy_coordinates.py
   $ python binding/nanobind/examples/inspect_urdf.py /path/to/robot.urdf

The URDF inspector exits with an error when the path does not exist or the
file cannot be parsed.
