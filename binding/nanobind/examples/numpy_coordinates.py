"""Use NumPy views and sequence edits to transform bounded coordinates."""

import numpy as np
import rbdyn

URDF = """\
<robot name="bounded_arm">
  <link name="base">
    <inertial><mass value="1"/>
      <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <link name="shoulder_link">
    <inertial><mass value="1"/>
      <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <link name="elbow_link">
    <inertial><mass value="1"/>
      <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <joint name="shoulder" type="revolute">
    <parent link="base"/><child link="shoulder_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" velocity="2" effort="3"/>
  </joint>
  <joint name="elbow" type="revolute">
    <parent link="shoulder_link"/><child link="elbow_link"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2" upper="2" velocity="2" effort="3"/>
  </joint>
</robot>
"""


def initialize_bounded_coordinates(result, rng):
    """Initialize each limited joint using its parser-provided bounds."""
    for joint_index in range(result.mb.nrJoints()):
        joint = result.mb.joint(joint_index)
        if joint.name() not in result.limits.lower:
            continue

        lower = np.asarray(list(result.limits.lower[joint.name()]), dtype=float)
        upper = np.asarray(list(result.limits.upper[joint.name()]), dtype=float)
        values = rng.uniform(lower, upper)

        if joint.name() == "shoulder":
            # Direct sequence assignment is useful for isolated scalar edits.
            result.mbc.q[joint_index][0] = float(values[0])
        else:
            # NumPy views update the same C++-owned generalized-coordinate row.
            result.mbc.q[joint_index].numpy()[:] = values


def main():
    result = rbdyn.parsers.from_urdf(URDF)
    result.mbc.zero(result.mb)
    initialize_bounded_coordinates(result, np.random.default_rng(42))

    model = result.mb
    config = result.mbc
    parameters = rbdyn.paramToVector(model, config.q)
    print(f"initial parameters: {parameters.tolist()}")

    lower = np.array(
        [
            result.limits.lower[model.joint(i).name()][0]
            for i in range(model.nrJoints())
            if model.joint(i).name() in result.limits.lower
        ]
    )
    upper = np.array(
        [
            result.limits.upper[model.joint(i).name()][0]
            for i in range(model.nrJoints())
            if model.joint(i).name() in result.limits.upper
        ]
    )
    print(
        f"initially within limits: {bool(np.all((parameters >= lower) & (parameters <= upper)))}"
    )

    transformed = 0.5 * parameters
    rbdyn.vectorToParam(transformed, config.q)
    updated = rbdyn.paramToVector(model, config.q)
    print(f"transformed parameters: {updated.tolist()}")
    print(f"write-back matches NumPy result: {bool(np.allclose(updated, transformed))}")


if __name__ == "__main__":
    main()
