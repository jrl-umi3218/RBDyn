import gc
import pickle
import subprocess
import sys

import numpy as np
import pytest
import rbdyn
import sva

URDF = """\
<robot name="test">
  <link name="base">
    <inertial><mass value="2"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><box size="1 2 3"/></geometry></visual>
  </link>
  <link name="tip">
    <inertial><origin xyz="1 0 0" rpy="0 0 0"/><mass value="1"/>
      <inertia ixx="1" iyy="2" izz="3" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <joint name="joint" type="revolute">
    <parent link="base"/><child link="tip"/>
    <origin xyz="1 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" velocity="2" effort="3"/>
  </joint>
</robot>
"""

YAML = """\
robot:
  name: test
  anglesInDegrees: false
  links:
    - name: base
      inertial:
        mass: 2
        frame: {xyz: [0, 0, 0], rpy: [0, 0, 0]}
        inertia: {Ixx: 1, Iyy: 1, Izz: 1, Ixy: 0, Ixz: 0, Iyz: 0}
    - name: tip
      inertial:
        mass: 1
        frame: {xyz: [1, 0, 0], rpy: [0, 0, 0]}
        inertia: {Ixx: 1, Iyy: 2, Izz: 3, Ixy: 0, Ixz: 0, Iyz: 0}
  joints:
    - name: joint
      parent: base
      child: tip
      type: revolute
      axis: [0, 0, 1]
      frame: {xyz: [1, 0, 0], rpy: [0, 0, 0]}
      limits: {lower: -1, upper: 1, velocity: 2, effort: 3}
"""


@pytest.fixture
def parsed():
    result = rbdyn.parsers.from_urdf(URDF)
    result.mbc.zero(result.mb)
    rbdyn.forwardKinematics(result.mb, result.mbc)
    rbdyn.forwardVelocity(result.mb, result.mbc)
    rbdyn.forwardAcceleration(result.mb, result.mbc)
    return result


def test_body_joint_and_vector_families():
    inertia = sva.RBInertiad(2.0, np.array([1.0, 2.0, 3.0]), np.eye(3))
    body = rbdyn.Body(inertia, "body")
    assert body.name() == "body"
    assert body == rbdyn.Body(body)
    assert "body" in repr(body)

    joints = [
        rbdyn.Joint(rbdyn.Joint.Rev, [0, 0, 1], True, "rev"),
        rbdyn.Joint(rbdyn.Joint.Prism, [1, 0, 0], False, "prism"),
        rbdyn.Joint(rbdyn.Joint.Spherical, False, "spherical"),
        rbdyn.Joint(rbdyn.Joint.Planar, True, "planar"),
        rbdyn.Joint(rbdyn.Joint.Cylindrical, [0, 1, 0], True, "cyl"),
        rbdyn.Joint(rbdyn.Joint.Free, True, "free"),
        rbdyn.Joint(rbdyn.Joint.Fixed, False, "fixed"),
    ]
    assert [j.dof() for j in joints] == [1, 1, 3, 3, 2, 6, 0]
    joints[0].setRotorInertia(0.5)
    joints[0].setGearRatio(2.0)
    joints[0].makeMimic("other", 2.0, 1.0)
    assert joints[0].isMimic() and joints[0].mimicName() == "other"
    assert joints[0].rotorInertia() == 0.5 and joints[0].gearRatio() == 2.0
    with pytest.raises((ValueError, RuntimeError)):
        rbdyn.Joint(rbdyn.Joint.Rev, [0, 0], True, "bad")

    assert len(rbdyn.BodyVector([body])) == 1
    assert len(rbdyn.JointVector(joints)) == len(joints)
    assert list(rbdyn.IntVector([1, 2])) == [1, 2]


def test_sva_vector_wrappers_are_read_write():
    force = sva.ForceVecd(np.ones(3), np.zeros(3))
    motion = sva.MotionVecd(np.ones(3), np.zeros(3))
    transform = sva.PTransformd.Identity()
    matrix = np.eye(2)

    forces = rbdyn.ForceVecVector([force])
    motions = rbdyn.MotionVecVector([motion])
    transforms = rbdyn.PTransformVector([transform])
    matrices = rbdyn.MatrixVector([matrix])
    forces[0] = sva.ForceVecd(np.zeros(3), np.ones(3))
    motions.append(motion)
    transforms[0] = sva.PTransformd(np.ones(3))
    matrices[0] = 2 * matrix
    assert len(forces) == 1 and np.allclose(forces[0].force(), 1)
    assert len(motions) == 2 and np.allclose(motions[0].angular(), 1)
    assert np.allclose(transforms[0].translation(), 1)
    assert np.allclose(matrices[0], 2 * matrix)


def test_multibody_and_graph_overloads(parsed):
    mb = parsed.mb
    assert (mb.nrBodies(), mb.nrJoints(), mb.nrDof(), mb.nrParams()) == (2, 2, 1, 1)
    assert mb.bodyIndexByName("tip") == 1
    assert mb.jointIndexByName("joint") == 1
    assert mb.predecessor(1) == 0 and mb.successor(0) == 0
    assert mb.parent(1) == 0
    assert mb.jointPosInDof(1) == 0
    assert mb.jointPosInParam(1) == 0
    mb.body(0, rbdyn.Body(mb.body(0)))
    mb.transform(0, sva.PTransformd.Identity())
    assert len(mb.bodies()) == 2 and len(mb.joints()) == 2

    graph = rbdyn.MultiBodyGraph("base")
    graph.addBody(mb.body(0))
    graph.addBody(mb.body(1))
    graph.addJoint(mb.joint(1))
    graph.linkBodies(
        "base", sva.PTransformd.Identity(), "tip", sva.PTransformd.Identity(), "joint"
    )
    assert graph.nrNodes() == 2 and graph.nrJoints() == 1
    made = graph.makeMultiBody("base", True)
    assert made.nrBodies() == 2
    graph.clear()
    assert graph.nrNodes() == 0


def test_multibody_config_all_vector_fields(parsed):
    mbc = rbdyn.MultiBodyConfig(parsed.mb)
    mbc.force[0] = sva.ForceVecd(np.zeros(3), np.ones(3))
    mbc.jointConfig[0] = sva.PTransformd.Identity()
    mbc.jointVelocity[0] = sva.MotionVecd(np.ones(3), np.zeros(3))
    mbc.jointTorque[1][0] = 2.0
    mbc.bodyPosW[0] = sva.PTransformd.Identity()
    mbc.parentToSon[0] = sva.PTransformd.Identity()
    mbc.bodyVelW[0] = sva.MotionVecd(np.ones(3), np.zeros(3))
    mbc.bodyVelB[0] = sva.MotionVecd(np.zeros(3), np.ones(3))
    mbc.bodyAccB[0] = sva.MotionVecd(np.ones(3), np.ones(3))
    assert np.allclose(mbc.force[0].force(), 1)
    assert np.allclose(mbc.jointVelocity[0].angular(), 1)
    assert mbc.jointTorque[1][0] == 2.0


def test_multibody_config_mutability_and_lifetime(parsed):
    mbc = rbdyn.MultiBodyConfig(parsed.mb)
    mbc.zero(parsed.mb)
    mbc.q[1][0] = 0.25
    mbc.alpha[1][0] = 0.5
    mbc.jointTorque[1][0] = 1.0
    mbc.force[0] = sva.ForceVecd(np.ones(6))
    mbc.motionSubspace = [np.ones((6, 1)), np.ones((6, 1))]
    row = mbc.q[1]
    del mbc
    gc.collect()
    assert row[0] == 0.25


def test_numeric_vectors_expose_zero_copy_numpy_views(parsed):
    mbc = rbdyn.MultiBodyConfig(parsed.mb)
    mbc.q[1][0] = 0.25
    q_view = mbc.q[1].numpy()
    assert isinstance(q_view, np.ndarray)
    assert q_view.dtype == np.float64
    assert q_view.shape == (1,)
    q_view[0] = 0.5
    assert mbc.q[1][0] == 0.5

    predecessors = parsed.mb.predecessors()
    topology_view = predecessors.numpy()
    assert topology_view.dtype == np.int32
    topology_view[0] = -7
    assert predecessors[0] == -7

    del q_view, topology_view, predecessors, mbc
    gc.collect()


def test_config_converter_and_vector_helpers(parsed):
    mb, mbc = parsed.mb, parsed.mbc
    converter = rbdyn.ConfigConverter(mb, mb)
    target = rbdyn.MultiBodyConfig(mb)
    converter.convert(mbc, target)
    assert list(target.q[1]) == list(mbc.q[1])
    assert list(converter.convertJoint([0.0, 1.0])) == [0.0, 1.0]
    assert np.asarray(rbdyn.inertiaToVector(mb.body(0).inertia())).shape == (10,)
    assert np.asarray(rbdyn.multiBodyToInertialVector(mb)).shape == (20,)
    vector = rbdyn.paramToVector(mb, mbc.q)
    assert isinstance(vector, np.ndarray)
    assert vector.dtype == np.float64
    assert vector.flags.c_contiguous
    output = np.empty(1)
    assert rbdyn.paramToVector(mbc.q, output) is None
    assert np.allclose(output, vector)
    assert list(rbdyn.vectorToParam(mb, vector)[1]) == list(mbc.q[1])
    assert np.allclose(rbdyn.dofToVector(mb, mbc.alpha), [0.0])
    assert list(rbdyn.vectorToDof(mb, np.array([0.75]))[1]) == [0.75]
    assert np.allclose(
        rbdyn.inertiaToVector(
            rbdyn.sVectorToInertia(rbdyn.inertiaToVector(mb.body(0).inertia()))
        ),
        rbdyn.inertiaToVector(mb.body(0).inertia()),
    )


def test_kinematics_jacobian_dynamics_com_momentum_zmp_idim(parsed):
    mb, mbc = parsed.mb, parsed.mbc
    jac = rbdyn.Jacobian()
    assert jac.dof() == 0
    jac = rbdyn.Jacobian(mb, "tip", [0.1, 0.2, 0.3])
    assert jac.point().shape == (3,)
    assert jac.jacobian(mb, mbc).shape == (6, 1)
    assert jac.jacobian(mb, mbc, sva.PTransformd.Identity()).shape == (6, 1)
    assert jac.jacobianDot(mb, mbc).shape == (6, 1)
    assert jac.bodyJacobian(mb, mbc).shape == (6, 1)
    assert jac.bodyJacobianDot(mb, mbc).shape == (6, 1)
    assert jac.vectorJacobian(mb, mbc, np.zeros(3)).shape == (6, 1)
    assert jac.vectorBodyJacobian(mb, mbc, np.zeros(3)).shape == (6, 1)
    assert jac.velocity(mb, mbc).angular().shape == (3,)
    assert jac.velocity(mb, mbc, sva.PTransformd.Identity()).linear().shape == (3,)
    assert jac.bodyVelocity(mb, mbc).angular().shape == (3,)
    assert jac.normalAcceleration(mb, mbc).linear().shape == (3,)
    assert jac.bodyNormalAcceleration(mb, mbc).linear().shape == (3,)

    inverse = rbdyn.InverseDynamics(mb)
    inverse.inverseDynamics(mb, mbc)
    inverse.inverseDynamicsNoInertia(mb, mbc)
    forward = rbdyn.ForwardDynamics(mb)
    forward.computeH(mb, mbc)
    forward.computeC(mb, mbc)
    forward.forwardDynamics(mb, mbc)
    assert forward.H().shape == (1, 1)
    assert rbdyn.Coriolis(mb).coriolis(mb, mbc).shape == (1, 1)

    com = rbdyn.CoMJacobian(mb)
    assert list(com.weight()) == [1.0, 1.0]
    assert com.jacobian(mb, mbc).shape == (3, 1)
    com.jacobianDot(mb, mbc)
    com.velocity(mb, mbc)
    com.normalAcceleration(mb, mbc)
    dummy = rbdyn.CoMJacobianDummy(mb)
    assert dummy.jacobian(mb, mbc).shape == (3, 1)
    cmm = rbdyn.CentroidalMomentumMatrix(mb)
    com_position = rbdyn.computeCoM(mb, mbc)
    cmm.computeMatrix(mb, mbc, com_position)
    cmm.computeMatrixDot(mb, mbc, com_position, np.zeros(3))
    cmm.computeMatrixAndMatrixDot(mb, mbc, com_position, np.zeros(3))
    cmm.momentum(mb, mbc, com_position)
    assert cmm.matrix().shape == (6, 1)
    rbdyn.IDIM(mb).computeY(mb, mbc)

    assert rbdyn.computeCoM(mb, mbc).shape == (3,)
    assert rbdyn.computeCoMVelocity(mb, mbc).shape == (3,)
    assert rbdyn.computeCoMAcceleration(mb, mbc).shape == (3,)
    rbdyn.computeCentroidalMomentum(mb, mbc, com_position)
    rbdyn.computeCentroidalMomentumDot(mb, mbc, com_position, np.zeros(3))
    assert rbdyn.computeCentroidalZMP(
        mbc, np.zeros(3), np.array([0, 0, -9.81]), 0.1
    ).shape == (3,)
    assert rbdyn.IMPhi(sva.MotionVecd(np.zeros(6))).shape == (6, 10)
    rbdyn.eulerIntegration(mb, mbc, 0.01)


def test_extended_cpp_api_bindings(parsed):
    mb, mbc = parsed.mb, parsed.mbc

    assert rbdyn.imagePointJacobian(np.array([0.1, 0.2]), 1.0).shape == (2, 6)
    assert rbdyn.imagePointJacobian(np.array([0.1, 0.2, 1.0])).shape == (2, 6)
    assert rbdyn.imagePointJacobianDot(
        np.array([0.1, 0.2]), np.zeros(2), 1.0, 0.0
    ).shape == (2, 6)
    assert rbdyn.poseJacobian(np.eye(3)).shape == (6, 6)
    assert rbdyn.depthDotJacobian(np.zeros(2), 1.0).shape == (6,)
    angle, axis = rbdyn.getAngleAxis(np.eye(3))
    assert angle == 0.0 and axis.shape == (3,)
    assert rbdyn.getSkewSym(np.ones(3)).shape == (3, 3)

    quaternion, warning = rbdyn.SO3Integration(
        sva.Quaternion(np.array([1.0, 0.0, 0.0, 0.0])),
        np.zeros(3),
        np.zeros(3),
        0.01,
    )
    assert isinstance(quaternion, sva.Quaternion) and isinstance(warning, bool)
    assert len(rbdyn.jointIntegration(rbdyn.Joint.Rev, [0.0], [0.0], 0.01)) == 1
    rbdyn.sIntegration(mb, mbc, 0.01)

    forward = rbdyn.ForwardDynamics(mb)
    forward.computeHIr(mb)
    assert forward.HIr().shape == (mb.nrDof(), mb.nrDof())

    jac = rbdyn.Jacobian(mb, "tip", "base", np.zeros(3))
    jacobian = jac.jacobian(mb, mbc)
    expanded = jac.expand(mb, jacobian)
    assert expanded.size > 0
    blocks = jac.compactPath(mb)
    assert all(isinstance(block, rbdyn.Block) for block in blocks)
    result = np.zeros_like(expanded)
    jac.expandAdd(mb, jacobian, result)
    jac.addFullJacobian(mb, jacobian, result)

    com = rbdyn.CoMJacobian(mb)
    com.jacobian(mb, mbc)
    com.jacobianDot(mb, mbc)
    assert com.jacobian().shape == (3, mb.nrDof())
    assert com.jacobianDot().shape == (3, mb.nrDof())

    inertia = mb.body(0).inertia()
    assert np.allclose(
        rbdyn.inertiaToVector(rbdyn.vectorToInertia(rbdyn.inertiaToVector(inertia))),
        rbdyn.inertiaToVector(inertia),
    )


def test_parser_objects_strings_files_options_and_errors(tmp_path):
    urdf = rbdyn.parsers.from_urdf(URDF)
    filtered = rbdyn.parsers.from_urdf(
        URDF, fixed=False, filteredLinks=["tip"], withVirtualLinks=False
    )
    yaml = rbdyn.parsers.from_yaml(YAML)
    assert urdf.name == b"test" and yaml.name == b"test"
    assert len(urdf.visual) == 1
    assert len(urdf.collision) == 0
    assert len(urdf.limits.lower) == 1
    assert len(urdf.limits.upper) == 1
    assert len(urdf.limits.velocity) == 1
    assert len(urdf.limits.torque) == 1
    assert urdf.visual
    assert filtered.mb.nrBodies() == 1
    visual = next(iter(urdf.visual.values()))[0]
    assert visual.geometry.type == rbdyn.parsers.Geometry.BOX
    assert visual.geometry.data.size.tolist() == [1, 2, 3]
    assert type(rbdyn.parsers.GeometryBox()) is not type(
        rbdyn.parsers.GeometryCylinder()
    )
    mesh = rbdyn.parsers.GeometryMesh()
    mesh.filename = "mesh.dae"
    mesh.scaleV = np.ones(3)
    assert mesh.filename == "mesh.dae"
    visual = rbdyn.parsers.Visual()
    visual.name = "visual"
    assert visual.name == "visual"
    limits = rbdyn.parsers.Limits()
    assert limits.lower == {}
    assert rbdyn.parsers.to_urdf(urdf).startswith("<robot")
    assert "robot:" in rbdyn.parsers.to_yaml(yaml)
    assert rbdyn.parsers.prefix_path("/root/mesh.dae") == "file:///root/mesh.dae"

    urdf_path = tmp_path / "model.urdf"
    yaml_path = tmp_path / "model.yaml"
    urdf_path.write_text(URDF)
    yaml_path.write_text(YAML)
    assert rbdyn.parsers.from_urdf_file(str(urdf_path)).name == b"test"
    assert rbdyn.parsers.from_yaml_file(str(yaml_path)).name == b"test"
    assert rbdyn.parsers.from_file(str(urdf_path)).name == b"test"
    with pytest.raises((RuntimeError, ValueError, OSError)):
        rbdyn.parsers.from_urdf("<robot")
    with pytest.raises((RuntimeError, ValueError, OSError)):
        rbdyn.parsers.from_file(str(tmp_path / "missing.urdf"))

    geometry = rbdyn.parsers.Geometry()
    geometry.type = rbdyn.parsers.Geometry.BOX
    assert geometry.type == rbdyn.parsers.Geometry.BOX
    for value in (
        rbdyn.parsers.GeometryBox(),
        rbdyn.parsers.GeometryCylinder(),
        rbdyn.parsers.GeometrySphere(),
        rbdyn.parsers.GeometrySuperellipsoid(),
        rbdyn.parsers.GeometryMesh(),
    ):
        assert value is not None
    color = rbdyn.parsers.MaterialColor()
    color.r, color.g, color.b, color.a = 1.0, 0.5, 0.25, 1.0
    texture = rbdyn.parsers.MaterialTexture()
    texture.filename = "texture.png"
    material = rbdyn.parsers.Material()
    material.type = rbdyn.parsers.MaterialType.COLOR
    assert color.a == 1.0 and texture.filename == "texture.png"
    assert material.type == rbdyn.parsers.MaterialType.COLOR


def test_pickle_and_subprocess_shutdown():
    result = rbdyn.parsers.from_urdf(URDF)
    for value in (result.mb.body(0), result.mb.joint(1), result.mb):
        restored = pickle.loads(pickle.dumps(value))
        assert type(restored) is type(value)

    joints = [
        rbdyn.Joint(rbdyn.Joint.Rev, [0, 0, 1], True, "rev"),
        rbdyn.Joint(rbdyn.Joint.Prism, [1, 0, 0], False, "prism"),
        rbdyn.Joint(rbdyn.Joint.Spherical, False, "spherical"),
        rbdyn.Joint(rbdyn.Joint.Planar, True, "planar"),
        rbdyn.Joint(rbdyn.Joint.Cylindrical, [0, 1, 0], True, "cylindrical"),
        rbdyn.Joint(rbdyn.Joint.Free, True, "free"),
        rbdyn.Joint(rbdyn.Joint.Fixed, False, "fixed"),
    ]
    for joint in joints:
        restored = pickle.loads(pickle.dumps(joint))
        assert restored.type() == joint.type()
        assert restored.name() == joint.name()
        assert restored.direction() == joint.direction()

    bodies = [
        rbdyn.Body(sva.RBInertiad(1.0, np.zeros(3), np.eye(3)), f"body{i}")
        for i in range(7)
    ]
    multibody = rbdyn.MultiBody(
        bodies,
        joints,
        list(range(-1, 6)),
        list(range(7)),
        list(range(-1, 6)),
        [sva.PTransformd(np.array([0.0, float(i), 0.0])) for i in range(7)],
    )
    restored = pickle.loads(pickle.dumps(multibody))
    assert [body.name() for body in restored.bodies()] == [
        body.name() for body in bodies
    ]
    assert [joint.name() for joint in restored.joints()] == [
        joint.name() for joint in joints
    ]
    assert list(restored.predecessors()) == list(multibody.predecessors())
    assert list(restored.successors()) == list(multibody.successors())
    assert list(restored.parents()) == list(multibody.parents())
    assert list(restored.transforms()) == list(multibody.transforms())

    code = "import pickle, rbdyn; b=rbdyn.Body(); assert pickle.loads(pickle.dumps(b)) == b"
    subprocess.run([sys.executable, "-c", code], check=True)
