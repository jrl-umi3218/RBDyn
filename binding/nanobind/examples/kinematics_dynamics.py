"""Run kinematics, center-of-mass, and dynamics computations."""

import numpy as np
import rbdyn
import sva


def make_model():
    bodies = [
        rbdyn.Body(sva.RBInertiad(1.0, np.zeros(3), np.eye(3)), "base"),
        rbdyn.Body(sva.RBInertiad(2.0, np.zeros(3), np.eye(3)), "tip"),
    ]
    joints = [
        rbdyn.Joint(rbdyn.Joint.Fixed, True, "base_joint"),
        rbdyn.Joint(rbdyn.Joint.Rev, [0.0, 0.0, 1.0], True, "shoulder"),
    ]
    return rbdyn.MultiBody(
        bodies,
        joints,
        [-1, 0],
        [0, 1],
        [-1, 0],
        [sva.PTransformd.Identity(), sva.PTransformd(np.array([0.0, 1.0, 0.0]))],
    )


def main():
    model = make_model()
    config = rbdyn.MultiBodyConfig(model)
    config.q[1][0] = 0.5
    q_view = config.q[1].numpy()
    q_view[0] = 0.5
    rbdyn.forwardKinematics(model, config)
    rbdyn.forwardVelocity(model, config)

    com = rbdyn.computeCoM(model, config)
    parameters = rbdyn.paramToVector(model, config.q)
    jacobian = rbdyn.Jacobian(model, "tip", [0.0, 0.0, 0.0])
    jacobian_value = jacobian.jacobian(model, config)
    dynamics = rbdyn.InverseDynamics(model)
    dynamics.inverseDynamics(model, config)

    print(f"center of mass: {com.tolist()}")
    print(f"parameter vector: {parameters.tolist()}")
    print(f"joint view shares storage: {q_view[0] == config.q[1][0]}")
    print(f"tip Jacobian shape: {jacobian_value.shape}")
    print(f"joint torque entries: {len(config.jointTorque)}")
    print(f"gravity: {config.gravity.tolist()}")


if __name__ == "__main__":
    main()
