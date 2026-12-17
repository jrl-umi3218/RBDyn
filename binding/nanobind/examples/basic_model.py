"""Build a small RBDyn model and inspect its Python-facing containers."""

import numpy as np
import rbdyn
import sva


def main():
    body = rbdyn.Body(
        sva.RBInertiad(1.0, np.zeros(3), np.eye(3)),
        "base",
    )
    tip = rbdyn.Body(
        sva.RBInertiad(2.0, np.array([0.0, 0.5, 0.0]), np.eye(3)),
        "tip",
    )
    joint = rbdyn.Joint(rbdyn.Joint.Rev, [0.0, 0.0, 1.0], True, "shoulder")

    model = rbdyn.MultiBody(
        [body, tip],
        [rbdyn.Joint(rbdyn.Joint.Fixed, True, "base_joint"), joint],
        [-1, 0],
        [0, 1],
        [-1, 0],
        [sva.PTransformd.Identity(), sva.PTransformd(np.array([0.0, 1.0, 0.0]))],
    )
    config = rbdyn.MultiBodyConfig(model)
    config.q[1][0] = 0.25

    print(f"bodies: {model.nrBodies()}, joints: {model.nrJoints()}")
    print(f"degrees of freedom: {model.nrDof()}")
    for current_body in model.bodies():
        print(f"body {current_body.name()}: mass={current_body.inertia().mass():.3f}")
    print(f"joint {model.joint(1).name()}: q={config.q[1][0]:.3f}")


if __name__ == "__main__":
    main()
