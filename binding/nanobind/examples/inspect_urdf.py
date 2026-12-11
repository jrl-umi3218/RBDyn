"""Inspect an arbitrary URDF using the RBDyn Python bindings."""

import argparse
from pathlib import Path

import rbdyn


def _format_vector(value):
    return "[" + ", ".join(f"{float(item):.6g}" for item in value) + "]"


def _geometry_description(geometry):
    data = geometry.data
    if geometry.type == rbdyn.parsers.Geometry.MESH:
        return f"mesh path={data.filename} scale={_format_vector(data.scaleV)}"
    if geometry.type == rbdyn.parsers.Geometry.BOX:
        return f"box size={_format_vector(data.size)}"
    if geometry.type == rbdyn.parsers.Geometry.CYLINDER:
        return f"cylinder radius={data.radius:.6g} length={data.length:.6g}"
    if geometry.type == rbdyn.parsers.Geometry.SPHERE:
        return f"sphere radius={data.radius:.6g}"
    if geometry.type == rbdyn.parsers.Geometry.SUPERELLIPSOID:
        return (
            f"superellipsoid size={_format_vector(data.size)} "
            f"epsilon1={data.epsilon1:.6g} epsilon2={data.epsilon2:.6g}"
        )
    return "unknown"


def inspect(path):
    result = rbdyn.parsers.from_urdf_file(str(path))
    model = result.mb

    print(
        f"robot: {result.name.decode() if isinstance(result.name, bytes) else result.name}"
    )
    print(
        f"bodies: {model.nrBodies()}, joints: {model.nrJoints()}, dof: {model.nrDof()}"
    )
    total_mass = sum(body.inertia().mass() for body in model.bodies())
    print(f"total mass: {total_mass:.6g}")

    for index, body in enumerate(model.bodies()):
        inertia = body.inertia()
        print(
            f"body[{index}] name={body.name()} mass={inertia.mass():.6g} "
            f"com={_format_vector(inertia.momentum())}"
        )

    for index, joint in enumerate(model.joints()):
        print(
            f"joint[{index}] name={joint.name()} type={joint.type()} "
            f"dof={joint.dof()} parent={model.predecessor(index)} "
            f"child={model.successor(index)}"
        )
        if joint.name() in result.limits.lower:
            lower = result.limits.lower[joint.name()]
            upper = result.limits.upper[joint.name()]
            velocity = result.limits.velocity[joint.name()]
            torque = result.limits.torque[joint.name()]
            print(
                f"  limits lower={_format_vector(lower)} "
                f"upper={_format_vector(upper)} "
                f"velocity={_format_vector(velocity)} "
                f"torque={_format_vector(torque)}"
            )

    for kind, elements in (("visual", result.visual), ("collision", result.collision)):
        for body_name, entries in elements.items():
            for index, entry in enumerate(entries):
                print(
                    f"{kind} body={body_name} index={index} name={entry.name} "
                    f"{_geometry_description(entry.geometry)}"
                )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path, help="path to the URDF file to inspect")
    args = parser.parse_args()
    if not args.urdf.is_file():
        parser.error(f"URDF file does not exist: {args.urdf}")
    try:
        inspect(args.urdf)
    except (OSError, RuntimeError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
