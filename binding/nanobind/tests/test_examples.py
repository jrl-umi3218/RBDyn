import subprocess
import sys
from pathlib import Path

EXAMPLES = Path(__file__).parents[1] / "examples"
URDF = """\
<robot name="sample">
  <link name="base">
    <inertial><mass value="1"/>
      <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <link name="tip">
    <inertial><mass value="2"/>
      <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
    <visual><geometry><box size="1 2 3"/></geometry></visual>
    <collision><geometry><mesh filename="collision.stl"/></geometry></collision>
  </link>
  <joint name="hinge" type="revolute">
    <parent link="base"/><child link="tip"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" velocity="2" effort="3"/>
  </joint>
</robot>
"""


def run_example(name, *args, cwd=None):
    result = subprocess.run(
        [sys.executable, str(EXAMPLES / name), *map(str, args)],
        cwd=cwd,
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    return result


def test_basic_and_kinematics_examples():
    basic = run_example("basic_model.py")
    assert "body base: mass=1.000" in basic.stdout
    assert "joint shoulder: q=0.250" in basic.stdout

    dynamics = run_example("kinematics_dynamics.py")
    assert "tip Jacobian shape: (6, 1)" in dynamics.stdout
    assert "center of mass:" in dynamics.stdout
    assert "joint view shares storage: True" in dynamics.stdout


def test_numpy_coordinates_example():
    result = run_example("numpy_coordinates.py")
    assert "initially within limits: True" in result.stdout
    assert "write-back matches NumPy result: True" in result.stdout


def test_urdf_inspector_from_arbitrary_working_directory(tmp_path):
    urdf_path = tmp_path / "sample.urdf"
    urdf_path.write_text(URDF)
    result = run_example("inspect_urdf.py", urdf_path, cwd=tmp_path)
    assert "robot: sample" in result.stdout
    assert "total mass: 3" in result.stdout
    assert "body[0] name=base mass=1" in result.stdout
    assert "joint[1] name=hinge" in result.stdout
    assert "limits lower=[-1]" in result.stdout
    assert "visual body=tip index=0" in result.stdout
    assert "box size=[1, 2, 3]" in result.stdout
    assert "collision body=tip index=0" in result.stdout
    assert "mesh path=collision.stl" in result.stdout


def test_urdf_inspector_reports_missing_path(tmp_path):
    completed = subprocess.run(
        [
            sys.executable,
            str(EXAMPLES / "inspect_urdf.py"),
            str(tmp_path / "missing.urdf"),
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    assert completed.returncode != 0
    assert "URDF file does not exist" in completed.stderr
