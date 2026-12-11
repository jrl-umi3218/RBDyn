import gc
import pickle
import subprocess
import sys

import rbdyn


def test_legacy_constants_and_nested_mutability():
    joint = rbdyn.Joint(rbdyn.Joint.Rev, [0, 0, 1], True, "joint")
    assert joint.type() == rbdyn.Joint.Rev
    mbc = rbdyn.MultiBodyConfig()
    mbc.q.resize(1)
    mbc.q[0].append(1.0)
    mbc.q[0][0] = 2.0
    assert mbc.q[0][0] == 2.0


def test_pickle_body_joint():
    body = rbdyn.Body()
    joint = rbdyn.Joint(rbdyn.Joint.Fixed, True, "fixed")
    assert pickle.loads(pickle.dumps(body)) == body
    assert pickle.loads(pickle.dumps(joint)) == joint


def test_pickle_roundtrip_exits_cleanly():
    code = """
import pickle
import rbdyn
body = rbdyn.Body()
joint = rbdyn.Joint(rbdyn.Joint.Rev, [1, 0, 0], True, "joint")
assert pickle.loads(pickle.dumps(body)) == body
assert pickle.loads(pickle.dumps(joint)) == joint
"""
    subprocess.run([sys.executable, "-c", code], check=True)


def test_raw_vector_fields_are_mutable():
    mbc = rbdyn.MultiBodyConfig()
    mbc.jointTorque.append([1.0])
    mbc.jointTorque[0][0] = 2.0
    assert mbc.jointTorque[0][0] == 2.0


def test_nested_vector_keeps_owner_alive():
    mbc = rbdyn.MultiBodyConfig()
    mbc.q.resize(1)
    row = mbc.q[0]
    del mbc
    gc.collect()
    row.append(3.0)
    assert row[0] == 3.0
