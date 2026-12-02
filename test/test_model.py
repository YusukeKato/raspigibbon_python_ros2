from math import dist
from random import Random
from pathlib import Path

import pytest
import xacro
from ament_index_python.packages import get_package_share_directory

from raspigibbon_python_ros2.model import Model, quaternion
from raspigibbon_python_ros2.pose_goal import Target


@pytest.fixture
def model():
    path = Path(get_package_share_directory('raspigibbon_python_ros2')) / 'urdf/raspigibbon.urdf.xacro'
    xml = xacro.process_file(str(path), mappings={'tcp_offset': '0.061'}).toxml()
    return Model.from_urdf(xml)


def test_published_geometry_and_axis(model):
    assert model.forward((1.1, 0., 0., 0.))[0] == pytest.approx((0., 0., 0.28165))
    upright = Target((0., 0., 0.28165), None, quaternion(1.1, 0.), 1e-6, 1e-6)
    assert upright.candidates(model, [0.]*4)[0] == pytest.approx((1.1, 0., 0., 0.), abs=1e-6)


def test_reachable_quaternions_and_joint_limits(model):
    rng = Random(2604)
    for _ in range(200):
        q = [rng.uniform(low, high) for low, high in model.limits]
        xyz, tilt = model.forward(q)
        goal = Target(xyz, None, quaternion(q[0], tilt), 1e-7, 1e-7)
        candidates = goal.candidates(model, [0.]*4)
        assert any(dist(q, candidate) < 1e-6 for candidate in candidates)


def test_unsupported_roll_and_workspace_boundary(model):
    assert not Target((0., -.09, .22), None, (0., 0., .7071, .7071), .002, .02).candidates(
        model, [0.]*4)
    assert not model.inverse((0., 0., .5), 0., 0.)
    relaxed = Target((0., 0., .282), 0., None, .002, .02)
    assert relaxed.candidates(model, [0.]*4)
