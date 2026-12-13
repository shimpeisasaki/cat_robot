"""Offline checks of the installed Cyber Cat model, without ROS nodes."""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import xacro


def pose(xyz, rpy):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def origin(element):
    return pose(*(np.fromstring(element.get(key), sep=' ') for key in ('xyz', 'rpy')))


@pytest.fixture(params=['true', 'false'])
def model(request):
    path = Path(get_package_share_directory('cat_bringup')) / 'urdf/experiment_robot.urdf.xacro'
    doc = xacro.process_file(str(path), mappings={'use_zed': request.param})
    return ET.fromstring(doc.toxml()), request.param == 'true'


def test_zed_left_lens(model):
    robot, enabled = model
    if not enabled:
        assert robot.find("link[@name='zed_camera_link']") is None
        return
    lens = np.eye(4)
    for name in ('zed_mount_joint', 'zed_camera_center_joint', 'zed_left_camera_joint'):
        lens = lens @ origin(robot.find(f"joint[@name='{name}']/origin"))
    expected = pose([.024501, .0315, .400399], np.deg2rad([0, 6, 0]))
    np.testing.assert_allclose(lens, expected, atol=1e-9)


def test_horizon_calibration_and_housing(model):
    robot, _ = model
    laser = origin(robot.find("joint[@name='horizon_joint']/origin"))
    calibrated = pose([.043542, 0, .301020], np.deg2rad([178.9437, 9.3766, 0]))
    np.testing.assert_allclose(laser, calibrated, atol=1e-9)
    visual = origin(robot.find("link[@name='livox_frame']/visual/origin"))
    export = pose([.043542, 0, .321532], np.deg2rad([180, 25.4, 0]))
    np.testing.assert_allclose(laser @ visual, export, atol=1e-9)


def test_horizon_imu_in_point_cloud_frame(model):
    robot, _ = model
    joint = robot.find("joint[@name='horizon_imu_joint']")
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == 'livox_frame'
    assert joint.find('child').get('link') == 'livox_imu_link'
    expected = pose([-.05512, -.02226, .02970], [0, 0, 0])
    np.testing.assert_allclose(origin(joint.find('origin')), expected, atol=1e-9)
