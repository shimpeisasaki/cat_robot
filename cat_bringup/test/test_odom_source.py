"""No hardware or ROS graph: numerical conversion and publication contract."""
import importlib.util
from importlib.machinery import SourceFileLoader
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped

loader = SourceFileLoader('odom_source_impl', str(Path(__file__).parents[1]/'scripts/odom_source'))
spec = importlib.util.spec_from_loader(loader.name, loader)
impl = importlib.util.module_from_spec(spec)
loader.exec_module(impl)


def subject(source):
    tf = TransformStamped()
    tf.transform.rotation.w = 1.
    # T_camera_base, camera 0.27m behind and 0.56m above base.
    tf.transform.translation.x = .27
    tf.transform.translation.z = -.56
    obj = NS(source=source, pose_mode='planar', failed=False, origin=None, previous=None, last_stamp=None,
             input_frames=None, jump_since=None, jump_grace=.5,
             pub=Mock(), tf=Mock(), buffer=Mock(), get_logger=Mock(),
             get_clock=lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000)))
    obj.buffer.lookup_transform.return_value = tf
    obj.receive = lambda msg: impl.OdomSource.receive(obj, msg)
    obj.fail = lambda reason: impl.OdomSource.fail(obj, reason)
    return obj


def message(t=10., wheel=False):
    msg = Odometry()
    msg.header.stamp.sec = int(t)
    msg.header.stamp.nanosec = round((t-int(t))*1e9)
    msg.header.frame_id = 'wheel_odom' if wheel else 'zed_odom'
    msg.child_frame_id = 'base_link' if wheel else 'zed_camera_link'
    msg.pose.pose.orientation.w = 1.
    return msg


def test_wheel_relay_and_single_tf():
    obj = subject('wheel'); msg = message(wheel=True)
    msg.pose.pose.position.x = 3.
    msg.twist.twist.linear.x = .2
    impl.OdomSource.receive(obj, msg)
    out = obj.pub.publish.call_args.args[0]
    assert out.header.frame_id == 'odom' and out.child_frame_id == 'base_link'
    assert out.pose.pose.position.x == 3. and out.twist.twist.linear.x == .2
    assert msg.header.frame_id == 'wheel_odom'
    assert obj.tf.sendTransform.call_count == 1


def test_vio_zero_origin_translation_and_velocity():
    obj = subject('vio'); msg = message(9.9)
    impl.OdomSource.receive(obj, msg)
    assert obj.pub.publish.call_args.args[0].pose.pose.position.x == 0.
    msg = message(); msg.pose.pose.position.x = .02
    impl.OdomSource.receive(obj, msg)
    out = obj.pub.publish.call_args.args[0]
    assert np.isclose(out.pose.pose.position.x, .02)
    assert np.isclose(out.twist.twist.linear.x, .2)
    assert out.pose.pose.position.z == 0.


def test_camera_lever_arm_during_base_spin():
    obj = subject('vio')
    impl.OdomSource.receive(obj, message(9.9))
    msg = message()
    theta = .05
    # Base remains at x=.27; the rear-mounted camera moves around it.
    msg.pose.pose.position.x = .27*(1-np.cos(theta))
    msg.pose.pose.position.y = -.27*np.sin(theta)
    msg.pose.pose.orientation.z = np.sin(theta/2)
    msg.pose.pose.orientation.w = np.cos(theta/2)
    impl.OdomSource.receive(obj, msg)
    out = obj.pub.publish.call_args.args[0]
    assert abs(out.pose.pose.position.x) < 1e-10
    assert abs(out.pose.pose.position.y) < 1e-10
    assert abs(out.twist.twist.linear.x) < 1e-10
    assert np.isclose(out.twist.twist.angular.z, .5)


def test_gap_latches_output_off():
    obj = subject('vio'); obj.last_stamp = 8.
    impl.OdomSource.receive(obj, message())
    assert obj.failed
    obj.pub.publish.assert_not_called()


def test_single_pose_jump_is_dropped_and_good_sample_recovers():
    obj = subject('vio')
    impl.OdomSource.receive(obj, message(9.9))
    msg = message(); msg.pose.pose.position.x = 5.
    impl.OdomSource.receive(obj, msg)
    assert not obj.failed and obj.pub.publish.call_count == 1
    msg = message(10.05); msg.pose.pose.position.x = .01
    impl.OdomSource.receive(obj, msg)
    assert not obj.failed and obj.pub.publish.call_count == 2
    assert obj.jump_since is None


def test_pose_jumps_inside_grace_period_do_not_latch_output_off():
    obj = subject('vio')
    impl.OdomSource.receive(obj, message(9.5))
    msg = message(9.51); msg.pose.pose.position.x = 5.
    impl.OdomSource.receive(obj, msg)
    msg = message(10.0); msg.pose.pose.position.x = 5.1
    impl.OdomSource.receive(obj, msg)
    assert not obj.failed and obj.pub.publish.call_count == 1


def test_pose_jumps_beyond_grace_period_latch_output_off():
    obj = subject('vio')
    impl.OdomSource.receive(obj, message(9.5))
    msg = message(9.51); msg.pose.pose.position.x = 5.
    impl.OdomSource.receive(obj, msg)
    msg = message(10.01); msg.pose.pose.position.x = 5.1
    impl.OdomSource.receive(obj, msg)
    assert obj.failed and obj.pub.publish.call_count == 1


def test_old_and_duplicate_messages_not_republished():
    obj = subject('wheel')
    impl.OdomSource.receive(obj, message(1., wheel=True))
    assert obj.pub.publish.call_count == 0
    impl.OdomSource.receive(obj, message(wheel=True))
    impl.OdomSource.receive(obj, message(wheel=True))
    assert obj.pub.publish.call_count == 1


def test_yaw_wrap():
    v = impl.velocity(np.array([0., 0., np.pi-.01]), np.array([0., 0., -np.pi+.01]), .1)
    assert np.isclose(v[2], .2)


def test_starting_heading_normalized():
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('z', 1.2).as_matrix()
    t[:3, 3] = [2., 3., .5]
    assert np.allclose(impl.origin_for(t)@t, np.eye(4))


def spatial_message(obj, base, stamp):
    mounting = obj.buffer.lookup_transform.return_value.transform
    camera = base @ np.linalg.inv(impl.matrix(mounting.translation, mounting.rotation))
    msg = message(stamp)
    msg.header.frame_id = 'zed_map'
    for axis, value in zip(('x', 'y', 'z'), camera[:3, 3]):
        setattr(msg.pose.pose.position, axis, float(value))
    for axis, value in zip(('x', 'y', 'z', 'w'), Rotation.from_matrix(camera[:3, :3]).as_quat()):
        setattr(msg.pose.pose.orientation, axis, float(value))
    return msg


def test_spatial_vio_preserves_slope_height_and_attitude_in_single_tf():
    obj = subject('vio')
    obj.pose_mode = 'spatial'
    base = np.eye(4)
    base[:3, :3] = Rotation.from_euler('xyz', [.05, -.12, .7]).as_matrix()
    base[:3, 3] = [2., 3., .2]
    origin = impl.origin_for(base)
    impl.OdomSource.receive(obj, spatial_message(obj, base, 9.9))
    base[:3, 3] += [.01, .01, .005]
    base[:3, :3] = base[:3, :3] @ Rotation.from_euler('xyz', [.02, -.01, 0.]).as_matrix()
    impl.OdomSource.receive(obj, spatial_message(obj, base, 10.))
    out = obj.pub.publish.call_args.args[0]
    actual = impl.matrix(out.pose.pose.position, out.pose.pose.orientation)
    assert np.allclose(actual, origin @ base)
    assert np.isclose(out.pose.pose.position.z, .005)
    assert abs(out.pose.pose.orientation.x) > .001
    assert abs(out.pose.pose.orientation.y) > .001
    tf = obj.tf.sendTransform.call_args.args[0]
    assert np.allclose(impl.matrix(tf.transform.translation, tf.transform.rotation), actual)
    assert obj.tf.sendTransform.call_count == 2
    assert np.all(np.diag(np.array(out.pose.covariance).reshape(6, 6)) < 1e6)


def test_spatial_velocity_uses_body_frame_and_pitch_rate():
    previous = np.eye(4)
    current = np.eye(4)
    current[:3, :3] = Rotation.from_euler('y', -.1).as_matrix()
    current[:3, 3] = current[:3, :3] @ [.02, 0., 0.]
    speed = impl.spatial_velocity(previous, current, .1)
    assert np.allclose(speed[:3], [.2, 0., 0.])
    assert np.allclose(speed[3:], [0., -1., 0.])


def test_spatial_camera_lever_arm_during_pitch_does_not_translate_base():
    obj = subject('vio')
    obj.pose_mode = 'spatial'
    base = np.eye(4)
    impl.OdomSource.receive(obj, spatial_message(obj, base, 9.9))
    base[:3, :3] = Rotation.from_euler('y', .05).as_matrix()
    impl.OdomSource.receive(obj, spatial_message(obj, base, 10.))
    out = obj.pub.publish.call_args.args[0]
    p = out.pose.pose.position
    assert np.allclose([p.x, p.y, p.z], 0.)
    v = out.twist.twist.linear
    assert np.allclose([v.x, v.y, v.z], 0.)
    assert np.isclose(out.twist.twist.angular.y, .5)


def test_spatial_vertical_jump_is_dropped_and_gap_latches_off():
    obj = subject('vio')
    obj.pose_mode = 'spatial'
    base = np.eye(4)
    impl.OdomSource.receive(obj, spatial_message(obj, base, 9.5))
    base[2, 3] = 5.
    impl.OdomSource.receive(obj, spatial_message(obj, base, 9.51))
    assert not obj.failed and obj.pub.publish.call_count == 1
    impl.OdomSource.receive(obj, spatial_message(obj, base, 10.01))
    assert obj.failed and obj.pub.publish.call_count == 1


def test_spatial_roll_jump_is_rejected_even_when_yaw_is_unchanged():
    obj = subject('vio')
    obj.pose_mode = 'spatial'
    base = np.eye(4)
    impl.OdomSource.receive(obj, spatial_message(obj, base, 9.9))
    base[:3, :3] = Rotation.from_euler('x', 1.).as_matrix()
    impl.OdomSource.receive(obj, spatial_message(obj, base, 10.))
    assert obj.pub.publish.call_count == 1


@pytest.mark.parametrize('mount_pitch', [0., 6., 10., 12., 15.])
@pytest.mark.parametrize('initial_pitch', [-5., 0., 5.])
def test_world_pose_preserves_initial_slope_and_removes_camera_mount(mount_pitch, initial_pitch):
    obj = subject('vio')
    obj.pose_mode = 'spatial'
    mount = np.eye(4)
    mount[:3, :3] = Rotation.from_euler('y', np.deg2rad(mount_pitch)).as_matrix()
    mount[:3, 3] = [-.285, 0., .55]
    inverse = np.linalg.inv(mount)
    tf = obj.buffer.lookup_transform.return_value.transform
    for axis, value in zip(('x', 'y', 'z'), inverse[:3, 3]):
        setattr(tf.translation, axis, float(value))
    for axis, value in zip(('x', 'y', 'z', 'w'), Rotation.from_matrix(inverse[:3, :3]).as_quat()):
        setattr(tf.rotation, axis, float(value))
    body = np.eye(4)
    body[:3, :3] = Rotation.from_euler('xyz', [.02, np.deg2rad(initial_pitch), .7]).as_matrix()
    body[:3, 3] = [2., 3., .5]
    origin = impl.origin_for(body)
    for stamp in [9.9, 10.]:
        raw = spatial_message(obj, body, stamp)
        pose = PoseWithCovarianceStamped(header=raw.header, pose=raw.pose)
        impl.OdomSource.receive_pose(obj, pose)
        out = obj.pub.publish.call_args.args[0]
        assert np.allclose(impl.matrix(out.pose.pose.position, out.pose.pose.orientation), origin @ body)
        body[:3, 3] += [.01, 0., .005]
        body[:3, :3] = body[:3, :3] @ Rotation.from_euler('y', -.01).as_matrix()


def test_spatial_mode_rejects_camera_relative_odometry():
    obj = subject('vio')
    obj.pose_mode = 'spatial'
    impl.OdomSource.receive(obj, message())
    assert obj.pub.publish.call_count == 0
    assert obj.origin is None


def test_spatial_profile_uses_gravity_world_pose_without_loop_closure():
    import yaml
    config = yaml.safe_load((Path(__file__).parents[1]/'config/zed_vio.yaml').read_text())
    settings = config['/**']['ros__parameters']['pos_tracking']
    assert settings['set_gravity_as_origin']
    assert settings['imu_fusion']
    assert settings['publish_odom_pose'] and settings['publish_pose_cov']
    assert not settings['two_d_mode']
    assert not settings['area_memory']
    assert not settings['publish_tf'] and not settings['publish_map_tf']


def lio_message(stamp):
    msg = message(stamp)
    msg.header.frame_id = 'lio_odom'
    msg.child_frame_id = 'livox_imu_link'
    return msg


@pytest.mark.parametrize('mode', ['planar', 'spatial'])
def test_lio_uses_inverted_mount_and_base_velocity(mode):
    obj = subject('lio')
    obj.pose_mode = mode
    # Calibrated horizon_joint and horizon_imu_joint, including the IMU lever arm.
    mount = np.eye(4)
    mount[:3, :3] = Rotation.from_euler('xyz', [178.8742, 9.9861, 0.], degrees=True).as_matrix()
    mount[:3, 3] = [.043542, 0., .314] + mount[:3, :3] @ [-.05512, -.02226, .02970]
    inverse = np.linalg.inv(mount)
    tf = obj.buffer.lookup_transform.return_value.transform
    for axis, value in zip('xyz', inverse[:3, 3]):
        setattr(tf.translation, axis, float(value))
    for axis, value in zip('xyzw', Rotation.from_matrix(inverse[:3, :3]).as_quat()):
        setattr(tf.rotation, axis, float(value))

    base = np.eye(4)
    base[:3, :3] = Rotation.from_euler('xyz', [.04, -.11, .7]).as_matrix()
    base[:3, 3] = [2., 3., -.5]
    origin = impl.origin_for(base)
    for stamp in (9.9, 10.):
        imu = base @ mount
        msg = lio_message(stamp)
        for axis, value in zip('xyz', imu[:3, 3]):
            setattr(msg.pose.pose.position, axis, float(value))
        for axis, value in zip('xyzw', Rotation.from_matrix(imu[:3, :3]).as_quat()):
            setattr(msg.pose.pose.orientation, axis, float(value))
        msg.twist.twist.linear.x = 999.
        obj.receive(msg)
        assert obj.buffer.lookup_transform.call_args.args[:2] == ('livox_imu_link', 'base_link')
        out = obj.pub.publish.call_args.args[0]
        tf = obj.tf.sendTransform.call_args.args[0]
        assert out.header.stamp == tf.header.stamp == msg.header.stamp
        assert out.header.frame_id == tf.header.frame_id == 'odom'
        assert out.child_frame_id == tf.child_frame_id == 'base_link'
        expected = origin @ base
        if mode == 'planar':
            expected[:3, :3] = Rotation.from_euler('z', impl.planar(expected)[2]).as_matrix()
            expected[2, 3] = 0.
        assert np.allclose(impl.matrix(out.pose.pose.position, out.pose.pose.orientation), expected)
        assert np.allclose(impl.matrix(tf.transform.translation, tf.transform.rotation), expected)
        assert abs(out.twist.twist.linear.x) < .1
        base[:3, :3] = Rotation.from_euler('xyz', [.04, -.11, .75]).as_matrix()
        base[2, 3] += .005
    assert obj.tf.sendTransform.call_count == obj.pub.publish.call_count == 2
    if mode == 'planar':
        assert np.isclose(out.twist.twist.angular.z, .5)
        assert np.isclose(out.twist.twist.linear.x, 0.)
    else:
        assert np.isclose(out.twist.twist.linear.z, .05 * base[2, 2])


@pytest.mark.parametrize('fault', ['frame', 'regression', 'gap', 'jump'])
def test_lio_fault_latches_odom_and_tf_without_fallback(fault):
    obj = subject('lio')
    obj.receive(message())  # ZED
    obj.receive(message(wheel=True))
    obj.receive(lio_message(8.))  # stale
    obj.receive(lio_message(10.2))  # future
    assert obj.origin is None
    obj.receive(lio_message(9.6))
    obj.receive(lio_message(9.6))
    if fault == 'frame':
        obj.receive(message(9.7))
    elif fault == 'regression':
        obj.receive(lio_message(9.55))
    elif fault == 'gap':
        obj.get_clock = lambda: NS(now=lambda: NS(nanoseconds=11_000_000_000))
        obj.receive(lio_message(10.9))
    else:
        for stamp in (9.61, 10.12):
            obj.get_clock = lambda: NS(now=lambda: NS(nanoseconds=int(stamp * 1e9)))
            bad = lio_message(stamp)
            bad.pose.pose.position.x = 5.
            obj.receive(bad)
    assert obj.failed
    obj.receive(lio_message(11. if fault == 'gap' else 10.05))
    assert obj.tf.sendTransform.call_count == obj.pub.publish.call_count == 1


@pytest.mark.parametrize('source,mode,topic', [
    ('vio', 'planar', '/zed/zed_node/odom'),
    ('vio', 'spatial', '/zed/zed_node/pose_with_covariance'),
    ('wheel', 'planar', '/wheel_odom'),
    ('wheel', 'spatial', None),
    ('lio', 'planar', '/lio/odom'),
    ('lio', 'spatial', '/lio/odom'),
])
def test_single_input_subscription(monkeypatch, source, mode, topic):
    params = {'source': source, 'pose_mode': mode}
    subscribe = Mock()
    monkeypatch.setattr(impl.Node, '__init__', lambda *args: None)
    monkeypatch.setattr(impl.Node, 'declare_parameter', lambda self, name, default: NS(value=params[name]))
    monkeypatch.setattr(impl.Node, 'get_logger', Mock())
    monkeypatch.setattr(impl.Node, 'create_publisher', Mock())
    monkeypatch.setattr(impl.Node, 'create_subscription', subscribe)
    for name in ('TransformBroadcaster', 'TransformListener', 'Buffer'):
        monkeypatch.setattr(impl, name, Mock())
    if topic is None:
        with pytest.raises(ValueError, match='wheel EKF is planar'):
            impl.OdomSource()
        subscribe.assert_not_called()
        return
    obj = impl.OdomSource()
    pose = source == 'vio' and mode == 'spatial'
    subscribe.assert_called_once_with(PoseWithCovarianceStamped if pose else Odometry, topic,
                                      obj.receive_pose if pose else obj.receive, impl.qos_profile_sensor_data)
