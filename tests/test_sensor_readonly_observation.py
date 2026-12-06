import json
from types import SimpleNamespace

import pytest
from sensor_msgs.msg import Image, Imu

from tools import run_v014_3v3_sensor_acceptance as observer


def test_observation_rejects_missing_frames_and_malformed_stride():
    image = Image(width=1, height=1, step=3, encoding='rgb8', data=b'\x01\x02\x03')
    with pytest.raises(ValueError, match='frame_id'):
        observer.observation_sample(image)
    image.header.frame_id = 'camera'
    image.step = 0
    with pytest.raises(ValueError, match='Image.step'):
        observer.observation_sample(image)
    image.step = 4
    image.data = b'\x01\x02\x03\xff'
    image.header.stamp.sec = 7
    row = observer.observation_sample(image)
    assert row['source_stamps_ns'] == [7_000_000_000]
    assert row['bytes'] == 4
    assert image.header.stamp.sec == 7


def test_imu_unavailable_orientation_is_not_fabricated():
    imu = Imu()
    imu.header.frame_id = 'imu'
    imu.orientation.w = 0.
    with pytest.raises(ValueError, match='zero quaternion'):
        observer.observation_sample(imu)
    imu.orientation_covariance[0] = -1
    assert observer.observation_sample(imu)['orientation_available'] is False
    imu.angular_velocity.x = float('nan')
    with pytest.raises(ValueError, match='nonfinite'):
        observer.observation_sample(imu)


def test_absent_topic_or_messages_never_pass():
    graph = {'types': [], 'publishers': [], 'subscribers': []}
    row = observer.observation_summary([], graph, 'sensor_msgs/msg/Image', 10.)
    assert row['status'] == 'NOT_TESTED'
    assert row['receipt_rate_over_window_hz'] is None
    assert row['source_stamp_rate_hz'] is None


def test_frequency_keeps_source_and_receipt_clocks_separate():
    graph = {'types': ['rosgraph_msgs/msg/Clock'], 'publishers': [{'node_name': 'clock'}]}
    samples = [{'receipt_monotonic_s': wall, 'source_stamps_ns': [stamp], 'frame_ids': []}
               for wall, stamp in [(10., 1_000_000_000), (10.5, 1_000_000_000), (11., 2_000_000_000)]]
    row = observer.observation_summary(samples, graph, 'rosgraph_msgs/msg/Clock', 2.)
    assert row['receipt_interval_rate_hz'] == 2.
    assert row['duplicate_stamp_pairs'] == 1
    assert row['source_stamp_rate_hz'] is None
    assert row['status'] == 'ROS_MESSAGES_OBSERVED'


def test_malformed_message_is_fail_even_with_valid_receipts():
    samples = [{'receipt_monotonic_s': 1., 'error': 'bad'}]
    graph = {'types': ['sensor_msgs/msg/Image'], 'publishers': [{'node_name': 'camera'}]}
    assert observer.observation_summary(samples, graph, 'sensor_msgs/msg/Image', 1.)['status'] == 'FAIL'


def test_observe_only_never_creates_control_publishers_and_fails_empty_graph(tmp_path, monkeypatch):
    calls, subscriptions = [], {}
    node = SimpleNamespace(
        create_subscription=lambda message_type, topic, callback, qos: subscriptions.update({topic: qos}),
        get_topic_names_and_types=lambda: [],
        get_publishers_info_by_topic=lambda topic: [],
        get_subscriptions_info_by_topic=lambda topic: [],
        destroy_node=lambda: calls.append('destroy'),
    )
    # No create_publisher method exists on this double: a control path cannot run.
    monkeypatch.setattr(observer.rclpy, 'init', lambda **kwargs: calls.append(kwargs))
    monkeypatch.setattr(observer.rclpy, 'create_node', lambda *args, **kwargs: node)
    monkeypatch.setattr(observer.rclpy, 'spin_once', lambda *args, **kwargs: None)
    monkeypatch.setattr(observer.rclpy, 'shutdown', lambda: calls.append('shutdown'))
    out = tmp_path / 'observation'
    assert observer.observe_only(57, .001, out) == 1
    result = json.loads((out / 'RESULT.json').read_text())
    assert result['status'] == 'INCOMPLETE_OBSERVATION'
    assert result['first_messages'] == {}
    assert len(subscriptions) == 7
    assert '/tf' in subscriptions
    assert result['topic_overrides'] == {}
    static = subscriptions['/tf_static']
    assert static.reliability == observer.QoSReliabilityPolicy.RELIABLE
    assert static.durability == observer.QoSDurabilityPolicy.TRANSIENT_LOCAL
    assert all(qos.reliability == observer.QoSReliabilityPolicy.BEST_EFFORT
               for topic, qos in subscriptions.items() if topic != '/tf_static')
    assert not any('cmd' in topic for topic in subscriptions)
    assert calls[0]['domain_id'] == 57
    with pytest.raises(FileExistsError):
        observer.observe_only(57, .001, out)


def test_observation_retains_midrun_publishers_after_they_disappear(tmp_path, monkeypatch):
    from rosgraph_msgs.msg import Clock

    ticks, subscriptions = [0.], {}
    def alive():
        return 0. < ticks[0] < 2.8
    info = SimpleNamespace(
        node_name='isaac_clock', node_namespace='/', topic_type='rosgraph_msgs/msg/Clock',
        endpoint_gid=[1]*16, qos_profile=observer.QoSProfile(depth=1),
    )
    subscriber = SimpleNamespace(**{**vars(info), 'node_name': 'observer', 'endpoint_gid': [2]*16})
    node = SimpleNamespace(
        create_subscription=lambda typ, topic, callback, qos: subscriptions.update({topic: callback}),
        get_topic_names_and_types=lambda: [('/clock', ['rosgraph_msgs/msg/Clock'])] if alive() else [],
        get_publishers_info_by_topic=lambda topic: [info] if topic == '/clock' and alive() else [],
        get_subscriptions_info_by_topic=lambda topic: [subscriber] if topic == '/clock' and alive() else [],
        destroy_node=lambda: None,
    )
    def spin(*args, **kwargs):
        ticks[0] += .4
        if alive():
            message = Clock()
            message.clock.sec = int(ticks[0])
            message.clock.nanosec = int((ticks[0] % 1) * 1e9)
            subscriptions['/clock'](message)
    monkeypatch.setattr(observer.time, 'monotonic', lambda: ticks[0])
    monkeypatch.setattr(observer.rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(observer.rclpy, 'create_node', lambda *args, **kwargs: node)
    monkeypatch.setattr(observer.rclpy, 'spin_once', spin)
    monkeypatch.setattr(observer.rclpy, 'shutdown', lambda: None)
    out = tmp_path / 'midrun'
    assert observer.observe_only(0, 3., out, tf_topic='/tf_isaac_raw') == 1  # Other required streams are absent.
    result = json.loads((out / 'RESULT.json').read_text())
    clock = result['topics']['clock']
    assert clock['count'] > 2
    assert clock['status'] == 'ROS_MESSAGES_OBSERVED'
    assert not result['initial_graph']['clock']['publishers']
    assert not result['final_graph']['clock']['publishers']
    assert len(clock['graph']['publishers']) == 1
    assert clock['graph']['publishers'][0]['gid'] == [1]*16
    assert clock['graph']['publishers'][0]['qos']['depth'] == 1
    assert len(result['graph_snapshots']) >= 4

    assert len(clock['graph']['subscribers']) == 1
    assert clock['graph']['subscribers'][0]['gid'] == [2]*16
    assert '/tf_isaac_raw' in subscriptions and '/tf' not in subscriptions
    assert result['topic_overrides'] == {'tf_topic': '/tf_isaac_raw'}
    assert result['topics']['tf']['graph']['topic'] == '/tf_isaac_raw'
