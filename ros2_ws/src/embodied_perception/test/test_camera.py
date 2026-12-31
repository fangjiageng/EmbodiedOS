"""合成输入只测试契约，真实几何由 scripts/camera_evaluate.py 独立核对。"""
from dataclasses import replace

from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException

from embodied_perception.frames import Pairs, lookup
from embodied_perception.geometry import (BASE, OPTICAL, PROFILE, Frame, apply, camera_model,
                                          depth_meters, locate_pixel, project, sample, transform,
                                          unproject)


def test_math():
    k = np.array([[600, 0, 320], [0, 600, 240], [0, 0, 1]])
    p = unproject(k, 380, 270, .8)
    assert p == pytest.approx([.08, .04, .8])
    assert project(k, p) == pytest.approx([380, 270])
    assert unproject(k, 320, 240, .8) == pytest.approx([0, 0, .8])
    assert unproject(k, 380, 270, np.linalg.norm(p), radial=True) == pytest.approx(p)
    t = transform([1, 2, 3], [0, 0, 2**-.5, 2**-.5])
    assert apply(t, p) == pytest.approx([.96, 2.08, 3.8])
    assert apply(np.linalg.inv(t), apply(t, p)) == pytest.approx(p)
    with pytest.raises(ValueError, match='QUATERNION'):
        transform([0] * 3, [0] * 4)


@pytest.fixture
def info():
    msg = CameraInfo(width=640, height=480, distortion_model='plumb_bob', d=[0.] * 5)
    msg.header.frame_id = OPTICAL
    f = 320 * np.sqrt(3)
    k = np.array([[f, 0, 320], [0, f, 240], [0, 0, 1]])
    msg.k, msg.r, msg.p = k.ravel(), np.eye(3).ravel(), np.c_[k, np.zeros(3)].ravel()
    return msg


def test_model(info):
    assert np.array_equal(camera_model(info), camera_model(info, 'rectified'))
    for key, value in [('width', 320), ('binning_y', 2), ('d', [.1] * 5), ('k', np.zeros(9)),
                       ('r', np.zeros(9)), ('p', np.ones(12))]:
        old = getattr(info, key)
        setattr(info, key, value)
        with pytest.raises(ValueError):
            camera_model(info)
        setattr(info, key, old)
    info.roi.x_offset = 1
    with pytest.raises(ValueError):
        camera_model(info)
    with pytest.raises(ValueError, match='MISSING'):
        camera_model(None)


def test_decode():
    msg = Image(width=640, height=480, step=1282, encoding='16UC1', is_bigendian=1)
    msg.header.frame_id = OPTICAL
    msg.data = np.full((480, 641), 800, dtype='>u2').tobytes()
    assert depth_meters(msg)[20, 50] == pytest.approx(.8)
    msg.header.frame_id = 'camera_link'
    with pytest.raises(ValueError, match='WRONG_FRAME'):
        depth_meters(msg)


@pytest.mark.parametrize('bad', [np.nan, np.inf, -.6, 0., .049, 8.1])
def test_depth(bad):
    d = np.ones((5, 5))
    d[2, 2] = bad
    assert sample(d, 2, 2, 2)['reason'] == 'INVALID_DEPTH'
    d[2:, :] = 2
    assert sample(d, 2, 2, 2)['reason'] == 'MIXED_DEPTH'
    assert sample(d, 2, 2, 0)['median_m'] == 2


def test_frozen(info, tmp_path):
    frame = Frame((1,) * 3, np.zeros((480, 640, 3), np.uint8), np.ones((480, 640)),
                  camera_model(info), np.eye(4), PROFILE, '32FC1', 'original')
    copy = Frame.load(frame.save(tmp_path))
    assert locate_pixel(copy, 320, 240)['history']
    with pytest.raises(ValueError):
        copy.depth[5, 5] = 2
    for row in [locate_pixel(copy, 0, -1), locate_pixel(copy, 640, 0),
                locate_pixel(copy, 0, 0, now_ns=300000002)]:
        assert not row['ok'] and 'base' not in row
    for kwargs in [dict(stamps=(1, 2, 1)), dict(profile='other'), dict(k=np.eye(3)),
                   dict(bc=None), dict(bc=np.zeros((4, 4))), dict(bc=np.ones(4)),
                   dict(encoding='unknown'), dict(depth=copy.depth.astype(np.uint16))]:
        with pytest.raises(ValueError):
            replace(copy, **kwargs)


def test_pairing():
    q = Pairs()
    q.clock(100)
    q.add('info', 99, True)
    q.add('depth', 99, True)
    q.add('rgb', 100, True)
    assert not q.ready()
    q.add('rgb', 99, True)
    assert q.ready()[0] == 99
    session = q.session
    assert q.clock(1) and not q.pending and q.session != session
    for i in range(1, 50):
        q.add('rgb', i, True)
    assert q.dropped == 41 and len(q.pending) == 8


def test_timed_tf():
    buf = Buffer()
    edge = TransformStamped(child_frame_id=OPTICAL)
    edge.header.frame_id = 'tool0'
    edge.transform.translation.z = .095
    q = edge.transform.rotation
    q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
    buf.set_transform_static(edge, 'fixture')
    edge = TransformStamped(child_frame_id='tool0')
    edge.header.frame_id = BASE
    edge.transform.rotation.w = 1.
    for sec in [1, 3]:
        edge.header.stamp = Time(seconds=sec).to_msg()
        edge.transform.translation.x = sec * .1
        buf.set_transform(edge, 'fixture')
    assert lookup(buf, 2_000_000_000)[0, 3] == pytest.approx(.2)
    with pytest.raises(TransformException):
        lookup(buf, 4_000_000_000)
    buf.clear()
    with pytest.raises(TransformException):
        lookup(buf, 2_000_000_000)


def test_source_conflict():
    from types import SimpleNamespace
    from tf2_msgs.msg import TFMessage
    from embodied_perception.frames import ArmTransforms, Reader

    sources = {'/tf': ['base_controller', 'robot_state_publisher'],
               '/tf_static': ['robot_state_publisher']}
    reader = Reader.__new__(Reader)
    reader.node = SimpleNamespace(
        count_publishers=lambda name: 1,
        get_publishers_info_by_topic=lambda name: [
            SimpleNamespace(node_name=n) for n in sources.get(name, ['sensor_bridge'])])
    reader.validate_sources()
    sources['/tf'].append('foreign')
    with pytest.raises(ValueError, match='TF_SOURCE_CONFLICT'):
        reader.validate_sources()
    tf = ArmTransforms()
    wrong = TransformStamped(child_frame_id=OPTICAL)
    wrong.header.frame_id = 'base_link'
    tf.receive(TFMessage(transforms=[wrong]), True)
    assert tf.fault == 'TF_CONFLICT'


def test_sloping_plane():
    y, x = np.indices((9, 9))
    # 深度沿斜面连续变化，目标在亚像素处。修改单列制造前/后景台阶。
    d = 1. / (.55 + .001 * y + .0005 * x)
    assert sample(d, 3.5, 4, 2)['depth_m'] == pytest.approx(1. / .55575)
    d[:, 4] += .01
    assert sample(d, 3.5, 4, 2)['reason'] == 'MIXED_DEPTH'


def test_display_history():
    from visualization_msgs.msg import Marker
    from embodied_perception.display import markers

    row = dict(ok=True, id='N0', base=[.1, .2, .3], reference=[.1, .199, .3])
    frame = markers([row], 123)
    assert frame.markers[0].action == Marker.DELETEALL
    arrow = frame.markers[-1]
    assert arrow.header.frame_id == BASE and arrow.header.stamp.nanosec == 123
    assert arrow.points[1].y - arrow.points[0].y == pytest.approx(.02)
    assert len(markers([dict(ok=False)], 124).markers) == 1
    assert markers([], 0).markers[0].action == Marker.DELETEALL


def test_timeout_and_reset(monkeypatch):
    """TF 不覆盖采集时刻只能等待或拒绝，时钟回跳后清掉整个会话。"""
    from types import SimpleNamespace
    from rosgraph_msgs.msg import Clock
    from embodied_perception import frames
    from embodied_perception.display import ResetWatch

    node = SimpleNamespace(create_subscription=lambda *args: None)
    reader = frames.Reader(node)
    monkeypatch.setattr(reader, 'validate_sources', lambda: None)
    wall = 1.
    monkeypatch.setattr(frames, 'time', SimpleNamespace(monotonic=lambda: wall))
    watch = ResetWatch(node)

    def clock(sec):
        msg = Clock(clock=Time(seconds=sec).to_msg())
        reader.clock(msg)
        watch.clock(msg)

    clock(3)
    session = reader.pairs.session
    for key in ('rgb', 'depth', 'info'):
        reader.pairs.add(key, 3_000_000_000, True)
    assert reader.read() is None
    wall = 2.1
    with pytest.raises(ValueError, match='STALE_FRAME'):
        reader.read()
    clock(4)
    for key in ('rgb', 'depth', 'info'):
        reader.pairs.add(key, 4_000_000_000, True)
    # 时钟仍在推进，慢速回放下帧年龄合格，但等待动态边已超墙钟期限。
    assert reader.read() is None
    for i in range(1, 5):
        wall += .28
        msg = Clock(clock=Time(seconds=4, nanoseconds=i * 50_000_000).to_msg())
        reader.clock(msg)
        watch.clock(msg)
    with pytest.raises(ValueError, match='TF_UNAVAILABLE'):
        reader.read()
    assert not watch.reset
    clock(1)
    assert watch.reset and reader.pairs.session != session
    assert reader.waiting_since is None and not reader.pairs.pending


def test_surface_context(info):
    from embodied_perception.display import markers

    depth = np.full((480, 640), np.nan)
    depth[240, 324] = .5
    frame = Frame((1,) * 3, np.zeros((480, 640, 3), np.uint8), depth, camera_model(info),
                  transform([1, 2, 3], [0, 0, 0, 1]), PROFILE, '32FC1', 'surface')
    hit = locate_pixel(frame, 324, 240, radius=0)
    context = markers([hit], 1, frame).markers[-1]
    assert len(context.points) == len(context.colors) == 1
    p = context.points[0]
    assert [p.x, p.y, p.z] == pytest.approx(hit['base'])
    with pytest.raises(ValueError, match='TIME_MISMATCH'):
        markers([hit], 2, frame)
    assert len(markers([dict(ok=False)], 1, frame).markers) == 1
