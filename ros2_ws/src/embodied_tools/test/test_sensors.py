"""已知输入仅在内存中校验，不接入运行中的 ROS 图。"""
import math

from diagnostic_msgs.msg import DiagnosticStatus as D
import numpy as np
from sensor_msgs.msg import Image, Imu, LaserScan

from embodied_tools.sensor_checks import Channel, depth_stats, depth_view, inspect, OPTICAL, STREAMS
from embodied_tools.sensor_monitor import alignment


def test_depth_layout_and_invalid():
    msg = Image(width=2, height=2, encoding='16UC1', is_bigendian=1, step=6)
    msg.header.frame_id = OPTICAL
    msg.data = np.array([[1000, 0, 2], [2000, 9000, 3]], dtype='>u2').tobytes()
    assert depth_view(msg).tolist() == [[1000, 0], [2000, 9000]]
    error, fields = inspect('depth', msg, (2, 2))
    assert not error and fields['valid'] == .5 and fields['zeros'] == fields['outside'] == 1
    msg.data = bytes(12)
    assert inspect('depth', msg, (2, 2))[0] == 'invalid_depth'
    msg.step = 1
    assert inspect('depth', msg, (2, 2))[0] == 'bad_layout'
    result = depth_stats(np.array([[0., 1., np.nan, -np.inf, np.inf, 9.]]))
    assert [result[k] for k in ['zeros', 'nan', 'neg_inf', 'pos_inf', 'outside']] == [1] * 5


def test_scan_and_imu():
    msg = LaserScan(angle_min=-math.pi, angle_max=math.pi, angle_increment=math.pi / 180,
                    range_min=.06, range_max=8., ranges=[math.inf] * 361)
    assert inspect('scan', msg, (0, 0))[0] == 'wrong_frame'
    msg.header.frame_id = 'lidar_link'
    assert inspect('scan', msg, (0, 0)) == ('', dict(valid=0., rays=361))
    msg.ranges[80] = float('nan')
    assert inspect('scan', msg, (0, 0))[0] == 'bad_scan_values'
    msg.intensities = [0.]
    assert inspect('scan', msg, (0, 0))[0] == 'bad_scan_geometry'
    imu = Imu()
    imu.orientation.w = 0.
    imu.header.frame_id = 'imu_link'
    assert inspect('imu', imu, (0, 0))[0] == 'bad_quaternion'
    imu.orientation_covariance[0] = -1.
    assert inspect('imu', imu, (0, 0))[1]['orientation'] == 'unavailable'
    imu.angular_velocity.z = float('inf')
    assert inspect('imu', imu, (0, 0))[0] == 'nonfinite_imu'


def test_freshness_and_alignment():
    streams = {k: Channel(k) for k in STREAMS}
    for c in streams.values():
        for i in range(5):
            c.feed(1 + i / 15, i / 15, '', {})
    assert alignment(streams).level == D.OK
    c = streams['rgb']
    assert c.report(.3, 1.3, 'ok', 1, False).level == D.OK
    c.feed(c.last, .5, '', {})
    assert c.valid < .3 and c.problem == 'duplicate'
    assert c.report(.5, 1.5, 'ok', 1, False).level == D.ERROR
    assert c.report(2., 1.5, 'clock_not_advancing', 1, False).message == 'clock_not_advancing'
    assert c.report(2., 2., 'ok', 1, False).message == 'stale'
    c.feed(.1, 2., '', {})
    assert c.problem == 'backwards'
    for i in range(3):
        c.feed(2 + i / 15, 2 + i / 15, '', {})
    assert c.recoveries == 1
    assert alignment(streams).message == 'unpaired'
