"""用受控时间的真实 TF2 Buffer 检查点变换、插值和错误分类."""

from math import cos, pi, sin

from embodied_tools.tf_common import frame_id

from geometry_msgs.msg import Point, PointStamped, TransformStamped

import pytest

from rclpy.time import Time

from tf2_geometry_msgs import do_transform_point

from tf2_ros import Buffer, ConnectivityException, ExtrapolationException, LookupException


def edge(parent, child, xyz, yaw=0, second=0):
    """构造已知偏航、平移和时间的变换."""
    tf = TransformStamped()
    tf.header.frame_id = parent
    tf.header.stamp = Time(seconds=second).to_msg()
    tf.child_frame_id = child
    t, q = tf.transform.translation, tf.transform.rotation
    t.x, t.y, t.z = map(float, xyz)
    q.z, q.w = sin(yaw / 2), cos(yaw / 2)
    return tf


def xyz(message):
    """提取点坐标."""
    return message.point.x, message.point.y, message.point.z


@pytest.mark.parametrize('translation,yaw,point,expected', [
    ((1, 2, 3), 0, (0.1, 0.2, 0.3), (1.1, 2.2, 3.3)),
    ((0, 0, 0), pi/2, (1, 0, 0), (0, 1, 0)),
    ((1, 2, 0), pi/2, (1, 0, 0), (1, 3, 0)),
])
def test_point(translation, yaw, point, expected):
    """校验纯平移、纯旋转及二者组合."""
    msg = PointStamped(point=Point(**dict(zip('xyz', map(float, point)))))
    msg.header.frame_id = 'sensor'
    tf = edge('body', 'sensor', translation, yaw)
    assert xyz(do_transform_point(msg, tf)) == pytest.approx(expected)


def test_chain_inverse_and_time():
    """检查组合、逆变换和时间边界."""
    buf = Buffer()
    buf.set_transform_static(edge('body', 'sensor', (1, 0, 0)), 'test')
    buf.set_transform_static(edge('island', 'isolated', (0, 0, 0)), 'test')
    for second in (10, 12):
        buf.set_transform(edge('world', 'body', (second, 0, 0), pi/2, second), 'test')
    msg = PointStamped(point=Point(x=1.0))
    msg.header.frame_id = 'sensor'
    msg.header.stamp = Time(seconds=11).to_msg()

    def convert(point, target, second):
        transform = buf.lookup_transform(target, point.header.frame_id, Time(seconds=second))
        return do_transform_point(point, transform)

    historical = convert(msg, 'world', 11)
    assert xyz(historical) == pytest.approx((11, 2, 0))
    assert xyz(convert(convert(msg, 'body', 11), 'world', 11)) == pytest.approx(xyz(historical))
    assert xyz(convert(historical, 'sensor', 11)) == pytest.approx(xyz(msg))
    latest = convert(msg, 'world', 0)
    assert latest.header.stamp.sec == 12 and xyz(latest) == pytest.approx((12, 2, 0))
    for second in (1, 20):
        assert xyz(convert(msg, 'body', second)) == pytest.approx((2, 0, 0))
        with pytest.raises(ExtrapolationException):
            convert(msg, 'world', second)
    with pytest.raises(ConnectivityException):
        convert(msg, 'island', 11)
    with pytest.raises(LookupException):
        convert(msg, 'unknown', 0)


@pytest.mark.parametrize('name', ['', '/tool0', 'arm//link', 'bad frame', 'x/'])
def test_invalid_frame(name):
    """拒绝无效的坐标系名称."""
    with pytest.raises(ValueError):
        frame_id(name)
