"""Small 2D helpers shared by the motion nodes."""
import math

from geometry_msgs.msg import Quaternion


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def transform_2d(tf, x, y, yaw):
    """Apply a TransformStamped (planar part) to a 2D pose."""
    t = tf.transform.translation
    ty = yaw_of(tf.transform.rotation)
    c, s = math.cos(ty), math.sin(ty)
    return t.x + c * x - s * y, t.y + s * x + c * y, wrap(ty + yaw)


def world_to_body(vx_w, vy_w, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx_w + s * vy_w, -s * vx_w + c * vy_w


def clamp_norm(vx, vy, vmax):
    n = math.hypot(vx, vy)
    if n > vmax > 0:
        return vx * vmax / n, vy * vmax / n
    return vx, vy


def clamp(v, lim):
    return max(-lim, min(lim, v))
