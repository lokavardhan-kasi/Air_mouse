"""
saranyu_pose: the drone's pose in the MAP frame, for any node that plans or draws on /map.

Why this exists
  /map (SLAM Toolbox) is in the "map" frame. /odom is in the "odom" frame. The two are
  only the same while SLAM's map -> odom correction is zero. As soon as SLAM shifts the
  map (scan matching, loop closure, or on the real drone where RF2O odometry drifts),
  a pose taken straight from /odom no longer lines up with the map: the planner would
  put the drone in the wrong cell and fly into walls it "cannot see".

  This helper asks TF for map -> base_link, which is always consistent with /map.
  If TF is not available yet it falls back to the last /odom pose and says so.

Usage (inside a Node):
    from saranyu_pose import MapPose
    self.where = MapPose(self)           # subscribes to /odom, starts a TF listener
    pose = self.where.get()              # (x, y, yaw) in the map frame, or None
"""

import math

from nav_msgs.msg import Odometry
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MapPose:

    def __init__(self, node, map_frame='map', base_frame='base_link', odom_topic='/odom'):
        self.node = node
        self.map_frame = map_frame
        self.base_frame = base_frame
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.odom = None            # (x, y, z, yaw) in the odom frame
        self.source = 'none'        # 'tf' | 'odom' | 'none'
        node.create_subscription(Odometry, odom_topic, self._on_odom, 20)

    def _on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))

    def get(self):
        """(x, y, yaw) of base_link in the map frame (latest TF), else the odom pose."""
        try:
            t = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            tr, q = t.transform.translation, t.transform.rotation
            self.source = 'tf'
            return (tr.x, tr.y, yaw_of(q))
        except Exception:  # noqa: BLE001  (TF not ready yet)
            if self.odom is None:
                self.source = 'none'
                return None
            if self.source != 'odom':
                self.node.get_logger().warn(
                    f'No TF {self.map_frame} -> {self.base_frame} yet: using /odom as the map pose',
                    throttle_duration_sec=5.0)
            self.source = 'odom'
            return (self.odom[0], self.odom[1], self.odom[3])
