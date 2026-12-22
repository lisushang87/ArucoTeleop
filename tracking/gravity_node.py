"""Publish opt-in gravity-aligned TF frames without modifying raw tracking."""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Imu
from tf2_ros import (Buffer, TransformListener, TransformBroadcaster,
                     StaticTransformBroadcaster, TransformException)
from .imu_gravity import IMUGravityAlign, unit, align_rotation, reference_to_child_quaternion


class GravityNode(Node):
    def __init__(self):
        super().__init__("imu_gravity_alignment")
        defaults = dict(accel_topic="/camera/camera/accel/sample",
                        reference_frame="camera_color_optical_frame",
                        child_frame="camera_gravity_aligned",
                        lock_reference=False, alpha=0.01,
                        accel_sign=-1.0, max_age_s=0.5)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        params = {k: self.get_parameter(k).value for k in defaults}
        self.reference = params["reference_frame"]
        self.child = params["child_frame"]
        self.lock_reference = params["lock_reference"]
        self.max_age = params["max_age_s"]
        if not self.reference or not self.child or self.reference == self.child or self.max_age <= 0:
            raise ValueError("Invalid gravity TF frames or age")
        self.target_down = np.array([0., 0., -1.] if self.lock_reference else [0., 1., 0.])
        self.aligner = IMUGravityAlign(alpha=params["alpha"], target_down=self.target_down,
                                       accel_sign=params["accel_sign"])
        self.sign = params["accel_sign"]
        self.buffer = Buffer(cache_time=Duration(seconds=10))
        self.listener = TransformListener(self.buffer, self)
        self.dynamic = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self.pending = deque(maxlen=256)
        self.samples = deque()
        self.last_stamp = None
        self.last_seen = None
        self.locked = False
        self.sub = self.create_subscription(Imu, params["accel_topic"], self.receive,
                                            qos_profile_sensor_data)
        self.timer = self.create_timer(0.01, self.drain)
        self.get_logger().info(f"Gravity alignment: {self.reference} -> {self.child}; "
                               f"lock={self.lock_reference}. Keep camera stationary for odom initialization.")

    def receive(self, msg):
        if not self.locked:
            self.pending.append(msg)

    def drain(self):
        if self.locked:
            self.pending.clear()
            return
        now = self.get_clock().now().nanoseconds
        if self.last_seen is not None and now < self.last_seen:
            self.pending.clear()
            self.samples.clear()
            self.last_stamp = None
            self.aligner.accel_data = self.aligner.correction_matrix = None
        self.last_seen = now
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            ns = stamp.nanoseconds
            if ns <= 0 or not msg.header.frame_id or (now-ns)/1e9 > self.max_age or (
                    self.last_stamp is not None and ns <= self.last_stamp):
                self.pending.popleft()
                continue
            if ns > now + 30_000_000:
                self.pending.popleft()
                continue
            try:
                if msg.header.frame_id == self.reference:
                    R = Rotation.identity()
                else:
                    tf = self.buffer.lookup_transform(self.reference, msg.header.frame_id, stamp)
                    q = tf.transform.rotation
                    R = Rotation.from_quat([q.x, q.y, q.z, q.w])
            except TransformException:
                # The odom transform may arrive after the IMU sample. Retry
                # until its bounded age expires, rather than using latest TF.
                break
            except ValueError:
                self.pending.popleft()
                continue
            self.pending.popleft()
            self.last_stamp = ns
            a = msg.linear_acceleration
            try:
                accel = R.apply([a.x, a.y, a.z])
                correction = self.aligner.update_imu_data(accel)
                if self.lock_reference:
                    # In the odom frame estimate a stable initial gravity
                    # direction. Lock the rotation once; never rotate past
                    # trajectories on every incoming sample.
                    direction = unit(self.sign * accel)
                    self.samples.append((ns, direction))
                    while self.samples and ns-self.samples[0][0] > 1_000_000_000:
                        self.samples.popleft()
                    if len(self.samples) < 20 or ns-self.samples[0][0] < 500_000_000:
                        continue
                    directions = np.array([d for _, d in self.samples])
                    mean = unit(np.mean(directions, axis=0))
                    if np.min(directions @ mean) < np.cos(np.deg2rad(5.)):
                        continue
                    correction = align_rotation(mean, self.target_down)
                self.publish_transform(msg.header.stamp, correction)
                if self.lock_reference:
                    self.locked = True
                    self.get_logger().info("Odom gravity alignment locked. Restart after odom reset.")
                    break
            except ValueError:
                self.samples.clear()
                self.aligner.accel_data = self.aligner.correction_matrix = None

    def publish_transform(self, stamp, correction):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id = stamp, self.reference
        t.child_frame_id = self.child
        q = reference_to_child_quaternion(correction)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, q)
        (self.static if self.lock_reference else self.dynamic).sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = GravityNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
