import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class Circle(Node):
    def __init__(self):
        super().__init__('circle')
        self.output = Path(self.declare_parameter('output', '').value)
        self.velocity = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(TFMessage, '/tf', self.transforms, 100)
        self.create_subscription(OccupancyGrid, '/map', self.map_received, 5)
        self.create_timer(0.1, self.tick)
        self.frames = set()
        self.phase = None
        self.angle = 0.
        self.start = self.stop = self.ready = None
        self.last_map = self.last_gt = -1.
        self.finished = False

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def map_received(self, msg):
        if msg.info.width:
            self.last_map = self.now()

    def transforms(self, msg):
        for tf in msg.transforms:
            pair = (tf.header.frame_id, tf.child_frame_id)
            self.frames.add(pair)
            if pair != ('world', 'base_link_gt'):
                continue
            self.last_gt = self.now()
            pos = tf.transform.translation
            phase = math.atan2(pos.y, pos.x)
            if self.phase is not None and self.start is not None:
                self.angle += math.remainder(phase - self.phase, math.tau)
            self.phase = phase

    def tick(self):
        now = self.now()
        if self.start is None:
            if now > 120:
                raise RuntimeError(f'Initialization timeout: TF {self.frames}, map {self.last_map}')
            required = {('map', 'odom'), ('odom', 'base_link'), ('world', 'base_link_gt')}
            if not required <= self.frames or self.last_map < 0:
                return
            if self.ready is None:
                for topic in ('/tf', '/map'):
                    if not any('recorder' in sub.node_name
                               for sub in self.get_subscriptions_info_by_topic(topic)):
                        return
                self.ready = now
            if now - self.ready < 2:
                return
            self.start = now

        if now - self.start > 300 or now - self.last_gt > 2:
            raise RuntimeError('Incomplete experiment: check motion, GT and map')
        if self.stop is None and self.angle >= 4 * math.tau:
            self.stop = now

        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        if self.stop is None:
            command.twist.linear.x = 0.18
            command.twist.angular.z = 0.12
        self.velocity.publish(command)
        if self.stop is not None and self.last_map > self.stop + 5 and now > self.stop + 12:
            (self.output / 'motion.txt').write_text(f'{self.start} {self.stop}\n')
            self.finished = True


def main():
    rclpy.init()
    node = Circle()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

