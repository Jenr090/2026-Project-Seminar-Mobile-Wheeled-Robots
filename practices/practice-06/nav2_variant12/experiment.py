import argparse
import csv
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import UInt32
from tf2_ros import Buffer, TransformListener


ROUTE = ((1.0, 0.90), (-0.80, 0.88), (-0.90, -0.90), (1.0, -0.90), (1.0, -0.38))
RADIUS = 0.30
LIMIT = 120.0


class Experiment(Node):
    def __init__(self):
        super().__init__('variant12_experiment', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.action = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.lifecycle = self.create_client(GetState, 'bt_navigator/get_state')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(PoseStamped, '/practice06/pose', self.receive_pose, 20)
        self.create_subscription(UInt32, '/practice06/contacts', self.receive_contacts, 20)
        self.latest_pose = None
        self.contacts = None
        self.initial_contacts = None
        self.sent = None
        self.trajectory = []
        self.arrivals = []
        self.elapsed = None

    def receive_contacts(self, message):
        self.contacts = message.data

    def receive_pose(self, message):
        p = message.pose.position
        self.latest_pose = (p.x, p.y)
        stamp = message.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        if self.sent is None or t < self.sent:
            return
        elapsed = t - self.sent
        self.trajectory.append((elapsed, p.x, p.y))
        index = len(self.arrivals)
        if index < len(ROUTE) and math.dist(self.latest_pose, ROUTE[index]) <= RADIUS:
            self.arrivals.append(elapsed)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, ready, deadline, description, driving=False):
        while not ready():
            if time.monotonic() >= deadline:
                raise TimeoutError(description)
            if driving and self.now() - self.sent > LIMIT:
                raise TimeoutError('Превышен лимит времени симуляции')
            rclpy.spin_once(self, timeout_sec=0.1)

    def drive(self):
        deadline = time.monotonic() + 120
        self.wait(lambda: self.action.server_is_ready() and self.lifecycle.service_is_ready()
                  and self.latest_pose is not None and self.contacts is not None
                  and self.now() > 0, deadline, 'Стек навигации или Webots не запустился')
        while True:
            state = self.lifecycle.call_async(GetState.Request())
            self.wait(state.done, deadline, 'Нет ответа от bt_navigator')
            if state.result().current_state.label == 'active' and self.tf.can_transform(
                'map', 'base_link', rclpy.time.Time()
            ):
                break
            if time.monotonic() >= deadline:
                raise TimeoutError('Nav2 не активировался или AMCL не публикует map → base_link')
            rclpy.spin_once(self, timeout_sec=0.2)

        goal = NavigateThroughPoses.Goal()
        poses = []
        for x, y in ROUTE:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.z = math.sin(math.pi / 4)
            pose.pose.orientation.w = math.cos(math.pi / 4)
            poses.append(pose)
        if hasattr(goal.poses, 'goals'):
            goal.poses.header.frame_id = 'map'
            goal.poses.goals = poses
        else:
            goal.poses = poses

        self.initial_contacts = self.contacts
        self.sent = self.now()
        response = self.action.send_goal_async(goal)
        self.wait(response.done, time.monotonic() + 15, 'Nav2 не принял задание', driving=True)
        handle = response.result()
        if not handle.accepted:
            raise RuntimeError('Nav2 отклонил задание')
        try:
            result = handle.get_result_async()
            self.wait(result.done, time.monotonic() + 360, 'Симуляция остановилась или идёт слишком медленно',
                      driving=True)
            self.elapsed = self.now() - self.sent
            final_distance = math.dist(self.latest_pose, ROUTE[-1])
            # Allow the telemetry callbacks from the final simulator step to be dispatched.
            for _ in range(5):
                rclpy.spin_once(self, timeout_sec=0.01)
            result = result.result()
            nav_success = result.status == GoalStatus.STATUS_SUCCEEDED and getattr(result.result, 'error_code', 0) == 0
            return nav_success, final_distance, f'Nav2 status={result.status}, error_code={getattr(result.result, "error_code", 0)}'
        except TimeoutError:
            cancellation = handle.cancel_goal_async()
            self.wait(cancellation.done, time.monotonic() + 3, 'Nav2 не подтвердил отмену')
            raise

    def save(self, output, navigation_success, final_distance, detail):
        contact_steps = None if self.initial_contacts is None else self.contacts - self.initial_contacts
        passed = (
            navigation_success and len(self.arrivals) == len(ROUTE)
            and final_distance <= RADIUS and contact_steps == 0 and self.elapsed <= LIMIT
        )
        with (output / 'trajectory.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(('seconds', 'x', 'y'))
            writer.writerows(self.trajectory)
        summary = {
            'success': passed, 'navigation_success': navigation_success, 'detail': detail,
            'route': ROUTE, 'arrival_radius_m': RADIUS, 'time_limit_s': LIMIT,
            'arrival_seconds': self.arrivals + [None] * (len(ROUTE) - len(self.arrivals)),
            'elapsed_seconds': self.elapsed, 'final_distance_m': final_distance,
            'contact_steps': contact_steps,
        }
        (output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
        print(json.dumps(summary, ensure_ascii=False), flush=True)
        return passed


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    output = parser.parse_args().output
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    experiment = Experiment()
    try:
        try:
            outcome = experiment.drive()
        except (RuntimeError, TimeoutError) as exc:
            outcome = False, None, str(exc)
        passed = experiment.save(output, *outcome)
    finally:
        experiment.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if passed else 1)
