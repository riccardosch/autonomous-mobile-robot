"""mission: runs the robot's skills in order, and remembers how far it got.

Version for phase 1, step 1: if there is no 2D map yet, it asks the exploration
skill for one (/explore action) and records the result in the state file. The
decisions are in mission_state.py; this file only talks to ROS.

Publishes its state on /mission/state (std_msgs/String, latched): '<phase>: <what it does>'.
"""
import os

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from agv_interfaces.action import Explore
from agv_mission import mission_state as ms


class Mission(Node):

    def __init__(self):
        super().__init__('mission')
        home = os.path.expanduser(self.declare_parameter('home_dir', '~/maps').value)
        self.state_file = os.path.join(home, 'mission.yaml')
        self.map_name = self.declare_parameter('map_name', 'house').value
        self.time_limit_min = float(self.declare_parameter('explore_time_limit_min', 20.0).value)
        self.max_failures = int(self.declare_parameter('max_explore_failures', 2).value)

        self.pub = self.create_publisher(String, 'mission/state',
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.explore = ActionClient(self, Explore, 'explore')
        self.state = ms.load(self.state_file)
        self.busy = False
        self.last_feedback_log = 0.0
        self.get_logger().info(f'state file {self.state_file}: phase {self.state.phase}')
        self.timer = self.create_timer(1.0, self.step)

    def announce(self, text):
        self.pub.publish(String(data=f'{self.state.phase}: {text}'))
        self.get_logger().info(text)

    def step(self):
        if self.busy:
            return
        step = ms.next_step(self.state, self.max_failures)
        if step == ms.EXPLORE:
            if not self.explore.server_is_ready():
                self.get_logger().info('waiting for the exploration skill (/explore)', throttle_duration_sec=10.0)
                return
            self.start_explore()
        elif step == ms.FAILED:
            self.timer.cancel()
            self.announce(f'exploration failed {self.state.explore_failures} times: stopped, '
                          f'check the robot and delete {self.state_file} to try again')
        else:
            self.timer.cancel()
            self.announce(f'2D map ready ({self.state.map_2d}); the next phases (3D map, rooms) '
                          'come with the next blocks')

    def start_explore(self):
        self.busy = True
        goal = Explore.Goal(map_name=self.map_name, time_limit_min=self.time_limit_min)
        self.announce(f'exploring to build the 2D map "{self.map_name}"')
        future = self.explore.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('the exploration skill refused the goal; retrying')
            self.busy = False
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def on_feedback(self, msg):
        fb = msg.feedback
        if fb.elapsed_s - self.last_feedback_log >= 30.0:
            self.last_feedback_log = fb.elapsed_s
            self.get_logger().info(f'exploring: {fb.elapsed_s / 60:.1f} min, {fb.goals_sent} goals, '
                                   f'{fb.frontiers} frontiers, {fb.state}')

    def on_result(self, future):
        result = future.result().result
        self.get_logger().info(f'exploration ended: {result.reason}; map {result.map_path or "not saved"}')
        self.state = ms.explore_done(self.state, result.success, result.map_path)
        ms.save(self.state, self.state_file)
        self.last_feedback_log = 0.0
        self.busy = False


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # Ctrl+C
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
