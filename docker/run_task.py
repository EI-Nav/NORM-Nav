"""Run one trial: start the simulator and the stack, publish the constraint, send the goal, score."""
import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Odometry
from navibot_instruction_parsing.structured_output import StructuredOutput
from navibot_interfaces.msg import BehavioralConstraintArray, OBBInfo2DArray
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image

import metrics
import tasks
import world_tools

HERE = os.path.dirname(os.path.abspath(__file__))
IMU_X = 0.12  # the map frame starts at the IMU (NaviBot_sim.xacro)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Trial(Node):
    """Records the trial and talks to the stack."""

    def __init__(self):
        super().__init__('trial')
        self.path, self.limits, self.boxes, self.map, self.map_count = [], [], {}, None, 0
        self.commands, self.history, self.image, self.images = [], [], None, 0
        self.create_subscription(Image, '/grounded_sam2_tracker/output_image', self.on_image, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(SpeedLimit, '/speed_limit', self.on_limit, 10)
        self.create_subscription(OBBInfo2DArray, '/object_modeling/object_obb_info', self.on_boxes, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.pub = self.create_publisher(BehavioralConstraintArray, '/behavioral_constraints', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def on_odom(self, msg):
        """Ground truth (gazebo_ros_diff_drive publishes the world pose)."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.path.append((stamp, msg.pose.pose.position.x, msg.pose.pose.position.y))

    def on_limit(self, msg):
        """Speed limits sent by the velocity layer."""
        self.limits.append((self.path[-1][0] if self.path else 0.0, msg.speed_limit))

    def on_command(self, msg):
        """Velocity commands sent to the simulated base."""
        if self.path:
            self.commands.append((*self.path[-1], msg.linear.x, msg.angular.z))

    def on_boxes(self, msg):
        """Last box of each object, from the authors' object modeling."""
        for box in msg.obb_array:
            self.boxes[box.object_name] = [round(float(v), 2) for v in (*box.center, *box.size, box.rotation)]

            entry = (round(self.path[-1][0], 1) if self.path else 0.0, box.object_name, *self.boxes[box.object_name])
            if not self.history or self.history[-1][1:] != entry[1:]:
                self.history.append(entry)

    def on_image(self, msg):
        """Annotated picture of the real tracker; keeps the first one after a box exists."""
        self.images += 1
        if self.image is None or len(self.history) < 2:
            self.image = msg

    def on_map(self, msg):
        """Fused costmap."""
        self.map, self.map_count = msg, self.map_count + 1

    def wait(self, condition, wall):
        """Spin until the condition holds; False after `wall` seconds."""
        end = time.monotonic() + wall
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False


def make_constraints(task):
    """Build the message with the authors' own StructuredOutput class (hand-made, no LLM)."""
    entries = [{'object_list': [name], 'direction_constrain': None if d == tasks.NULL else d,
                'velocity_constrain': None if v == tasks.NULL else v, 'traversability_constrain': t}
               for name, d, v, t in task['constraints']]
    return StructuredOutput.from_dict({'constraints': entries}).to_ros_msg_array()


def drive(node, args, task, start, goal):
    """Publish the constraint, send the goal and wait for the result."""
    info = {}
    if not node.wait(lambda: node.map_count > 1 and len(node.path) > 10, args.wall):
        return None, {'error': 'no fused map'}
    if not node.nav.wait_for_server(timeout_sec=args.wall):
        return None, {'error': 'Nav2 not active'}
    if args.constraint:
        node.pub.publish(make_constraints(task))
    t0 = node.path[-1][0]
    node.wait(lambda: node.path[-1][0] - t0 > 8.0, args.wall)
    request = NavigateToPose.Goal()
    request.pose.header.frame_id = 'map'
    request.pose.pose.position.x = goal[0] - start[0] - IMU_X
    request.pose.pose.position.y = goal[1] - start[1]
    request.pose.pose.orientation.w = 1.0
    handle = None
    for _ in range(20):
        future = node.nav.send_goal_async(request)
        node.wait(future.done, 20)
        handle = future.result() if future.done() else None
        if handle is not None and handle.accepted:
            break
        node.wait(lambda: False, 2)
    if handle is None or not handle.accepted:
        return None, {'error': 'goal rejected'}
    first, begin = len(node.path) - 1, node.path[-1][0]
    result = handle.get_result_async()
    clock = time.monotonic()
    node.wait(lambda: result.done() or node.path[-1][0] - begin > args.limit, args.wall * 4)
    duration = node.path[-1][0] - begin
    info['sim_seconds'] = round(duration, 1)
    info['real_time_factor'] = round(duration / (time.monotonic() - clock), 2)
    info['nav_ok'] = bool(result.done() and result.result().status == GoalStatus.STATUS_SUCCEEDED)
    return np.array(node.path[first:]), info


def fixed_bringup(folder):
    """Copy the authors' robot description and parameters and apply extra_trials.patch to the copy."""
    target = os.path.join(folder, 'src', 'navibot_bringup')
    for name in ('urdf', 'config'):
        shutil.copytree(os.path.join(get_package_share_directory('navibot_bringup'), name), os.path.join(target, name))
    subprocess.run(['patch', '-p1', '-d', folder, '-i', os.path.join(HERE, 'extra_trials.patch')], check=True)
    return target


def changed_yaml(folder, name, old, new):
    """Copy one of the authors' parameter files with one value changed."""
    source = os.path.join(os.environ['BRINGUP_DIR'], 'config', 'simulation', 'costmap', name)
    with open(source, encoding='utf-8') as handle:
        text = handle.read()
    if old not in text:
        raise ValueError(f'{old} not found in {name}')
    target = os.path.join(folder, name)
    with open(target, 'w', encoding='utf-8') as handle:
        handle.write(text.replace(old, new))
    return target


def main():
    """Command line."""
    parser = argparse.ArgumentParser()
    parser.add_argument('task', choices=sorted(tasks.TASKS))
    parser.add_argument('--variant', type=int, default=0)
    parser.add_argument('--no-constraint', dest='constraint', action='store_false')
    parser.add_argument('--alpha', type=float, help='interpolation_alpha (default: the shipped 1.0)')
    parser.add_argument('--fixes', action='store_true', help='apply extra_trials.patch to a copy of the files')
    parser.add_argument('--perception', action='store_true',
                        help="the authors' GroundingDINO + SAM 2 tracker instead of the simulator masks "
                             '(GPU, Dockerfile.perception, start under xvfb-run)')
    parser.add_argument('--rtf', type=float, default=float(os.environ.get('RTF', '1.0')))
    parser.add_argument('--timeout', type=float, default=15.0, help='fusion layer timeout, wall seconds')
    parser.add_argument('--limit', type=float, default=240.0, help='simulated seconds')
    parser.add_argument('--wall', type=float, default=180.0, help='wall seconds for each waiting step')
    parser.add_argument('--out', default=os.environ.get('OUT_DIR', tempfile.gettempdir()))
    args = parser.parse_args()
    task = tasks.TASKS[args.task]
    start = task['starts'][args.variant]
    goal = (task['goal_x'], task.get('goal_y', start[1]))
    label = f"{args.task}_v{args.variant}_{'with' if args.constraint else 'without'}"
    label += f'_a{args.alpha}' if args.alpha else ''
    label += '_perception' if args.perception else ''
    label += '_fixed' if args.fixes else ''
    work = tempfile.mkdtemp()
    os.environ['BRINGUP_DIR'] = (fixed_bringup(work) if args.fixes
                                 else get_package_share_directory('navibot_bringup'))
    world = os.path.join(work, 'medium.world')
    world_tools.write_world(os.path.join(get_package_share_directory('navibot_simulation'), 'world', 'medium_osm',
                                         'medium_osm.world'), world, args.rtf, args.task == 'T1')
    command = ['ros2', 'launch', os.path.join(HERE, 'sim.launch.py'), f'world:={world}', f'x:={start[0]}',
               f'y:={start[1]}', 'yaw:=0.0', f'seed:={args.variant + 1}']
    # The fusion node measures its 5 s layer timeout on the wall clock; keep 5 s of simulated time when slower
    command.append('fusion:=' + changed_yaml(work, 'costmap_fusion_params_sim.yaml', 'timeout_threshold: 5.0',
                                             f'timeout_threshold: {args.timeout}'))
    if args.alpha:
        command.append('directional:=' + changed_yaml(work, 'directional_constraint_costmap_params_sim.yaml',
                                                      'interpolation_alpha: 1.0',
                                                      f'interpolation_alpha: {args.alpha}'))
    detector = [sys.executable, os.path.join(HERE, 'mask_publisher.py'), args.task]
    if args.perception:
        detector = ['ros2', 'run', 'navibot_grounded_sam2', 'grounded_sam2_tracker', '--ros-args', '-r',
                    '__node:=grounded_sam2_tracker', '--params-file',
                    os.path.join(get_package_share_directory('navibot_bringup'), 'config', 'simulation',
                                 'tracker_params_sim.yaml'), '-p', 'use_sim_time:=true']
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, label + '.log'), 'w', encoding='utf-8') as log:
        stack = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        masks = subprocess.Popen(detector, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        node = Trial()
        try:
            path, info = drive(node, args, task, start, goal)
        finally:
            for process in (masks, stack):
                os.killpg(process.pid, signal.SIGINT)
            for process in (masks, stack):
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
    record = {'trial': label, 'task': args.task, 'variant': args.variant, 'constraint': args.constraint,
              'alpha': args.alpha or 1.0, 'start': start, 'goal': goal, **info}
    if path is not None:
        record.update(metrics.evaluate(args.task, start, goal, path, info['nav_ok']))
        record['boxes_map'] = node.boxes
        if args.perception:
            record['annotated_images'] = node.images
            with open(os.path.join(args.out, label + '_boxes.json'), 'w', encoding='utf-8') as handle:
                json.dump(node.history, handle)
        if node.image is not None:
            cv2.imwrite(os.path.join(args.out, label + '.png'), CvBridge().imgmsg_to_cv2(node.image, 'bgr8'))
        record['speed_limits'] = [(round(t - path[0][0], 1), round(v, 1)) for t, v in node.limits][-20:]
        np.savetxt(os.path.join(args.out, label + '.csv'), path, delimiter=',', header='t,x,y', fmt='%.4f')
        np.savetxt(os.path.join(args.out, label + '_cmd.csv'), np.array(node.commands), delimiter=',',
                   header='t,x,y,v,w', fmt='%.4f')
        if node.map is not None:
            grid = np.array(node.map.data, dtype=np.int8).reshape(node.map.info.height, node.map.info.width)
            origin = node.map.info.origin.position
            np.savez_compressed(os.path.join(args.out, label + '_map.npz'), grid=grid, res=node.map.info.resolution,
                                origin=(origin.x + start[0] + IMU_X, origin.y + start[1]))
    with open(os.path.join(args.out, label + '.json'), 'w', encoding='utf-8') as handle:
        json.dump(record, handle, indent=1, default=lambda v: None if isinstance(v, float) and math.isnan(v) else v)
    print('[trial]', json.dumps(record), flush=True)


if __name__ == '__main__':
    main()
