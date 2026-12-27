"""Stand-in for the GroundedSAM2 tracker: label images made from the simulator geometry.

For every registered cloud, the known objects of the task are projected into the robot's camera with the
ground-truth pose, and the masks are published in the authors' GroundedSam message. Everything after the
detector (point selection, clustering, box fitting, costmap layers) is the authors' code.
Occlusion between objects is ignored.
"""
import sys
from bisect import bisect_left

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from navibot_interfaces.msg import GroundedSam
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, RegionOfInterest

import tasks
import world_tools

# Camera of NaviBot_sim.xacro and modeling_params_sim.yaml
FOCAL, CX, CY, WIDTH, HEIGHT = 381.36246688, 320.5, 240.5, 640, 480
CAMERA_IN_BASE = np.array([0.15, 0.0, 0.2])
TO_OPTICAL = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])


def rotation(q):
    """Rotation matrix of a quaternion message."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def seconds(stamp):
    """Stamp message to seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


class MaskPublisher(Node):
    """Publish one GroundedSam message per registered cloud."""

    def __init__(self, task):
        super().__init__('mask_publisher')
        self.objects = [(o['name'], world_tools.vertices(o)) for o in tasks.TASKS[task]['objects']]
        self.times, self.poses = [], []
        self.bridge = CvBridge()
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(PointCloud2, '/cloud_registered', self.on_cloud, qos_profile_sensor_data)
        self.pub = self.create_publisher(GroundedSam, '/grounded_sam2_tracker/grounded_sam', 10)

    def on_odom(self, msg):
        """Keep the last seconds of ground truth."""
        self.times.append(seconds(msg.header.stamp))
        self.poses.append(msg.pose.pose)
        del self.times[:-400], self.poses[:-400]

    def on_cloud(self, cloud):
        """Project the objects at the time of the cloud."""
        if not self.times:
            return
        i = min(bisect_left(self.times, seconds(cloud.header.stamp)), len(self.times) - 1)
        pose = self.poses[i]
        rot = rotation(pose.orientation)
        origin = np.array([pose.position.x, pose.position.y, pose.position.z]) + rot @ CAMERA_IN_BASE
        label = np.zeros((HEIGHT, WIDTH), dtype=np.uint16)
        out = GroundedSam()
        out.header = cloud.header
        for number, (name, pts) in enumerate(self.objects, start=1):
            cam = (pts - origin) @ rot @ TO_OPTICAL.T
            cam = cam[(cam[:, 2] > 0.3) & (cam[:, 2] < 25.0)]
            if len(cam) < 3:
                continue
            uv = np.column_stack([FOCAL * cam[:, 0] / cam[:, 2] + CX, FOCAL * cam[:, 1] / cam[:, 2] + CY])
            hull = cv2.convexHull(np.clip(uv, -5000, 5000).astype(np.int32))
            mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
            cv2.fillConvexPoly(mask, hull, 1)
            if mask.sum() < 100:
                continue
            label[mask > 0] = number
            x, y, w, h = cv2.boundingRect(mask)
            out.class_names.append(name)
            out.ids.append(number)
            out.confidences.append(1.0)
            out.boxes.append(RegionOfInterest(x_offset=x, y_offset=y, width=w, height=h))
        out.label_image = self.bridge.cv2_to_imgmsg(label, encoding='mono16')
        out.label_image.header = cloud.header
        self.pub.publish(out)


def main():
    """Run until the launch file stops the node."""
    rclpy.init()
    rclpy.spin(MaskPublisher(sys.argv[1]))


if __name__ == '__main__':
    main()
