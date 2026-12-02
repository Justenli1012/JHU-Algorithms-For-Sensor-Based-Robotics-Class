#!/usr/bin/env python3

import math
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_msgs.msg import TFMessage


class ErrorCalculator(Node):

    def __init__(self):
        super().__init__('error_calculator')

        self.truth = None
        self.posterior = None

        self.new_truth = False
        self.new_posterior = False

        self.create_subscription(
            TFMessage,
            '/model/robot/pose',
            self.truth_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            PoseWithCovarianceStamped,
            '/posterior',
            self.posterior_callback,
            qos_profile_sensor_data
        )


    def truth_callback(self, msg):

        for tf in msg.transforms:

            # Main robot pose
            if tf.child_frame_id == 'robot':

                p = tf.transform.translation

                self.truth = (
                    p.x,
                    p.y,
                    p.z
                )

                self.new_truth = True

                self.compare()
                return


    def posterior_callback(self, msg):

        p = msg.pose.pose.position

        self.posterior = (
            p.x,
            p.y,
            p.z
        )

        self.new_posterior = True

        self.compare()


    def compare(self):

        # Wait until BOTH topics have given a new value
        if not self.new_truth or not self.new_posterior:
            return

        tx, ty, tz = self.truth
        px, py, pz = self.posterior

        dx = px - tx
        dy = py - ty
        dz = pz - tz

        error = math.sqrt(
            dx**2 +
            dy**2 +
            dz**2
        )

        print(
            f"Truth:     ({tx:.3f}, {ty:.3f}, {tz:.3f})\n"
            f"Posterior: ({px:.3f}, {py:.3f}, {pz:.3f})\n"
            f"Error:     {error:.3f} m\n"
        )

        # Require a NEW message from both topics
        # before calculating again
        self.new_truth = False
        self.new_posterior = False


def main():

    print("Starting Gazebo -> ROS bridge...")

    bridge = subprocess.Popen([
        'ros2',
        'run',
        'ros_gz_bridge',
        'parameter_bridge',
        '/model/robot/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
    ])

    time.sleep(1.0)

    rclpy.init()

    node = ErrorCalculator()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        bridge.terminate()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()