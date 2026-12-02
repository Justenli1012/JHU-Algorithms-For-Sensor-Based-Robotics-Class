#!/usr/bin/env python3

#reads out Gazebo x,y,z and GPS latitude/longitude/altitude 
#USED TO:
#for calculating a0, a1, a2, b0, b1, b2
#for finding gps nsf[] 
#for gps = h_gps * [x y z]
#this simplifies the 3 equations


import subprocess
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import NavSatFix


class CalibrationReader(Node):

    def __init__(self):
        super().__init__('calibration_reader')

        self.robot_pos = None

        self.lat_samples = deque(maxlen=3)
        self.lon_samples = deque(maxlen=3)
        self.alt_samples = deque(maxlen=3)

        self.create_subscription(
            TFMessage,
            '/model/robot/pose',
            self.pose_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            NavSatFix,
            '/sensors/gps_0/fix',
            self.gps_callback,
            qos_profile_sensor_data
        )

        # Print once per second
        self.create_timer(1.0, self.print_values)


    def pose_callback(self, msg):

        for tf in msg.transforms:

            # Use the overall robot pose
            if tf.child_frame_id == 'robot':

                p = tf.transform.translation

                self.robot_pos = (
                    p.x,
                    p.y,
                    p.z
                )

                return


    def gps_callback(self, msg):

        self.lat_samples.append(msg.latitude)
        self.lon_samples.append(msg.longitude)
        self.alt_samples.append(msg.altitude)


    def print_values(self):

        if self.robot_pos is None:
            return

        if len(self.lat_samples) < 3:
            return

        x, y, z = self.robot_pos

        lat = sum(self.lat_samples) / len(self.lat_samples)
        lon = sum(self.lon_samples) / len(self.lon_samples)
        alt = sum(self.alt_samples) / len(self.alt_samples)

        print("\n----------------------------------------")

        print(f"x         = {x:.10f}")
        print(f"y         = {y:.10f}")
        print(f"z         = {z:.10f}")

        print(f"latitude  = {lat:.12f}")
        print(f"longitude = {lon:.12f}")
        print(f"altitude  = {alt:.10f}")

        print("\nMATLAB row:")

        print(
            f"{x:.10f}, {y:.10f}, {z:.10f}, "
            f"{lat:.12f}, {lon:.12f}, {alt:.10f};"
        )


def main():

    print("Starting Gazebo pose bridge...")

    bridge = subprocess.Popen([
        'ros2',
        'run',
        'ros_gz_bridge',
        'parameter_bridge',
        '/model/robot/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
    ])

    time.sleep(1.0)

    rclpy.init()

    node = CalibrationReader()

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