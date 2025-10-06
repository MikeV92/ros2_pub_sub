#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from px4_msgs.msg import VehicleOdometry, TrajectorySetpoint
import math
import time

class example_pub_sub(Node):
    def __init__(self, drone_id=1):
        super().__init__('example_pub_sub')
        self.drone_id = drone_id

        # Subscriber to drone odometry
        self.odom_sub = self.create_subscription(
            VehicleOdometry,
            f'/px4_{self.drone_id}/fmu/out/vehicle_odometry',
            self.odom_callback,
            10
        )

        # Publisher for velocity commands
        self.vel_pub = self.create_publisher(
            TrajectorySetpoint,
            f'/px4_{self.drone_id}/fmu/in/trajectory_setpoint',
            10
        )

        # Timer for sending velocity commands
        self.timer = self.create_timer(0.1, self.publish_velocity)

        # Current state
        self.position = [0.0, 0.0, 0.0]
        self.yaw = 0.0

        ### Target velocity (to be updated by our controller) ###
        self.velocity_cmd = [0.0, 0.0, 0.0]  # vx, vy, vz
        self.yaw_cmd = 0.0

    def odom_callback(self, msg: VehicleOdometry):
        # Store current position
        self.position = [msg.position[0], msg.position[1], msg.position[2]]
        q = msg.q  # quaternion [x, y, z, w]
        # Convert quaternion to yaw
        siny_cosp = 2.0 * (q[3] * q[2] + q[0] * q[1])
        cosy_cosp = 1.0 - 2.0 * (q[1] ** 2 + q[2] ** 2)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)

    def publish_velocity(self):
        msg = TrajectorySetpoint()
        msg.timestamp = int(time.time() * 1e6)
        msg.position = [math.nan, math.nan, math.nan]  # unused
        msg.velocity = self.velocity_cmd
        msg.yaw = self.yaw_cmd
        msg.yawspeed = 0.0
        self.vel_pub.publish(msg)
        self.get_logger().info(f"Publishing velocity: {self.velocity_cmd}, yaw: {self.yaw_cmd:.2f}")

def main(args=None):
    rclpy.init(args=args)
    node = example_pub_sub(drone_id=1)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
