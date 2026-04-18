#!/usr/bin/env python3

import numpy as np

import rclpy
from geometry_msgs.msg import TwistStamped, WrenchStamped
from rclpy.node import Node


class AdmittanceController(Node):

    def __init__(self):
        super().__init__('admittance_controller')

        # Change this topic for the real robot:
        # '/simulated_wrench' -> '/force_torque_sensor_broadcaster/wrench'
        self.wrench_topic_ = '/simulated_wrench'

        # MoveIt Servo Cartesian velocity input topic.
        self.servo_twist_topic_ = '/servo_node/delta_twist_cmds'
        self.twist_frame_id_ = 'tool0'
        self.publish_debug_ = False

        self.sub_ = self.create_subscription(
            WrenchStamped,
            self.wrench_topic_,
            self.wrench_callback,
            10,
        )

        self.pub_ = self.create_publisher(
            TwistStamped,
            self.servo_twist_topic_,
            10,
        )

        self.timer_ = self.create_timer(0.01, self.update)

        # ---------------- Initialize vectors ---------------- #
        self.wrench_ = np.zeros(6)
        self.velocity_ = np.zeros(6)
        self.velocity_des_prev = np.zeros(6)

        self.wrench_valid_ = False

        # ---------------- Diagonal M and D ---------------- #
        self.M_ = np.diag([2.0, 2.0, 2.0, 1.0, 1.0, 1.0])
        self.D_ = np.diag([20.0, 20.0, 20.0, 5.0, 5.0, 5.0])
        self.M_inv_ = np.linalg.inv(self.M_)

        self.last_time_ = self.get_clock().now()

        self.get_logger().info(
            'Admittance controller started: '
            f"wrench_topic='{self.wrench_topic_}', "
            f"servo_twist_topic='{self.servo_twist_topic_}'"
        )

    def wrench_callback(self, msg: WrenchStamped):
        wrench = self.wrench_msg_to_array(msg)
        self.wrench_valid_ = self.wrench_is_valid(wrench)
        if self.wrench_valid_:
            self.wrench_ = wrench
        else:
            self.wrench_ = np.zeros(6)

    def wrench_msg_to_array(self, msg: WrenchStamped):
        return np.array([
            msg.wrench.force.x,
            msg.wrench.force.y,
            msg.wrench.force.z,
            msg.wrench.torque.x,
            msg.wrench.torque.y,
            msg.wrench.torque.z,
        ])

    def wrench_is_valid(self, wrench):
        return np.isfinite(wrench).all() and not np.isnan(wrench).any()

    # ---------------- Update loop ---------------- #
    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time_).nanoseconds * 1e-9
        self.last_time_ = now

        if dt <= 0.0:
            return

        active_wrench = self.wrench_ if self.wrench_valid_ else np.zeros(6)

        # ------------------------- Admittance dynamics ------------------------- #

        # Method 1: v_dot = M^-1 (F - D v)
        v_dot = self.M_inv_ @ (active_wrench - self.D_ @ self.velocity_)

        # Integrate velocity
        self.velocity_ += v_dot * dt

        # Method 2 (Recommanded): Compute velocity from discretisation
        # for i in range(len(self.velocity_)):
        #     self.velocity_[i] = (
        #         active_wrench[i] * dt + self.velocity_des_prev[i] * self.M_[i, i]
        #     ) / (self.M_[i, i] + self.D_[i, i] * dt)
        #
        # self.velocity_des_prev = self.velocity_

        # ----------------------------------------------------------------------- #

        # ---------------- Publish TwistStamped ---------------- #
        msg = TwistStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.twist_frame_id_

        msg.twist.linear.x = float(self.velocity_[0])
        msg.twist.linear.y = float(self.velocity_[1])
        msg.twist.linear.z = float(self.velocity_[2])

        msg.twist.angular.x = float(self.velocity_[3])
        msg.twist.angular.y = float(self.velocity_[4])
        msg.twist.angular.z = float(self.velocity_[5])

        self.pub_.publish(msg)

        if self.publish_debug_:
            self.get_logger().info(
                f"Vel: [{self.velocity_[0]:.2f} {self.velocity_[1]:.2f} {self.velocity_[2]:.2f} "
                f"{self.velocity_[3]:.2f} {self.velocity_[4]:.2f} {self.velocity_[5]:.2f}]"
            )


def main(args=None):
    rclpy.init(args=args)
    node = AdmittanceController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
