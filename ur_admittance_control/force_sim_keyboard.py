#!/usr/bin/env python3

import fcntl
import os
import sys
import termios

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node


class KeyboardWrenchTeleop(Node):

    class Mode:
        FORCE = 0
        TORQUE = 1

    def __init__(self):
        super().__init__('keyboard_wrench_teleop')

        self.publisher_ = self.create_publisher(WrenchStamped, '/simulated_wrench', 10)

        self.timer_ = self.create_timer(0.05, self.loop)

        self.mode_ = self.Mode.FORCE
        self.active_key_ = ''

        self.force_scale_ = 5.0
        self.torque_scale_ = 2.0
        self.wrench_frame_id_ = 'tool0'
        self.key_timeout_sec_ = 0.5

        self.last_key_time_ = self.get_clock().now()

        self.setup_keyboard()

        self.get_logger().info(
            "Started. WASD+QE control. Press 'm' to toggle FORCE/TORQUE mode. "
            "Publishing to '/simulated_wrench'."
        )

    def setup_keyboard(self):
        self.old_tio_ = termios.tcgetattr(sys.stdin)
        self.new_tio_ = termios.tcgetattr(sys.stdin)

        self.new_tio_[3] = self.new_tio_[3] & ~(termios.ICANON | termios.ECHO)
        termios.tcsetattr(sys.stdin, termios.TCSANOW, self.new_tio_)

        fd = sys.stdin.fileno()
        flags = fcntl.fcntl(fd, fcntl.F_GETFL)
        fcntl.fcntl(fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)

    def restore_keyboard(self):
        termios.tcsetattr(sys.stdin, termios.TCSANOW, self.old_tio_)

    def process_key(self, c):
        if c == 'm':
            if self.mode_ == self.Mode.FORCE:
                self.mode_ = self.Mode.TORQUE
                self.get_logger().info('Switched to TORQUE mode')
            else:
                self.mode_ = self.Mode.FORCE
                self.get_logger().info('Switched to FORCE mode')
            return

        self.active_key_ = c
        self.last_key_time_ = self.get_clock().now()

    def key_is_active(self):
        age = (self.get_clock().now() - self.last_key_time_).nanoseconds * 1e-9
        return age <= self.key_timeout_sec_

    def loop(self):
        try:
            while True:
                c = sys.stdin.read(1)
                if not c:
                    break
                self.process_key(c)
        except IOError:
            pass

        if not self.key_is_active():
            self.active_key_ = ''

        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.wrench_frame_id_

        msg.wrench.force.x = 0.0
        msg.wrench.force.y = 0.0
        msg.wrench.force.z = 0.0
        msg.wrench.torque.x = 0.0
        msg.wrench.torque.y = 0.0
        msg.wrench.torque.z = 0.0

        scale = self.force_scale_ if self.mode_ == self.Mode.FORCE else self.torque_scale_

        if self.active_key_ == 'w':
            if self.mode_ == self.Mode.FORCE:
                msg.wrench.force.x = scale
            else:
                msg.wrench.torque.x = scale
        elif self.active_key_ == 's':
            if self.mode_ == self.Mode.FORCE:
                msg.wrench.force.x = -scale
            else:
                msg.wrench.torque.x = -scale
        elif self.active_key_ == 'a':
            if self.mode_ == self.Mode.FORCE:
                msg.wrench.force.y = scale
            else:
                msg.wrench.torque.y = scale
        elif self.active_key_ == 'd':
            if self.mode_ == self.Mode.FORCE:
                msg.wrench.force.y = -scale
            else:
                msg.wrench.torque.y = -scale
        elif self.active_key_ == 'q':
            if self.mode_ == self.Mode.FORCE:
                msg.wrench.force.z = scale
            else:
                msg.wrench.torque.z = scale
        elif self.active_key_ == 'e':
            if self.mode_ == self.Mode.FORCE:
                msg.wrench.force.z = -scale
            else:
                msg.wrench.torque.z = -scale

        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardWrenchTeleop()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.restore_keyboard()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
