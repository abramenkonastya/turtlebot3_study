#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import time

from std_srvs.srv import Empty
from sensor_msgs.msg import Image
from geometry_msgs.msg import TwistStamped

import cv2
import numpy as np
from cv_bridge import CvBridge

class LineFollowerAdaptive(Node):

    def __init__(self):
        super().__init__('line_follower_adaptive')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        self.sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.bridge = CvBridge()

        self.forward_speed = 0.1

        self.kp_base = 0.6
        self.ki_base = 0.03
        self.kd_base = 0.3

        self.kp = self.kp_base
        self.ki = self.ki_base
        self.kd = self.kd_base

        self.prev_error = 0.0
        self.integral = 0.0
        self.prev_time = self.get_clock().now().nanoseconds

        self.start_time = time.time()
        self.startup_duration = 5.0
        self.finish_threshold = 0.50
        self.get_logger().info("Line follower adaptive PID started")
        self.last_log_time = time.time()

    def startup_drive(self):
        if time.time() - self.start_time < self.startup_duration:
            twist = TwistStamped()
            twist.twist.linear.x = self.forward_speed
            twist.twist.angular.z = 0.0
            self.cmd_pub.publish(twist)
            return True

        return False
    
    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.startup_drive():
            cv2.waitKey(1)
            return

        h, w, _ = frame.shape

        roi = frame[int(h * 0.5):, :]
        roi_h, roi_w, _ = roi.shape

        x_left = int(roi_w * 0.1)
        x_right = int(roi_w * 0.9)

        roi = roi[:, x_left:x_right]
        roi_h, roi_w, _ = roi.shape

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        _, mask = cv2.threshold(gray, 60, 255, cv2.THRESH_BINARY_INV)

        white_ratio = cv2.countNonZero(mask) / mask.size

        if white_ratio > self.finish_threshold:
            self.get_logger().info(
                f"FINISH! white_ratio = {white_ratio:.2f}"
            )

            stop = TwistStamped()
            self.cmd_pub.publish(stop)

            cv2.destroyAllWindows()

            self.destroy_node()
            rclpy.shutdown()
            return

        twist = TwistStamped()

        y_top = int(roi_h * 0.4)
        y_bottom = int(roi_h * 0.95)

        top_row = mask[y_top, :]
        bottom_row = mask[y_bottom, :]

        top_x = np.where(top_row > 0)[0]
        bottom_x = np.where(bottom_row > 0)[0]

        if len(top_x) > 0 and len(bottom_x) > 0:

            x_top = int(np.mean(top_x))
            x_bottom = int(np.mean(bottom_x))

            cx = roi_w // 2

            error = ((x_top + x_bottom) / 2) - cx

            now = self.get_clock().now().nanoseconds
            dt = (now - self.prev_time) / 1e9
            if dt <= 0:
                dt = 1e-3
            
            self.integral += error * dt
            self.integral = np.clip(self.integral, -50, 50)
            d_error = (error - self.prev_error) / dt

            if abs(error) > 50:
                self.kp = self.kp_base * 2.0
                self.kd = self.kd_base * 1.5
                self.ki = self.ki_base * 0.5
            elif abs(error) > 25:
                self.kp = self.kp_base * 1.3
                self.kd = self.kd_base * 1.2
                self.ki = self.ki_base * 0.8
            elif abs(error) > 10:
                self.kp = self.kp_base * 1.0
                self.kd = self.kd_base * 1.0
                self.ki = self.ki_base * 1.0
            else:
                self.kp = self.kp_base * 0.7
                self.kd = self.kd_base * 0.8
                self.ki = self.ki_base * 1.2

            control = (
                    self.kp * error +
                    self.ki * self.integral +
                    self.kd * d_error
                    )                   

            self.prev_error = error
            self.prev_time = now

            twist.twist.linear.x = self.forward_speed
            twist.twist.angular.z = -control
            if time.time() - self.last_log_time > 0.2:
                self.get_logger().info(
                    f"err={error:7.2f} | d={d_error:7.2f} | ctrl={control:7.2f} | kp={self.kp:.2f} kd={self.kd:.2f}"
                )
                self.last_log_time = time.time()

            cv2.circle(roi, (x_top, y_top), 5, (0, 0, 255), -1)
            cv2.circle(roi, (x_bottom, y_bottom), 5, (0, 255, 0), -1)
            cv2.line(roi, (x_top, y_top), (x_bottom, y_bottom), (255, 0, 0), 2)

        else:
            twist.twist.linear.x = 0.07
            self.get_logger().warn("Line not found")

        self.cmd_pub.publish(twist)

        cv2.imshow("roi", roi)
        cv2.imshow("camera", frame)
        cv2.waitKey(1)

def main():
    rclpy.init()
    node = LineFollowerAdaptive()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info("Shutdown signal received, stopping robot")

        stop_msg = TwistStamped()
        stop_msg.twist.linear.x = 0.0
        stop_msg.twist.angular.z = 0.0

        for _ in range(5):
            node.cmd_pub.publish(stop_msg)
            rclpy.spin_once(node, timeout_sec=0.05)

        from std_srvs.srv import Empty

        client = node.create_client(Empty, "/world/default/control")

        if client.wait_for_service(timeout_sec=2.0):
            req = Empty.Request()
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future)

    finally:
        cv2.destroyAllWindows()
        cv2.waitKey(1)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()