#!/usr/bin/env python3
import math
import os
import termios

import rospy
import tf2_ros
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def wrap_degrees(value):
    return (value + 180.0) % 360.0 - 180.0


def format_frame(x_m, y_m, yaw_deg):
    return "X:{:.3f},Y:{:.3f},YAW:{:.2f}\r\n".format(
        x_m * 100.0, y_m * 100.0, wrap_degrees(yaw_deg)
    )


class CorrectedPoseUart:
    def __init__(self):
        self.port = rospy.get_param("~port", "/dev/ttyS3")
        self.rate_hz = float(rospy.get_param("~rate", 10.0))
        self.stale_timeout = float(rospy.get_param("~stale_timeout", 0.5))
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_link")

        self.last_scan = None
        self.last_odom = None
        self.origin = None
        self.fd = self._open_uart(self.port)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.frame_pub = rospy.Publisher("/lidar/uart_frame", String, queue_size=10)
        self.odom_pub = rospy.Publisher("/lidar/fused_odom", Odometry, queue_size=10)
        rospy.Subscriber("/scan", LaserScan, self._scan_cb, queue_size=1)
        rospy.Subscriber("/odom_rf2o", Odometry, self._odom_cb, queue_size=1)
        rospy.on_shutdown(self._close_uart)

    @staticmethod
    def _open_uart(port):
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
        return fd

    def _close_uart(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def _scan_cb(self, _msg):
        self.last_scan = rospy.Time.now()

    def _odom_cb(self, _msg):
        self.last_odom = rospy.Time.now()

    @staticmethod
    def _yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _inputs_fresh(self, now):
        return (
            self.last_scan is not None
            and self.last_odom is not None
            and (now - self.last_scan).to_sec() <= self.stale_timeout
            and (now - self.last_odom).to_sec() <= self.stale_timeout
        )

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        warned = False
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            if not self._inputs_fresh(now):
                if not warned:
                    rospy.logwarn("C1 scan or RF2O odometry is stale; UART output paused")
                    warned = True
                rate.sleep()
                continue

            try:
                transform = self.tf_buffer.lookup_transform(
                    self.map_frame, self.base_frame, rospy.Time(0), rospy.Duration(0.1)
                )
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                rate.sleep()
                continue

            warned = False
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            yaw = self._yaw_from_quaternion(rotation)
            if self.origin is None:
                self.origin = (translation.x, translation.y, yaw)
                rospy.loginfo("Startup pose fixed as X=0, Y=0, Yaw=0")

            x0, y0, yaw0 = self.origin
            dx = translation.x - x0
            dy = translation.y - y0
            x_rel = math.cos(yaw0) * dx + math.sin(yaw0) * dy
            y_rel = -math.sin(yaw0) * dx + math.cos(yaw0) * dy
            yaw_rel = wrap_degrees(math.degrees(yaw - yaw0))

            frame = format_frame(x_rel, y_rel, yaw_rel)
            os.write(self.fd, frame.encode("ascii"))
            self.frame_pub.publish(frame.rstrip("\r\n"))

            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = "startup"
            odom.child_frame_id = self.base_frame
            odom.pose.pose.position.x = x_rel
            odom.pose.pose.position.y = y_rel
            half_yaw = math.radians(yaw_rel) * 0.5
            odom.pose.pose.orientation.z = math.sin(half_yaw)
            odom.pose.pose.orientation.w = math.cos(half_yaw)
            self.odom_pub.publish(odom)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("corrected_pose_uart")
    CorrectedPoseUart().run()
