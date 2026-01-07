#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion
import cv2
import cv2.aruco as aruco
import math
import numpy as np
from collections import deque


class DetectArucoNode(Node):
   
    def __init__(self):
        super().__init__('detect_aruco_node')
        
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.image_pub = self.create_publisher(Image, '/aruco_centered_image', 10)

        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(CompressedImage, '/camera/image/compressed', self.image_callback, 10)

        self.bridge = CvBridge()
        self.aruco_dict = aruco.Dictionary_get(aruco.DICT_ARUCO_ORIGINAL)
        self.aruco_params = aruco.DetectorParameters_create()

        # Odometry
        self.current_yaw = 0.0
        self.current_pos = (0.0, 0.0)
        self.yaw_received = False

        # State machine
        self.state = "rotating" 
        # States: "rotating" -> "centering" -> "approaching" -> "returning" -> "done"
        
        # Parameters
        self.angular_speed = 0.3
        self.prev_yaw = 0.0
        self.total_rotated = 0.0
        
        # Targets
        self.detected_ids = set()
        self.marker_angles = {}
        self.target_list = []
        self.current_target = None
        
        # Approach & Return Logic
        self.start_approach_pos = None  
        self.TARGET_HEIGHT_PX = 120.0   #distance to targ 
        self.DIST_TOLERANCE_PX = 5.0    
        self.RETURN_TOLERANCE_M = 0.05    # 5 tol for return
        
        # Control Gains
        self.kp_angular = 0.0005        # Centering gain
        self.kp_linear = 0.002         
        self.max_angular = 0.4
        self.max_linear = 0.3
        
        # Buffers
        self.current_image = None
        self.center_history = deque(maxlen=5)
        self.centered_counts = 0
        self.REQUIRED_CONSECUTIVE = 5

        self.get_logger().info("Waiting for odometry...")
        while not self.yaw_received:
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info("Starting 360° rotation scan...")
        
        
        
        self.fsm_timer = self.create_timer(0.1, self.update_fsm)

    ##############################################################
    # Callbacks
    ##############################################################

    def odom_callback(self, msg: Odometry):
        orientation_q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion(
            [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])
        self.current_yaw = yaw
        self.current_pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.yaw_received = True


    def image_callback(self, msg):
        try:
            self.current_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().warn(f"cv_bridge error: {e}")

    def update_fsm(self):
        """Finite State Machine Loop"""
        if self.state == "rotating":
            self.update_rotating_state()
        elif self.state == "centering":
            self.update_centering_state()
        elif self.state == "approaching":
            self.update_approaching_state()
        elif self.state == "returning":
            self.update_returning_state()
        elif self.state == "done":
            self.cmd_vel_pub.publish(Twist())

    # --- STATE: ROTATING ---
    def update_rotating_state(self):
        # Detect markers in current image

        if self.current_image is not None:
            self.detect_markers_during_scan()
        
        # Rotate logic
        twist = Twist()
        twist.angular.z = self.angular_speed
        self.cmd_vel_pub.publish(twist)
        
        # Track rotation
        delta = self.current_yaw - self.prev_yaw
        delta = (delta + math.pi) % (2 * math.pi) - math.pi
        self.total_rotated += abs(delta)
        self.prev_yaw = self.current_yaw
        
        # Stop after full circle (with small buffer)
        if self.total_rotated >= 2 * math.pi + 0.2:
            self.stop_rotation()

    def stop_rotation(self):
        self.cmd_vel_pub.publish(Twist())
        self.target_list = sorted(list(self.detected_ids))
        self.get_logger().info(f"Scan complete. Found markers: {self.target_list}")
        
        if self.target_list:
            self.state = "centering"
            self.current_target = self.target_list.pop(0)
            self.get_logger().info(f"Targeting Marker {self.current_target}...")
        else:
            self.state = "done"

    def detect_markers_during_scan(self):
        gray = cv2.cvtColor(self.current_image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)
        if ids is not None:
            for m_id in ids.flatten():
                if m_id not in self.detected_ids:
                    self.detected_ids.add(m_id)
                    self.marker_angles[m_id] = self.current_yaw

    # --- STATE: CENTERING (ALIGNING) ---
    def update_centering_state(self):
        if self.current_image is None: return

        gray = cv2.cvtColor(self.current_image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)

        target_idx = -1
        if ids is not None:
            flat = ids.flatten()
            if self.current_target in flat:
                target_idx = list(flat).index(self.current_target)

        twist = Twist()
        
        if target_idx != -1:
            pts = corners[target_idx][0]
            cx = pts[:, 0].mean()
            img_w = gray.shape[1]
            err_x = cx - (img_w / 2)
            
            twist.angular.z = -self.kp_angular * err_x
            twist.angular.z = max(min(twist.angular.z, self.max_angular), -self.max_angular)
            
            # Check if centered
            if abs(err_x) < 10:
                self.centered_counts += 1
            else:
                self.centered_counts = 0
                
            if self.centered_counts >= self.REQUIRED_CONSECUTIVE:
                self.cmd_vel_pub.publish(Twist()) # Stop
                self.start_approach_pos = self.current_pos # Record start pos
                self.get_logger().info(f"Aligned. Start Pos: {self.start_approach_pos}. Moving to Approach.")
                self.state = "approaching"
                self.centered_counts = 0
                return
        else:
            # Simple fallback:  slow rotazione
            twist.angular.z = 0.2

        self.cmd_vel_pub.publish(twist)

    # --- STATE: APPROACHING ---
    def update_approaching_state(self):
        if self.current_image is None: return
        
        gray = cv2.cvtColor(self.current_image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)
        
        target_idx = -1
        if ids is not None and self.current_target in ids.flatten():
            target_idx = list(ids.flatten()).index(self.current_target)

        if target_idx == -1:
            self.get_logger().warn("Lost marker")
            self.cmd_vel_pub.publish(Twist())
            return

        pts = corners[target_idx][0]
        h_px = abs(pts[:, 1].max() - pts[:, 1].min())
        
        cx = pts[:, 0].mean()
        err_rot = cx - (gray.shape[1] / 2)

        # Calculate Distance Error
        err_dist = self.TARGET_HEIGHT_PX - h_px
        
        twist = Twist()
        
        # If marker is too small (h_px < target), err_dist > 0 -> Move Forward (+)
        # If marker is too big (h_px > target), err_dist < 0 -> Move Backward (-)
        twist.linear.x = self.kp_linear * err_dist
        twist.linear.x = max(min(twist.linear.x, self.max_linear), -self.max_linear)
        
        # Angular correction
        twist.angular.z = -self.kp_angular * err_rot
        twist.angular.z = max(min(twist.angular.z, self.max_angular), -self.max_angular)

        self.cmd_vel_pub.publish(twist)

        if abs(err_dist) < self.DIST_TOLERANCE_PX:
            self.get_logger().info(f"Reached Target Size: {h_px:.1f}px. Returning to {self.start_approach_pos}")
            self.cmd_vel_pub.publish(Twist()) # Stop
            # Optional: Publish the centered/close-up image here
            self.publish_debug_image(pts)
            self.state = "returning"

    # --- STATE: RETURNING ---
    def update_returning_state(self):
        # Calculate distance to start_approach_pos
        dx = self.start_approach_pos[0] - self.current_pos[0]
        dy = self.start_approach_pos[1] - self.current_pos[1]
        dist_to_start = math.sqrt(dx*dx + dy*dy)
        
        if dist_to_start < self.RETURN_TOLERANCE_M:
            self.get_logger().info("Returned to start position.")
            self.cmd_vel_pub.publish(Twist())
            self.advance_to_next()
            return

        # Simple logic - faced the marker to go there so we just go back without rotating.
        #  we haven't turned around.
        
        twist = Twist()
        twist.linear.x = -0.2 # Back up
        twist.angular.z = 0.0 # Maintain orientation
        self.cmd_vel_pub.publish(twist)

    def advance_to_next(self):
        if self.target_list:
            self.current_target = self.target_list.pop(0)
            self.state = "centering"
            self.get_logger().info(f"Next Target: {self.current_target}")
        else:
            self.get_logger().info("All markers processed.")
            self.state = "done"

    def publish_debug_image(self, pts):
        out = self.current_image.copy()
        center = pts.mean(axis=0)
        cv2.circle(out, (int(center[0]), int(center[1])), 10, (0, 0, 255), -1)
        cv2.putText(out, "TARGET REACHED", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        msg = self.bridge.cv2_to_imgmsg(out, encoding="bgr8")
        self.image_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = DetectArucoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()