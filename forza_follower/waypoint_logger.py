#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import pandas as pd
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray

class WaypointLogger(Node):
    def __init__(self):
        super().__init__('waypoint_logger')
        
        # Parameters
        self.declare_parameter('filename', 'e7_floor5.csv')
        self.declare_parameter('min_dist', 0.2)  # Save a point every 20cm
        
        self.filename = self.get_parameter('filename').get_parameter_value().string_value
        self.min_dist = self.get_parameter('min_dist').get_parameter_value().double_value
        
        # State
        self.waypoints = []
        self.last_pos = None
        
        self.marker_pub = self.create_publisher(MarkerArray, '/waypoint_markers', 10)
        self.timer = self.create_timer(1.0, self.publish_markers)

        # Subscriber to Odometry
        self.sub_odom = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        
        self.get_logger().info(f"Waypoint Logger started. Saving to {self.filename}")
        self.get_logger().info("Drive the car manually to start recording...")

    def odom_callback(self, msg):
        curr_pos = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y])
        curr_vel = msg.twist.twist.linear.x

        if self.last_pos is None or np.linalg.norm(curr_pos - self.last_pos) > self.min_dist:
            self.waypoints.append([curr_pos[0], curr_pos[1], curr_vel])
            self.last_pos = curr_pos
            # Trigger an immediate marker update when a new point is added
            self.publish_markers()

    def add_waypoint(self, pos, vel):
        # Format: x, y, velocity (standard for Pure Pursuit)
        self.waypoints.append([pos[0], pos[1], vel])
        self.last_pos = pos
        self.get_logger().info(f"Recorded waypoint {len(self.waypoints)} at {pos}", once=False)


    def publish_markers(self):
        if not self.waypoints:
            return
            
        marker_array = MarkerArray()
        for i, wp in enumerate(self.waypoints):
            marker = Marker()
            marker.header.frame_id = "map" # Matches your simulation global frame
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = float(wp[0])
            marker.pose.position.y = float(wp[1])
            marker.scale.x = 0.15
            marker.scale.y = 0.15
            marker.scale.z = 0.15
            marker.color.a = 1.0 # Opacity
            marker.color.r = 1.0 # Red color for visibility
            marker_array.markers.append(marker)
            
        self.marker_pub.publish(marker_array)
    def save_to_csv(self):
        if not self.waypoints:
            self.get_logger().warn("No waypoints recorded!")
            return
            
        df = pd.DataFrame(self.waypoints, columns=['x', 'y', 'velocity'])
        # Add dummy columns (curvature, heading) to match Forza's expected 7-column matrix
        df['curvature'] = 0.0
        df['heading'] = 0.0
        df['extra1'] = 0.0
        df['extra2'] = 0.0
        
        df.to_csv(self.filename, index=False)
        self.get_logger().info(f"Successfully saved {len(self.waypoints)} points to {self.filename}")

def main(args=None):
    rclpy.init(args=args)
    node = WaypointLogger()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.save_to_csv()
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
