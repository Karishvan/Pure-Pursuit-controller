#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
import numpy as np
import pandas as pd
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory

# Import the ForzaETH class
from .PP_Controller import PP_Controller

class ForzaFollower(Node):
    def __init__(self):
        super().__init__('forza_follower')
        
        # 1. Initialize the Forza Controller with the parameters we discussed
        self.controller = PP_Controller(
            t_clip_min=0.8, t_clip_max=8.0, m_l1=0.2, q_l1=-0.3,
            speed_lookahead=0.00, lat_err_coeff=1.0, 
            acc_scaler_for_steer=1.2, dec_scaler_for_steer=0.9,
            start_scale_speed=7.0, end_scale_speed=8.0, downscale_factor=0.2,
            speed_lookahead_for_steer=0.0,
            prioritize_dyn=False, trailing_gap=1.5,
            trailing_p_gain=1.0, trailing_i_gain=0.0, trailing_d_gain=0.2,
            blind_trailing_speed=1.5, loop_rate=20.0, wheelbase=0.33, 
            state_machine_rate=20.0
        )

        # 2. Setup Subscribers
        self.sub_odom = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        
        # 3. Setup Publisher (This goes TO your AEB node or the Sim)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)

        # 4. State Variables
        self.waypoints = self.load_waypoints() # You need to implement this
        self.current_speed = 0.0
        self.current_pose = None # [x, y, yaw]

    def odom_callback(self, msg):
        self.current_speed = msg.twist.twist.linear.x
        
        # Convert Quat to Yaw
        q = msg.pose.pose.orientation
        yaw = np.arctan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))
        
        self.current_pose = np.array([[
            msg.pose.pose.position.x, 
            msg.pose.pose.position.y, 
            yaw
        ]])

        self.run_control_loop()

    def run_control_loop(self):
        if self.current_pose is None or self.waypoints is None:
            return

        # ForzaETH needs Frenet coordinates for lateral error. 
        # For a simple test, we can approximate s and d:
        # pos_frenet = [dist_along_path, dist_from_center_line, speed_in_frenet]
        pos_frenet = [0.0, 0.0, self.current_speed] 

        # Call the Forza Main Loop
        speed, acc, jerk, steer, L1_pt, L1_dist, target_idx = self.controller.main_loop(
            state="DRIVING",
            position_in_map=self.current_pose,
            waypoint_array_in_map=self.waypoints,
            speed_now=self.current_speed,
            opponent=None, # No opponent for now
            position_in_map_frenet=pos_frenet,
            acc_now=0.0,
            track_length=100.0
        )

        print(speed, "speed")

        # Publish the command
        drive_msg = AckermannDriveStamped()
        drive_msg.drive.speed = float(speed)
        drive_msg.drive.steering_angle = float(steer)
        self.drive_pub.publish(drive_msg)

    def load_waypoints(self):
        # Implementation: Load your .csv racing line here
        # Format must be a numpy array where each row is [x, y, v, ...]
        try:
            package_share_dir = get_package_share_directory('forza_follower')
            csv_path = os.path.join(package_share_dir, 'e7_floor5.csv')
            #column_names = ['x', 'y', 'velocity']
            df = pd.read_csv(csv_path)

            waypoints_matrix = df[['x', 'y', 'velocity']].to_numpy()
            padding = np.zeros((waypoints_matrix.shape[0], 4))
            waypoints_matrix = np.hstack((waypoints_matrix, padding))

            self.get_logger().info(f"Loaded {len(waypoints_matrix)} waypoints from e7_floor5.csv")
            return waypoints_matrix

        except Exception as e:
            self.get_logger().error(f"Failed to load waypoints: {e}")
            return None

def main(args=None):
    rclpy.init(args=args)
    node = ForzaFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
