#!/usr/bin/env python

import rospy
import tf2_ros
import tf2_geometry_msgs
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
import csv
import rosbag
import os
import sys
from datetime import datetime

class KinestheticRecorder:
    def __init__(self):
        rospy.init_node('kinesthetic_recorder')
        
        # Parameters
        self.output_file = rospy.get_param('~output_file', 'kinesthetic_demo')
        
        # Create bag_data directory if it doesn't exist
        self.bag_data_dir = os.path.join(os.getcwd(), 'bag_data')
        if not os.path.exists(self.bag_data_dir):
            os.makedirs(self.bag_data_dir)
            rospy.loginfo("Created bag_data directory: %s", self.bag_data_dir)
        
        # Update output file path to include bag_data directory
        self.output_file = os.path.join(self.bag_data_dir, os.path.basename(self.output_file))
        self.ee_frame = rospy.get_param('~ee_frame', 'gripper_link')
        self.base_frame = rospy.get_param('~base_frame', 'base_link')
        
        # Data storage
        self.joint_states = []
        self.ee_poses = []
        self.timestamps = []
        self.recording = False
        self.first_joint_state = True
        
        # Arm joint names (excluding gripper and base)
        self.arm_joint_names = [
            'torso_lift_joint',
            'shoulder_pan_joint', 
            'shoulder_lift_joint',
            'upperarm_roll_joint',
            'elbow_flex_joint',
            'forearm_roll_joint',
            'wrist_flex_joint',
            'wrist_roll_joint'
        ]
        
        # TF listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Subscribers and publishers
        self.joint_state_sub = rospy.Subscriber('/joint_states', JointState, self.joint_state_callback)
        self.ee_pose_pub = rospy.Publisher('/recorded_ee_pose', PoseStamped, queue_size=10)
        
        rospy.loginfo("Kinesthetic Recorder initialized")
        rospy.loginfo("Output file: %s", self.output_file)
        rospy.loginfo("EE Frame: %s, Base Frame: %s", self.ee_frame, self.base_frame)
        rospy.loginfo("Commands: 'r'=start/stop recording, 's'=save data, 'q'=quit")
    
    def joint_state_callback(self, msg):
        if not self.recording:
            return
            
        # Filter only arm joints
        filtered_joint_state = JointState()
        filtered_joint_state.header = msg.header
        
        for joint_name in self.arm_joint_names:
            if joint_name in msg.name:
                idx = msg.name.index(joint_name)
                filtered_joint_state.name.append(joint_name)
                filtered_joint_state.position.append(msg.position[idx])
                filtered_joint_state.velocity.append(msg.velocity[idx])
                filtered_joint_state.effort.append(msg.effort[idx])
        
        # Get end-effector pose
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, self.ee_frame, rospy.Time(0), rospy.Duration(0.1))
            
            ee_pose = PoseStamped()
            ee_pose.header = msg.header
            ee_pose.header.frame_id = self.base_frame
            ee_pose.pose.position.x = transform.transform.translation.x
            ee_pose.pose.position.y = transform.transform.translation.y
            ee_pose.pose.position.z = transform.transform.translation.z
            ee_pose.pose.orientation = transform.transform.rotation
            
            # Store data
            self.joint_states.append(filtered_joint_state)
            self.ee_poses.append(ee_pose)
            self.timestamps.append(msg.header.stamp)
            
            # Publish for visualization
            self.ee_pose_pub.publish(ee_pose)
            
            if self.first_joint_state:
                rospy.loginfo("Started recording kinesthetic data...")
                self.first_joint_state = False
                
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as ex:
            rospy.logwarn("Could not get transform: %s", ex)
    
    def start_recording(self):
        if not self.recording:
            self.recording = True
            self.first_joint_state = True
            self.joint_states = []
            self.ee_poses = []
            self.timestamps = []
            rospy.loginfo("Recording started! Move the arm manually...")
        else:
            rospy.logwarn("Already recording!")
    
    def stop_recording(self):
        if self.recording:
            self.recording = False
            rospy.loginfo("Recording stopped. Recorded %d data points.", len(self.joint_states))
        else:
            rospy.logwarn("Not currently recording!")
    
    def save_data(self):
        if not self.joint_states:
            rospy.logwarn("No data to save!")
            return
            
        # Save as CSV format
        csv_file = self.output_file + '.csv'
        with open(csv_file, 'w') as file:
            writer = csv.writer(file)
            
            # Write header
            header = ['timestamp', 'frame_id']
            for joint_name in self.arm_joint_names:
                header.extend([joint_name + '_pos', joint_name + '_vel', joint_name + '_eff'])
            header.extend(['ee_x', 'ee_y', 'ee_z', 'ee_qx', 'ee_qy', 'ee_qz', 'ee_qw'])
            writer.writerow(header)
            
            # Write data
            for i in range(len(self.joint_states)):
                row = [self.timestamps[i].to_sec(), self.joint_states[i].header.frame_id]
                
                # Write joint data
                for joint_name in self.arm_joint_names:
                    if joint_name in self.joint_states[i].name:
                        idx = self.joint_states[i].name.index(joint_name)
                        row.extend([
                            self.joint_states[i].position[idx],
                            self.joint_states[i].velocity[idx],
                            self.joint_states[i].effort[idx]
                        ])
                    else:
                        row.extend([0, 0, 0])
                
                # Write end-effector pose
                row.extend([
                    self.ee_poses[i].pose.position.x,
                    self.ee_poses[i].pose.position.y,
                    self.ee_poses[i].pose.position.z,
                    self.ee_poses[i].pose.orientation.x,
                    self.ee_poses[i].pose.orientation.y,
                    self.ee_poses[i].pose.orientation.z,
                    self.ee_poses[i].pose.orientation.w
                ])
                writer.writerow(row)
        
        rospy.loginfo("Data saved to: %s (%d data points)", csv_file, len(self.joint_states))
        
        # Also save as ROS bag format
        self.save_as_rosbag()
    
    def save_as_rosbag(self):
        bag_file = self.output_file + '.bag'
        with rosbag.Bag(bag_file, 'w') as bag:
            for i in range(len(self.joint_states)):
                bag.write('/recorded_joint_states', self.joint_states[i], self.timestamps[i])
                bag.write('/recorded_ee_poses', self.ee_poses[i], self.timestamps[i])
        
        rospy.loginfo("ROS bag saved to: %s", bag_file)
    
    def print_status(self):
        rospy.loginfo("=== Kinesthetic Recorder Status ===")
        rospy.loginfo("Recording: %s", "YES" if self.recording else "NO")
        rospy.loginfo("Data points: %d", len(self.joint_states))
        rospy.loginfo("Commands: 'r'=start/stop, 's'=save, 'q'=quit")

def main():
    try:
        recorder = KinestheticRecorder()
        
        rospy.loginfo("Kinesthetic Recorder Node Started")
        rospy.loginfo("Commands: 'r'=start/stop recording, 's'=save data, 'q'=quit")
        
        rate = rospy.Rate(10)  # 10 Hz
        
        while not rospy.is_shutdown():
            # Check for keyboard input (non-blocking)
            import select
            import sys
            import tty
            import termios
            
            if select.select([sys.stdin], [], [], 0) == ([sys.stdin], [], []):
                char = sys.stdin.read(1)
                if char == 'r':
                    if recorder.recording:
                        recorder.stop_recording()
                    else:
                        recorder.start_recording()
                elif char == 's':
                    recorder.save_data()
                elif char == 'q':
                    rospy.loginfo("Quitting...")
                    break
                elif char == 'p':
                    recorder.print_status()
            
            rate.sleep()
            
    except rospy.ROSInterruptException:
        pass
    except KeyboardInterrupt:
        rospy.loginfo("Shutting down...")

if __name__ == '__main__':
    main()
