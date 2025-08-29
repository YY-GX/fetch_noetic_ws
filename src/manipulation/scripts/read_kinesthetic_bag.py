#!/usr/bin/env python

import rosbag
import rospy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
import sys
import os

def read_kinesthetic_bag(bag_file):
    """Read and display kinesthetic recording bag file"""
    
    if not os.path.exists(bag_file):
        print("Error: Bag file '{}' not found!".format(bag_file))
        return
    
    print("=" * 60)
    print("KINESTHETIC RECORDING ANALYSIS")
    print("=" * 60)
    print("Bag file: {}".format(bag_file))
    print()
    
    joint_states = []
    ee_poses = []
    
    try:
        with rosbag.Bag(bag_file, 'r') as bag:
            print("Bag info:")
            print("  Duration: {:.2f} seconds".format(bag.get_end_time() - bag.get_start_time()))
            print("  Start time: {:.2f}".format(bag.get_start_time().to_sec()))
            print("  End time: {:.2f}".format(bag.get_end_time().to_sec()))
            print("  Message count: {}".format(bag.get_message_count()))
            print()
            
            # Read joint states
            print("Reading joint states...")
            for topic, msg, t in bag.read_messages(topics=['/recorded_joint_states']):
                joint_states.append((msg, t))
            
            # Read end-effector poses
            print("Reading end-effector poses...")
            for topic, msg, t in bag.read_messages(topics=['/recorded_ee_poses']):
                ee_poses.append((msg, t))
            
            print("Found {} joint state messages".format(len(joint_states)))
            print("Found {} end-effector pose messages".format(len(ee_poses)))
            print()
            
            # Display summary statistics
            if joint_states:
                print("=" * 60)
                print("JOINT STATES SUMMARY")
                print("=" * 60)
                
                # Get joint names from first message
                first_joint_state = joint_states[0][0]
                joint_names = first_joint_state.name
                
                print("Joint names: {}".format(', '.join(joint_names)))
                print()
                
                # Calculate statistics for each joint
                for i, joint_name in enumerate(joint_names):
                    positions = [js[0].position[i] for js in joint_states if i < len(js[0].position)]
                    velocities = [js[0].velocity[i] for js in joint_states if i < len(js[0].velocity)]
                    efforts = [js[0].effort[i] for js in joint_states if i < len(js[0].effort)]
                    
                    if positions:
                        print("Joint: {}".format(joint_name))
                        print("  Position: min={:.4f}, max={:.4f}, range={:.4f}".format(
                            min(positions), max(positions), max(positions) - min(positions)))
                        print("  Velocity: min={:.4f}, max={:.4f}".format(
                            min(velocities), max(velocities)))
                        print("  Effort: min={:.4f}, max={:.4f}".format(
                            min(efforts), max(efforts)))
                        print()
            
            # Display end-effector statistics
            if ee_poses:
                print("=" * 60)
                print("END-EFFECTOR POSE SUMMARY")
                print("=" * 60)
                
                x_positions = [pose[0].pose.position.x for pose in ee_poses]
                y_positions = [pose[0].pose.position.y for pose in ee_poses]
                z_positions = [pose[0].pose.position.z for pose in ee_poses]
                
                print("Position (in {} frame):".format(ee_poses[0][0].header.frame_id))
                print("  X: min={:.4f}, max={:.4f}, range={:.4f}".format(
                    min(x_positions), max(x_positions), max(x_positions) - min(x_positions)))
                print("  Y: min={:.4f}, max={:.4f}, range={:.4f}".format(
                    min(y_positions), max(y_positions), max(y_positions) - min(y_positions)))
                print("  Z: min={:.4f}, max={:.4f}, range={:.4f}".format(
                    min(z_positions), max(z_positions), max(z_positions) - min(z_positions)))
                print()
                
                # Calculate total distance traveled
                total_distance = 0.0
                for i in range(1, len(ee_poses)):
                    prev_pose = ee_poses[i-1][0].pose.position
                    curr_pose = ee_poses[i][0].pose.position
                    dx = curr_pose.x - prev_pose.x
                    dy = curr_pose.y - prev_pose.y
                    dz = curr_pose.z - prev_pose.z
                    distance = (dx*dx + dy*dy + dz*dz)**0.5
                    total_distance += distance
                
                print("Total distance traveled: {:.4f} meters".format(total_distance))
                print()
            
            # Display sample data
            print("=" * 60)
            print("SAMPLE DATA (First 5 records)")
            print("=" * 60)
            
            for i in range(min(5, len(joint_states))):
                js, t = joint_states[i]
                print("Record {}:".format(i+1))
                print("  Time: {:.3f}".format(t.to_sec()))
                print("  Joint positions: {}".format([round(p, 4) for p in js.position]))
                
                if i < len(ee_poses):
                    ep, _ = ee_poses[i]
                    print("  EE position: [{:.4f}, {:.4f}, {:.4f}]".format(
                        ep.pose.position.x, ep.pose.position.y, ep.pose.position.z))
                print()
            
            print("=" * 60)
            print("ANALYSIS COMPLETE")
            print("=" * 60)
            
    except Exception as e:
        print("Error reading bag file: {}".format(e))

def main():
    # Check if bag_data directory exists and look there first
    bag_data_dir = os.path.join(os.getcwd(), 'bag_data')
    if os.path.exists(bag_data_dir):
        print("Found bag_data directory: {}".format(bag_data_dir))
        print("Available bag files:")
        for f in os.listdir(bag_data_dir):
            if f.endswith('.bag'):
                print("  - {}".format(f))
        print()
    if len(sys.argv) != 2:
        print("Usage: python read_kinesthetic_bag.py <bag_file>")
        print("Example: python read_kinesthetic_bag.py bag_data/kinesthetic_demo.bag")
        print("         python read_kinesthetic_bag.py kinesthetic_demo.bag")
        sys.exit(1)
    
    bag_file = sys.argv[1]
    read_kinesthetic_bag(bag_file)

if __name__ == '__main__':
    main()
