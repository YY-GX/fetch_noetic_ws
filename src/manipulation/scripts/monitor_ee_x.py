#!/usr/bin/env python

import rospy
from geometry_msgs.msg import PoseStamped
import tf2_ros
import tf2_geometry_msgs

class EEMonitor:
    def __init__(self):
        rospy.init_node('ee_x_monitor', anonymous=True)
        
        self.ee_frame = rospy.get_param('~ee_frame', 'gripper_link')
        self.base_frame = rospy.get_param('~base_frame', 'base_link')
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        rospy.loginfo("Monitoring EE X position at 1 Hz")
        rospy.loginfo("EE Frame: %s, Base Frame: %s", self.ee_frame, self.base_frame)
        
    def get_ee_x(self):
        try:
            transform = self.tf_buffer.lookup_transform(self.base_frame, self.ee_frame, rospy.Time(0), rospy.Duration(1.0))
            return transform.transform.translation.x
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as ex:
            rospy.logwarn("Could not get transform: %s", ex)
            return None
    
    def run(self):
        rate = rospy.Rate(1)  # 1 Hz
        while not rospy.is_shutdown():
            ee_x = self.get_ee_x()
            if ee_x is not None:
                print("EE X position: {:.4f} meters".format(ee_x))
            else:
                print("EE X position: N/A")
            rate.sleep()

def main():
    try:
        monitor = EEMonitor()
        monitor.run()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()
