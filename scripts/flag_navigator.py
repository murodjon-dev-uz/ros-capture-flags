#!/usr/bin/env python3

import rospy
import actionlib
import tf2_ros
import math
import threading

from geometry_msgs.msg import PoseStamped, PointStamped
from visualization_msgs.msg import Marker, MarkerArray
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.srv import GetPlan
from actionlib_msgs.msg import GoalStatus

class FlagNavigator:
    def __init__(self):
        rospy.init_node('flag_navigator')

        self.flags = []
        self.flags_lock = threading.Lock()
        self.total_flags = 5
        self.capture_radius = 0.3

        rospy.Subscriber('/flag_goal', PointStamped, self.goal_cb)
        self.marker_pub = rospy.Publisher('/flag_markers', MarkerArray, queue_size=10)
        
        self.move_base = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo("Waiting for move_base action server...")
        self.move_base.wait_for_server()

        rospy.loginfo("Waiting for make_plan service...")
        rospy.wait_for_service('/move_base/make_plan')
        self.make_plan = rospy.ServiceProxy('/move_base/make_plan', GetPlan)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.update_markers()
        rospy.loginfo("Ready! Please place %d flags using 'Place Flag' tool in RViz.", self.total_flags)

    def goal_cb(self, msg):
        with self.flags_lock:
            if len(self.flags) < self.total_flags:
                pose_msg = PoseStamped()
                pose_msg.header = msg.header
                pose_msg.pose.position = msg.point
                pose_msg.pose.orientation.w = 1.0
                
                self.flags.append(pose_msg)
                rospy.loginfo("Flag %d added at [%.2f, %.2f]. (%d/%d)", 
                              len(self.flags), msg.point.x, msg.point.y, len(self.flags), self.total_flags)
                self.update_markers()

    def get_robot_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform('map', 'base_footprint', rospy.Time(0), rospy.Duration(1.0))
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = trans.transform.translation.x
            pose.pose.position.y = trans.transform.translation.y
            pose.pose.position.z = trans.transform.translation.z
            pose.pose.orientation = trans.transform.rotation
            return pose
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None

    def calculate_path_length(self, start_pose, goal_pose):
        try:
            plan = self.make_plan(start_pose, goal_pose, 0.2)
            if not plan.plan.poses:
                dist = math.hypot(goal_pose.pose.position.x - start_pose.pose.position.x,
                                  goal_pose.pose.position.y - start_pose.pose.position.y)
                return dist + 1000.0 

            length = 0.0
            prev_pose = plan.plan.poses[0]
            for p in plan.plan.poses[1:]:
                dx = p.pose.position.x - prev_pose.pose.position.x
                dy = p.pose.position.y - prev_pose.pose.position.y
                length += math.hypot(dx, dy)
                prev_pose = p
            return length
        except rospy.ServiceException:
            return float('inf')

    def dist_to_target(self, target_pose):
        robot = self.get_robot_pose()
        if not robot: return float('inf')
        return math.hypot(robot.pose.position.x - target_pose.pose.position.x,
                          robot.pose.position.y - target_pose.pose.position.y)

    def update_markers(self, active_index=-1, captured_indices=None):
        if captured_indices is None:
            captured_indices = []

        marker_array = MarkerArray()
        
        clear_marker = Marker()
        clear_marker.action = Marker.DELETEALL
        marker_array.markers.append(clear_marker)

        for i, flag in enumerate(self.flags):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = rospy.Time.now()
            marker.ns = "flags"
            marker.id = i
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose = flag.pose
            marker.pose.position.z = 0.1
            marker.scale.x = self.capture_radius * 2
            marker.scale.y = self.capture_radius * 2
            marker.scale.z = 0.05
            
            r, g, b = 1.0, 0.0, 0.0
            if i in captured_indices:
                r, g, b = 0.0, 1.0, 0.0
            elif i == active_index:
                r, g, b = 1.0, 1.0, 0.0
                
            marker.color.r = r
            marker.color.g = g
            marker.color.b = b
            marker.color.a = 0.4
            marker_array.markers.append(marker)
            
            text_marker = Marker()
            text_marker.header.frame_id = "map"
            text_marker.ns = "flag_labels"
            text_marker.id = i + 100
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = flag.pose.position.x
            text_marker.pose.position.y = flag.pose.position.y
            text_marker.pose.position.z = 0.4
            text_marker.scale.z = 0.2
            text_marker.color.r, text_marker.color.g, text_marker.color.b, text_marker.color.a = 1.0, 1.0, 1.0, 1.0
            
            if i in captured_indices:
                text_marker.text = f"Captured"
            else:
                text_marker.text = f"Flag {i+1}"
                
            marker_array.markers.append(text_marker)

        self.marker_pub.publish(marker_array)

    def run(self):
        while not rospy.is_shutdown():
            with self.flags_lock:
                flags_count = len(self.flags)
            if flags_count < self.total_flags:
                rospy.sleep(0.5)
                continue
            
            rospy.loginfo("All flags placed! Starting capture mission...")
            captured_indices = []
            pending_indices = list(range(self.total_flags))
            
            while not rospy.is_shutdown() and len(pending_indices) > 0:
                robot_pose = self.get_robot_pose()
                if not robot_pose:
                    rospy.sleep(1.0)
                    continue

                best_dist = float('inf')
                best_idx = -1
                with self.flags_lock:
                    flags_snapshot = list(self.flags)
                for idx in pending_indices:
                    dist = self.calculate_path_length(robot_pose, flags_snapshot[idx])
                    if dist < best_dist:
                        best_dist = dist
                        best_idx = idx

                if best_idx == -1:
                    break
                    
                rospy.loginfo("Next target: Flag %d", best_idx + 1)
                self.update_markers(active_index=best_idx, captured_indices=captured_indices)
                
                goal = MoveBaseGoal()
                goal.target_pose = flags_snapshot[best_idx]
                self.move_base.send_goal(goal)
                
                flag_captured = False
                rate = rospy.Rate(10)
                while not rospy.is_shutdown():
                    state = self.move_base.get_state()
                    if state in [GoalStatus.ABORTED, GoalStatus.REJECTED]:
                        rospy.logwarn("FAILED to reach Flag %d", best_idx + 1)
                        pending_indices.remove(best_idx)
                        break
                    
                    current_dist = self.dist_to_target(flags_snapshot[best_idx])
                    rospy.loginfo_throttle(1.0, "Target Flag %d | Distance: %.2fm | Progress: %d/%d", 
                                          best_idx + 1, current_dist, len(captured_indices), self.total_flags)

                    if current_dist <= self.capture_radius:
                        rospy.loginfo("Flag %d CAPTURED!", best_idx + 1)
                        self.move_base.cancel_goal()
                        flag_captured = True
                        break
                    
                    if state == GoalStatus.SUCCEEDED:
                        rospy.loginfo("Flag %d CAPTURED!", best_idx + 1)
                        flag_captured = True
                        break
                    rate.sleep()

                if flag_captured:
                    captured_indices.append(best_idx)
                    pending_indices.remove(best_idx)
                    self.update_markers(active_index=-1, captured_indices=captured_indices)
                    rospy.sleep(0.5)

            rospy.loginfo("Mission accomplished! You can now place 5 new flags to start over.")
            with self.flags_lock:
                self.flags = []
            self.update_markers()
            rospy.sleep(1.0)

if __name__ == '__main__':
    try:
        navigator = FlagNavigator()
        navigator.run()
    except rospy.ROSInterruptException:
        pass