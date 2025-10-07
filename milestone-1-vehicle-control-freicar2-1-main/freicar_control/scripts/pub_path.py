#!/usr/bin/env python3
import rospy
from raiscar_msgs.msg import ControllerPath
from geometry_msgs.msg import PoseStamped, Pose, PoseArray
import json
import rospkg
import argparse

parser = argparse.ArgumentParser(description="Please provide rel_path to path to be published.",
				formatter_class=argparse.ArgumentDefaultsHelpFormatter)
parser.add_argument("--rel_path", type=str, default="data/path_aismap1.json", help="Requires relative path to path description as *.json")
parser.add_argument("--agent_name", type=str, default="freicar_1", help="When not provided, uses agent freicar_1")

args = parser.parse_args()
config = vars(args)


path = rospkg.RosPack().get_path('freicar_control') +"/" + config["rel_path"]

with open(path) as f:
    poses = json.load(f)

pub = rospy.Publisher(config['agent_name']+'/path_segment', ControllerPath, queue_size=10)
pub_viz = rospy.Publisher(config['agent_name']+'freicar_1/path_viz', PoseArray, queue_size=10)
rospy.init_node('exercise_path_publisher')

msg = ControllerPath()
viz_msg = PoseArray()

msg.des_vel = 0.2
viz_msg.header.stamp = msg.path_segment.header.stamp = rospy.Time.now()
viz_msg.header.frame_id = msg.path_segment.header.frame_id = 'map'

for p in poses:
    point = PoseStamped()
    viz_p = Pose()
    point.header.stamp = rospy.Time.now()
    point.header.frame_id = 'map'

    viz_p.position.x = point.pose.position.x = p[0]
    viz_p.position.y = point.pose.position.y = p[1]
    viz_p.position.z = point.pose.position.z = 0.0
    viz_p.orientation.w = point.pose.orientation.w = 1.0

    msg.path_segment.poses.append(point)
    viz_msg.poses.append(viz_p)

rospy.sleep(1)
pub.publish(msg)

while not rospy.is_shutdown():
    pub_viz.publish(viz_msg)
    rospy.Rate(10).sleep()
