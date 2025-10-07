#!/usr/bin/env python3
import roslib
import rospkg
import rospy
import tf
import numpy as np
import json
import argparse

parser = argparse.ArgumentParser(description="Please provide rel_path for path to be recorded.",
                                formatter_class=argparse.ArgumentDefaultsHelpFormatter)
parser.add_argument("--dest_path", type=str, required=True, help="Requires relative path to track saved as *.json")
parser.add_argument("--agent_name", type=str, default="freicar_1", help="When not provided, uses agent freicar_1")

args = parser.parse_args()
config = vars(args)

dest = rospkg.RosPack().get_path('freicar_control') +"/" + config["dest_path"]


if __name__ == '__main__':
    rospy.init_node('path_recorder')

    listener = tf.TransformListener()

    last_t = np.array([0, 0])
    rate = rospy.Rate(100.0)

    poses  = []
    print("Recording path to:" + dest)
    while not rospy.is_shutdown():
        try:
            (trans, rot) = listener.lookupTransform('/map', '/' + config['agent_name'], rospy.Time(0))
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            continue

        current_t = np.array([trans[0], trans[1]])
        dist = np.linalg.norm(last_t - current_t)

        if dist > 0.1:
            poses.append([current_t[0], current_t[1]])
            last_t = current_t
            with open(dest, 'w') as json_file:
                json.dump(poses, json_file)

        rate.sleep()
