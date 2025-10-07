/*
* FreiCAR class - winter semester 2024/25
* Do NOT distribute this code to anyone outside the FreiCAR project.
*/

#include "freicar_control/controller.h"

#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf2/convert.h>
#include <tf2/transform_datatypes.h>
#include <tf2/transform_storage.h>
#include <tf2/utils.h>

#include <cmath>
#include <string>

#include "freicar_control/pid.h"
#include "freicar_rc_agent/agent.h"
#include "raiscar_msgs/ControlCommand.h"
#include "raiscar_msgs/ControllerPath.h"
#include "std_msgs/Bool.h"

/*
* Sends a boolean true as a topic message if the final goal has been reached
*/
void Controller::sendGoalMsg(const bool reached) {
   if (!completion_advertised_) {
       completion_advertised_ = true;
       std_msgs::Bool msg;
       msg.data = reached;
       pub_goal_reached_.publish(msg);
   }
}

/*
* Transforms a given path to any target frame
*/
std::vector<tf2::Transform> Controller::transformPath(nav_msgs::Path& path, const std::string& target_frame) {
   std::vector<tf2::Transform> t_path;
   if (path.header.frame_id != target_frame) {
       geometry_msgs::TransformStamped tf_msg;
       tf2::Stamped<tf2::Transform> transform;
       tf_msg = tf_buffer_.lookupTransform(path.header.frame_id, target_frame, ros::Time(0));
       tf2::convert(tf_msg, transform);

       for (const auto& i : path.poses) {
           tf2::Transform t_pose;
           tf2::convert(i.pose, t_pose);
           t_pose = transform * t_pose;
           t_pose.getOrigin().setZ(0);
           t_path.push_back(t_pose);
       }
   } else {
       for (const auto& i : path.poses) {
           tf2::Transform t_pose;
           tf2::convert(i.pose, t_pose);
           t_pose.getOrigin().setZ(0);
           t_path.push_back(t_pose);
       }
   }
   return t_path;
}

/*
* Callback function that receives a path
*/
void Controller::receivePath(raiscar_msgs::ControllerPath new_path) {
   // When a new path received, the previous one is simply discarded
   // It is up to the planner/motion manager to make sure that the new
   // path is feasible.
   // ROS_INFO("Received new path");
   if (new_path.path_segment.poses.size() > 0) {
       path_ = transformPath(new_path.path_segment, map_frame_id_);
       goal_reached_ = false;
       completion_advertised_ = false;
   } else {
       path_ = std::vector<tf2::Transform>();
       goal_reached_ = true;
       completion_advertised_ = true;
   }
}

/*
* Callback function that receives a nav msg path
*/
void Controller::receivePathMsg(nav_msgs::Path new_path) {
   // When a new path received, the previous one is simply discarded
   // It is up to the planner/motion manager to make sure that the new
   // path is feasible.
   // ROS_INFO("Received new path");
   if (new_path.poses.size() > 0) {
       path_ = transformPath(new_path, map_frame_id_);
       goal_reached_ = false;
       completion_advertised_ = false;
   } else {
       path_ = std::vector<tf2::Transform>();
       goal_reached_ = true;
       completion_advertised_ = true;
   }
}


/*
* Virtual function that needs to be reimplemented
*/
bool Controller::makeStep(nav_msgs::Odometry odom) { ROS_WARN("No action implemented ..."); }

Controller::Controller() : pos_tol_(0.1), idx_(0), goal_reached_(true), nh_private_("~"), tf_listener_(tf_buffer_) {
   // Get parameters from the parameter server
   nh_private_.param<std::string>("map_frame_id", map_frame_id_, "map");
   nh_private_.param<std::string>("robot_frame_id", tracker_frame_id, "freicar");
   nh_private_.param<std::string>("target_frame_id", target_frame_id_, tracker_frame_id + "/lookahead");
   nh_private_.param<double>("wheelbase", L_, 0.36);
   nh_private_.param<double>("position_tolerance", pos_tol_, 0.1);
   nh_private_.param<double>("steering_angle_limit", steering_angle_max_, 2);
   nh_private_.param<float>("vmax", vmax_, 2.0);
   nh_private_.param<float>("throttle_limit", throttle_limit_, 0.7);
   nh_private_.param<float>("curvature_vel_limit_factor", curvature_vel_limit_factor_, 0.44);
   nh_private_.param<float>("steering_vel_limit_factor", steering_vel_limit_factor_, 2.0);
   nh_private_.param<float>("distance_vel_limit_factor", dist_vel_limit_factor_, 0.3);
   nh_private_.param<float>("minimum_throttle_limit", minimum_throttle_limit_, 0.0);
   nh_private_.param<float>("desired_velocity", des_v_, 0.5);

   nh_private_.param<double>("pid_p", pid_p_, 1.25);
   nh_private_.param<double>("pid_i", pid_i_, 0.01);
   nh_private_.param<double>("pid_d", pid_d_, 0.01);

   front_axis_frame_id_ = tracker_frame_id + "/front_axis";
   rear_axis_frame_id_ = tracker_frame_id + "/rear_axis";
   handle_frame_id_ = tracker_frame_id + "/base_link";

   // Initialize PID controller
   vel_pid = PID(pid_p_, pid_i_, pid_d_);

   // Populate messages with static data
   target_p_.header.frame_id = map_frame_id_;
   target_p_.child_frame_id = target_frame_id_;
   target_p_.transform.rotation.w = 1.0;

   // Subscribers to path segment and odometry
   //sub_path_ = nh_.subscribe("path_segment", 1, &Controller::receivePath, this);
   //sub_odom_ = nh_.subscribe("odometry", 1, &Agent::Drive, this);
   //sub_path_nav_msg_ = nh_.subscribe("path_nav_msg", 1, &Controller::receivePathMsg, this);
   // Publishers for the control command and the "reached" message
   pub_acker_ = nh_.advertise<raiscar_msgs::ControlCommand>("control", 1);
   pub_front_pose_ = nh_.advertise<geometry_msgs::PoseStamped>("front_pose", 1);
   pub_goal_reached_ = nh_.advertise<std_msgs::Bool>("goal_reached", 1);
   completion_advertised_ = false;
   current_steering_angle_ = 0;
   current_throttle_ = 0;
}
