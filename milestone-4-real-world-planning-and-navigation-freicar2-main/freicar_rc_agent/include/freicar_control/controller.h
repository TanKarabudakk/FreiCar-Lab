/*
* FreiCAR class - winter semester 2024/25
* Do NOT distribute this code to anyone outside the FreiCAR project.
*/

#pragma once

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <tf2/utils.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <string>

#include "freicar_control/pid.h"
#include "raiscar_msgs/ControlCommand.h"
#include "raiscar_msgs/ControllerPath.h"

class Controller {
  public:
   Controller();
   virtual bool makeStep(nav_msgs::Odometry odom);
   void receivePath(raiscar_msgs::ControllerPath new_path);
   void receivePathMsg(nav_msgs::Path new_path);
   void sendGoalMsg(bool reached);
   std::vector<tf2::Transform> transformPath(nav_msgs::Path& path, const std::string& target_frame);
   // Vehicle parameters
   double L_;
   // Algorithm variables
   // Position tolerance is measured along the x-axis of the robot!
   double pos_tol_;
   // Control variables for Ackermann steering
   double steering_angle_max_;
   std::vector<tf2::Transform> path_;
   unsigned idx_;
   bool goal_reached_;
   bool completion_advertised_;
   raiscar_msgs::ControlCommand cmd_control_;

   // ROS infrastructure
   ros::NodeHandle nh_, nh_private_;
   ros::Subscriber sub_odom_, sub_path_, sub_path_nav_msg_;
   ros::Publisher pub_acker_, pub_goal_reached_, pub_front_pose_;
   tf2_ros::Buffer tf_buffer_;
   tf2_ros::TransformListener tf_listener_;
   tf2_ros::TransformBroadcaster tf_broadcaster_;

   geometry_msgs::TransformStamped target_p_;
   std::string map_frame_id_, front_axis_frame_id_, rear_axis_frame_id_, target_frame_id_, tracker_frame_id;
   std::string handle_frame_id_;
   double current_steering_angle_;
   float current_throttle_;

   PID vel_pid;
   double pid_p_, pid_i_, pid_d_;
   float vmax_;
   float des_v_;
   float throttle_limit_, curvature_vel_limit_factor_, steering_vel_limit_factor_, dist_vel_limit_factor_,
       minimum_throttle_limit_;
};
