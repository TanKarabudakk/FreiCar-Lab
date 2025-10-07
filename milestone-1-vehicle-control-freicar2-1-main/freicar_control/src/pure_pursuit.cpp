/*
 * FreiCAR class - winter semester 2024/25
 * Do NOT distribute this code to anyone outside the FreiCAR project.
 */

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf2/convert.h>
#include <tf2/transform_datatypes.h>
#include <tf2/transform_storage.h>
#include <tf2/utils.h>
#include <cmath>

#include "freicar_control/pure_pursuit.h"

PurePursuit::PurePursuit() {
    // Get parameters from the parameter server
    nh_private_.param<double>("lookahead_dist", ld_dist_, 0.7);
    ROS_INFO_STREAM("Pure Pursuit Controller started for frame : " << tracker_frame_id);
}

/*
 * Implement your controller here! The function gets called each time a new odometry is incoming.
 * The path to follow is saved in the variable "path_". Once you calculated the new control outputs you can send it with
 * the pub_acker_ publisher.
 */
void PurePursuit::makeStep(nav_msgs::Odometry odom) {
    // PLEASE FILL THIS FUNCTION
    if(path_.empty()){ return;}
    // The following code blocks might be useful:
    // to receive the pose of the rear axle of the car in the map frame
    // given by profs
    tf2::Stamped<tf2::Transform> rear_pose_tf;
    tf2::Stamped<tf2::Transform> front_pose_tf;

    try {
        geometry_msgs::TransformStamped rear_axis_tf_msg;
        geometry_msgs::TransformStamped front_axis_tf_msg;

        tf2::Stamped<tf2::Transform> map_t_ra;
        // Receive the current pose in the map coordinate system
        rear_axis_tf_msg = tf_buffer_.lookupTransform(map_frame_id_, rear_axis_frame_id_, ros::Time(0));
        front_axis_tf_msg = tf_buffer_.lookupTransform(map_frame_id_, front_axis_frame_id_, ros::Time(0));
        // Parse the TF messages
        tf2::convert(rear_axis_tf_msg, map_t_ra);
        rear_pose_tf = map_t_ra;
        tf2::convert(front_axis_tf_msg, map_t_ra);
        front_pose_tf = map_t_ra;
    } catch (tf2::TransformException& ex) {
        ROS_WARN_STREAM(ex.what());
        return;
    }

    geometry_msgs::Point rear_pose_geo = tf2_to_point(rear_pose_tf);
    geometry_msgs::Point front_pose = tf2_to_point(front_pose_tf); // we need it to check if the goal has been reached

    completion_advertised_ = false; // in sendGoalMsg this will be set to true
    goal_reached_ = goal_reached(front_pose, path_);
    //check if goal has been reached
    if (goal_reached_){
        ROS_INFO("GOAL HAS BEEN REACHED, CAR STOPPED  and control node shutdown ...");
        goal_reached_ = true;
        sendGoalMsg(goal_reached_);
        // we stop the car and we shutdown the node, in the future instead of shutting down the node it would be better
        // to pause the node until it receives a new path
        stop_car();
        ros::shutdown();
    }
    //We find the lookahead point
    geometry_msgs::Point lookahead_point = comp_Lookahead_Point(rear_pose_geo, path_);

    // We calculate steering angle with pure pursuit logic
    double dx = lookahead_point.x - rear_pose_geo.x;
    double dy = lookahead_point.y - rear_pose_geo.y;

    //yaw angle
    double yaw_angle = tf2::getYaw(rear_pose_tf.getRotation());

    // angle alpha to lookahead point
    double alpha = std::atan2(dy, dx) - yaw_angle;
    alpha = std::atan2(std::sin(alpha), std::cos(alpha));

    //Calculates the steering angle with Pure Pursuit formulas and lookahead distance
    current_steering_angle_ = std::atan2(2.0 * L_ * std::sin(alpha), ld_dist_);
    //and we limit steering angle to the maximum allowed

    current_steering_angle_ = std::max(-steering_angle_max_, std::min(steering_angle_max_, current_steering_angle_));

    // Control a certain velocity using PID control
    // given by profs
    if (des_v_ >= 0) {
        current_throttle_ = vel_pid.step((des_v_ - odom.twist.twist.linear.x), ros::Time::now()); //used here by profs
    } else {
        current_throttle_ = des_v_;
        vel_pid.resetIntegral();
    }

    //set current throttle
    current_throttle_ = std::min(current_throttle_, throttle_limit_);
    // Send control commands to the car
    // Make sure that the steering angle and throttle are constrained by the max values steering_angle_max_ and vmax_
    // given by profs
    cmd_control_.steering = current_steering_angle_ * 180 / M_PI;
    cmd_control_.throttle = current_throttle_;
    cmd_control_.throttle_mode = 0;              // do not change this
    cmd_control_.brake = 0.0;                    // do not change this
    cmd_control_.hand_brake = false;

    pub_acker_.publish(cmd_control_);
    sendGoalMsg(goal_reached_);

    // This could be used for sending out a tf-pose for debugging
    // Optional
    // given by profs
    /*
    target_p_.transform.translation.x = 0; // dummy value
    target_p_.transform.translation.y = 0; // dummy value
    target_p_.transform.translation.z = 0; // dummy value
    target_p_.header.frame_id = map_frame_id_;
    target_p_.header.stamp = ros::Time::now();
    tf_broadcaster_.sendTransform(target_p_);
     */
}
geometry_msgs::Point PurePursuit::comp_Lookahead_Point(const geometry_msgs::Point& rear_position, std::vector<tf2::Transform> path1) {
    // Step 1 is to obtain a path, for our case it is path1 (path_)
    // Step 2 is to obtain an x_current, y_current. For our case they are rear_position
    geometry_msgs::Point ld_pt; // lookahead point which we will assign and return

    try {
        if (path1.empty()) {
            throw std::runtime_error("Path is empty!");
        }

        // Step 3 is to find the closest point on our path, to our rear_pose_geo.position
        double min_dist = std::numeric_limits<double>::max();
        int closest_index = 0;
        // Not so Secret Step 3.5 is What we do below:
        // We do a bunch of steps in our path lets call these time t
        // In each time t, we do something, first we fetch this data for time t.
        // Then we fetch our distance between our carts position and the pose we have at hand.
        // If the min_dist is bigger, we make dist the new min_dist, and change the index too.
        // The basic algorithm of find the smallest value in an array
        for (int t = 0; t < path1.size(); t++) {
            geometry_msgs::Point curr_point = tf2_to_point(path1[t]);
            double dist = calcDist(rear_position, curr_point);
            if (dist < min_dist) {
                min_dist = dist;
                closest_index = t;
            }
        }

        // Step 4 is to find the lookahead point on our path
        // In the end we expect to find the closest point beyond the lookahead distance.
        for (int i = closest_index; i < path1.size(); i++) {
            geometry_msgs::Point path_pt = tf2_to_point(path1[i]);
            double dist = calcDist(rear_position, path_pt);
            // ld_dist_ is from PurePursuit class defined by Profs
            if (dist >= ld_dist_) {
                ld_pt = path_pt;
                break;
            }
        }

        if (ld_pt.x == 0 && ld_pt.y == 0 && ld_pt.z == 0) {
            ld_pt = tf2_to_point(path1.back());
        }

    } catch (const std::runtime_error &e) {
        ROS_WARN("EXCEPTION CAUGHT: %s", e.what());
    }

    return ld_pt;
}
// returns true if the goal has been reached, that is if we reached the last point in the path
// we use a threshold epsilon to compute the difference between the current point and the path point to estimate a point close to the goal
bool PurePursuit::goal_reached(geometry_msgs::Point point, std::vector<tf2::Transform> path) {
    bool reached = false;
    double epsilon = 0.5;
    geometry_msgs::Point last_point = tf2_to_point(path.back());
    if ((std::fabs(point.x - last_point.x) < epsilon) && (std::fabs(point.y - last_point.y) < epsilon)){
        reached = true;
    }
    return reached;
}

// stops the car by setting the throttle to 0.0 (this doesn't actually stop the car need to ask the teachers)
void PurePursuit::stop_car() {
    cmd_control_.throttle = 0.0;
}

// tf2 Transform -> Point
geometry_msgs::Point PurePursuit::tf2_to_point(const tf2::Transform &transform) {
    geometry_msgs::Point point;

    point.x = transform.getOrigin().x();
    point.y = transform.getOrigin().y();
    point.z = transform.getOrigin().z();

    return point;
}




// a function to do the calculation we all know of which is
// sqrt((x2 - x1)^2 + (y2 - y1)^2) but we also have z too
// since we are in a 3D environment
double PurePursuit::calcDist(const geometry_msgs::Point& p1, const geometry_msgs:: Point& p2){
    return std::sqrt(std::pow(p2.x - p1.x, 2) + std::pow(p2.y - p1.y, 2) + std::pow(p2.z - p1.z, 2));
}


void PurePursuit::run() { ros::spin(); }




int main(int argc, char** argv) {
    ros::init(argc, argv, "pure_pursuit_controller");

    PurePursuit controller;
    controller.run();

    return 0;
}
