/*
 * FreiCAR class - winter semester 2024/25
 * Do NOT distribute this code to anyone outside the FreiCAR project.
 */

#pragma once

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>

#include "freicar_control/controller.h"

class PurePursuit : public Controller {
public:
    PurePursuit();

    void run();  // Run the controller

private:
    void makeStep(nav_msgs::Odometry odom) override;

    double ld_dist_;  // Lookahead distance
    //First helper func: to calculate the Lookahead point
    geometry_msgs::Point comp_Lookahead_Point(const geometry_msgs::Point& rear_position, std::vector<tf2::Transform> path1);
    // A function whose sole purpose is to transform tf2::Transform
    // to geometry_msgs::Point.
    geometry_msgs::Point tf2_to_point(const tf2::Transform& transform);
    // a function to do the calculation we all know of which is
    // sqrt((x2 - x1)^2 + (y2 - y1)^2) but we also have z too
    // since we are in a 3D environment
    double calcDist(const geometry_msgs::Point& p1, const geometry_msgs:: Point& p2);
    // Hint: You might need to add more helper variables and/or functions.
    bool goal_reached(geometry_msgs::Point point, std::vector<tf2::Transform> vector1);

    void stop_car();
};