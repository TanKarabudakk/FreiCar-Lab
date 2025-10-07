/*
 * FreiCAR class - winter semester 2024/25
 * Do NOT distribute this code to anyone outside the FreiCAR project.
 */

#pragma once

#include <ros/ros.h>

class PID {
   public:
    PID() = default;
    PID(double p, double i, double d);

    double step(float error, const ros::Time stamp);
    void resetIntegral();

   private:
    double p_;
    double i_;
    double d_;
    double integral_;
    double prev_e_;
    ros::Time prev_t_;
};
