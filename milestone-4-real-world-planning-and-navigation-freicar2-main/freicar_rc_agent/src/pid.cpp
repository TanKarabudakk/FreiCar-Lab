/*
 * FreiCAR class - winter semester 2024/25
 * Do NOT distribute this code to anyone outside the FreiCAR project.
 */

#include <ros/ros.h>

#include "freicar_control/pid.h"

/*
 * Constructor
 */
PID::PID(double p, double i, double d) : p_(p), i_(i), d_(d), prev_e_(0.0), integral_(0.0) {
    prev_t_ = ros::Time::now();
    p_ = 0.05;
    i_ = 0.015;
    d_ = 0.001;
};

/*
 * Executes one step of the PID controller
 */
double PID::step(float error, const ros::Time stamp) {
    // PLEASE FILL THIS FUNCTION
    /*
     * Calculates the time interval (dt) between the current time (stamp)
     * and the previous time (prev_t_). And after that we update the previous time
     * with our current timestamp.
     * */
    ros::Duration dt = stamp - prev_t_;

    //Proportional Control
    double p_output = p_ * error;

    //Integral Control
    /*
     * Approximation of the total error since the last update
     * When multiple of these stack up we get the ideal result of
     * i_output = ki * sum(error(t)) * dt
     * */
    integral_ += error * dt.toSec();
    double i_output = i_ * integral_;

    //Derivative control
    double d_output = 0.0;
    if(dt.toSec() > 0.0){
        d_output = d_ * (error - prev_e_) / dt.toSec();
    }
    //we should also set prev_e and prev_t to currents
    prev_e_ = error;
    prev_t_ = stamp;

    //Getting the sum of Proportional, Integral and Derivative results.
    double pid_res = p_output + i_output + d_output;
    return pid_res;
    // Hint: To compute the difference between two timestamps in ROS, use the class ros::Duration
}

/*
 * Resets the integral part to avoid biases
 */
void PID::resetIntegral() {
    // PLEASE FILL THIS FUNCTION
    //Sets the integral value (integral_) to 0.0
    integral_ = 0.0;
}
