/*
* FreiCAR class - winter semester 2023/24
* Do NOT distribute this code to anyone outside the FreiCAR project.
*/

#include "freicar_rc_agent/agent.h"

#include <freicar_rc_agent_msgs/AgentCommand.h>
#include <freicar_rc_agent_msgs/AgentState.h>
#include <freicar_rc_agent_msgs/Track.h>
#include <raiscar_msgs/ControlCommand.h>
#include <raiscar_msgs/ControlReport.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <stdlib.h>
#include <tf2/transform_datatypes.h>
#include <csignal>

#include "map_constructor_project/Map.h"
#include <filesystem>

#include <iostream>
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/point.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <visualization_msgs/Marker.h>
#include <nav_msgs/Odometry.h>
#include <tf2/LinearMath/Transform.h>  // For tf2::Transform
#include <tf2/LinearMath/Quaternion.h> // For tf2::Quaternion
#include <tf2/LinearMath/Vector3.h>    // For tf2::Vector3
#include <tf2/transform_datatypes.h>   // For tf2::Stamped<T>
#include <geometry_msgs/Quaternion.h>
namespace bg = boost::geometry;
namespace fs = std::filesystem;
typedef bg::model::d2::point_xy<double> Point;


// Define Boost.Geometry types
typedef bg::model::polygon<Point> Polygon;

// Function to publish a Boost.Geometry polygon
void publishPolygon(const Polygon& polygon, const std::string& frame_id, ros::Publisher& marker_pub) {
   // Create a Marker message
   visualization_msgs::Marker polygon_marker;

   polygon_marker.header.frame_id = frame_id;  // Coordinate frame, e.g., "map" or "odom"
   polygon_marker.header.stamp = ros::Time::now();
   polygon_marker.ns = "polygon";             // Namespace
   polygon_marker.id = 0;                     // Unique ID for this marker
   polygon_marker.type = visualization_msgs::Marker::LINE_STRIP;  // Use LINE_STRIP to connect the points
   polygon_marker.action = visualization_msgs::Marker::ADD;

   // Set the marker's scale
   polygon_marker.scale.x = 0.1;  // Line width

   // Set the marker's color (e.g., green)
   polygon_marker.color.r = 0.0;
   polygon_marker.color.g = 1.0;
   polygon_marker.color.b = 0.0;
   polygon_marker.color.a = 1.0;  // Alpha for transparency (1.0 = opaque)

   // Add the outer ring of the polygon to the Marker
   for (const auto& point : polygon.outer()) {
       geometry_msgs::Point p;
       p.x = bg::get<0>(point);  // X-coordinate
       p.y = bg::get<1>(point);  // Y-coordinate
       p.z = 0.0;                // Z-coordinate (assume flat surface for 2D polygon)
       polygon_marker.points.push_back(p);
   }

   // Close the polygon by adding the first point to the end
   if (!polygon.outer().empty()) {
       geometry_msgs::Point first_point;
       first_point.x = bg::get<0>(polygon.outer().front());
       first_point.y = bg::get<1>(polygon.outer().front());
       first_point.z = 0.0;
       polygon_marker.points.push_back(first_point);
   }

   // Publish the polygon marker
   marker_pub.publish(polygon_marker);
}

// Signal-safe flag for whether shutdown is requested
sig_atomic_t volatile g_request_shutdown = 0;

Agent::Agent()
   : nh_private_("~"), tf_listener_(tf_buffer_), is_stopped_ext_(false), is_registered_(false), control_mode_(false) {
   // Receive parameters from the parameter server
   nh_private_.getParam("agent_name", agent_name_);
   nh_private_.getParam("global_frame", global_frame_);
   nh_private_.getParam("cmd_topic", cmd_topic_);
   nh_private_.getParam("agent_state_topic", agent_state_topic_);
   nh_private_.getParam("track_service", track_service_id_);
   nh_private_.getParam("requires_chaperone", requires_chaperone_);
   nh_private_.getParam("safety_radius", safety_radius_);
   nh_private_.getParam("safety_localization_time", safety_localization_time_);
   nh_private_.getParam("csv_data_path", csv_data_path_);
   nh_private_.getParam("path_topic", path_topic_);
   odom_topic_ = "/freicar_4/odometry";
   odometry_received_ = false;
   GetMap();
   // TF parameters
   rear_axis_frame_ = agent_name_ + "/rear_axis";
   base_link_frame_ = agent_name_ + "/base_link";
   controller_.rear_axis_frame_id_ = rear_axis_frame_;
   controller_.front_axis_frame_id_ = agent_name_ + "/front_axis";

   // Set up subscribers and publishers
   agent_cmd_sub_ = nh_.subscribe(cmd_topic_, 10, &Agent::ProcessCommand, this); // Commands coming from Chaperone e.g. Stopping command
   control_report_sub_ =
       nh_.subscribe("/" + agent_name_ + "/control_report", 1000, &Agent::ControlReportCallback, this);//Monitors the current control mode of the vehicle (manual vs. autonomous)
   odom_sub_ = nh_.subscribe(odom_topic_, 100, &Agent::ProcessOdometry, this);
   path_sub_ = nh_.subscribe(path_topic_, 100, &Agent::receivePathMsg, this);

   state_pub_ = nh_.advertise<freicar_rc_agent_msgs::AgentState>(agent_state_topic_, 1);
   control_cmd_pub_ = nh_.advertise<raiscar_msgs::ControlCommand>("/" + agent_name_ + "/control", 1000);
   control_mode_pub_ = nh_.advertise<std_msgs::Bool>("/" + agent_name_ + "/control_mode", 1000);
   polygon_pub_ = nh_.advertise<visualization_msgs::Marker>("/" + agent_name_ + "/polygon_map", 100);
   // Enable graceful termination of the node, e.g., when requested via CTRL+C
   std::signal(SIGINT, SignalHandler);
   std::signal(SIGKILL, SignalHandler);
}

Agent::~Agent() {}

int Agent::Run() {

   // Register this agent to be tracked by the chaperone
   if (requires_chaperone_ && !RegisterToChaperone()) {
       ROS_ERROR_STREAM("[" << agent_name_ << "] Error since agent is not registered to the chaperone.");
       std::exit(EXIT_FAILURE);
   }

   // This update frequency is just a recommendation
   ros::Duration timestep(0.05);

   // Enable autonomous control
   SetControlMode(true);

   // Main agent loop:
   // The loop condition is very important for a timely graceful shutdown of this node. If the code below contains any
   // inner loops that take a long time to run, make sure they break quickly after this condition becomes false.
   int i = 0;
   while (!g_request_shutdown && ros::ok()) {

       // Loop until the message is received
       while (ros::ok() && !odometry_received_) {
           ROS_WARN_STREAM("[Waiting for odom in Drive function]");
           ros::spinOnce();  // Process callbacks
           ros::Duration(0.1).sleep();  // Sleep briefly to prevent busy waiting
       }
       bool goal_reached = Drive(i++);
       // Make sure to publish state info periodically.
       if (!is_stopped_ext_) {
           PublishState(freicar_rc_agent_msgs::AgentState::STATE_IDLE);
       } else {
           PublishState(freicar_rc_agent_msgs::AgentState::STATE_STOPPED_EXT);
       }

       // REMINDER: ros::spin() or ros::spinOnce() are required for messages to be published and received!
       // If the code above contains any inner loops that take a long time to execute, run ros::spinOnce() inside
       // them as well. Otherwise a command may be missed.
       ros::spinOnce();
       timestep.sleep();

       if (goal_reached || i == 300) {
           break;
       }
   }


   // Stop the car
   DoEmergencyStop();

   // Deregister this agent from the tracking of the chaperone
   if (requires_chaperone_ && !DeregisterFromChaperone()) {
       return EXIT_FAILURE;
   }
   return EXIT_SUCCESS;
}

// set odometry
void Agent::ProcessOdometry(const nav_msgs::Odometry& odometry) {
   odometry_ = odometry;
   odometry_received_ = true;
}

void Agent::SetControlMode(bool enable_control) {
   // Sends a message to the topic /control_mode to set the car to automatic control, enabling /control_cmd commands.
   // Note that the control_mode is automatically disabled if the hand remote is used.
   bool is_already_set = control_mode_ == enable_control;

   if (!is_already_set) {
       ros::Rate rate(10);
       std_msgs::Bool control_mode_msg;
       control_mode_msg.data = enable_control;
       int i = 0;
       while (control_mode_ != enable_control && ros::ok()) {
           ROS_INFO_STREAM_THROTTLE(0.5, "[" << agent_name_ << "] Trying to set control_mode to " << enable_control);
           control_mode_pub_.publish(control_mode_msg);
           rate.sleep();
           ros::spinOnce();
           // Avoid infinite loop if the car does not react
           if (g_request_shutdown && i++ == 10) {
               break;
           }
       }
   }

   if (!is_already_set && enable_control) {
       ROS_INFO_STREAM("[" << agent_name_ << "] Enabled automatic control");
   } else if (is_already_set && enable_control) {
       ROS_INFO_STREAM_THROTTLE(2.0, "[" << agent_name_ << "] Automatic control was already enabled");
   } else if (!is_already_set && !enable_control) {
       ROS_INFO_STREAM_THROTTLE(2.0, "[" << agent_name_ << "] Disabled automatic control");
   } else {
       ROS_INFO_STREAM_THROTTLE(2.0, "[" << agent_name_ << "] Automatic control was already disabled");
   }
}

void Agent::ControlReportCallback(const raiscar_msgs::ControlReportConstPtr& control_report) {
   control_mode_ = control_report->control_mode;
}

void Agent::SendControlCommand(float throttle, float steering) {
   // This function should not be changed! If you believe that you have to adapt the code, talk to the TAs.

   // CAUTION: forward and reverse driving are inverted on some cars.
   if (agent_name_ == "freicar_2" || agent_name_ == "freicar_3" || agent_name_ == "freicar_6") {
       throttle *= -1;
   }

   raiscar_msgs::ControlCommand control_cmd_msg;
   control_cmd_msg.header.frame_id = agent_name_;
   control_cmd_msg.header.stamp = ros::Time::now();
   control_cmd_msg.throttle = throttle;
   control_cmd_msg.steering = steering;
   control_cmd_pub_.publish(control_cmd_msg);
}

void Agent::DoEmergencyStop() {
   ROS_INFO_STREAM("[" << agent_name_ << "] Emergency stopping...");
   SetControlMode(true);  // For redundancy
   SendControlCommand(0.0, 0.0);
   SetControlMode(false);
}

bool Agent::GetPose(tf2::Stamped<tf2::Transform>& pose, std::string frame_id) {
   try {
       ROS_INFO_STREAM("[Frame id: " << frame_id << "]");
       // Receive the current pose in the map coordinate system
       geometry_msgs::TransformStamped pose_tf_msg = tf_buffer_.lookupTransform(global_frame_, frame_id, ros::Time(0));
       pose_tf_msg = tf_buffer_.lookupTransform("map", global_frame_, ros::Time(0));

       ROS_INFO_STREAM("[X Pose after transform" << pose_tf_msg.transform.translation.x << "]");
       ROS_INFO_STREAM("[Y Pose after transform" << pose_tf_msg.transform.translation.y << "]");

       // Check whether the transform is too old - > car is not being tracked anymore
       ros::Duration lag_transform = ros::Time::now() - pose_tf_msg.header.stamp;
       if (lag_transform.toSec() > safety_localization_time_) {
           ROS_WARN_STREAM("[" << agent_name_ << "] Localization too old: " << lag_transform.toSec() << " sec");
           return false;
       }

       // Parse the TF message
       tf2::convert(pose_tf_msg, pose);
       return true;
   } catch (tf2::TransformException& ex) {
       ROS_ERROR_STREAM("[" << agent_name_ << "] Failed to lookup car pose: " << ex.what());
       return false;
   }
}



bool Agent::GetMap() {
   map_ = create_map_from_csv(csv_data_path_);

   if (map_.size() == 0) {
       ROS_ERROR_STREAM("[" << agent_name_ << "] No points in map, failed to generate map using shared library.");
       std::exit(EXIT_FAILURE);

       return false;
   }

   ROS_INFO_STREAM("[" << agent_name_ << "] Successfully generated map using shared library.");
   return true;
}

Polygon convertToPolygon(const std::vector<MapPointContinuous>& map) {
   Polygon hull;
   std::vector<Point> points;
   for (const auto map_point : map) {
       Point point = Point(map_point.getPosition().x(), map_point.getPosition().y());
       points.push_back(point);
   }
   Polygon map_poly;
   for (const auto& p : points) {
       bg::append(map_poly.outer(), p);
   }

   // Ensure the polygon is valid
   bg::correct(map_poly);

   bg::convex_hull(map_poly, hull);
   return hull;
}

// true if the point is inside the map polygon
bool isPointInsideMap(const std::vector<MapPointContinuous>& map, const tf2::Stamped<tf2::Transform>& point, ros::Publisher polygon_pub) {
   // Define a 2D point type and a polygon type
   const tf2::Vector3& translation = point.getOrigin();

   // Create a Boost.Geometry point and assign the values
   Point boostPoint(translation.x(), translation.y());
   ROS_INFO_STREAM("[Pose X: " << translation.x() << "]");
   ROS_INFO_STREAM("[Pose Y: " << translation.y() << "]");

   // Create a polygon
   Polygon polygon = convertToPolygon(map);
   publishPolygon(polygon, "map", polygon_pub);

   return bg::within(boostPoint, polygon);
}

bool Agent::IsOutsideMap(const tf2::Stamped<tf2::Transform>& agent_pose, float radius) {
   std::vector<MapPointContinuous> outer_loop = map_.getContinuousPointsOuter();
   std::vector<MapPointContinuous> inner_loop_left = map_.getContinuousPointsInnerLeft();
   std::vector<MapPointContinuous> inner_loop_right = map_.getContinuousPointsInnerRight();
   bool is_inside_outer_loop = isPointInsideMap(outer_loop, agent_pose, polygon_pub_);
   if(!is_inside_outer_loop){
       ROS_WARN_STREAM("[" << agent_name_ << "] Agent is outside of the outer map bounds.");
       return true;
   }
   //bool is_inside_inner_loop_right = isPointInsideMap(inner_loop_right, agent_pose);
   /*
   if(is_inside_inner_loop_right){
       ROS_WARN_STREAM("[" << agent_name_ << "] Agent is outside of the map bounds because it is inside of the right innerloop, .");
       return true;
   }
   bool is_inside_inner_loop_left = isPointInsideMap(inner_loop_left, agent_pose);
   if(is_inside_inner_loop_left){
       ROS_WARN_STREAM("[" << agent_name_ << "] Agent is outside of the map bounds because it is inside of the left innerloop, .");
       return true;
   }
   */
   return false;

}



tf2::Stamped<tf2::Transform> odometryToTransform(const nav_msgs::Odometry& odometry_msg) {
   // Extract position
   const geometry_msgs::Point& position = odometry_msg.pose.pose.position;
   ROS_WARN_STREAM("[Odometry X: " <<  position.x << "].");
   ROS_WARN_STREAM("[Odometry Y: " <<  position.y << "].");


   // Extract orientation
   const geometry_msgs::Quaternion& orientation = odometry_msg.pose.pose.orientation;

   // Create a tf2::Transform
   tf2::Transform transform;
   transform.setOrigin(tf2::Vector3(position.x, position.y, position.z));
   transform.setRotation(tf2::Quaternion(orientation.x, orientation.y, orientation.z, orientation.w));

   // Create a stamped transform
   tf2::Stamped<tf2::Transform> stamped_transform(
       transform,
       odometry_msg.header.stamp,      // Time from the Odometry message
       odometry_msg.header.frame_id    // Frame ID from the Odometry message
   );

   return stamped_transform;
}

bool Agent::Drive(int i) {
   ROS_INFO("Inside drive fucntion Before getPose . . .");
   bool localization_ok = GetPose(rear_axis_pose_, rear_axis_frame_) && GetPose(base_link_pose_, base_link_frame_);
   // Safety check: if no car location can be obtained or the location is outside the drivable area by more than
   // the configured safety radius, perform an emergency stop
   tf2::Stamped<tf2::Transform> odom_tf = odometryToTransform(odometry_);
   if (!localization_ok || IsOutsideMap(odom_tf, safety_radius_)) {
       ROS_WARN("IS OUTSIDE MAP");
       DoEmergencyStop();
       return true;
   }
   bool goal_reached = controller_.makeStep(odometry_);
   float steering = controller_.current_steering_angle_;
   float throttle = controller_.current_throttle_;
   ROS_INFO_STREAM("Throttle: " << throttle);
   ROS_INFO_STREAM("Steering: " << steering);

   // CAUTION: freicar_6 needs slightly higher values for throttle
   if (agent_name_ == "freicar_6") {
       throttle = 0.085;
   }
   SendControlCommand(throttle, steering);

   return goal_reached;
}
///////////////////////////////////////////////////////////////////////////////
// Communication with the chaperone
///////////////////////////////////////////////////////////////////////////////
// THE CODE BELOW SHOULD ONLY BE CHANGED WITH CARE!
///////////////////////////////////////////////////////////////////////////////

void Agent::PublishState(uint8_t state) {
   /*
    * Generates and publishes an AgentState message with the given state on the given publisher.
    */
   freicar_rc_agent_msgs::AgentState state_msg;
   state_msg.header.frame_id = global_frame_;
   state_msg.header.stamp = ros::Time::now();

   state_msg.agent_id = agent_name_;

   // TODO: Set these fields once you have a plan
   // state_msg.current_plan.poses = plan_;
   // state_msg.current_plan.header = state_msg.header;
   // state_msg.plan_index = plan_index;

   assert(state == state_msg.STATE_IDLE || state == state_msg.STATE_DRIVING || state == state_msg.STATE_STOPPED_EXT ||
          state == state_msg.STATE_STOPPED_SELF);
   state_msg.state = state;

   state_pub_.publish(state_msg);
}

bool Agent::RegisterToChaperone() {
   /*
    * Sends a track request to the chaperone. Will terminate the program if the registration was unsuccessful.
    */
   if (is_registered_) {
       ROS_WARN_STREAM("[" << agent_name_ << "] Error registering to the chaperone since it is already registered.");
       return true;
   }

   ros::ServiceClient client = nh_.serviceClient<freicar_rc_agent_msgs::Track>(track_service_id_);

   freicar_rc_agent_msgs::Track track;
   track.request.track = true;

   // Make sure to always set this to the car's frame ID and that a transform to the global map frame is available a
   // the time of registration!
   track.request.agent_id = agent_name_;

   // TODO: If the agent already knows the plan, set this to true and publish it via the State message.
   track.request.knows_plan = false;

   if (!client.call(track)) {
       ROS_ERROR_STREAM("[" << agent_name_ << "] Error registering to chaperone: could not connect to chaperone.");
       // Immediately exit if chaperone can't be reached
       std::exit(EXIT_FAILURE);
   }

   if (track.response.success) {
       ROS_INFO_STREAM("[" << agent_name_ << "] Successfully registered to the chaperone.");
       is_registered_ = true;
   } else {
       ROS_ERROR_STREAM("[" << agent_name_ << "] Error registering to the chaperone!");
       // Exit if the registration was unsuccessful
       std::exit(EXIT_FAILURE);
   }

   return track.response.success;
}

bool Agent::DeregisterFromChaperone() {
   /*
    * Deregisters the agent from the chaperone. Should be called before the node shuts down.
    */
   if (!is_registered_) {
       ROS_WARN_STREAM("[" << agent_name_ << "] Error deregistering from chaperone since it was not registered");
       return true;
   }

   ros::ServiceClient client = nh_.serviceClient<freicar_rc_agent_msgs::Track>(track_service_id_);

   freicar_rc_agent_msgs::Track track;

   track.request.track = false;
   track.request.agent_id = agent_name_;

   if (!client.call(track)) {
       ROS_ERROR_STREAM("[" << agent_name_ << "] Error deregistering from chaperone: could not connect to chaperone.");
   }

   if (track.response.success) {
       ROS_INFO_STREAM("[" << agent_name_ << "] Successfully deregistered from the chaperone.");
       is_registered_ = false;
   } else {
       ROS_ERROR_STREAM("[" << agent_name_ << "] Failed to deregister from the chaperone!");
   }

   return track.response.success;
}

void Agent::ProcessCommand(const freicar_rc_agent_msgs::AgentCommand& cmd) {
   /* This is a basic callback for processing agent commands (for now just stop and resume). The Command includes more
    * information such as the issuing authority and a reason, both are not stored in this example.
    */

   // ignore commands not meant for us
   if (cmd.target_agent != agent_name_) {
       return;
   }

   if (cmd.command == cmd.CMD_STOP) {
       ROS_INFO_STREAM("[" << agent_name_ << "] Received a stop command from " << cmd.authority);
       DoEmergencyStop();
       // TODO: remember at which step of the plan the agent stopped
       is_stopped_ext_ = true;
   } else if (cmd.command == cmd.CMD_RESUME) {
       ROS_INFO_STREAM("[" << agent_name_ << "] Received a resume command from " << cmd.authority);
       SetControlMode(true);
       // TODO: resume executing the plan, i.e., following the path
       is_stopped_ext_ = false;
   } else {
       ROS_WARN_STREAM("[" << agent_name_ << "] Received unknown command: " << cmd.command << " -- IGNORING");
   }
}

///////////////////////////////////////////////////////////////////////////////
// Static functions
///////////////////////////////////////////////////////////////////////////////

void Agent::SignalHandler(int signal) {
   /* Signal handler that allows us to do stuff (e.g., deregister from chaperone) before the node exits.
    * Instead of exiting right here, a flag is set that interrupts the main loop below.
    * Actions that should run before shutdown can be added here or below the main loop (for easy access to the
    * NodeHandle). See:
    * https://answers.ros.org/question/27655/what-is-the-correct-way-to-do-stuff-before-a-node-is-shutdown/
    */
   switch (signal) {
       case 2:
           ROS_INFO_STREAM("Received SIGINT, getting ready to exit...");
           break;
       case 9:
           ROS_INFO_STREAM("Received SIGKILL, getting ready to exit...");
           break;
       default:
           ROS_WARN_STREAM("Signal handler received an unexpected signal, ignoring.");
           return;
   }

   // set a signal-safe flag to indicate that this node wants to shut down
   g_request_shutdown = 1;
}



Map Agent::create_map_from_csv(std::string main_directory_path){
   // true if we have the csv file with the preprocessed transformed map
   std::cout << "Loading CSV files from directory: " << main_directory_path << std::endl;

   //preprocessing::compute_mean(path_csv_continuous_lines, path_csv_continuous_lines_mean + "/mean.csv");
   std::string target_frame = "map";
   // Iterate through each subdirectory in the main directory
   for (const auto &subdir : fs::directory_iterator(main_directory_path)) {
       if (!fs::is_directory(subdir)) continue;  // Skip if not a directory

       std::string subdir_name = subdir.path().filename().string();
       // Process files based on subdirectory name
       if (subdir_name == "filtered_continuous_lines") {
           for (const auto &entry: fs::directory_iterator(subdir.path())) {
               if (entry.path().extension() == ".csv") {
                   std::string file_path = entry.path().string();
                   std::string file_name = entry.path().filename().string();
                   // Load continuous points from the CSV and append them to the map
                   std::vector<MapPointContinuous> cont_lines = map_.continuous_lines_from_csv(file_path);
                   if(file_name == "outerLoop.csv"){
                       std::cout << "Processing continuous lines file: " << file_name << std::endl;
                       map_.appendContinuousPointsOuter(cont_lines);
                   }else if(file_name == "innerLoopLeft.csv"){
                       std::cout << "Processing continuous lines file: " << file_name << std::endl;
                       map_.appendContinuousPointsInnerLeft(cont_lines);
                   }else if(file_name == "innerLoopRight.csv"){
                       std::cout << "Processing continuous lines file: " << file_name << std::endl;
                       map_.appendContinuousPointsInnerRight(cont_lines);
                   }else if(file_name == "fullInnerCircle.csv"){
                       std::cout << "Processing continuous lines file: " << file_name << std::endl;
                       map_.appendContinuousPointsInnerFull(cont_lines);
                   }
               }
           }
       } else if (subdir_name == "filtered_dashed_lines") {
           for (const auto &entry: fs::directory_iterator(subdir.path())) {
               if (entry.path().extension() == ".csv") {
                   std::string file_path = entry.path().string();
                   std::string file_name = entry.path().filename().string();
                   // Load continuous points from the CSV and append them to the map
                   std::vector<MapPointDashed> dash_lines = map_.dashed_lines_from_csv(file_path);
                   if(file_name == "betweenLine.csv"){
                       std::cout << "Processing dashed lines file: " << file_name << std::endl;
                       map_.appendDashedBetweenPoints(dash_lines);
                   }else if(file_name == "innerCenterLine.csv"){
                       std::cout << "Processing dashed lines file: " << file_name << std::endl;
                       map_.appendDashedInnerCenterPoints(dash_lines);
                   }
               }
           }
       } else if (subdir_name == "filtered_stopping_lines") {
           for (const auto &entry: fs::directory_iterator(subdir.path())) {
               if (entry.path().extension() == ".csv") {
                   std::string file_path = entry.path().string();
                   std::string file_name = entry.path().filename().string();
                   std::cout << "Processing stopping lines file: " << file_name << std::endl;
                   // Load stopping points from the CSV and append them to the map
                   std::vector<MapPointStopping> stop_lines = map_.stopping_lines_from_csv(file_path);
                   map_.appendStoppingPoints(stop_lines);
               }
           }
       }else if (subdir_name == "additional_lines_for_segmentation") {
           for (const auto &entry: fs::directory_iterator(subdir.path())) {
               if (entry.path().extension() == ".csv") {
                   std::string file_name = entry.path().filename().string();
                   std::string file_path = entry.path().string();
                   std::cout << "Processing additional lines for segmentation file: " << file_name << std::endl;
                   // Load stopping points from the CSV and append them to the map
                   std::vector <MapPointContinuous> additional_lines = map_.continuous_lines_from_csv(file_path);
                   map_.appendAdditionalSegmentationLines(additional_lines);
               }
           }
       }
   }
   return map_;
}


/*
* Callback function that receives a nav msg path
*/
void Agent::receivePathMsg(nav_msgs::Path new_path) {
   // When a new path received, the previous one is simply discarded
   // It is up to the planner/motion manager to make sure that the new
   // path is feasible.
   ROS_INFO("Received new path");
   if (new_path.poses.size() > 0) {
       path_ = controller_.transformPath(new_path, "map");
       controller_.goal_reached_ = false;
       controller_.completion_advertised_ = false;
       controller_.path_ = path_;
   } else {
       path_ = std::vector<tf2::Transform>();
       controller_.path_ = path_;
       controller_.goal_reached_ = true;
       controller_.completion_advertised_ = true;
   }
}