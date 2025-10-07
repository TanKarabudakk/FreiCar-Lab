//
// Created by freicar on 12/1/24.
//

#ifndef MAP_CONSTRUCTOR_PROJECT_RVIZINTERFACE_H
#define MAP_CONSTRUCTOR_PROJECT_RVIZINTERFACE_H


#include <interactive_markers/interactive_marker_server.h>
#include <visualization_msgs/InteractiveMarker.h>
#include <visualization_msgs/InteractiveMarkerControl.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PointStamped.h>  // Added this header
#include <visualization_msgs/MarkerArray.h>  // Added for marker array
class RvizInterface {
private:
    ros::NodeHandle nh_;
    ros::Subscriber goal_sub_;
    ros::Subscriber waypoint_sub_;
    ros::Subscriber starting_point_sub_;
    ros::Publisher marker_pub_;
    ros::Publisher selected_node_pub_;
    ros::Publisher starting_node_pub_;
    std::shared_ptr<interactive_markers::InteractiveMarkerServer> marker_server_;
    std::vector<geometry_msgs::PoseStamped> waypoints_;
    geometry_msgs::PoseStamped starting_pose_;
    geometry_msgs::PoseStamped current_goal_;
    bool has_goal_ = false;
    LaneGraph* lane_graph_;  // Pointer to LaneGraph

public:
    RvizInterface(LaneGraph* graph) : nh_("~"), lane_graph_(graph) {
        // Set up subscribers
        goal_sub_ = nh_.subscribe("/move_base_simple/goal", 1,
                                  &RvizInterface::goalCallback, this);
        waypoint_sub_ = nh_.subscribe("/clicked_point", 1,
                                      &RvizInterface::waypointCallback, this);
        starting_point_sub_ = nh_.subscribe("/clicked_point", 1,
                                            &RvizInterface::startingPointCallback, this);

        // Initialize publishers
        marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("waypoint_markers", 1);
        selected_node_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("goal_closest_node", 1);
        starting_node_pub_ = nh_.advertise<visualization_msgs::Marker>("starting_point_closest_node", 1);

        // Initialize interactive marker server
        marker_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>("goal_markers");

        createGoalMarker();
        marker_server_->applyChanges();
    }

    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        current_goal_ = *msg;
        has_goal_ = true;
        updateGoalVisualization();

        // Find and visualize closest node
        Eigen::Vector2d position(msg->pose.position.x, msg->pose.position.y);
        Eigen::Quaterniond orientation(msg->pose.orientation.w,
                                       msg->pose.orientation.x,
                                       msg->pose.orientation.y,
                                       msg->pose.orientation.z);

        LaneGraph::Node* closest_node = lane_graph_->findClosestCompatibleNode(position, orientation);
        lane_graph_->setGoal(closest_node);

        if (closest_node) {
            publishSelectedNode(closest_node);
        }
    }

    void startingPointCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
        starting_pose_.header = msg->header;
        starting_pose_.pose.position = msg->point;
        starting_pose_.pose.orientation.w = 1.0;  // Default orientation
        startingPointVisualization();
    }

    void startingPointVisualization() {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = "starting_node";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;

        Eigen::Vector2d position(starting_pose_.pose.position.x, starting_pose_.pose.position.y);
        Eigen::Quaterniond orientation(starting_pose_.pose.orientation.w,
                                       starting_pose_.pose.orientation.x,
                                       starting_pose_.pose.orientation.y,
                                       starting_pose_.pose.orientation.z);
        LaneGraph::Node* closest_node = lane_graph_->findClosestCompatibleNode(position, orientation);
        lane_graph_->setStartingNode(closest_node);
        if (closest_node) {
            marker.pose.position.x = closest_node->position.x();
            marker.pose.position.y = closest_node->position.y();
            marker.pose.position.z = 0.0;  // Assuming 2D map, set z to 0
            marker.pose.orientation.w = 1.0;

            marker.scale.x = 0.3;
            marker.scale.y = 0.3;
            marker.scale.z = 0.3;

            marker.color.r = 1.0;
            marker.color.g = 0.0;
            marker.color.b = 0.0;
            marker.color.a = 1.0;

            starting_node_pub_.publish(marker);
        }
    }

    void waypointCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
        geometry_msgs::PoseStamped waypoint;
        waypoint.header = msg->header;
        waypoint.pose.position = msg->point;
        waypoint.pose.orientation.w = 1.0;  // Default orientation
        waypoints_.push_back(waypoint);
        updateWaypointVisualization();
    }

    visualization_msgs::MarkerArray getGoalMarkers() {
        visualization_msgs::MarkerArray markers;
        if (!has_goal_) return markers;

        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = "goal_marker";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::ARROW;
        marker.action = visualization_msgs::Marker::ADD;

        marker.pose = current_goal_.pose;

        marker.scale.x = 0.5;  // Arrow length
        marker.scale.y = 0.1;  // Arrow width
        marker.scale.z = 0.1;  // Arrow height

        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;

        markers.markers.push_back(marker);
        return markers;
    }

    visualization_msgs::MarkerArray getWaypointMarkers() {
        visualization_msgs::MarkerArray markers;

        for (size_t i = 0; i < waypoints_.size(); i++) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = ros::Time::now();
            marker.ns = "waypoints";
            marker.id = i;
            marker.type = visualization_msgs::Marker::SPHERE;
            marker.action = visualization_msgs::Marker::ADD;

            marker.pose = waypoints_[i].pose;
            marker.scale.x = 0.2;
            marker.scale.y = 0.2;
            marker.scale.z = 0.2;

            marker.color.r = 0.0;
            marker.color.g = 1.0;
            marker.color.b = 0.0;
            marker.color.a = 1.0;

            markers.markers.push_back(marker);
        }

        return markers;
    }
    // Getters for the goal and waypoints
    bool hasGoal() const { return has_goal_; }

    geometry_msgs::PoseStamped getCurrentGoal() const {
        return current_goal_;
    }

    std::vector<geometry_msgs::PoseStamped> getWaypoints() const {
        return waypoints_;
    }

private:

    void publishSelectedNode(LaneGraph::Node* node) {
        visualization_msgs::MarkerArray marker_array;
        visualization_msgs::Marker marker;

        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = "selected_node";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;

        marker.pose.position.x = node->position.x();
        marker.pose.position.y = node->position.y();
        marker.pose.position.z = 0.1;

        marker.scale.x = 0.3;  // Larger than normal nodes
        marker.scale.y = 0.3;
        marker.scale.z = 0.3;

        marker.color.r = 0.0;
        marker.color.g = 0.0;
        marker.color.b = 1.0;
        marker.color.a = 1.0;

        marker_array.markers.push_back(marker);
        selected_node_pub_.publish(marker_array);
    }

    void createGoalMarker() {
        visualization_msgs::InteractiveMarker int_marker;
        int_marker.header.frame_id = "map";
        int_marker.name = "goal_marker";
        int_marker.description = "Goal Pose";

        // Create a control that will move in plane
        visualization_msgs::InteractiveMarkerControl control;
        control.orientation.w = 1;
        control.orientation.x = 0;
        control.orientation.y = 1;
        control.orientation.z = 0;
        control.interaction_mode = visualization_msgs::InteractiveMarkerControl::MOVE_PLANE;
        int_marker.controls.push_back(control);

        // Add rotation control
        control.interaction_mode = visualization_msgs::InteractiveMarkerControl::ROTATE_AXIS;
        int_marker.controls.push_back(control);

        // Add visual marker
        visualization_msgs::Marker arrow;
        arrow.type = visualization_msgs::Marker::ARROW;
        arrow.scale.x = 1.0;  // Length
        arrow.scale.y = 0.1;  // Width
        arrow.scale.z = 0.1;  // Height
        arrow.color.r = 1.0;
        arrow.color.g = 0.0;
        arrow.color.b = 0.0;
        arrow.color.a = 1.0;

        control.markers.push_back(arrow);
        control.interaction_mode = visualization_msgs::InteractiveMarkerControl::NONE;
        int_marker.controls.push_back(control);

        marker_server_->insert(int_marker);
        marker_server_->setCallback(int_marker.name,
                                    boost::bind(&RvizInterface::processGoalFeedback, this, _1));
    }

    void updateGoalVisualization() {
        if (!has_goal_) return;

        visualization_msgs::InteractiveMarker int_marker;
        marker_server_->get("goal_marker", int_marker);
        int_marker.pose = current_goal_.pose;
        marker_server_->insert(int_marker);
        marker_server_->applyChanges();
    }

    void updateWaypointVisualization() {
        visualization_msgs::MarkerArray marker_array;

        for (size_t i = 0; i < waypoints_.size(); i++) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = ros::Time::now();
            marker.ns = "waypoints";
            marker.id = i;
            marker.type = visualization_msgs::Marker::SPHERE;
            marker.action = visualization_msgs::Marker::ADD;

            marker.pose = waypoints_[i].pose;
            marker.scale.x = 0.3;
            marker.scale.y = 0.3;
            marker.scale.z = 0.3;

            marker.color.r = 0.8;
            marker.color.g = 0.161;
            marker.color.b = 0.8;
            marker.color.a = 1.0;

            marker_array.markers.push_back(marker);
        }

        // Connect waypoints with lines
        if (waypoints_.size() > 1) {
            visualization_msgs::Marker line_marker;
            line_marker.header.frame_id = "map";
            line_marker.header.stamp = ros::Time::now();
            line_marker.ns = "waypoint_connections";
            line_marker.id = 0;
            line_marker.type = visualization_msgs::Marker::LINE_STRIP;
            line_marker.action = visualization_msgs::Marker::ADD;

            for (const auto& waypoint : waypoints_) {
                geometry_msgs::Point point;
                point.x = waypoint.pose.position.x;
                point.y = waypoint.pose.position.y;
                point.z = waypoint.pose.position.z;
                line_marker.points.push_back(point);
            }

            line_marker.scale.x = 0.05;  // Line width
            line_marker.color.r = 0.8;
            line_marker.color.g = 0.161;
            line_marker.color.b = 0.8;
            line_marker.color.a = 0.5;

            marker_array.markers.push_back(line_marker);
        }

        marker_pub_.publish(marker_array);
    }

    void processGoalFeedback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr& feedback) {
        if (feedback->event_type == visualization_msgs::InteractiveMarkerFeedback::POSE_UPDATE) {
            current_goal_.pose = feedback->pose;
            has_goal_ = true;
            // Here you could emit a signal or call a callback for goal updates
        }
    }


};

#endif //MAP_CONSTRUCTOR_PROJECT_RVIZINTERFACE_H
