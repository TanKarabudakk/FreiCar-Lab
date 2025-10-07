#include "../include/map_constructor_project/Map.h"
#include "../include/map_constructor_project/preprocessing.h"
#include "../include/map_constructor_project/map_converter.h"
#include "../include/map_constructor_project/lane_construct/LaneGraph.h"
#include "../include/map_constructor_project/lane_construct/ShortestPathFinder.h"
#include <ros/ros.h>                        // For ROS node and messages
#include <sensor_msgs/PointCloud2.h>        // For PointCloud2 message type
#include <nav_msgs/OccupancyGrid.h>         // For handling OccupancyGrid messages
#include <opencv2/opencv.hpp>               // For OpenCV operations
#include "sensor_msgs/Image.h"              // For Image message type
#include "sensor_msgs/image_encodings.h"    // For image encodings used with sensor_msgs::Image
#include "../include/map_constructor_project/RvizInterface.h"
#include <pcl_conversions/pcl_conversions.h> // For conversions between PointCloud2 and PCL
#include <tf2_ros/transform_listener.h>     // For TF2 listener
#include <tf2/transform_datatypes.h>        // For handling transform types
#include <geometry_msgs/TransformStamped.h> // For handling transform messages
#include <filesystem>
#include <geometry_msgs/PoseArray.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

namespace fs = std::filesystem;

ros::Publisher occupancy_grid_pub;
std::string BASE_DIR = "/home/freicar/freicar_ws/src/milestone-2-ground-truth-map-construction-freicar2/map_constructor_project/src/";
// Create an object of the MapConverter class
MapConverter converter(0.01);
Map map;

bool saveImage(const cv::Mat& image, const std::string& filepath) {
    // Check if the image is empty
    if (image.empty()) {
        std::cerr << "Error: The image is empty." << std::endl;
        return false;
    }

    // Try to save the image using OpenCV's imwrite function
    if (cv::imwrite(filepath, image)) {
        std::cout << "Image saved successfully to: " << filepath << std::endl;
        return true;
    } else {
        std::cerr << "Error: Failed to save the image to " << filepath << std::endl;
        return false;
    }
}
cv::Mat readImage(const std::string& filepath) {
    cv::Mat image = cv::imread(filepath, cv::IMREAD_UNCHANGED);

    if(image.empty()) {
        throw std::runtime_error("Error: Could not read image from " + filepath);
    }

    return image;
}

void map_segmentation( nav_msgs::OccupancyGrid occupancy_grid){
    cv::Mat image = converter.occupancyGridToImage(occupancy_grid);
    saveImage(image, BASE_DIR + "binary_road_map.jpg");
    cv::Mat segmented_image = map.segmentTrackPaths(image);
    saveImage(segmented_image, BASE_DIR + "segmented_road_map.jpg");
}
void convert_and_pub_occ(const sensor_msgs::PointCloud2ConstPtr& msg) {
    ros::NodeHandle nh;


    // Convert the PointCloud2 message to an OccupancyGrid
    nav_msgs::OccupancyGrid occupancy_grid = converter.pointcloudToOccupancyGrid(*msg);

    // Publish the resulting OccupancyGrid
    occupancy_grid_pub.publish(occupancy_grid);

}

Map create_map_from_csv(std::string main_directory_path){
    // true if we have the csv file with the preprocessed transformed map
    std::cout << "Loading CSV files from directory: " << main_directory_path << std::endl;

    //preprocessing::compute_mean(path_csv_continuous_lines, path_csv_continuous_lines_mean + "/mean.csv");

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
                    std::vector<MapPointContinuous> cont_lines = map.continuous_lines_from_csv(file_path);
                    if(file_name == "outerLoop.csv"){
                        std::cout << "Processing continuous lines file: " << file_name << std::endl;
                        map.appendContinuousPointsOuter(cont_lines);
                    }else if(file_name == "innerLoopLeft.csv"){
                        std::cout << "Processing continuous lines file: " << file_name << std::endl;
                        map.appendContinuousPointsInnerLeft(cont_lines);
                    }else if(file_name == "innerLoopRight.csv"){
                        std::cout << "Processing continuous lines file: " << file_name << std::endl;
                        map.appendContinuousPointsInnerRight(cont_lines);
                    }else if(file_name == "fullInnerCircle.csv"){
                        std::cout << "Processing continuous lines file: " << file_name << std::endl;
                        map.appendContinuousPointsInnerFull(cont_lines);
                    }
                }
            }
        } else if (subdir_name == "filtered_dashed_lines") {
            for (const auto &entry: fs::directory_iterator(subdir.path())) {
                if (entry.path().extension() == ".csv") {
                    std::string file_path = entry.path().string();
                    std::string file_name = entry.path().filename().string();
                    // Load continuous points from the CSV and append them to the map
                    std::vector<MapPointDashed> dash_lines = map.dashed_lines_from_csv(file_path);
                    if(file_name == "betweenLine.csv"){
                        std::cout << "Processing dashed lines file: " << file_name << std::endl;
                        map.appendDashedBetweenPoints(dash_lines);
                    }else if(file_name == "innerCenterLine.csv"){
                        std::cout << "Processing dashed lines file: " << file_name << std::endl;
                        map.appendDashedInnerCenterPoints(dash_lines);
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
                    std::vector<MapPointStopping> stop_lines = map.stopping_lines_from_csv(file_path);
                    map.appendStoppingPoints(stop_lines);
                }
            }
        }else if (subdir_name == "additional_lines_for_segmentation") {
            for (const auto &entry: fs::directory_iterator(subdir.path())) {
                if (entry.path().extension() == ".csv") {
                    std::string file_name = entry.path().filename().string();
                    std::string file_path = entry.path().string();
                    std::cout << "Processing additional lines for segmentation file: " << file_name << std::endl;
                    // Load stopping points from the CSV and append them to the map
                    std::vector <MapPointContinuous> additional_lines = map.continuous_lines_from_csv(file_path);
                    map.appendAdditionalSegmentationLines(additional_lines);
                }
            }
        }
    }
    return map;
}

visualization_msgs::MarkerArray visualizeEdgePath(const std::vector<LaneGraph::Edge*>& path) {
    visualization_msgs::MarkerArray marker_array;
    int id = 0;

    for (const auto& edge : path) {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";  // Adjust to your map frame
        marker.header.stamp = ros::Time::now();
        marker.ns = "edge_path";
        marker.id = id++;
        marker.type = visualization_msgs::Marker::ARROW;
        marker.action = visualization_msgs::Marker::ADD;

        // Set start and end points of the arrow
        geometry_msgs::Point start_point, end_point;
        start_point.x = edge->start->position.x();
        start_point.y = edge->start->position.y();
        start_point.z = 0.0;  // Assuming a 2D map

        end_point.x = edge->end->position.x();
        end_point.y = edge->end->position.y();
        end_point.z = 0.0;

        marker.points.push_back(start_point);
        marker.points.push_back(end_point);

        // Set arrow properties
        marker.scale.x = 0.05;  // Shaft diameter
        marker.scale.y = 0.1;   // Head diameter
        marker.scale.z = 0.1;   // Head length

        // Set color (e.g., green for visibility)
        marker.color.r = 0.0;
        marker.color.g = 1.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;

        marker_array.markers.push_back(marker);
    }
    return marker_array;
}

visualization_msgs::MarkerArray createEdgeMarkers(const std::vector<LaneGraph::Edge*>& edges) {
    visualization_msgs::MarkerArray marker_array;

    for (size_t i = 0; i < edges.size(); i++) {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = "edge_markers";
        marker.id = i;
        marker.type = visualization_msgs::Marker::LINE_STRIP;
        marker.action = visualization_msgs::Marker::ADD;

        // Add line points
        geometry_msgs::Point start_point, end_point;
        start_point.x = edges[i]->start->position.x();
        start_point.y = edges[i]->start->position.y();
        start_point.z = 0.1;

        end_point.x = edges[i]->end->position.x();
        end_point.y = edges[i]->end->position.y();
        end_point.z = 0.1;

        marker.points.push_back(start_point);
        marker.points.push_back(end_point);

        // Set line width
        marker.scale.x = 0.05;  // Line width

        // Color based on whether it's an intersection edge or not
        if (edges[i]->start->is_intersection || edges[i]->end->is_intersection) {
            // Set color (red)
            marker.color.r = 1.0;
            marker.color.g = 0.0;
            marker.color.b = 0.0;
            marker.color.a = 0.8;
        } else {
            // Set color (blue)
            marker.color.r = 0.0;
            marker.color.g = 0.0;
            marker.color.b = 1.0;
            marker.color.a = 0.8;
        }


        marker.lifetime = ros::Duration(0.0);

        marker_array.markers.push_back(marker);
    }

    return marker_array;
}

visualization_msgs::MarkerArray createEdgeArrows(const std::vector<LaneGraph::Edge*>& edges) {
    visualization_msgs::MarkerArray marker_array;

    for (size_t i = 0; i < edges.size(); i++) {
        const LaneGraph::Edge* edge = edges[i];
        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = "edge_markers";
        marker.id = i;
        marker.type = visualization_msgs::Marker::LINE_LIST;  // Changed to line list to show exact direction
        marker.action = visualization_msgs::Marker::ADD;

        // Add start and end points of the line
        geometry_msgs::Point start_point, end_point;
        start_point.x = edge->start->position.x();
        start_point.y = edge->start->position.y();
        start_point.z = 0.1;

        end_point.x = edge->end->position.x();
        end_point.y = edge->end->position.y();
        end_point.z = 0.1;

        marker.points.push_back(start_point);
        marker.points.push_back(end_point);

        // Set line properties
        marker.scale.x = 0.03;  // Line width

        // Color based on whether it's an intersection edge or not
        if (edge->start->is_intersection || edge->end->is_intersection) {
            marker.color.r = 1.0;  // Red for intersection edges
            marker.color.g = 0.0;
            marker.color.b = 0.0;
        } else {
            marker.color.r = 0.0;  // Blue for normal edges
            marker.color.g = 0.0;
            marker.color.b = 1.0;
        }
        marker.color.a = 1.0;

        marker.lifetime = ros::Duration(0.0);
        marker_array.markers.push_back(marker);

        // Add an arrow marker at the midpoint to show direction
        visualization_msgs::Marker arrow_marker;
        arrow_marker = marker;  // Copy basic properties
        arrow_marker.id = edges.size() + i;  // Different ID for arrow
        arrow_marker.type = visualization_msgs::Marker::ARROW;
        arrow_marker.points.clear();

        // Calculate midpoint for arrow position
        Eigen::Vector2d midpoint = (edge->start->position + edge->end->position) / 2.0;
        arrow_marker.pose.position.x = midpoint.x();
        arrow_marker.pose.position.y = midpoint.y();
        arrow_marker.pose.position.z = 0.1;

        // Calculate direction from start to end
        Eigen::Vector2d direction = (edge->end->position - edge->start->position).normalized();
        double yaw = atan2(direction.y(), direction.x());

        // Set arrow orientation
        arrow_marker.pose.orientation.x = 0.0;
        arrow_marker.pose.orientation.y = 0.0;
        arrow_marker.pose.orientation.z = sin(yaw/2.0);
        arrow_marker.pose.orientation.w = cos(yaw/2.0);

        // Set arrow size
        arrow_marker.scale.x = 0.2;  // Length
        arrow_marker.scale.y = 0.05;  // Width
        arrow_marker.scale.z = 0.05;  // Height

        marker_array.markers.push_back(arrow_marker);
    }

    return marker_array;
}

visualization_msgs::MarkerArray createBezierEdgeMarkers(const std::vector<LaneGraph::Edge*>& edges) {
    visualization_msgs::MarkerArray marker_array;

    for (size_t i = 0; i < edges.size(); i++) {
        if (!edges[i]->linear && !edges[i]->bezier_control_points.empty()) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = ros::Time::now();
            marker.ns = "bezier_edges";
            marker.id = i;
            marker.type = visualization_msgs::Marker::LINE_STRIP;
            marker.action = visualization_msgs::Marker::ADD;

            // Sample points along the Bezier curve
            const int num_points = 50;  // Number of points to sample
            for (int j = 0; j <= num_points; j++) {
                double t = static_cast<double>(j) / num_points;

                // Quadratic Bezier curve formula: B(t) = (1-t)²P₀ + 2(1-t)tP₁ + t²P₂
                Eigen::Vector2d p0 = edges[i]->bezier_control_points[0];  // Start
                Eigen::Vector2d p1 = edges[i]->bezier_control_points[1];  // Control
                Eigen::Vector2d p2 = edges[i]->bezier_control_points[2];  // End

                double u = 1.0 - t;
                Eigen::Vector2d point = u * u * p0 + 2 * u * t * p1 + t * t * p2;

                geometry_msgs::Point p;
                p.x = point.x();
                p.y = point.y();
                p.z = 0.1;  // Slightly above ground
                marker.points.push_back(p);
            }

            // Set line properties
            marker.scale.x = 0.03;  // Line width

            // Set color based on edge type or any other criteria
            marker.color.r = 1.0;
            marker.color.g = 1.0;
            marker.color.b = 0.0;
            marker.color.a = 0.8;

            marker.lifetime = ros::Duration(0.0);
            marker_array.markers.push_back(marker);

            // Optionally visualize control points
            visualization_msgs::Marker control_marker;
            control_marker = marker;  // Copy basic properties
            control_marker.id = edges.size() + i;  // Different ID
            control_marker.ns = "bezier_control_points";
            control_marker.type = visualization_msgs::Marker::SPHERE;
            control_marker.points.clear();

            control_marker.pose.position.x = edges[i]->bezier_control_points[1].x();
            control_marker.pose.position.y = edges[i]->bezier_control_points[1].y();
            control_marker.pose.position.z = 0.1;

            control_marker.scale.x = 0.1;
            control_marker.scale.y = 0.1;
            control_marker.scale.z = 0.1;

            control_marker.color.r = 1.0;  // Red color for control points
            control_marker.color.g = 0.0;
            control_marker.color.b = 0.0;

            marker_array.markers.push_back(control_marker);
        }
    }

    return marker_array;
}

visualization_msgs::MarkerArray createBezierEdgeArrowMarkers(const std::vector<LaneGraph::Edge*>& edges) {
    visualization_msgs::MarkerArray marker_array;

    for (size_t i = 0; i < edges.size(); i++) {
        if (!edges[i]->linear && !edges[i]->bezier_control_points.empty()) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = ros::Time::now();
            marker.ns = "bezier_arrows";
            marker.id = i;
            marker.type = visualization_msgs::Marker::ARROW;  // Changed to ARROW
            marker.action = visualization_msgs::Marker::ADD;

            // Sample points along the Bezier curve to create small arrow segments
            const int num_segments = 10;  // Number of arrow segments
            for (int j = 0; j < num_segments; j++) {
                double t1 = static_cast<double>(j) / num_segments;
                double t2 = static_cast<double>(j + 1) / num_segments;

                // Calculate two consecutive points on the curve
                Eigen::Vector2d p0 = edges[i]->bezier_control_points[0];
                Eigen::Vector2d p1 = edges[i]->bezier_control_points[1];
                Eigen::Vector2d p2 = edges[i]->bezier_control_points[2];

                double u1 = 1.0 - t1;
                double u2 = 1.0 - t2;

                Eigen::Vector2d point1 = u1 * u1 * p0 + 2 * u1 * t1 * p1 + t1 * t1 * p2;
                Eigen::Vector2d point2 = u2 * u2 * p0 + 2 * u2 * t2 * p1 + t2 * t2 * p2;

                // Create an arrow for each segment
                visualization_msgs::Marker segment_marker;
                segment_marker = marker;
                segment_marker.id = i * num_segments + j;  // Unique ID for each segment

                geometry_msgs::Point start_point, end_point;
                start_point.x = point1.x();
                start_point.y = point1.y();
                start_point.z = 0.1;

                end_point.x = point2.x();
                end_point.y = point2.y();
                end_point.z = 0.1;

                segment_marker.points.push_back(start_point);
                segment_marker.points.push_back(end_point);

                // Set arrow properties
                segment_marker.scale.x = 0.03;  // Shaft diameter
                segment_marker.scale.y = 0.05;  // Head diameter
                segment_marker.scale.z = 0.1;   // Head length

                // Set color
                segment_marker.color.r = 0.0;
                segment_marker.color.g = 1.0;
                segment_marker.color.b = 0.0;
                segment_marker.color.a = 1.0;

                segment_marker.lifetime = ros::Duration(0.0);
                marker_array.markers.push_back(segment_marker);
            }
        }
    }

    return marker_array;
}
// To print nodes on rviz
visualization_msgs::MarkerArray createNodeMarkers(const std::vector<LaneGraph::Node*>& nodes) {
    visualization_msgs::MarkerArray marker_array;

    for (size_t i = 0; i < nodes.size(); ++i) {
        const auto& node = nodes[i];

        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";  // Replace with the appropriate frame
        marker.header.stamp = ros::Time::now();
        marker.ns = "lane_graph_nodes";
        marker.id = i;  // Unique ID for each marker
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;

        marker.pose.position.x = node->position.x();
        marker.pose.position.y = node->position.y();
        marker.pose.position.z = 0.0;
        marker.pose.orientation.x = node->orientation.x();
        marker.pose.orientation.y = node->orientation.y();
        marker.pose.orientation.z = node->orientation.z();
        marker.pose.orientation.w = node->orientation.w();

        marker.scale.x = 0.1;
        marker.scale.y = 0.1;
        marker.scale.z = 0.1;
#
        if(nodes[i]->is_intersection){
            //yellow
            marker.color.r = 1.0;
            marker.color.g = 1.0;
            marker.color.b = 0.0;
            marker.color.a = 0.8;
        }else if(nodes[i]->type == LaneGraph::Node::NodeType::CenterLeft) {
            //brown
            marker.color.r = 0.647;
            marker.color.g = 0.165;
            marker.color.b = 0.165;
            marker.color.a = 0.8;
        }else if(nodes[i]->type == LaneGraph::Node::NodeType::CenterRight){
            //purple
            marker.color.r = 0.5;
            marker.color.g = 0.0;
            marker.color.b = 0.5;
            marker.color.a = 0.8;
        }
        else{
            marker.color.r = 0.0f;
            marker.color.g = 1.0f;
            marker.color.b = 0.0f;
            marker.color.a = 0.8f;
        }



        marker_array.markers.push_back(marker);
    }

    return marker_array;
}


visualization_msgs::MarkerArray createAreaMarkers(const std::vector<LaneGraph::IntersectionArea>& areas) {
    visualization_msgs::MarkerArray marker_array;

    for (size_t i = 0; i < areas.size(); i++) {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = "intersection_areas";
        marker.id = i;
        marker.type = visualization_msgs::Marker::LINE_STRIP;
        marker.action = visualization_msgs::Marker::ADD;

        // Add corner points in order
        geometry_msgs::Point p;

        // Bottom left
        p.x = areas[i].bottom_left.x();
        p.y = areas[i].bottom_left.y();
        p.z = 0.1;
        marker.points.push_back(p);

        // Top left
        p.x = areas[i].top_left.x();
        p.y = areas[i].top_left.y();
        marker.points.push_back(p);

        // Top right
        p.x = areas[i].top_right.x();
        p.y = areas[i].top_right.y();
        marker.points.push_back(p);

        // Bottom right
        p.x = areas[i].bottom_right.x();
        p.y = areas[i].bottom_right.y();
        marker.points.push_back(p);

        // Close the loop
        p.x = areas[i].bottom_left.x();
        p.y = areas[i].bottom_left.y();
        marker.points.push_back(p);

        marker.scale.x = 0.05;  // Line width

        marker.color.r = 0.0;
        marker.color.g = 0.0;
        marker.color.b = 1.0;
        marker.color.a = 1.0;

        marker.lifetime = ros::Duration(0.0);

        marker_array.markers.push_back(marker);
    }

    return marker_array;
}




/*
 * Reads from CSV files in subdirectories (continuous_lines, dashed_lines, stopping_lines),
 * transforms points into sensor_msgs::PointCloud2, and publishes them to the "pointcloud_topic" topic.
 */
int main(int argc, char *argv[]) {
    // Initialize the ROS node
    ros::init(argc, argv, "map_published_node");
    ros::NodeHandle nh;
    // csv paths
    std::string base_path = "/home/freicar/freicar_ws/src/milestone-2-ground-truth-map-construction-freicar2/map_constructor_project/csv_files";
    std::string path_csv_continuous_lines = base_path + "/continuous_lines/";
    std::string path_csv_continuous_lines_mean = base_path + "/filtered_continuous_lines/";
    std::string path_csv_dashed_lines = base_path + "/dashed_lines/";
    std::string path_csv_stopping_lines = base_path + "/stopping_lines/";
    // Define the main directory path
    std::string main_directory_path = argv[1];

    // PUBLISHERS

    ros::Publisher goal_viz_pub = nh.advertise<visualization_msgs::MarkerArray>("goalpoint_markers", 1);
    ros::Publisher most_appropriate_node = nh.advertise<visualization_msgs::Marker>("goalpoint_markers", 1);
    ros::Publisher path_viz_pub = nh.advertise<visualization_msgs::MarkerArray>("shortest_path_markers", 1);
    ros::Publisher waypoint_viz_pub = nh.advertise<visualization_msgs::MarkerArray>("waypoint_markers", 1);
    ros::Publisher pointcloud_pub = nh.advertise<sensor_msgs::PointCloud2>("pointcloud_map", 10);
    ros::Publisher pointcloud_segmentation_pub = nh.advertise<sensor_msgs::PointCloud2>("pointcloud_segmentation_map", 10);
    ros::Publisher poseArray_pub = nh.advertise<geometry_msgs::PoseArray>("poseArray_map", 10);
    ros::Publisher node_marker_pub = nh.advertise<visualization_msgs::MarkerArray>("lane_graph_nodes", 10);
    ros::Publisher edge_marker_pub = nh.advertise<visualization_msgs::MarkerArray>("lane_graph_edges", 10);
    ros::Publisher edge_arrow_pub = nh.advertise<visualization_msgs::MarkerArray>("lane_graph_edges_as_arrows", 10);
    ros::Publisher bezier_markers_pub = nh.advertise<visualization_msgs::MarkerArray>("lane_graph_bezier_curves", 10);
    ros::Publisher area_marker_pub = nh.advertise<visualization_msgs::MarkerArray>("lane_graph_intersections", 10);
    ros::Publisher bezier_arrows_pub = nh.advertise<visualization_msgs::MarkerArray>("lane_graph_bezier_curves_arrows", 10);
    occupancy_grid_pub = nh.advertise<nav_msgs::OccupancyGrid>("occupancy_grid_map", 10);

    // SUBSCRIBERS
    ros::Subscriber point_cloud_sub = nh.subscribe("pointcloud_segmentation_map", 10, convert_and_pub_occ);
    ros::Subscriber occupancy_grid_sub = nh.subscribe("occupancy_grid_map", 10, map_segmentation);


    map = create_map_from_csv(main_directory_path);
    std::cout << "CREATED MAP SUCCESSFULLY" << std::endl;
    LaneGraph lane_graph;
    std::vector<MapLine> dashed_lines_between = map.getDashedLinesBetween();
    std::vector<MapLine> dashed_lines_inner_center = map.getDashedLinesInnerCenter();
    std::vector<MapPointContinuous> points_inner_circle(map.getContinuousPointsInnerFull());
    lane_graph.addNodesAndEdges(dashed_lines_between, map.getContinuousPointsOuter(), LaneGraph::Node::NodeType::OuterLoop);
    lane_graph.addNodesAndEdges(dashed_lines_between, points_inner_circle, LaneGraph::Node::NodeType::InnerLoop);
    lane_graph.addNodesAndEdges(dashed_lines_inner_center, map.getContinuousPointsInnerLeft(), LaneGraph::Node::NodeType::CenterLeft);
    lane_graph.addNodesAndEdges(dashed_lines_inner_center, map.getContinuousPointsInnerRight(), LaneGraph::Node::NodeType::CenterRight);
    std::cout << "NODES AND EDGES CREATED SUCCESSFULLY" << std::endl;
    std::vector<MapLine> stopping_lines =  map.getStoppingLines();
    std::cout << "Found " << stopping_lines.size() << " Stopping lines with these coordinates " << std::endl;
    for (const auto& line : stopping_lines) {
        std::cout << "point1 "<< "x: " << line.point1.getPosition().x() << " y: " << line.point1.getPosition().y() << " ";
        std::cout << "point2 "<< "x: " << line.point2.getPosition().x() << " y: " << line.point2.getPosition().y() << std::endl;
    }
    std::vector<LaneGraph::IntersectionArea> intersection_areas = lane_graph.findIntersectionAreas(stopping_lines);
    lane_graph.makeIntersectionNodes(map.getStoppingLines());
    RvizInterface rviz_interface(&lane_graph);

    std::cout << "INTERSECTION NODES AND EDGES CREATED SUCCESSFULLY" << std::endl;

    // Convert Map to PointCloud2 and to PoseArray
    sensor_msgs::PointCloud2 pointcloud = map.toPointCloud2();
    std::cout << "POINTCLOUD CREATED SUCCESSFULLY" << std::endl;
    sensor_msgs::PointCloud2 pointcloud_segmentation = map.toPointCloud2ForSegmentation();
    std::cout << "POINTCLOUD SEGMENTATION CREATED SUCCESSFULLY" << std::endl;
    geometry_msgs::PoseArray posearray = map.toPoseArray();
    std::cout << "POSEARRAY  CREATED SUCCESSFULLY" << std::endl;

    // Set up tf2 buffer and listener
    tf2_ros::Buffer tf2_buffer;
    tf2_ros::TransformListener tf2_listener(tf2_buffer);
    std::string target_frame = "map";  // Target frame for transformation

    // Publish the PointCloud2 message in a loop
    ros::Rate loop_rate(1);  // Set loop rate to 1 Hz
    while (ros::ok()) {
        // Set the header timestamp to the current time for each message
        pointcloud.header.stamp = ros::Time::now();
        pointcloud_segmentation.header.stamp = ros::Time::now();
        // Ensure the point cloud has a frame_id set for transformation
        if (pointcloud.header.frame_id.empty()) {
            ROS_WARN("PointCloud2 message has no frame_id set. Setting frame_id to 'base_link'.");
            pointcloud.header.frame_id = "base_link";  // Set to correct source frame if not set
        }
        // Ensure the point cloud has a frame_id set for transformation
        if (pointcloud_segmentation.header.frame_id.empty()) {
            ROS_WARN("PointCloud2 message has no frame_id set. Setting frame_id to 'base_link'.");
            pointcloud_segmentation.header.frame_id = "base_link";  // Set to correct source frame if not set
        }

        // Transform the point cloud to the target frame
        sensor_msgs::PointCloud2 transformed_cloud;
        sensor_msgs::PointCloud2 transformed_cloud_segmentation;

        try {
            // Wait for the transform to become available
            geometry_msgs::TransformStamped transform_stamped = tf2_buffer.lookupTransform(
                    target_frame,  // The target frame to transform to
                    pointcloud.header.frame_id,  // The source frame
                    pointcloud.header.stamp,  // The timestamp of the point cloud
                    ros::Duration(1.0)  // Timeout
            );
            // Wait for the transform to become available
            geometry_msgs::TransformStamped transform_stamped_segmentation = tf2_buffer.lookupTransform(
                    target_frame,  // The target frame to transform to
                    pointcloud_segmentation.header.frame_id,  // The source frame
                    pointcloud_segmentation.header.stamp,  // The timestamp of the point cloud
                    ros::Duration(1.0)  // Timeout
            );

            // Apply the transformation to the PointCloud2 data
            transformed_cloud = pointcloud;
            transformed_cloud_segmentation = pointcloud_segmentation;
            pointcloud_pub.publish(transformed_cloud);
            pointcloud_segmentation_pub.publish(transformed_cloud_segmentation);
            poseArray_pub.publish(posearray);
            ROS_INFO("PointCloud transformed and published to frame: %s", target_frame.c_str());


        } catch (tf2::TransformException &ex) {
            ROS_ERROR("Transform error: %s", ex.what());
        }
        std::vector<LaneGraph::Node*> nodes = lane_graph.getNodes();

        // Create and publish node markers
        visualization_msgs::MarkerArray node_markers = createNodeMarkers(nodes);
        visualization_msgs::MarkerArray edge_markers = createEdgeMarkers(lane_graph.getEdges());
        visualization_msgs::MarkerArray area_markers = createAreaMarkers(intersection_areas);
        visualization_msgs::MarkerArray edge_arrows = createEdgeArrows(lane_graph.getEdges());
        visualization_msgs::MarkerArray bezier_markers = createBezierEdgeMarkers(lane_graph.getEdges());
        visualization_msgs::MarkerArray bezier_arrows = createBezierEdgeArrowMarkers(lane_graph.getEdges());
        node_marker_pub.publish(node_markers);
        edge_marker_pub.publish(edge_markers);
        area_marker_pub.publish(area_markers);
        edge_arrow_pub.publish(edge_arrows);
        bezier_markers_pub.publish(bezier_markers);
        bezier_arrows_pub.publish(bezier_arrows);
        // Get and publish RViz interface markers
        if (rviz_interface.hasGoal()) {
            // Get the interactive marker array
            //visualization_msgs::MarkerArray goal_markers = rviz_interface.getGoalMarkers();
            //goal_viz_pub.publish(goal_markers);
            // Get and publish waypoint markers if any exist
            //visualization_msgs::MarkerArray starting_markers = rviz_interface.getWaypointMarkers();
            //waypoint_viz_pub.publish(starting_markers);
            if(lane_graph.getStartingNode() && lane_graph.getGoal()) {
                std::cout << "RECEIVED STARTING AND ENDING GOAL" <<std::endl;
                std::vector<LaneGraph::Edge *> shortest_path = ShortestPathFinder::findShortestPath(
                        lane_graph.getStartingNode(), lane_graph.getGoal(), lane_graph);
                std::cout << "FOUND SHORTEST PATH: " << std::endl;

                visualization_msgs::MarkerArray path_markers = visualizeEdgePath(shortest_path);
                path_viz_pub.publish(path_markers);
            }
        }

        // Allow other ROS callbacks to execute
        ros::spinOnce();

        // Sleep for the remainder of the loop rate
        loop_rate.sleep();
    }
    return 0;
}
