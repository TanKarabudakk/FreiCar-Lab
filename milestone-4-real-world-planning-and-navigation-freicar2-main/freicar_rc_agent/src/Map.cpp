#include "map_constructor_project/Map.h"
#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <fstream>
#include <sstream>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <iostream>
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include <queue>
#include <geometry_msgs/PoseArray.h>

using namespace std;
using namespace cv;

/*
 * Returns the PointCloud2 that represents the map, this converts the vectors ContinuousMapPoint, DashedMapPoint and
 * StoppingMapPoint which make the map.
 * Each PointCloud2 point will have 4 attributes: x, y, z and traversable (true for DashedMapPoint and StoppingMapPoint)
 */
sensor_msgs::PointCloud2 Map::toPointCloud2() const {
    sensor_msgs::PointCloud2 cloud;
    cloud.header.stamp = ros::Time::now();
    cloud.header.frame_id = "map";

    // Set the dimensions and fields of the PointCloud2 message
    cloud.height = 1;  // Unordered point cloud
    cloud.width = size();
    cout << cloud.width << endl;
    cloud.is_dense = false;
    cloud.is_bigendian = false;

    // Define point fields (x, y, z, traversable)
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(4,
                                  "x", 1, sensor_msgs::PointField::FLOAT32,
                                  "y", 1, sensor_msgs::PointField::FLOAT32,
                                  "z", 1, sensor_msgs::PointField::FLOAT32,
                                  "traversable", 1, sensor_msgs::PointField::UINT8);
    modifier.resize(cloud.width);

    // Use iterators to assign pose data to cloud data, including traversability
    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_traversable(cloud, "traversable");

    // Add continuous lines (non-traversable points)
    for (const auto& pose : getContinuousPoints()) {
        Eigen::Vector3d position = pose.getPosition();
        *iter_x = position.x();
        *iter_y = position.y();
        *iter_z = position.z();
        *iter_traversable = 0;  // 0 indicates non-traversable

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_traversable;
    }
    for (const auto& pose : getDashedPoints()) {
        Eigen::Vector3d position = pose.getPosition();
        *iter_x = position.x();
        *iter_y = position.y();
        *iter_z = position.z();
        *iter_traversable = 1;  // 1 indicates traversable

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_traversable;
    }

    // Add stopping lines
    for (const auto& pose : getStoppingPoints()) {
        Eigen::Vector3d position = pose.getPosition();
        *iter_x = position.x();
        *iter_y = position.y();
        *iter_z = position.z();
        *iter_traversable = 1;  // 1 indicates traversable

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_traversable;
    }

    return cloud;
}


sensor_msgs::PointCloud2 Map::toPointCloud2ForSegmentation() const {
    sensor_msgs::PointCloud2 cloud;
    cloud.header.stamp = ros::Time::now();
    cloud.header.frame_id = "map";

    // Set the dimensions and fields of the PointCloud2 message
    cloud.height = 1;  // Unordered point cloud
    cloud.width = getContinuousPoints().size() + getAllDashedPoints().size() + getStoppingPoints().size() + additional_lines_for_segmentation.size() ;
    cloud.is_dense = false;
    cloud.is_bigendian = false;

    // Define point fields (x, y, z, traversable)
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(4,
                                  "x", 1, sensor_msgs::PointField::FLOAT32,
                                  "y", 1, sensor_msgs::PointField::FLOAT32,
                                  "z", 1, sensor_msgs::PointField::FLOAT32,
                                  "traversable", 1, sensor_msgs::PointField::UINT8);
    modifier.resize(cloud.width);

    // Use iterators to assign pose data to cloud data, including traversability
    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_traversable(cloud, "traversable");

    // Add continuous lines (non-traversable points)
    for (const auto& pose : getContinuousPoints()) {
        Eigen::Vector3d position = pose.getPosition();
        *iter_x = position.x();
        *iter_y = position.y();
        *iter_z = position.z();
        *iter_traversable = 0;  // 0 indicates non-traversable

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_traversable;
    }
    // Add dashed lines
    for (const auto& pose : getAllDashedPoints()) {
        Eigen::Vector3d position = pose.getPosition();
        *iter_x = position.x();
        *iter_y = position.y();
        *iter_z = position.z();
        *iter_traversable = 1;  // 1 indicates traversable

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_traversable;
    }


    // Add stopping lines
    for (const auto& pose : getStoppingPoints()) {
        Eigen::Vector3d position = pose.getPosition();
        *iter_x = position.x();
        *iter_y = position.y();
        *iter_z = position.z();
        *iter_traversable = 1;  // 1 indicates traversable

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_traversable;
    }

    // Add additional lines
    for (const auto& pose : additional_lines_for_segmentation) {
        Eigen::Vector3d position = pose.getPosition();
        *iter_x = position.x();
        *iter_y = position.y();
        *iter_z = position.z();
        *iter_traversable = 0;  // 0 indicates non-traversable

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_traversable;
    }

    return cloud;
}



geometry_msgs::PoseArray Map::toPoseArray() const {
    // Create a PoseArray message
    geometry_msgs::PoseArray pose_array;
    pose_array.header.stamp = ros::Time::now();
    pose_array.header.frame_id = "map";  // Set your desired frame_id

    // Reserve space for the poses (size of the combined points)
    pose_array.poses.resize(size());

    // Add continuous lines (non-traversable points)
    size_t index = 0;
    int skip = 0;
    int max = 100;
    for (const auto& pose : getContinuousPoints()) {
        if(skip < max) {
            Eigen::Vector3d position = pose.getPosition();
            Eigen::Quaterniond orientation = pose.getOrientation(); // Assuming getOrientation() returns an Eigen::Quaterniond

            // Create a Pose for each point
            geometry_msgs::Pose pose_msg;
            pose_msg.position.x = position.x();
            pose_msg.position.y = position.y();
            pose_msg.position.z = position.z();

            // Set the orientation using the Eigen::Quaterniond
            pose_msg.orientation.x = orientation.x();
            pose_msg.orientation.y = orientation.y();
            pose_msg.orientation.z = orientation.z();
            pose_msg.orientation.w = orientation.w();

            // Add the pose to the PoseArray
            pose_array.poses[index] = pose_msg;
            ++index;
        }
        if(skip == 2*max){
            skip = 0;
        }
        skip++;
    }

    for (const auto& pose : getDashedPoints()) {
        Eigen::Vector3d position = pose.getPosition();
        Eigen::Quaterniond orientation = pose.getOrientation();

        geometry_msgs::Pose pose_msg;
        pose_msg.position.x = position.x();
        pose_msg.position.y = position.y();
        pose_msg.position.z = position.z();

        // Set the orientation for stopping lines
        pose_msg.orientation.x = orientation.x();
        pose_msg.orientation.y = orientation.y();
        pose_msg.orientation.z = orientation.z();
        pose_msg.orientation.w = orientation.w();

        pose_array.poses[index] = pose_msg;
        ++index;
    }

    // Add stopping lines (traversable points)
    for (const auto& pose : getStoppingPoints()) {
        Eigen::Vector3d position = pose.getPosition();
        Eigen::Quaterniond orientation = pose.getOrientation();

        geometry_msgs::Pose pose_msg;
        pose_msg.position.x = position.x();
        pose_msg.position.y = position.y();
        pose_msg.position.z = position.z();

        // Set the orientation for stopping lines
        pose_msg.orientation.x = orientation.x();
        pose_msg.orientation.y = orientation.y();
        pose_msg.orientation.z = orientation.z();
        pose_msg.orientation.w = orientation.w();

        pose_array.poses[index] = pose_msg;
        ++index;
    }

    return pose_array;
}



cv::Mat Map::segmentTrackPaths(const cv::Mat& inputImage) {
    // Apply Canny edge detection to enhance edges
    cv::Mat edges;
    int lowThreshold = 50; // Lower threshold for edge detection
    int highThreshold = 150; // Upper threshold for edge detection
    int kernel_size = 3; // Size of the Sobel kernel used internally by Canny

    // Perform the Canny edge detection
    cv::Canny(inputImage, edges, lowThreshold, highThreshold, kernel_size);

    // Dilation to make edges bigger (thicker)
    cv::Mat dilatedEdges;
    int dilation_size = 1;  // Size of the dilation kernel
    cv::Mat dilateKernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2 * dilation_size + 1, 2 * dilation_size + 1), cv::Point(dilation_size, dilation_size));
    cv::dilate(edges, dilatedEdges, dilateKernel);

    // Apply Gaussian blur after dilation
    cv::Mat blurredImage;
    cv::GaussianBlur(dilatedEdges, blurredImage, cv::Size(5, 5), 0);
    cv::Mat binaryImage;
    threshold(blurredImage, binaryImage, 50, 255, THRESH_BINARY);
    // Apply Gaussian blur to the image
    // Find all contours, including external and internal ones
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(binaryImage, contours, hierarchy, RETR_TREE, CHAIN_APPROX_SIMPLE);

    // Create an output image to store the colored regions
    cv::Mat outputImage = cv::Mat::zeros(inputImage.size(), CV_8UC3);  // Black image for colored roads

    // Iterate through the contours and fill areas between lanes with different colors
    for (size_t i = 0; i < contours.size(); ++i) {
        // Skip internal contours that are smaller or not part of the outer boundary
        // You can customize this depending on the map's specifics
        if (cv::contourArea(contours[i]) < 1) continue;  // Ignore small contours

        // Choose a random color for each lane area
        Scalar color(rand() % 256, rand() % 256, rand() % 256);

        // Fill the area inside the contour with the selected color
        cv::drawContours(outputImage, contours, (int)i, color, cv::FILLED);
    }

    return outputImage;
}


#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_eigen/tf2_eigen.h> // For Eigen <-> tf2 conversions
#include <tf2_geometry_msgs/tf2_geometry_msgs.h> // For tf2 <-> ROS types
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_listener.h> // Include tf2_ros
template <typename T>
std::vector<T> lines_from_csv(const std::string &filename) {
    // Check that T is derived from MapPoint
    static_assert(std::is_base_of<MapPoint, T>::value, "T must inherit from MapPoint");

    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Could not open the file!" << std::endl;
        return {};
    }

    std::string line;
    std::vector<T> data;

    // Skip the header line
    std::getline(file, line);

    // Read the CSV line by line
    while (std::getline(file, line)) {
        std::stringstream ss(line);
        std::string value;

        // Timestamp
        std::getline(ss, value, ',');
        double timestamp_ns = std::stod(value);
        int64_t timestamp_ns_int = static_cast<int64_t>(timestamp_ns);

        uint32_t secs = timestamp_ns_int / 1000000000;
        uint32_t nsecs = timestamp_ns_int % static_cast<int64_t>(std::pow(10, 10));
        ros::Time timestamp;
        timestamp.sec = secs;
        timestamp.nsec = nsecs;

        // Position
        std::getline(ss, value, ',');
        double pos_x = std::stod(value);
        std::getline(ss, value, ',');
        double pos_y = std::stod(value);
        std::getline(ss, value, ',');
        double pos_z = std::stod(value);
        tf2::Transform point_transform;
        point_transform.setOrigin(tf2::Vector3(pos_x, pos_y, pos_z));

        // Orientation
        std::getline(ss, value, ',');
        double orient_x = std::stod(value);
        std::getline(ss, value, ',');
        double orient_y = std::stod(value);
        std::getline(ss, value, ',');
        double orient_z = std::stod(value);
        std::getline(ss, value, ',');
        double orient_w = std::stod(value);
        point_transform.setRotation(tf2::Quaternion(orient_x, orient_y, orient_z, orient_w));

        // Transform the pose from world to target_frame
        tf2::Transform transformed_point = point_transform;

        // Extract transformed position and orientation
        tf2::Vector3 transformed_position = transformed_point.getOrigin();
        tf2::Quaternion transformed_orientation = transformed_point.getRotation();
        Eigen::Vector3d position(transformed_position.x(), transformed_position.y(), transformed_position.z());
        Eigen::Quaterniond orientation(transformed_orientation.w(), transformed_orientation.x(),
                                       transformed_orientation.y(), transformed_orientation.z());

        // Create and add a MapPoint of type T
        data.emplace_back(timestamp, position, orientation);
    }

    file.close();
    return data;
}





// Wrapper functions for each specific type
std::vector<MapPointContinuous> Map::continuous_lines_from_csv(const std::string &filename) {
    return lines_from_csv<MapPointContinuous>(filename);
}

std::vector<MapPointDashed> Map::dashed_lines_from_csv(const std::string &filename) {
    return lines_from_csv<MapPointDashed>(filename);
}

std::vector<MapPointStopping> Map::stopping_lines_from_csv(const std::string &filename) {
    return lines_from_csv<MapPointStopping>(filename);
}
