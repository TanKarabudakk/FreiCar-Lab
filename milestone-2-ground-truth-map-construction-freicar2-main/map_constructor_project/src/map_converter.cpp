#include "map_constructor_project/map_converter.h"
#include <opencv2/opencv.hpp>

// Constructor: Initialize the resolution
MapConverter::MapConverter(double resolution)
        : grid_resolution(resolution) {}

// Convert a PointCloud2 to an OccupancyGrid
nav_msgs::OccupancyGrid MapConverter::pointcloudToOccupancyGrid(const sensor_msgs::PointCloud2 &pointcloud) {
    // Calculate grid parameters dynamically
    int grid_width, grid_height;
    double grid_origin_x, grid_origin_y;
    calculateGridParameters(pointcloud, grid_width, grid_height, grid_origin_x, grid_origin_y);

    // Initialize the occupancy grid
    nav_msgs::OccupancyGrid grid_msg;
    grid_msg.header.stamp = ros::Time::now();
    grid_msg.header.frame_id = "map";

    // Set grid metadata
    grid_msg.info.resolution = grid_resolution;
    grid_msg.info.width = grid_width;
    grid_msg.info.height = grid_height;
    grid_msg.info.origin.position.x = grid_origin_x;
    grid_msg.info.origin.position.y = grid_origin_y;
    grid_msg.info.origin.position.z = 0.0;
    grid_msg.info.origin.orientation.w = 1.0;

    // Initialize grid data
    std::vector<int8_t> grid_data(grid_width * grid_height, 0);

    // Iterate through the point cloud
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(pointcloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(pointcloud, "y");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
        float x = *iter_x;
        float y = *iter_y;

        // Map (x, y) to grid indices
        int col = static_cast<int>((x - grid_origin_x) / grid_resolution);
        int row = static_cast<int>((y - grid_origin_y) / grid_resolution);

        if (row >= 0 && row < grid_height && col >= 0 && col < grid_width) {
            grid_data[row * grid_width + col] = 100; // Mark cell as occupied
        }
    }

    grid_msg.data = std::move(grid_data);
    return grid_msg;
}

cv::Mat MapConverter::occupancyGridToImage(const nav_msgs::OccupancyGrid& occupancy_grid) {
    unsigned int width = occupancy_grid.info.width;
    unsigned int height = occupancy_grid.info.height;
    cv::Mat img(height, width, CV_8UC1);  // 1 channel (grayscale)

    for (unsigned int i = 0; i < height; ++i) {
        for (unsigned int j = 0; j < width; ++j) {
            int index = i * width + j;
            int value = occupancy_grid.data[index];

            if (value == 100) {
                img.at<uchar>(i, j) = 255;  // Occupied cell
            } else if (value == 0) {
                img.at<uchar>(i, j) = 0;    // Free cell
            } else {
                img.at<uchar>(i, j) = 127;  // Unknown cell
            }
        }
    }
    return img;
}

// Helper function to calculate grid parameters dynamically
void MapConverter::calculateGridParameters(
        const sensor_msgs::PointCloud2& pointcloud,
        int& width, int& height,
        double& origin_x, double& origin_y) {

    double min_x = std::numeric_limits<double>::max();
    double min_y = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double max_y = std::numeric_limits<double>::lowest();

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(pointcloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(pointcloud, "y");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
        double x = *iter_x;
        double y = *iter_y;

        min_x = std::min(min_x, x);
        min_y = std::min(min_y, y);
        max_x = std::max(max_x, x);
        max_y = std::max(max_y, y);
    }

    // Compute grid parameters
    width = static_cast<int>(std::ceil((max_x - min_x) / grid_resolution));
    height = static_cast<int>(std::ceil((max_y - min_y) / grid_resolution));
    origin_x = min_x;
    origin_y = min_y;
}


