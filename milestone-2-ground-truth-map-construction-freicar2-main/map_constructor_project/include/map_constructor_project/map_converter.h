
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <vector>
#include <cmath>
#include <limits>
#include <sensor_msgs/Image.h>
#include "sensor_msgs/Image.h"
#include "sensor_msgs/image_encodings.h"
#include <opencv2/opencv.hpp>

/**
 * This class does some conversions useful for segmentation and visualizations
 */
class MapConverter {
public:
    // Constructor
    MapConverter(double resolution);

    // Convert a PointCloud2 to an OccupancyGrid
    nav_msgs::OccupancyGrid pointcloudToOccupancyGrid(const sensor_msgs::PointCloud2& pointcloud);
    cv::Mat occupancyGridToImage(const nav_msgs::OccupancyGrid& occupancy_grid);

private:
    // Helper function to calculate grid parameters dynamically
    void calculateGridParameters(const sensor_msgs::PointCloud2& pointcloud,
                                 int& width, int& height,
                                 double& origin_x, double& origin_y);

    double grid_resolution; // Resolution of the occupancy grid
};

