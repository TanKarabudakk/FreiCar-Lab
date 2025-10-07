#pragma once
#include "MapPoint.h"
#include "MapLine.h"
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseArray.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>
#include <fstream>
#include <sstream>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <opencv2/opencv.hpp>
#include <tf2_ros/transform_listener.h> // Include tf2_ros

/* The Map consists of vectors of MapPoint objects, there are three kinds of MapPoint:
    MapPointContinuous: these are non traversable points and they make up for the continuous lines (e.g. outer loop)
    MapPointDashed: these are traversable points and they make up for the dashed lines
    MapPointStopping: these are traversable points which make up for the lines placed at crossings
*/
class Map {
public:
    Map() = default;

    // load a vector of MapPointContinuous
    std::vector<MapPointContinuous> continuous_lines_from_csv(const std::string &filename);
    std::vector<MapPointDashed> dashed_lines_from_csv(const std::string &filename);
    std::vector<MapPointStopping> stopping_lines_from_csv (const std::string &filename);
    //get all the continuous points: outerloop and innerloops
    std::vector<MapPointContinuous> getContinuousPoints() const {
        std::vector<MapPointContinuous> all_map_points = {};
        all_map_points.insert(all_map_points.end(), continuous_lines_outer_loop.begin(), continuous_lines_outer_loop.end());
        all_map_points.insert(all_map_points.end(), continuous_lines_inner_loop_right.begin(), continuous_lines_inner_loop_right.end());
        all_map_points.insert(all_map_points.end(), continuous_lines_inner_loop_left.begin(), continuous_lines_inner_loop_left.end());
        return all_map_points;
    };
    std::vector<MapPointContinuous> getContinuousPointsOuter() const {
        return continuous_lines_outer_loop;
    };
    std::vector<MapPointContinuous> getContinuousPointsInnerLeft() const {
        return continuous_lines_inner_loop_left;
    };
    std::vector<MapPointContinuous> getContinuousPointsInnerRight() const {
        return continuous_lines_inner_loop_right;
    };
        // you get all dashed points, this corresponds to a vector ContinuousPoint representation
    std::vector<MapPointDashed> getAllDashedPoints() const {
        std::vector<MapPointDashed> all_map_points = {};
        all_map_points.insert(all_map_points.end(), dashed_lines_inner_center.begin(), dashed_lines_inner_center.end());
        all_map_points.insert(all_map_points.end(), dashed_lines_between.begin(), dashed_lines_between.end());
        return all_map_points;
    };

    // TODO:these three functions will be removed since we have now MapLine
    // gets all the dashed points but with a space in between the lines so that it resemble real dashed lines
    std::vector<MapPointDashed> getDashedPoints() const {
        std::vector<MapPointDashed> all_map_points = {};
        std::vector<MapPointDashed> between = getDashedPointsBetween();
        std::vector<MapPointDashed> inner = getDashedPointsInnerCenter();
        all_map_points.insert(all_map_points.end(), between.begin(), between.end());
        all_map_points.insert(all_map_points.end(), inner.begin(), inner.end());
        return all_map_points;
    };

    // you get some of the inner center dashedpoints, this representation is more appropriate for visualisation
    std::vector<MapPointDashed> getDashedPointsInnerCenter() const {
        std::vector<MapPointDashed> dashed_lines_less = {};
        const double interval = 0.05;  // 5 cm interval
        int count = 0;
        int max = 100;
        for (const auto& dash : dashed_lines_inner_center) {
            if (count > max) {  // Skip every other point (or every t-th point)
                dashed_lines_less.push_back(dash);
                if(count == 2 * max){
                    count = 0;
                }
            }
            count++;
        }
        return dashed_lines_less;
    };

    // you get some of the inner center dashedpoints, this representation is more appropriate for visualisation
    std::vector<MapPointDashed> getDashedPointsBetween() const {
        std::vector<MapPointDashed> dashed_lines_less = {};
        const double interval = 0.05;  // 5 cm interval
        int count = 0;
        int max = 100;
        for (const auto& dash : dashed_lines_between) {
            if (count > max) {  // Skip every other point (or every t-th point)
                dashed_lines_less.push_back(dash);
                if(count == 2 * max){
                    count = 0;
                }
            }
            count++;
        }
        return dashed_lines_less;
    };
    std::vector<MapLine> getDashedLinesBetween() const {
        std::vector<MapLine> dashed_lines;
        int count = 0;
        int max = 100;

        // Temporary container to store the dashed points within one group of 100 points
        std::vector<MapPoint> temp_points;

        for (const auto& dash : dashed_lines_between) {
            temp_points.push_back(dash);  // Add the current dashed point to the temp container
            count++;

            // When we have reached 100 points, create a MapLine connecting the 0th and 100th points
            if (count == max) {
                // Create the MapLine between the 0th and 100th points
                MapLine line(temp_points[0], temp_points[99]);
                dashed_lines.push_back(line);

                // Reset the temporary container and the counter for the next group
                temp_points.clear();
                count = 0;
            }
        }

        // Handle the case where there are fewer than 100 points left in the last batch
        if (count > 1) {
            // Create a line connecting the first and last points of the remaining batch
            MapLine line(temp_points[0], temp_points[count - 1]);
            dashed_lines.push_back(line);
        }

        return dashed_lines;
    }


    std::vector<MapLine> getDashedLinesInnerCenter() const {
        std::vector<MapLine> dashed_lines;
        int count = 0;
        int max = 100;

        // Temporary container to store the dashed points within one group of 100 points
        std::vector<MapPoint> temp_points;

        for (const auto& dash : dashed_lines_inner_center) {
            temp_points.push_back(dash);  // Add the current dashed point to the temp container
            count++;

            // When we have reached 100 points, create a MapLine connecting the 0th and 100th points
            if (count == max) {
                // Create the MapLine between the 0th and 100th points
                MapLine line(temp_points[0], temp_points[99]);
                dashed_lines.push_back(line);

                // Reset the temporary container and the counter for the next group
                temp_points.clear();
                count = 0;
            }
        }

        // Handle the case where there are fewer than 100 points left in the last batch
        if (count > 1) {
            // Create a line connecting the first and last points of the remaining batch
            MapLine line(temp_points[0], temp_points[count - 1]);
            dashed_lines.push_back(line);
        }

        return dashed_lines;
    }

    std::vector<MapLine> getStoppingLines() {
        std::vector<MapLine> stopping_lines;
        std::vector<MapPointStopping> stopping_points = getStoppingPoints();
        if (stopping_points.size() < 2) return stopping_lines;

        const double gap_threshold = 0.5; // Adjust based on your map scale - distance that indicates a new line
        size_t line_start_idx = 0;

        for (size_t i = 1; i < stopping_points.size(); i++) {
            // Calculate distance between consecutive points
            Eigen::Vector3d pos_prev = stopping_points[i-1].getPosition();
            Eigen::Vector3d pos_curr = stopping_points[i].getPosition();

            double distance = std::sqrt(
                    std::pow(pos_curr.x() - pos_prev.x(), 2) +
                    std::pow(pos_curr.y() - pos_prev.y(), 2)
            );

            // If we find a large gap or we're at the end of the vector
            if (distance > gap_threshold || i == stopping_points.size() - 1) {
                // For the last segment, include the current point
                size_t line_end_idx = (i == stopping_points.size() - 1) ? i : i-1;

                // Create a line between the first and last point of this segment
                stopping_lines.emplace_back(
                        stopping_points[line_start_idx],
                        stopping_points[line_end_idx]
                );

                // Start a new line from the current point
                line_start_idx = i;
            }
        }

        return stopping_lines;
    }



    std::vector<MapPointContinuous> getContinuousPointsInnerFull() const {return continuous_lines_inner_full;}
    std::vector<MapPointStopping> getStoppingPoints() const {return stopping_lines;};

    // Convert map points to a PointCloud2 message so that it is visualizable with Rviz
    sensor_msgs::PointCloud2 toPointCloud2() const;
    // convert map points to a PoseArray message
    geometry_msgs::PoseArray toPoseArray() const;
    // given the image that represent the image return the segmented map
    cv::Mat segmentTrackPaths(const cv::Mat& image);
    //convert it using all the lines also the additional ones for better segmentation
    sensor_msgs::PointCloud2 toPointCloud2ForSegmentation() const;

    // size of the map, that is the number of points it contains
    int size() const{
        return continuous_lines_inner_loop_left.size() + continuous_lines_outer_loop.size() + continuous_lines_inner_loop_right.size() +
        dashed_lines_between.size() + dashed_lines_inner_center.size() + stopping_lines.size();
    }

    // append continuous, dashed or stopping points to the map
    void appendContinuousPointsOuter(std::vector<MapPointContinuous>& ps) {
        continuous_lines_outer_loop.insert(continuous_lines_outer_loop.end(), ps.begin(), ps.end());
    }
    void appendContinuousPointsInnerRight(std::vector<MapPointContinuous>& ps) {
        continuous_lines_inner_loop_right.insert(continuous_lines_inner_loop_right.end(), ps.begin(), ps.end());
    }
    void appendContinuousPointsInnerLeft(std::vector<MapPointContinuous>& ps) {
        continuous_lines_inner_loop_left.insert(continuous_lines_inner_loop_left.end(), ps.begin(), ps.end());
    }
    void appendContinuousPointsInnerFull(std::vector<MapPointContinuous>& ps) {
        continuous_lines_inner_full.insert(continuous_lines_inner_full.end(), ps.begin(), ps.end());
    }
    void appendDashedInnerCenterPoints(std::vector<MapPointDashed>& ps) {
        dashed_lines_inner_center.insert(dashed_lines_inner_center.end(), ps.begin(), ps.end());
    }
    void appendDashedBetweenPoints(std::vector<MapPointDashed>& ps) {
        dashed_lines_between.insert(dashed_lines_between.end(), ps.begin(), ps.end());
    }
    void appendStoppingPoints(std::vector<MapPointStopping>& ps) {
        stopping_lines.insert(stopping_lines.end(), ps.begin(), ps.end());
    }
    void appendAdditionalSegmentationLines(std::vector<MapPointContinuous>& ps) {
        additional_lines_for_segmentation.insert(additional_lines_for_segmentation.end(), ps.begin(), ps.end());
    }






private:
    std::vector<MapPointContinuous> continuous_lines_outer_loop = {}; // the points that make up the outerloop
    std::vector<MapPointContinuous> continuous_lines_inner_loop_right = {}; // the points that make up the inner loop right
    std::vector<MapPointContinuous> continuous_lines_inner_loop_left = {}; // the points that make up the inner loop left
    std::vector<MapPointContinuous> continuous_lines_inner_full = {}; // full inner loop, for creating nodes
    std::vector<MapPointDashed> dashed_lines_inner_center = {}; // the points that make up for the inner center dashed lines
    std::vector<MapPointDashed> dashed_lines_between = {}; // the points that make up for the dashed lines between outer and inner loops
    std::vector<MapPointStopping> stopping_lines = {};
    std::vector<MapPointContinuous> additional_lines_for_segmentation = {}; // these are optional lines that can be added to better segment the map
};

