#ifndef MAP_POINT_H
#define MAP_POINT_H
#include <ros/ros.h>
#include <std_msgs/String.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

// Immutable object MapPoint

class MapPoint {
public:
    // Constructors
    MapPoint() = default;
    MapPoint(const ros::Time& ts, const Eigen::Vector3d& pos, const Eigen::Quaterniond& orient)
            : timestamp(ts), position(pos), orientation(orient) {}
    MapPoint(const ros::Time& ts, const Eigen::Vector3d& pos, const Eigen::Quaterniond& orient, const bool travers)
            : timestamp(ts), position(pos), orientation(orient), traversable(travers) {}

    // Getters
    ros::Time getTimestamp() const { return timestamp; }
    Eigen::Vector3d getPosition() const { return position; }
    Eigen::Quaterniond getOrientation() const { return orientation; }
    bool isTraversable() const { return traversable; }

    // extract yaw angle
    double getYawAngle() const{
        Eigen::Vector3d euler_angles = orientation.toRotationMatrix().eulerAngles(0, 1, 2);
        double yaw = euler_angles[2];
        return yaw;
    };


protected:
    // Attributes
    ros::Time timestamp;
    Eigen::Vector3d position;         // 3D position vector
    Eigen::Quaterniond orientation;   // Quaternion for orientation, his can be used to establish the route of driving
    bool traversable = true; // if a point is traversable the car can move onto it, default is true
};

// Subclass for continuous, non-traversable lines
class MapPointContinuous : public MapPoint {
public:
    MapPointContinuous(const ros::Time& timestamp, const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation)
            : MapPoint(timestamp, position, orientation) {
        traversable = false;
    }

    // Additional methods or attributes specific to continuous points can be added here
};

// Subclass for dotted, traversable lines
class MapPointDashed : public MapPoint {
public:
    MapPointDashed(const ros::Time& timestamp, const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation)
            : MapPoint(timestamp, position, orientation) {
        traversable = true;
    }

};

// Subclass for stopping places/crossings
class MapPointStopping : public MapPoint {
public:
    MapPointStopping(const ros::Time& timestamp, const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation)
            : MapPoint(timestamp, position, orientation) {}

};

#endif // MAP_POINT_H