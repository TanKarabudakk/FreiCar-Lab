//
// Created by freicar on 11/22/24.
//

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "map_constructor_project/Map.h"
#include "map_constructor_project/MapPoint.h"
#include "map_constructor_project/MapLine.h"

#include <vector>          // For std::vector
#include <limits>          // For std::numeric_limits
#include <stdexcept>       // For std::runtime_error
#include <cmath>           // For std::sqrt and std::pow
#include <ros/time.h>      // For ros::Time
#include <Eigen/Dense>     // For Eigen::Vector3d and Eigen::Quaterniond

class LaneGraph {

public:
    //structure for each node of the occupancy grid map
    class Node {
    public:
        enum class NodeType {
            OuterLoop,
            InnerLoop,
            CenterLeft,
            CenterRight
        };
        Eigen::Vector2d position;  // Position (x, y) of each node of the occupancy grid map
        Eigen::Quaterniond orientation;        // Orientation data, that is the yaw
        NodeType type;                         // Type of the node based on where it is in the map
        std::vector<Node *> predecessors;  // Multiple predecessors
        std::vector<Node *> successors;    // Multiple successors
        bool is_intersection = false;

        Node(Eigen::Vector2d &pos, Eigen::Quaterniond orient) : position(pos), orientation(orient) {}

        Node(Eigen::Vector2d &pos, Eigen::Quaterniond orient, NodeType type) : position(pos), orientation(orient),
                                                                               type(type) {}

        // Add predecessor node
        void addPredecessor(Node *pred) {
            predecessors.push_back(pred);
        }

        // Add successor node
        void addSuccessor(Node *succ) {
            successors.push_back(succ);
        }

        // Function to calculate Euclidean distance to another node (pointer version)
        double calculateDistance(const Node *other) const {
            if (!other) {
                throw std::invalid_argument("Other node pointer is null.");
            }
            return (position - other->position).norm();
        }
    };


    //structure for each edge that connects with nodes
    // the line that connects two node is a Be
    class Edge {
    public:
        Node *start;    // Starting node of edge
        Node *end;      // Ending node of edge
        bool linear; // true if linear, false if Bézier curve
        double cost;    // Cost or distance of the edge (Reward?)
        std::vector<Eigen::Vector2d> bezier_control_points = {};

        // The constructor for linear edges
        Edge(Node *start_node, Node *end_node)
                : start(start_node), end(end_node), linear(true), cost(calculateDistance()) {}

        // The constructor for the Bézier curved edges
        Edge(Node *start_node, Node *end_node, const std::vector<Eigen::Vector2d> &control_pts, double edge_cost)
                : start(start_node), end(end_node), linear(false), bezier_control_points(control_pts),
                  cost(edge_cost) {}


        // Calculate distance between start and end nodes
        double calculateDistance() const {
            return (end->position - start->position).norm();
        }
    };

    struct IntersectionArea {
        Eigen::Vector2d bottom_left;
        Eigen::Vector2d top_left;
        Eigen::Vector2d top_right;
        Eigen::Vector2d bottom_right;

        IntersectionArea(const Eigen::Vector2d &bl, const Eigen::Vector2d &tl,
                         const Eigen::Vector2d &tr, const Eigen::Vector2d &br)
                : bottom_left(bl), top_left(tl), top_right(tr), bottom_right(br) {}

        bool containsPoint(const Eigen::Vector2d &point) const {
            // Simple box check - point must be within x and y bounds
            return (point.x() >= bottom_left.x() && point.x() <= bottom_right.x() &&
                    point.y() >= bottom_left.y() && point.y() <= top_left.y());
        }
    };


public:
    // Helper function to get line direction
    Eigen::Vector2d getLineDirection(const MapLine &line) {
        Eigen::Vector2d p1(line.point1.getPosition().x(), line.point1.getPosition().y());
        Eigen::Vector2d p2(line.point2.getPosition().x(), line.point2.getPosition().y());
        return (p2 - p1).normalized();
    }
    void setGoal(Node* goal){goal_node = goal;}
    void setStartingNode(Node* start){starting_node = start;}

    std::vector<IntersectionArea> findIntersectionAreas(const std::vector<MapLine> &stopping_lines) {
        std::vector<IntersectionArea> areas;
        if (stopping_lines.size() != 6) {
            std::cout << "Expected 6 stopping lines, got " << stopping_lines.size() << std::endl;
            return areas;
        }

        // Separate lines into left and right groups based on their x-coordinate
        std::vector<std::pair<double, const MapLine *>> lines_with_x;
        for (const auto &line: stopping_lines) {
            double x_avg = (line.point1.getPosition().x() + line.point2.getPosition().x()) / 2.0;
            lines_with_x.push_back({x_avg, &line});
        }

        // Sort by x-coordinate
        std::sort(lines_with_x.begin(), lines_with_x.end(),
                  [](const auto &a, const auto &b) { return a.first > b.first; });

        // Extract pointers to create right and left groups
        std::vector<const MapLine *> right_lines;
        std::vector<const MapLine *> left_lines;

        // First 3 are right lines (higher x values)
        for (int i = 0; i < 3; i++) {
            right_lines.push_back(lines_with_x[i].second);
        }

        // Last 3 are left lines (lower x values)
        for (int i = 3; i < 6; i++) {
            left_lines.push_back(lines_with_x[i].second);
        }

        auto find_intersection_corners = [](const std::vector<const MapLine *> &lines) {
            // Classify lines - correct classification based on coordinate changes
            const MapLine *vertical_line = nullptr;
            std::vector<const MapLine *> horizontal_lines;

            for (const MapLine *line: lines) {
                Eigen::Vector3d p1 = line->point1.getPosition();
                Eigen::Vector3d p2 = line->point2.getPosition();

                // If x coordinates are similar (small difference), it's a vertical line
                if (std::abs(p1.x() - p2.x()) < 0.1) {  // Threshold for "similar" coordinates
                    vertical_line = line;
                    std::cout << "Found vertical line at x=" << p1.x()
                              << " y range=[" << std::min(p1.y(), p2.y())
                              << ", " << std::max(p1.y(), p2.y()) << "]" << std::endl;
                } else {
                    // If y coordinates are similar, it's a horizontal line
                    horizontal_lines.push_back(line);
                    std::cout << "Found horizontal line at y=" << p1.y()
                              << " x range=[" << std::min(p1.x(), p2.x())
                              << ", " << std::max(p1.x(), p2.x()) << "]" << std::endl;
                }
            }

            if (!vertical_line || horizontal_lines.size() != 2) {
                throw std::runtime_error("Expected 1 vertical and 2 horizontal lines");
            }

            // Get vertical line coordinates
            double x_vert = vertical_line->point1.getPosition().x();  // x should be similar for both points
            double y_vert_min = std::min(vertical_line->point1.getPosition().y(),
                                         vertical_line->point2.getPosition().y());
            double y_vert_max = std::max(vertical_line->point1.getPosition().y(),
                                         vertical_line->point2.getPosition().y());

            // Get horizontal lines y-coordinates and x ranges
            std::vector<std::pair<double, std::pair<double, double>>> horiz_data; // y, (min_x, max_x)
            for (const MapLine *h_line: horizontal_lines) {
                Eigen::Vector3d p1 = h_line->point1.getPosition();
                Eigen::Vector3d p2 = h_line->point2.getPosition();
                double y = (p1.y() + p2.y()) / 2.0;  // y should be similar for both points
                double min_x = std::min(p1.x(), p2.x());
                double max_x = std::max(p1.x(), p2.x());
                horiz_data.push_back({y, {min_x, max_x}});
            }

            // Sort horizontal lines by y-coordinate
            std::sort(horiz_data.begin(), horiz_data.end());

            // Use the x-range of horizontal lines to determine box width
            double min_x = std::numeric_limits<double>::max();
            double max_x = std::numeric_limits<double>::lowest();
            for (const auto &[y, x_range]: horiz_data) {
                min_x = std::min(min_x, x_range.first);
                max_x = std::max(max_x, x_range.second);
            }

            return std::make_tuple(min_x, max_x, horiz_data.back().first, horiz_data.front().first);
        };

        // Process right intersection
        try {
            auto [left, right, top, bottom] = find_intersection_corners(right_lines);
            std::cout << "Right box corners: (" << left << "," << bottom << ") to ("
                      << right << "," << top << ")" << std::endl;

            areas.emplace_back(
                    Eigen::Vector2d(left, bottom),   // bottom_left
                    Eigen::Vector2d(left, top),      // top_left
                    Eigen::Vector2d(right, top),     // top_right
                    Eigen::Vector2d(right, bottom)   // bottom_right
            );
        } catch (const std::exception &e) {
            std::cout << "Error processing right intersection: " << e.what() << std::endl;
        }

        // Process left intersection
        try {
            auto [left, right, top, bottom] = find_intersection_corners(left_lines);
            std::cout << "Left box corners: (" << left << "," << bottom << ") to ("
                      << right << "," << top << ")" << std::endl;

            areas.emplace_back(
                    Eigen::Vector2d(left, bottom),   // bottom_left
                    Eigen::Vector2d(left, top),      // top_left
                    Eigen::Vector2d(right, top),     // top_right
                    Eigen::Vector2d(right, bottom)   // bottom_right
            );
        } catch (const std::exception &e) {
            std::cout << "Error processing left intersection: " << e.what() << std::endl;
        }

        return areas;
    }


    double getYaw(const Eigen::Quaterniond &q) {
        Eigen::Matrix3d rot = q.toRotationMatrix();
        return atan2(rot(1, 0), rot(0, 0));  // atan2(R(1,0), R(0,0))
    }


    bool isSameDirection(const Eigen::Quaterniond &q1, const Eigen::Quaterniond &q2) {
        // Get yaw angles
        double yaw1 = std::atan2(std::sin(getYaw(q1)), std::cos(getYaw(q1))); // normalize to [-π, π]
        double yaw2 = std::atan2(std::sin(getYaw(q2)), std::cos(getYaw(q2))); // normalize to [-π, π]

        // Calculate the absolute angle difference (considering the shortest path)
        double angle_diff = std::abs(yaw1 - yaw2);
        if (angle_diff > M_PI) {
            angle_diff = 2 * M_PI - angle_diff;
        }

        std::cout << "yaw1: " << yaw1 << " yaw2: " << yaw2 << " diff: " << angle_diff << std::endl;

        // Allow rotation if the difference is less than 90 degrees
        const double MAX_TURN_ANGLE = M_PI / 2;  // 90 degrees
        return angle_diff <= MAX_TURN_ANGLE;
    }

    Eigen::Vector2d calculateBezierControlPoint(const Node *start, const Node *end) {
        if (!start || !end) {
            return Eigen::Vector2d::Zero();
        }

        // Get direction vectors from both nodes' orientations
        double start_yaw = getYaw(start->orientation);
        double end_yaw = getYaw(end->orientation);

        Eigen::Vector2d start_direction(cos(start_yaw), sin(start_yaw));
        Eigen::Vector2d end_direction(cos(end_yaw), sin(end_yaw));

        // Calculate distances for scaling the direction vectors
        double total_distance = (end->position - start->position).norm();
        double control_scale = total_distance * 0.5;  // You can adjust this factor

        // Create control point by extending from both start and end points
        Eigen::Vector2d from_start = start->position + start_direction * control_scale;
        Eigen::Vector2d from_end = end->position - end_direction * control_scale;

        // Take the average of these two points to get the final control point
        return (0.1*from_start + 0.9*from_end);
    }


private:
    std::vector<Node *> nodes = {};    // a List of nodes and...
    std::vector<Edge *> edges = {};    // a List of edges.
    Node* starting_node = nullptr;
    Node* goal_node = nullptr;
public:
    Node* getStartingNode(){return starting_node;}
    Node* getGoal(){return goal_node;}

    MapPointContinuous
    find_nearest_point(const MapPoint &dashed_point, const std::vector<MapPointContinuous> &continuous_lines) {
        // Check if the input vector is empty
        if (continuous_lines.empty()) {
            throw std::runtime_error("The continuous_lines vector is empty. Cannot find a nearest point.");
        }

        // Initialize variables to keep track of the nearest point and its distance
        MapPointContinuous nearest_point = continuous_lines[0];
        double min_distance = std::numeric_limits<double>::max();

        // Get the position of the dashed point
        Eigen::Vector3d dashed_position = dashed_point.getPosition();

        // Iterate through the continuous points to find the nearest one
        for (const auto &point: continuous_lines) {
            // Get the position of the current point
            Eigen::Vector3d position = point.getPosition();

            // Calculate the Euclidean distance in the x-y plane
            double distance = std::sqrt(
                    std::pow(position.x() - dashed_position.x(), 2) +
                    std::pow(position.y() - dashed_position.y(), 2)
            );

            // Update the nearest point if this one is closer
            if (distance < min_distance) {
                min_distance = distance;
                nearest_point = point;
            }
        }

        return nearest_point;
    }

    // every dashed line we create 1 node between the dash line and the continuous line, that is, the mean point of a dashed line.
    // every node will have a predecessor and a successor based on the order of creation. It also will get assigned to each one of them the node type.
    void addNodesAndEdges(const std::vector<MapLine> &dashed_lines,
                          const std::vector<MapPointContinuous> &continuous_lines,
                          Node::NodeType nodeType) {
        size_t line_count = dashed_lines.size();
        if (line_count == 0) return;

        std::vector<Node *> initial_nodes;  // Store first set of nodes
        Node *prevNode = nullptr;
        Node *firstNode = nullptr;

        // Determine direction
        bool isForward = false;
        switch (nodeType) {
            case Node::NodeType::OuterLoop:
                isForward = true;
                std::cout << "Processing OuterLoop (CCW)" << std::endl;
                break;
            case Node::NodeType::InnerLoop:
                isForward = false;
                std::cout << "Processing InnerLoop (CW)" << std::endl;
                break;
            case Node::NodeType::CenterLeft:
                isForward = false;
                std::cout << "Processing CenterLeft (Left->Right)" << std::endl;
                break;
            case Node::NodeType::CenterRight:
                isForward = true;
                std::cout << "Processing CenterRight (Right->Left)" << std::endl;
                break;
        }

        // First pass: Create nodes for each point1
        for (size_t i = 0; i < line_count; ++i) {
            MapPoint point = dashed_lines[i].point1;
            Eigen::Vector2d dashed_position(point.getPosition().x(), point.getPosition().y());
            MapPointContinuous continuousPoint = find_nearest_point(point, continuous_lines);
            Eigen::Vector2d continuous_position(continuousPoint.getPosition().x(), continuousPoint.getPosition().y());
            Eigen::Vector2d midpoint = (dashed_position + continuous_position) / 2.0;
            Eigen::Quaterniond orientation = continuousPoint.getOrientation();
            orientation.normalize();

            Node *node = new Node(midpoint, orientation, nodeType);
            nodes.push_back(node);
            initial_nodes.push_back(node);

            if (i == 0) {
                firstNode = node;
            }
            prevNode = node;
        }

        // Second pass: Create intermediate nodes and connections
        for (size_t i = 0; i < initial_nodes.size(); ++i) {
            Node* current = initial_nodes[i];
            Node* next = (i < initial_nodes.size() - 1) ? initial_nodes[i + 1] : firstNode;

            // Create intermediate node
            Eigen::Vector2d intermediate_pos = (current->position + next->position) / 2.0;
            Eigen::Quaterniond intermediate_orientation = current->orientation.slerp(0.5, next->orientation);
            Node* intermediate = new Node(intermediate_pos, intermediate_orientation, nodeType);

            // Find position of current node in nodes vector
            auto current_pos = std::find(nodes.begin(), nodes.end(), current);
            if (current_pos != nodes.end()) {
                // Insert intermediate node after current node
                nodes.insert(nodes.begin() + i, intermediate);
            }

            // Create connections
            if (isForward) {
                edges.push_back(new Edge(current, intermediate));
                current->addSuccessor(intermediate);
                intermediate->addPredecessor(current);

                edges.push_back(new Edge(intermediate, next));
                intermediate->addSuccessor(next);
                next->addPredecessor(intermediate);
            } else {
                edges.push_back(new Edge(intermediate, current));
                intermediate->addSuccessor(current);
                current->addPredecessor(intermediate);

                edges.push_back(new Edge(next, intermediate));
                next->addSuccessor(intermediate);
                intermediate->addPredecessor(next);
            }
        }

    }


    bool canMatchDirection(const Node* start_node, const Node* end_node) {
        // Get the direction vector between nodes
        Eigen::Vector2d path_direction = (end_node->position - start_node->position).normalized();

        // Convert quaternions to yaw angles and normalize
        double start_yaw = std::atan2(std::sin(getYaw(start_node->orientation)),
                                      std::cos(getYaw(start_node->orientation)));
        double end_yaw = std::atan2(std::sin(getYaw(end_node->orientation)),
                                    std::cos(getYaw(end_node->orientation)));

        // Get the angle of the path direction
        double path_angle = std::atan2(path_direction.y(), path_direction.x());

        // Calculate angles relative to the path direction
        double start_relative_angle = start_yaw - path_angle;
        double end_relative_angle = end_yaw - path_angle;

        // Normalize relative angles to [-π, π]
        start_relative_angle = std::atan2(std::sin(start_relative_angle), std::cos(start_relative_angle));
        end_relative_angle = std::atan2(std::sin(end_relative_angle), std::cos(end_relative_angle));

        std::cout << "Path angle: " << path_angle << std::endl;
        std::cout << "Start yaw: " << start_yaw << " relative to path: " << start_relative_angle << std::endl;
        std::cout << "End yaw: " << end_yaw << " relative to path: " << end_relative_angle << std::endl;

        // A car can make the turn if:
        // 1. The starting direction is roughly aligned with the path direction (within ±45°)
        // 2. The final direction is close to the target node's orientation
        const double MAX_START_DEVIATION = M_PI/2;  // 45 degrees
        const double MAX_END_DEVIATION = M_PI/2;    // 45 degrees

        return std::abs(start_relative_angle) <= MAX_START_DEVIATION &&
               std::abs(end_relative_angle) <= MAX_END_DEVIATION;
    }

    Node* findClosestNodeWithSameDirection(Node* target_node, const std::vector<Node*>& nodes) {
        if (nodes.empty()) {
            return nullptr;
        }

        Node* closest_node = nullptr;
        double min_distance = std::numeric_limits<double>::max();

        for (Node* node : nodes) {
            // Skip if it's the same node
            if (node == target_node) {
                continue;
            }

            double distance = (node->position - target_node->position).norm();

            if (distance < min_distance && canMatchDirection(target_node, node)) {
                min_distance = distance;
                closest_node = node;
            }
        }

        return closest_node;
    }
public:
    void makeIntersectionNodes(const std::vector<MapLine>& stopping_lines) {
        // Step 1: Find intersection areas
        auto intersection_areas = findIntersectionAreas(stopping_lines);
        std::cout << "Found " << intersection_areas.size() << " intersection areas" << std::endl;


        // Step 2: Mark nodes that belong to intersections
        for (auto &area: intersection_areas) {
            for (auto *node: nodes) {
                Eigen::Vector2d node_pos(node->position.x(), node->position.y());
                if (area.containsPoint(node_pos)) {
                    node->is_intersection = true;
                    std::cout << "Marked node as intersection at position: ("
                              << node_pos.x() << ", " << node_pos.y() << ")" << std::endl;
                }
            }
        }

        // Step 3: Connect intersection nodes
        for (const auto &area: intersection_areas) {
            std::vector<Node *> area_nodes;
            std::vector<Node *> outer_inner_nodes;
            std::vector<Node *> center_nodes;

            // First, collect all nodes that belong to this intersection area
            for (auto *node: nodes) {
                Eigen::Vector2d node_pos(node->position.x(), node->position.y());
                if (area.containsPoint(node_pos)) {
                    area_nodes.push_back(node);
                }
            }

            std::cout << "Found " << area_nodes.size() << " nodes in intersection area" << std::endl;

            // Separate nodes by type
            for (auto *node: area_nodes) {
                if (node->type == Node::NodeType::OuterLoop ||
                    node->type == Node::NodeType::InnerLoop) {
                    outer_inner_nodes.push_back(node);
                    std::cout << "Found outer/inner node at ("
                              << node->position.x() << ", " << node->position.y() << ")" << std::endl;
                }
            }
            std::vector<Node *> center_right = {};
            std::vector<Node *> center_left = {};
            for (auto *node: nodes) {
                if (node->type == Node::NodeType::CenterRight) {
                    center_right.push_back(node);
                }
                if (node->type == Node::NodeType::CenterLeft) {
                    center_left.push_back(node);
                }
            }
            center_nodes.push_back(center_right[0]);
            center_nodes.push_back(center_right.back());
            center_nodes.push_back(center_left[0]);
            center_nodes.push_back(center_left.back());
            // Connect outer/inner nodes to center nodes
            for (auto *outer_node: outer_inner_nodes) {
                Node *center_node = findClosestNodeWithSameDirection(outer_node, center_nodes);
                if (center_node ==
                    nullptr) { continue; }                    // Check if nodes have compatible directions
                if (outer_node->position.y() <= center_node->position.y() &&
                    center_node->type == Node::NodeType::CenterLeft && (outer_node->type
                                                                        == Node::NodeType::OuterLoop)) {
                    std::cout << "Outer node has passed center node" << std::endl;
                    continue;
                } else if (outer_node->position.y() >= center_node->position.y() &&
                           center_node->type == Node::NodeType::CenterRight && (outer_node->type
                                                                                == Node::NodeType::OuterLoop)) {
                    std::cout << "Outer node has passed center node" << std::endl;
                    continue;
                } else if (outer_node->position.y() <= center_node->position.y() &&
                           center_node->type == Node::NodeType::CenterRight && (outer_node->type
                                                                                == Node::NodeType::InnerLoop)) {
                    std::cout << "Inner node has passed center node" << std::endl;
                    continue;
                } else if (outer_node->position.y() >= center_node->position.y() &&
                           center_node->type == Node::NodeType::CenterLeft && (outer_node->type
                                                                               == Node::NodeType::InnerLoop)) {
                    std::cout << "Inner node has passed center node" << std::endl;
                    continue;
                }


                std::cout << "Creating connection between nodes at: ("
                          << outer_node->position.x() << ", " << outer_node->position.y()
                          << ") and ("
                          << center_node->position.x() << ", " << center_node->position.y()
                          << ")" << std::endl;

                // Create control point for Bezier curve
                Eigen::Vector2d control_point = calculateBezierControlPoint(outer_node, center_node);

                // Create a control node
                Node *control_node = new Node(control_point,
                                              outer_node->orientation.slerp(0.5, center_node->orientation));
                //nodes.push_back(control_node);

                // Create Bezier curve edges
                std::vector<Eigen::Vector2d> control_points = {
                        outer_node->position,
                        control_point,
                        center_node->position
                };

                // Calculate edge cost (approximate length of Bezier curve)
                double edge_cost = (control_points[1] - control_points[0]).norm() +
                                   (control_points[2] - control_points[1]).norm();

                // Create edge and update connections
                Edge *new_edge = new Edge(outer_node, center_node, control_points, edge_cost);
                edges.push_back(new_edge);
                outer_node->addSuccessor(center_node);
                center_node->addPredecessor(outer_node);


            }
            // COPIED THE CODE JUST TO SEE IF IT WORKS, FROM CENTER NODES TO INNER OUTER
            std::vector<Node*> center_nodes_outside = {};
            center_nodes_outside.push_back(center_right.back());
            center_nodes_outside.push_back(center_left[0]);

            for (auto *center_node: center_nodes_outside) {
                for (auto *outer_node: outer_inner_nodes) {
                    //Node *center_node = findClosestNodeWithSameDirection(outer_node, outer_inner_nodes);
                    if(!canMatchDirection(center_node, outer_node)){ continue;}
                    if((center_node->position - outer_node->position).norm() > 5 ){continue;}
                    if (outer_node->position.y() <= center_node->position.y() &&
                        center_node->type == Node::NodeType::CenterLeft && (outer_node->type
                                                                            == Node::NodeType::OuterLoop)) {
                        continue;
                    } else if (outer_node->position.y() >= center_node->position.y() &&
                               center_node->type == Node::NodeType::CenterRight && (outer_node->type
                                                                                    == Node::NodeType::OuterLoop)) {
                        continue;
                    } else if (outer_node->position.y() <= center_node->position.y() &&
                               center_node->type == Node::NodeType::CenterRight && (outer_node->type
                                                                                    == Node::NodeType::InnerLoop)) {
                        continue;
                    } else if (outer_node->position.y() >= center_node->position.y() &&
                               center_node->type == Node::NodeType::CenterLeft && (outer_node->type
                                                                                   == Node::NodeType::InnerLoop)) {
                        continue;
                    }


                    std::cout << "Creating connection between nodes at: ("
                              << outer_node->position.x() << ", " << outer_node->position.y()
                              << ") and ("
                              << center_node->position.x() << ", " << center_node->position.y()
                              << ")" << std::endl;

                    // Create control point for Bezier curve
                    Eigen::Vector2d control_point = calculateBezierControlPoint(center_node, outer_node);

                    // Create a control node
                    Node *control_node = new Node(control_point,
                                                  center_node->orientation.slerp(0.5, outer_node->orientation));
                    //nodes.push_back(control_node);

                    // Create Bezier curve edges
                    std::vector<Eigen::Vector2d> control_points = {
                            center_node->position,
                            control_point,
                            outer_node->position,
                    };

                    // Calculate edge cost (approximate length of Bezier curve)
                    double edge_cost = (control_points[1] - control_points[0]).norm() +
                                       (control_points[2] - control_points[1]).norm();

                    // Create edge and update connections
                    Edge *new_edge = new Edge(center_node, outer_node, control_points, edge_cost);
                    edges.push_back(new_edge);
                    center_node->addSuccessor(outer_node);
                    outer_node->addPredecessor(center_node);


                }
            }
        }
    }

    Node* findClosestCompatibleNode(const Eigen::Vector2d& position, const Eigen::Quaterniond& orientation) {
        if (nodes.empty()) {
            return nullptr;
        }

        Node* closest_node = nullptr;
        double min_score = std::numeric_limits<double>::max();

        // Get yaw from input orientation
        double pose_yaw = getYaw(orientation);
        Eigen::Vector2d pose_direction(cos(pose_yaw), sin(pose_yaw));

        // Parameters for weighting distance vs orientation
        const double MAX_DISTANCE = 5.0;  // Maximum distance to consider
        const double DISTANCE_WEIGHT = 1.0;
        const double ORIENTATION_WEIGHT = 0.0;

        for (Node* node : nodes) {
            // Calculate distance score
            double distance = (position - node->position).norm();
            if (distance > MAX_DISTANCE) continue;  // Skip nodes that are too far

            double distance_score = distance / MAX_DISTANCE;  // Normalize to [0,1]

            // Calculate orientation score
            double node_yaw = getYaw(node->orientation);
            Eigen::Vector2d node_direction(cos(node_yaw), sin(node_yaw));
            double orientation_diff = 1.0 - std::abs(pose_direction.dot(node_direction));  // Normalize to [0,1]

            // Combine scores with weights
            double total_score = DISTANCE_WEIGHT * distance_score +
                                 ORIENTATION_WEIGHT * orientation_diff;

            if (total_score < min_score) {
                min_score = total_score;
                closest_node = node;
            }
        }

        return closest_node;
    }

    std::vector<Edge*> find_shortest_path(const Node* start, const Node* end) {

    }




        // if you want to add other two nodes uncomment this code
            /*
            // Process point2
            MapPoint point2 = dashed_lines[i].point2;
            Eigen::Vector2d dashed_position2(point2.getPosition().x(), point2.getPosition().y());

            // Find the nearest continuous point for point2
            MapPointContinuous continuousPoint2 = find_nearest_point(dashed_lines[i].point2, continuous_lines);
            Eigen::Vector2d continuous_position2(continuousPoint2.getPosition().x(), continuousPoint2.getPosition().y());

            // Midpoint for point2
            Eigen::Vector2d midpoint2 = (dashed_position2 + continuous_position2) / 2.0;
            Eigen::Quaterniond orientation2 = continuousPoint2.getOrientation();
            //nodes.emplace_back(midpoint2, orientation2);

            // Midpoint between point1 and point2
            Eigen::Vector2d midpoint_between_points = (midpoint1 + midpoint2) / 2.0;

            // Ensure both quaternions are normalized (just in case)
            Eigen::Quaterniond normQ1 = orientation1.normalized();
            Eigen::Quaterniond normQ2 = orientation2.normalized();

            // Compute the mean orientation using SLERP
            Eigen::Quaterniond orientation_between_points = normQ1.slerp(0.2, normQ2); //more importance to the first point orientation

            //nodes.emplace_back(midpoint_between_points, orientation_between_points, nodeType);
             */
// Getters
    const std::vector<Node*> getNodes() const {
        return nodes;
    }
    std::vector<Edge*> const getEdges(){return edges;}

};
