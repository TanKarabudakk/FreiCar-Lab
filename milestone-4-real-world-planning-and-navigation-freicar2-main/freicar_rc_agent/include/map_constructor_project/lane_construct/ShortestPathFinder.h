//
// Created by freicar on 12/1/24.
//

#include <vector>
#include <queue>
#include <unordered_map>
#include <limits>
#include <algorithm>
#include <stdexcept>
#include <eigen3/Eigen/Dense>
#include <vector>
#include <queue>
#include <unordered_map>
#include <limits>
#include <algorithm>
#include <stdexcept>
#include <unordered_set>

class ShortestPathFinder {
public:
    // Dijkstra's algorithm to find the shortest path between start and end nodes
    static std::vector<LaneGraph::Edge*> findShortestPath(LaneGraph::Node* start, LaneGraph::Node* end, LaneGraph lane_graph) {
        // Validate input
        if (!start || !end) {
            throw std::invalid_argument("Start or end node is null");
        }

        // Priority queue for Dijkstra's algorithm
        using PQElement = std::pair<double, LaneGraph::Node*>;
        std::priority_queue<PQElement, std::vector<PQElement>, std::greater<PQElement>> pq;

        // Distance and previous node maps
        std::unordered_map<LaneGraph::Node*, double> distances;
        std::unordered_map<LaneGraph::Node*, LaneGraph::Node*> previous;
        std::unordered_map<LaneGraph::Node*, LaneGraph::Edge*> previousEdge;

        // Initialize distances
        for (auto node : lane_graph.getNodes()) {
            distances[node] = std::numeric_limits<double>::infinity();
        }
        distances[start] = 0.0;

        // Start Dijkstra's algorithm
        pq.push({0.0, start});
        while (!pq.empty()) {
            auto [current_distance, current_node] = pq.top();
            pq.pop();

            // If we've reached the end node, we're done
            if (current_node == end) break;

            // If we've found a longer path, skip
            if (current_distance > distances[current_node]) continue;

            // Check all successor edges
            for (LaneGraph::Node* successor : current_node->successors) {
                // Find the corresponding edge
                LaneGraph::Edge* connection = findEdge(current_node, successor, lane_graph);
                if (!connection) continue;
                double distance = current_distance + connection->cost;
                // If we've found a shorter path
                if (distance < distances[successor]) {
                    distances[successor] = distance;
                    previous[successor] = current_node;
                    previousEdge[successor] = connection;
                    pq.push({distance, successor});
                }
            }
        }

        // Reconstruct the path
        return reconstructPath(start, end, previous, previousEdge);
    }

private:
    // Helper function to find an edge between two nodes
    static LaneGraph::Edge* findEdge(LaneGraph::Node* start, LaneGraph::Node* end, LaneGraph lane_graph) {
            // Find the corresponding edge
            for (LaneGraph::Edge* edge : getAllEdges(start, lane_graph)) {
                if (edge->start == start && edge->end == end) {
                    return edge;
                }

            }
        return nullptr;
    }

    // Reconstruct the path from start to end
    static std::vector<LaneGraph::Edge*> reconstructPath(
            LaneGraph::Node* start,
            LaneGraph::Node* end,
            const std::unordered_map<LaneGraph::Node*, LaneGraph::Node*>& previous,
            const std::unordered_map<LaneGraph::Node*, LaneGraph::Edge*>& previousEdge
    ) {
        std::vector<LaneGraph::Edge*> path;

        // If no path exists
        if (previous.find(end) == previous.end()) {
            std::cout << "NO PATH FOUND" <<std::endl;
            return path;
        }

        // Trace back from end to start
        LaneGraph::Node* current = end;
        while (current != start) {
            auto prevNode = previous.at(current);
            auto edge = previousEdge.at(current);
            path.push_back(edge);
            current = prevNode;
        }

        // Reverse the path to go from start to end
        std::reverse(path.begin(), path.end());
        return path;
    }

    // Collect all unique nodes reachable from the start node
    static std::vector<LaneGraph::Node*> getAllNodes(LaneGraph::Node* start) {
        std::unordered_set<LaneGraph::Node*> unique_nodes;
        std::vector<LaneGraph::Node*> to_explore = {start};

        while (!to_explore.empty()) {
            LaneGraph::Node* current = to_explore.back();
            to_explore.pop_back();

            if (unique_nodes.find(current) != unique_nodes.end()) continue;

            unique_nodes.insert(current);

            // Add successors to exploration
            for (LaneGraph::Node* successor : current->successors) {
                if (unique_nodes.find(successor) == unique_nodes.end()) {
                    to_explore.push_back(successor);
                }
            }
        }

        return std::vector<LaneGraph::Node*>(unique_nodes.begin(), unique_nodes.end());
    }

    // Collect all edges starting from the start node
    static std::vector<LaneGraph::Edge*> getAllEdges(LaneGraph::Node* start, LaneGraph lane_graph) {
        std::unordered_set<LaneGraph::Edge*> unique_edges;
        std::vector<LaneGraph::Node*> to_explore = {start};
        std::unordered_set<LaneGraph::Node*> explored_nodes;

        while (!to_explore.empty()) {
            LaneGraph::Node* current = to_explore.back();
            to_explore.pop_back();

            if (explored_nodes.find(current) != explored_nodes.end()) continue;
            explored_nodes.insert(current);

            // Add successors and their connecting edges
            for (LaneGraph::Node* successor : current->successors) {
                for (LaneGraph::Edge* potentialEdge : lane_graph.getEdges()) {
                    if (potentialEdge->start == current && potentialEdge->end == successor) {
                        unique_edges.insert(potentialEdge);

                        // Explore new successors
                        if (explored_nodes.find(successor) == explored_nodes.end()) {
                            to_explore.push_back(successor);
                        }
                    }
                }
            }
        }

        return std::vector<LaneGraph::Edge*>(unique_edges.begin(), unique_edges.end());
    }

};