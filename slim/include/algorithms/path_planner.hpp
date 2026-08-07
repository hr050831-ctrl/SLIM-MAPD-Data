
#pragma once

#include "../core/types.hpp"
#include "../core/path_node.hpp"
#include "../core/task.hpp"
#include "../environment/grid_map.hpp"
#include <queue>
#include <unordered_set>
#include <memory>
#include <algorithm>
#include <limits>

namespace lns_mapf {

struct PlanResult {
    bool success = false;
    Path path;
    int hard_conflicts = 0;
    int soft_conflicts = 0;
    double cost = 0.0;

    size_t path_length() const { return path.size(); }
};

struct AStarNode {
    int x, y, t;
    double f, g, h;                 ///< f=g+h
    std::shared_ptr<AStarNode> parent;

    AStarNode(int x_, int y_, int t_, double g_, double h_,
              std::shared_ptr<AStarNode> p = nullptr)
        : x(x_), y(y_), t(t_), g(g_), h(h_), f(g_ + h_), parent(p) {}

    SpaceTimePoint to_tuple() const { return {x, y, t}; }

    Position to_position() const { return {x, y}; }
};

struct AStarNodeCompare {
    bool operator()(const std::shared_ptr<AStarNode>& a,
                    const std::shared_ptr<AStarNode>& b) const {
        if (a->f != b->f) return a->f > b->f;
        return a->h > b->h;
    }
};

class BasicSpaceTimeAStar {
public:
    BasicSpaceTimeAStar(const GridMap& map, const OccupancyMap& occupancy = {})
        : grid_map_(map), occupancy_(occupancy) {}

    void set_occupancy(const OccupancyMap& occupancy) {
        occupancy_ = occupancy;
    }

    PlanResult plan(const Position& start, const Position& goal,
                    int start_time, int task_id,
                    NodeType start_type = NodeType::Waypoint,
                    NodeType goal_type = NodeType::Waypoint) {
        int manhattan = grid_map_.manhattan_distance(start, goal);
        int max_time = start_time + std::max(500, manhattan * 5);

        std::priority_queue<std::shared_ptr<AStarNode>,
                           std::vector<std::shared_ptr<AStarNode>>,
                           AStarNodeCompare> open_set;

        std::unordered_set<SpaceTimePoint, SpaceTimePointHash> closed_set;

        double h = heuristic(start, goal);
        auto start_node = std::make_shared<AStarNode>(
            start.x, start.y, start_time, 0, h);
        open_set.push(start_node);

        while (!open_set.empty()) {
            auto current = open_set.top();
            open_set.pop();

            if (current->x == goal.x && current->y == goal.y) {
                return build_result(current, task_id, start_type, goal_type);
            }

            SpaceTimePoint current_key = current->to_tuple();
            if (closed_set.count(current_key)) continue;
            closed_set.insert(current_key);

            if (current->t >= max_time) continue;

            auto neighbors = grid_map_.get_neighbors(current->x, current->y, true);
            for (const auto& neighbor : neighbors) {
                int nx = neighbor.x, ny = neighbor.y;
                int nt = current->t + 1;
                SpaceTimePoint next_key{nx, ny, nt};

                if (closed_set.count(next_key)) continue;

                auto [hard, soft] = count_conflicts(nx, ny, nt);
                if (hard > 0) continue;

                double move_cost = 1.0;
                double conflict_penalty = soft * 0.1;
                double new_g = current->g + move_cost + conflict_penalty;
                double new_h = heuristic({nx, ny}, goal);

                auto next_node = std::make_shared<AStarNode>(
                    nx, ny, nt, new_g, new_h, current);
                open_set.push(next_node);
            }
        }

        return PlanResult{false, {}, 0, 0, 0};
    }

    PlanResult plan_with_waypoint(const Position& start, const Position& waypoint,
                                   const Position& goal, int start_time, int task_id) {
        auto result1 = plan(start, waypoint, start_time, task_id,
                           NodeType::Start, NodeType::Pickup);
        if (!result1.success) return result1;

        int waypoint_time = result1.path.empty() ? start_time :
                           result1.path.back().t;
        auto result2 = plan(waypoint, goal, waypoint_time, task_id,
                           NodeType::Pickup, NodeType::Delivery);
        if (!result2.success) return result2;

        Path combined_path = result1.path;
        if (!result2.path.empty()) {
            combined_path.insert(combined_path.end(),
                                result2.path.begin() + 1, result2.path.end());
        }

        return PlanResult{
            true,
            combined_path,
            result1.hard_conflicts + result2.hard_conflicts,
            result1.soft_conflicts + result2.soft_conflicts,
            result1.cost + result2.cost
        };
    }

private:
    const GridMap& grid_map_;
    OccupancyMap occupancy_;

    double heuristic(const Position& from, const Position& to) const {
        return static_cast<double>(grid_map_.manhattan_distance(from, to));
    }

    std::pair<int, int> count_conflicts(int x, int y, int t) const {
        int hard = 0, soft = 0;
        SpaceTimePoint key{x, y, t};

        auto it = occupancy_.find(key);
        if (it != occupancy_.end() && !it->second.empty()) {
            hard = static_cast<int>(it->second.size());
        }

        for (int dx = -2; dx <= 2; ++dx) {
            for (int dy = -2; dy <= 2; ++dy) {
                if (std::abs(dx) + std::abs(dy) > 2) continue;
                for (int dt = -2; dt <= 2; ++dt) {
                    if (dx == 0 && dy == 0 && dt == 0) continue;
                    SpaceTimePoint neighbor{x + dx, y + dy, t + dt};
                    auto nit = occupancy_.find(neighbor);
                    if (nit != occupancy_.end()) {
                        soft += static_cast<int>(nit->second.size());
                    }
                }
            }
        }

        return {hard, soft};
    }

    PlanResult build_result(std::shared_ptr<AStarNode> goal_node, int task_id,
                            NodeType start_type, NodeType goal_type) {
        Path path;
        auto node = goal_node;

        while (node) {
            NodeType type = NodeType::Waypoint;
            if (!node->parent) {
                type = start_type;
            } else if (node->x == goal_node->x && node->y == goal_node->y &&
                       node->t == goal_node->t) {
                type = goal_type;
            }

            path.emplace_back(node->x, node->y, node->t, type, task_id);
            node = node->parent;
        }

        std::reverse(path.begin(), path.end());

        int hard = 0, soft = 0;
        for (const auto& n : path) {
            auto [h, s] = count_conflicts(n.x, n.y, n.t);
            hard += h;
            soft += s;
        }

        return PlanResult{true, path, hard, soft, static_cast<double>(path.size())};
    }
};

class FastGreedyPlanner {
public:
    explicit FastGreedyPlanner(const GridMap& map) : grid_map_(map) {}

    PlanResult plan(const Position& start, const Position& goal,
                    int start_time, int task_id,
                    NodeType start_type = NodeType::Waypoint,
                    NodeType goal_type = NodeType::Waypoint) {
        struct SpatialNode {
            int x, y;
            double f, g, h;
            std::shared_ptr<SpatialNode> parent;

            SpatialNode(int x_, int y_, double g_, double h_,
                       std::shared_ptr<SpatialNode> p = nullptr)
                : x(x_), y(y_), g(g_), h(h_), f(g_ + h_), parent(p) {}
        };

        auto cmp = [](const std::shared_ptr<SpatialNode>& a,
                      const std::shared_ptr<SpatialNode>& b) {
            return a->f > b->f;
        };

        std::priority_queue<std::shared_ptr<SpatialNode>,
                           std::vector<std::shared_ptr<SpatialNode>>,
                           decltype(cmp)> open_set(cmp);

        std::unordered_set<int> closed_set;  // x * 10000 + y

        auto hash_pos = [](int x, int y) { return x * 10000 + y; };

        double h = grid_map_.manhattan_distance(start, goal);
        auto start_node = std::make_shared<SpatialNode>(start.x, start.y, 0, h);
        open_set.push(start_node);

        while (!open_set.empty()) {
            auto current = open_set.top();
            open_set.pop();

            if (current->x == goal.x && current->y == goal.y) {
                Path path;
                auto node = current;
                while (node) {
                    path.emplace_back(node->x, node->y, 0, NodeType::Waypoint, task_id);
                    node = node->parent;
                }
                std::reverse(path.begin(), path.end());

                int t = start_time;
                for (size_t i = 0; i < path.size(); ++i) {
                    path[i].t = t++;
                    if (i == 0) {
                        path[i].node_type = start_type;
                    } else if (i == path.size() - 1) {
                        path[i].node_type = goal_type;
                    }
                }

                return PlanResult{true, path, 0, 0, static_cast<double>(path.size())};
            }

            int key = hash_pos(current->x, current->y);
            if (closed_set.count(key)) continue;
            closed_set.insert(key);

            for (const auto& neighbor : grid_map_.get_neighbors(current->x, current->y, false)) {
                int nkey = hash_pos(neighbor.x, neighbor.y);
                if (closed_set.count(nkey)) continue;

                double new_g = current->g + 1.0;
                double new_h = grid_map_.manhattan_distance(neighbor, goal);
                auto next = std::make_shared<SpatialNode>(
                    neighbor.x, neighbor.y, new_g, new_h, current);
                open_set.push(next);
            }
        }

        return PlanResult{false, {}, 0, 0, 0};
    }

    PlanResult plan_with_waypoint(const Position& start, const Position& waypoint,
                                   const Position& goal, int start_time, int task_id) {
        auto result1 = plan(start, waypoint, start_time, task_id,
                           NodeType::Start, NodeType::Pickup);
        if (!result1.success) return result1;

        int waypoint_time = result1.path.empty() ? start_time :
                           result1.path.back().t;
        auto result2 = plan(waypoint, goal, waypoint_time, task_id,
                           NodeType::Pickup, NodeType::Delivery);
        if (!result2.success) return result2;

        Path combined_path = result1.path;
        if (!result2.path.empty()) {
            combined_path.insert(combined_path.end(),
                                result2.path.begin() + 1, result2.path.end());
        }

        return PlanResult{true, combined_path, 0, 0,
                         static_cast<double>(combined_path.size())};
    }

private:
    const GridMap& grid_map_;
};

}  // namespace lns_mapf
