
#pragma once

#include "../core/types.hpp"
#include "../core/path_node.hpp"
#include "../environment/grid_map.hpp"
#include "path_planner.hpp"
#include <queue>
#include <unordered_set>
#include <unordered_map>
#include <memory>
#include <algorithm>
#include <limits>
#include <tuple>
#include <iostream>
#include <chrono>
#include <fstream>
#include <mutex>
#include <atomic>

namespace lns_mapf {


struct EdgeKey {
    int x1, y1, x2, y2, t;

    EdgeKey(int x1_, int y1_, int x2_, int y2_, int t_)
        : x1(x1_), y1(y1_), x2(x2_), y2(y2_), t(t_) {}

    bool operator==(const EdgeKey& other) const {
        return x1 == other.x1 && y1 == other.y1 &&
               x2 == other.x2 && y2 == other.y2 && t == other.t;
    }
};

struct EdgeKeyHash {
    size_t operator()(const EdgeKey& e) const {
        size_t h1 = std::hash<int>()(e.x1);
        size_t h2 = std::hash<int>()(e.y1);
        size_t h3 = std::hash<int>()(e.x2);
        size_t h4 = std::hash<int>()(e.y2);
        size_t h5 = std::hash<int>()(e.t);
        return h1 ^ (h2 << 4) ^ (h3 << 8) ^ (h4 << 12) ^ (h5 << 16);
    }
};


struct SIPPNode {
    int x, y, t;
    double g, h, f;
    std::shared_ptr<SIPPNode> parent;

    SIPPNode(int x_, int y_, int t_, double g_, double h_,
             std::shared_ptr<SIPPNode> p = nullptr)
        : x(x_), y(y_), t(t_), g(g_), h(h_), f(g_ + h_), parent(p) {}

    SpaceTimePoint to_tuple() const { return {x, y, t}; }
    Position to_position() const { return {x, y}; }
};

struct SIPPNodeCompare {
    bool operator()(const std::shared_ptr<SIPPNode>& a,
                    const std::shared_ptr<SIPPNode>& b) const {
        if (a->f != b->f) return a->f > b->f;
        if (a->h != b->h) return a->h > b->h;
        return a->t < b->t;
    }
};



struct SafeIntervalGapCollector {
    std::vector<int> gaps;
    std::mutex mutex;
    bool enabled = false;
    int start_timestep = 100;
    int end_timestep = 400;
    std::atomic<int> current_timestep{0};

    void add(int gap) {
        if (!enabled || gap <= 0) return;
        int ts = current_timestep.load();
        if (ts < start_timestep || ts > end_timestep) return;
        std::lock_guard<std::mutex> lock(mutex);
        gaps.push_back(gap);
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex);
        gaps.clear();
    }

    void enable(int start_ts = 100, int end_ts = 500) {
        enabled = true;
        start_timestep = start_ts;
        end_timestep = end_ts;
    }
    void disable() { enabled = false; }

    void set_current_timestep(int ts) {
        current_timestep.store(ts);
    }

    bool export_to_csv(const std::string& filename) const {
        std::ofstream file(filename);
        if (!file.is_open()) return false;
        file << "gap\n";
        for (int g : gaps) {
            file << g << "\n";
        }
        return true;
    }

    void print_stats() const {
        if (gaps.empty()) {
            std::cout << "[SafeIntervalGap] no data\n";
            return;
        }
        double sum = 0;
        int max_gap = 0;
        for (int g : gaps) {
            sum += g;
            if (g > max_gap) max_gap = g;
        }
        double mean = sum / gaps.size();
        std::cout << "[SafeIntervalGap] samples=" << gaps.size()
                  << ", mean=" << mean
                  << ", max=" << max_gap << "\n";
    }

    struct Statistics {
        size_t count = 0;
        double mean = 0;
        double median = 0;
        double percentile_95 = 0;
        int max_val = 0;
    };

    Statistics get_statistics() const {
        Statistics stats;
        if (gaps.empty()) return stats;

        stats.count = gaps.size();

        double sum = 0;
        for (int g : gaps) {
            sum += g;
            if (g > stats.max_val) stats.max_val = g;
        }
        stats.mean = sum / gaps.size();

        std::vector<int> sorted_gaps = gaps;
        std::sort(sorted_gaps.begin(), sorted_gaps.end());

        size_t n = sorted_gaps.size();
        if (n % 2 == 0) {
            stats.median = (sorted_gaps[n/2 - 1] + sorted_gaps[n/2]) / 2.0;
        } else {
            stats.median = sorted_gaps[n/2];
        }

        size_t p95_idx = static_cast<size_t>(n * 0.95);
        if (p95_idx >= n) p95_idx = n - 1;
        stats.percentile_95 = sorted_gaps[p95_idx];

        return stats;
    }
};

inline SafeIntervalGapCollector g_safe_interval_gap_collector;

class HashSIPP {
public:
    static constexpr int MAX_WAIT = 50;

    explicit HashSIPP(const GridMap& map) : grid_map_(map) {}

    void build_from_occupancy(const OccupancyMap& occupancy, int exclude_agent = -1) {
        vertex_occupied_.clear();
        edge_occupied_.clear();

        for (const auto& [stp, agents] : occupancy) {
            for (int agent_id : agents) {
                if (agent_id != exclude_agent) {
                    vertex_occupied_.insert(stp);
                    break;
                }
            }
        }

    }

    void set_vertex_occupied(const std::unordered_set<SpaceTimePoint, SpaceTimePointHash>& occupied) {
        vertex_occupied_ = occupied;
    }

    void add_vertex_occupied(int x, int y, int t) {
        vertex_occupied_.insert({x, y, t});
    }

    void add_edge_occupied(int x1, int y1, int x2, int y2, int t) {
        edge_occupied_.insert(EdgeKey(x1, y1, x2, y2, t));
    }

    void build_from_paths(const std::vector<std::pair<int, Path>>& paths, int exclude_agent = -1) {
        vertex_occupied_.clear();
        occupied_times_.clear();
        times_sorted_ = false;
        edge_occupied_.clear();

        for (const auto& [agent_id, path] : paths) {
            if (agent_id == exclude_agent) continue;
            if (path.empty()) continue;

            for (size_t i = 0; i < path.size(); ++i) {
                const auto& node = path[i];

                vertex_occupied_.insert({node.x, node.y, node.t});
                occupied_times_[{node.x, node.y}].push_back(node.t);

                if (i > 0) {
                    const auto& prev = path[i - 1];
                    if (prev.x != node.x || prev.y != node.y) {
                        edge_occupied_.insert(EdgeKey(node.x, node.y, prev.x, prev.y, prev.t));
                    }
                }
            }
        }
    }

    void clear() {
        vertex_occupied_.clear();
        occupied_times_.clear();
        times_sorted_ = false;
        edge_occupied_.clear();
        excluded_agent_ = -1;
    }

    void add_path_constraint(int agent_id, const Path& path) {
        if (agent_id == excluded_agent_) return;
        if (path.empty()) return;

        times_sorted_ = false;

        for (size_t i = 0; i < path.size(); ++i) {
            const auto& node = path[i];

            vertex_occupied_.insert({node.x, node.y, node.t});
            occupied_times_[{node.x, node.y}].push_back(node.t);

            if (i > 0) {
                const auto& prev = path[i - 1];
                if (prev.x != node.x || prev.y != node.y) {
                    edge_occupied_.insert(EdgeKey(node.x, node.y, prev.x, prev.y, prev.t));
                }
            }
        }
    }

    void set_excluded_agent(int agent_id) {
        excluded_agent_ = agent_id;
    }

    int get_excluded_agent() const {
        return excluded_agent_;
    }

    PlanResult plan(const Position& start, const Position& goal,
                    int start_time, int task_id,
                    NodeType start_type = NodeType::Waypoint,
                    NodeType goal_type = NodeType::Waypoint) {
        // Ensure occupancy times are sorted before searching.
        finalize();

        best_g_.clear();

        int manhattan = grid_map_.manhattan_distance(start, goal);
        int max_time = start_time + std::max(500, manhattan * 5);

        std::priority_queue<std::shared_ptr<SIPPNode>,
                           std::vector<std::shared_ptr<SIPPNode>>,
                           SIPPNodeCompare> open_set;

        double h = heuristic(start, goal);
        auto start_node = std::make_shared<SIPPNode>(
            start.x, start.y, start_time, 0, h);

        if (is_vertex_occupied(start.x, start.y, start_time)) {
            int safe_time = find_earliest_safe_time(start.x, start.y, start_time);
            if (safe_time < 0 || safe_time > start_time + MAX_WAIT) {
                return PlanResult{false, {}, 0, 0, 0};
            }
            start_node = std::make_shared<SIPPNode>(
                start.x, start.y, safe_time, safe_time - start_time, h);
        }

        open_set.push(start_node);
        best_g_[start_node->to_tuple()] = start_node->g;

        while (!open_set.empty()) {
            auto current = open_set.top();
            open_set.pop();

            // Return as soon as the goal is reached.
            if (current->x == goal.x && current->y == goal.y) {
                return build_result(current, task_id, start_type, goal_type);
            }

            if (current->t >= max_time) continue;

            SpaceTimePoint current_key = current->to_tuple();
            auto it = best_g_.find(current_key);
            if (it != best_g_.end() && it->second < current->g) {
                continue;
            }

            expand_neighbors(current, goal, task_id, open_set);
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

    size_t vertex_occupied_count() const { return vertex_occupied_.size(); }

    size_t edge_occupied_count() const { return edge_occupied_.size(); }

private:
    const GridMap& grid_map_;

    int excluded_agent_ = -1;

    std::unordered_set<SpaceTimePoint, SpaceTimePointHash> vertex_occupied_;

    std::unordered_map<Position, std::vector<int>, PositionHash> occupied_times_;

    bool times_sorted_ = false;

    std::unordered_set<EdgeKey, EdgeKeyHash> edge_occupied_;

    std::unordered_map<SpaceTimePoint, double, SpaceTimePointHash> best_g_;

    double heuristic(const Position& from, const Position& to) const {
        return static_cast<double>(grid_map_.manhattan_distance(from, to));
    }

    bool is_vertex_occupied(int x, int y, int t) const {
        return vertex_occupied_.count({x, y, t}) > 0;
    }

    bool is_edge_occupied(int x1, int y1, int x2, int y2, int t) const {
        return edge_occupied_.count(EdgeKey(x1, y1, x2, y2, t)) > 0;
    }

    void finalize() {
        if (times_sorted_) return;
        for (auto& [pos, times] : occupied_times_) {
            if (times.size() > 1) {
                std::sort(times.begin(), times.end());
                times.erase(std::unique(times.begin(), times.end()), times.end());
            }
        }
        times_sorted_ = true;
    }

    int find_earliest_safe_time(int x, int y, int earliest) const {
        auto it = occupied_times_.find({x, y});
        if (it == occupied_times_.end() || it->second.empty()) {
            return earliest;
        }

        const auto& times = it->second;
        int max_time = earliest + MAX_WAIT;

        auto lower = std::lower_bound(times.begin(), times.end(), earliest);

        int t = earliest;
        while (t <= max_time) {
            if (lower == times.end()) {
                return t;
            }

            if (t < *lower) {
                return t;
            }

            ++t;
            while (lower != times.end() && *lower < t) {
                ++lower;
            }
        }

        return -1;
    }

    bool is_safe_during(int x, int y, int from_time, int to_time) const {
        auto it = occupied_times_.find({x, y});
        if (it == occupied_times_.end() || it->second.empty()) {
            return true;
        }

        const auto& times = it->second;

        auto lower = std::lower_bound(times.begin(), times.end(), from_time);

        if (lower == times.end()) {
            return true;
        }

        if (*lower > to_time) {
            return true;
        }

        return false;
    }

    void expand_neighbors(const std::shared_ptr<SIPPNode>& current,
                          const Position& goal, int task_id,
                          std::priority_queue<std::shared_ptr<SIPPNode>,
                                             std::vector<std::shared_ptr<SIPPNode>>,
                                             SIPPNodeCompare>& open_set) {
        auto neighbors = grid_map_.get_neighbors(current->x, current->y, true);

        for (const auto& neighbor : neighbors) {
            int nx = neighbor.x, ny = neighbor.y;
            int nt = current->t + 1;

            bool is_wait_action = (nx == current->x && ny == current->y);

            if (is_vertex_occupied(nx, ny, nt)) {
                int safe_time = find_earliest_safe_time(nx, ny, nt);
                if (safe_time < 0 || safe_time > current->t + MAX_WAIT) {
                    continue;
                }

                int gap = safe_time - nt;
                if (gap > 0) {
                    g_safe_interval_gap_collector.add(gap);
                }

                if (safe_time > nt && !is_safe_during(current->x, current->y, nt, safe_time - 1)) {
                    continue;
                }
                nt = safe_time;
            }

            if (!is_wait_action) {
                if (is_edge_occupied(current->x, current->y, nx, ny, nt - 1)) {
                    continue;
                }
            }

            SpaceTimePoint next_key{nx, ny, nt};
            double new_g = current->g + (nt - current->t);
            auto it = best_g_.find(next_key);
            if (it != best_g_.end() && it->second <= new_g) {
                continue;
            }
            best_g_[next_key] = new_g;

            double new_h = heuristic({nx, ny}, goal);
            auto next_node = std::make_shared<SIPPNode>(
                nx, ny, nt, new_g, new_h, current);
            open_set.push(next_node);
        }
    }

    PlanResult build_result(std::shared_ptr<SIPPNode> goal_node, int task_id,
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

        Path filled_path;
        for (size_t i = 0; i < path.size(); ++i) {
            filled_path.push_back(path[i]);

            if (i + 1 < path.size()) {
                int time_gap = path[i + 1].t - path[i].t;
                if (time_gap > 1) {
                    for (int t = path[i].t + 1; t < path[i + 1].t; ++t) {
                        filled_path.emplace_back(path[i].x, path[i].y, t,
                                                NodeType::Waypoint, task_id);
                    }
                }
            }
        }

        return PlanResult{
            true,
            filled_path,
            0,
            0,
            static_cast<double>(filled_path.size())
        };
    }
};

}  // namespace lns_mapf
