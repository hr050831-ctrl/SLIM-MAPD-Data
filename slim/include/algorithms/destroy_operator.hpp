
#pragma once

#include "../core/types.hpp"
#include "../core/task.hpp"
#include "../core/path_node.hpp"
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <algorithm>

namespace lns_mapf {

class Agent;

class DestroyOperator {
public:
    explicit DestroyOperator(Agent* agent);

    void set_global_occupancy(const std::vector<std::shared_ptr<Agent>>& all_agents);

    struct ConflictInfo {
        SpaceTimePoint position;
        std::unordered_map<int, int> agents;  // agent_id -> task_id
    };
    std::vector<ConflictInfo> detect_all_hard_conflicts() const;

    std::unordered_map<int, std::vector<int>> destroy_global();

    std::unordered_map<int, std::vector<int>> detect_conflicts_for_agent(int target_agent_id) const;

    std::vector<int> get_agents_with_conflicts() const;

    std::vector<TaskPtr> destroy();

    void set_locked_task_ids(const std::unordered_set<int>& locked_ids) {
        locked_task_ids_ = locked_ids;
    }

    int conflict_threshold = 200;
    int path_length_threshold = 50;

private:
    Agent* agent_;
    std::mt19937 rng_{std::random_device{}()};

    DetailedOccupancyMap global_occupancy_cache_;
    bool cache_valid_ = false;
    std::vector<std::shared_ptr<Agent>> all_agents_;

    std::unordered_set<int> locked_task_ids_;

    bool should_destroy_task();
    bool should_destroy_future_tasks();
    std::vector<TaskPtr> destroy_current_task();
    std::vector<TaskPtr> destroy_future_tasks();

    bool conflict_driven_decision();
    bool cost_driven_decision();
    bool conflict_driven_decision_future();
    bool cost_driven_decision_future();

    double compute_conflict_score() const;
    double compute_conflict_score_for_path(const Path& path) const;
    double compute_conflict_with_global_occupancy(const Path& path) const;
};

}  // namespace lns_mapf
