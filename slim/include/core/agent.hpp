
#pragma once

#include "types.hpp"
#include "task.hpp"
#include "task_pool.hpp"
#include "path_node.hpp"
#include "../environment/grid_map.hpp"
#include "../algorithms/destroy_operator.hpp"
#include "../algorithms/repair_operator.hpp"
#include "../algorithms/conflict_detector.hpp"
#include <memory>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <mutex>
#include <atomic>
#include <functional>

namespace lns_mapf {

struct OccupancyMessage {
    int agent_id;
    std::vector<SpaceTimePoint> path;
    double timestamp;
};

class Agent : public std::enable_shared_from_this<Agent> {
public:
    int agent_id;
    Position start_position;
    Position current_position;
    int current_time = 0;
    int comm_radius;

    GridMapPtr grid_map;
    TaskPoolPtr task_pool;

    TaskPtr current_task;
    Path current_path;
    std::vector<TaskPtr> future_tasks;
    std::vector<int> task_sequence;

    AgentMode mode = AgentMode::Planning;
    bool is_active = true;
    bool silent_mode = false;
    bool has_token = false;

    std::vector<std::shared_ptr<Agent>> neighbors;
    std::vector<std::shared_ptr<Agent>> all_agents;
    NeighborOccupancy neighbor_occupancy;

    std::unique_ptr<DestroyOperator> destroy_op;
    std::unique_ptr<RepairOperator> repair_op;

    int lns_iterations = 0;
    int token_rounds = 0;
    int effective_token_rounds = 0;
    int tasks_completed = 0;
    std::vector<int> completed_task_ids;
    int total_path_length = 0;
    std::vector<int> path_lengths;

    std::unordered_map<int, Path> path_history;
    std::unordered_map<int, Path> completed_paths;
    Path actual_trajectory;

    void update_future_paths_timestamps(int delta) {
        if (delta == 0) return;
        for (const auto& ft : future_tasks) {
            auto it = path_history.find(ft->task_id);
            if (it != path_history.end()) {
                for (auto& node : it->second) {
                    node.t += delta;
                }
            }
        }
    }

    double alpha = 1.0;
    double beta = 10000.0;
    double gamma = 50.0;

    std::atomic<bool> simulation_running{true};
    int convergence_threshold = 10;

    std::unordered_set<int> locked_task_ids;

    bool needs_repair_flag = false;

    Path pre_planned_path;
    int pre_plan_task_id = -1;
    int pre_plan_start_time = -1;
    bool pre_plan_valid = false;
    std::vector<std::pair<int, size_t>> pre_plan_constraint_versions;

    std::atomic<bool> pre_plan_pending{false};
    mutable std::mutex pre_plan_mutex;


    void clear_pre_plan_unlocked() {
        pre_planned_path.clear();
        pre_plan_task_id = -1;
        pre_plan_start_time = -1;
        pre_plan_valid = false;
        pre_plan_constraint_versions.clear();
        pre_plan_pending = false;
    }

    void clear_pre_plan() {
        std::lock_guard<std::mutex> lock(pre_plan_mutex);
        clear_pre_plan_unlocked();
    }

    Agent(int id, Position start_pos, GridMapPtr map, TaskPoolPtr pool, int radius = 15);

    void initialize_operators(RepairOperatorType repair_type = RepairOperatorType::Standard);

    void set_planner_type(PathPlannerType type);

    bool is_neighbor(const std::shared_ptr<Agent>& other) const;

    void execute_lns();

    void transfer_token();

    void gather_neighbor_occupancy();

    void broadcast_occupancy();

    void receive_message(const OccupancyMessage& msg);

    void execute_current_plan();

    double evaluate_current_solution() const;

    bool has_converged() const;

    void add_future_task(TaskPtr task, const Path& path);

    void release_future_task(TaskPtr task);

    Position get_end_position() const;

    int get_end_time() const;

    void set_locked_tasks(const std::unordered_set<int>& locked_ids);

private:
    std::mutex message_mutex_;
    std::queue<OccupancyMessage> message_queue_;
    RepairOperatorType repair_operator_type_ = RepairOperatorType::Standard;

    bool acquire_task_from_pool();
    bool handle_hard_conflicts();
    bool handle_soft_conflicts();
    bool handle_random_destroy();
    bool has_soft_conflicts_to_optimize() const;

    struct ConflictInfo {
        std::vector<std::pair<int, int>> conflicting_agents;  // (agent_id, task_id)
        SpaceTimePoint position;
    };
    std::optional<ConflictInfo> detect_path_history_conflicts() const;
    std::optional<ConflictInfo> detect_path_history_soft_conflicts() const;
};

using AgentPtr = std::shared_ptr<Agent>;

}  // namespace lns_mapf
