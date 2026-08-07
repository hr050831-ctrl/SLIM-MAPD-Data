
#pragma once

#include "../core/types.hpp"
#include "../core/task.hpp"
#include "../core/task_pool.hpp"
#include "../core/path_node.hpp"
#include "path_planner.hpp"
#include "hash_sipp.hpp"
#include <random>
#include <memory>
#include <optional>
#include <algorithm>

namespace lns_mapf {

class Agent;

enum class PathPlannerType {
    SpaceTimeAStar,
    HashSIPP         ///< HashSIPP
};

struct TaskEvaluation {
    TaskPtr task;
    Path path;
    double cost;
    int hard_conflicts;
    int soft_conflicts;
};

class RepairOperator {
public:
    RepairOperator(Agent* agent, TaskPoolPtr task_pool,
                   InitialSolutionType solution_type = InitialSolutionType::ConflictAware);

    void set_global_occupancy(const std::vector<std::shared_ptr<Agent>>& all_agents);

    TaskPtr acquire_new_task();

    std::optional<TaskEvaluation> plan_and_evaluate(TaskPtr task);

    int repair_tasks_to_agents(const std::vector<TaskPtr>& destroyed_tasks,
                               std::vector<std::shared_ptr<Agent>>& agents);

    int repair_future_tasks(const std::vector<TaskPtr>& destroyed_tasks);

    void set_initial_solution_type(InitialSolutionType type) {
        initial_solution_type_ = type;
    }

    InitialSolutionType get_initial_solution_type() const {
        return initial_solution_type_;
    }

    void set_planner_type(PathPlannerType type) {
        planner_type_ = type;
    }

    PathPlannerType get_planner_type() const {
        return planner_type_;
    }

    double alpha = 1.0;
    double beta = 10000.0;
    double gamma = 50.0;

    int max_candidates = 10;

protected:
    Agent* agent_;
    TaskPoolPtr task_pool_;
    InitialSolutionType initial_solution_type_;
    PathPlannerType planner_type_ = PathPlannerType::HashSIPP;
    std::mt19937 rng_{std::random_device{}()};

    OccupancyMap global_occupancy_;
    bool occupancy_valid_ = false;

    TaskPtr select_from_pool();
    std::vector<TaskPtr> prefilter_candidates(const std::vector<TaskPtr>& tasks);
    double calculate_cost(const TaskEvaluation& eval) const;
    Position get_agent_end_position() const;
    int get_agent_end_time() const;
};

class TimeAwareRepairOperator : public RepairOperator {
public:
    TimeAwareRepairOperator(Agent* agent, TaskPoolPtr task_pool);

    TaskPtr acquire_new_task();

    double calculate_time_aware_cost(const TaskEvaluation& eval) const;

    double deadline_penalty = 100.0;
};

}  // namespace lns_mapf
