
#include "algorithms/repair_operator.hpp"
#include "core/agent.hpp"
#include <iostream>
#include <algorithm>

namespace lns_mapf {

RepairOperator::RepairOperator(Agent* agent, TaskPoolPtr task_pool, InitialSolutionType solution_type)
    : agent_(agent)
    , task_pool_(task_pool)
    , initial_solution_type_(solution_type) {}

void RepairOperator::set_global_occupancy(const std::vector<std::shared_ptr<Agent>>& all_agents) {
    global_occupancy_.clear();

    for (const auto& agent : all_agents) {
        if (agent->agent_id == agent_->agent_id) continue;

        if (agent->mode == AgentMode::Planning) {
            for (const auto& node : agent->current_path) {
                global_occupancy_[node.to_tuple()].insert(agent->agent_id);
            }
        } else {
            for (const auto& node : agent->current_path) {
                global_occupancy_[node.to_tuple()].insert(agent->agent_id);
            }
            for (const auto& [task_id, path] : agent->path_history) {
                for (const auto& node : path) {
                    global_occupancy_[node.to_tuple()].insert(agent->agent_id);
                }
            }
        }
    }

    occupancy_valid_ = true;
}

TaskPtr RepairOperator::acquire_new_task() {
    return select_from_pool();
}

TaskPtr RepairOperator::select_from_pool() {
    auto available_tasks = task_pool_->get_all_tasks();
    if (available_tasks.empty()) return nullptr;

    auto candidates = prefilter_candidates(available_tasks);
    if (candidates.empty()) return nullptr;

    TaskPtr best_task = nullptr;
    double best_cost = std::numeric_limits<double>::max();
    Path best_path;

    for (const auto& task : candidates) {
        auto eval = plan_and_evaluate(task);
        if (!eval) continue;

        double cost = calculate_cost(*eval);
        if (cost < best_cost) {
            best_cost = cost;
            best_task = task;
            best_path = eval->path;
        }
    }

    if (best_task) {
        task_pool_->remove_task(best_task);

        best_task->planned_path = best_path;
        best_task->status = TaskStatus::Assigned;

        std::cout << "[Agent " << agent_->agent_id << "] assigned task " << best_task->task_id
                  << ", path_length=" << best_path.size() << std::endl;
    }

    return best_task;
}

std::vector<TaskPtr> RepairOperator::prefilter_candidates(const std::vector<TaskPtr>& tasks) {
    if (tasks.size() <= static_cast<size_t>(max_candidates)) {
        return tasks;
    }

    Position end_pos = get_agent_end_position();
    std::vector<std::pair<double, TaskPtr>> scored_tasks;

    for (const auto& task : tasks) {
        if (!agent_->grid_map->is_reachable(end_pos, task->pickup_location)) {
            continue;
        }
        if (!agent_->grid_map->is_reachable(task->pickup_location, task->delivery_location)) {
            continue;
        }

        double dist = manhattan_distance(end_pos, task->pickup_location) +
                      manhattan_distance(task->pickup_location, task->delivery_location);
        scored_tasks.emplace_back(dist, task);
    }

    std::sort(scored_tasks.begin(), scored_tasks.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });

    std::vector<TaskPtr> result;
    for (size_t i = 0; i < std::min(scored_tasks.size(), static_cast<size_t>(max_candidates)); ++i) {
        result.push_back(scored_tasks[i].second);
    }

    return result;
}

std::optional<TaskEvaluation> RepairOperator::plan_and_evaluate(TaskPtr task) {
    Position start_pos = get_agent_end_position();
    int start_time = get_agent_end_time();

    PlanResult result;

    if (planner_type_ == PathPlannerType::HashSIPP) {
        HashSIPP planner(*agent_->grid_map);

        std::vector<std::pair<int, Path>> other_paths;
        for (const auto& other_agent : agent_->all_agents) {
            if (other_agent->agent_id == agent_->agent_id) continue;

            Path full_path;
            if (other_agent->current_task) {
                auto it = other_agent->path_history.find(other_agent->current_task->task_id);
                if (it != other_agent->path_history.end() && !it->second.empty()) {
                    full_path = it->second;
                } else if (!other_agent->current_path.empty()) {
                    full_path = other_agent->current_path;
                }
            } else if (!other_agent->current_path.empty()) {
                full_path = other_agent->current_path;
            }

            if (!full_path.empty()) {
                Path future_path;
                for (const auto& node : full_path) {
                    if (node.t >= start_time) {
                        future_path.push_back(node);
                    }
                }
                if (future_path.empty() || future_path.front().t > start_time) {
                    future_path.insert(future_path.begin(),
                        PathNode(other_agent->current_position.x,
                                other_agent->current_position.y,
                                start_time,
                                NodeType::Waypoint, -1));
                }
                if (!future_path.empty()) {
                    other_paths.emplace_back(other_agent->agent_id, future_path);
                }
            }
        }
        planner.build_from_paths(other_paths, agent_->agent_id);

        result = planner.plan_with_waypoint(
            start_pos, task->pickup_location, task->delivery_location,
            start_time, task->task_id);
    } else if (initial_solution_type_ == InitialSolutionType::ConflictAware) {
        BasicSpaceTimeAStar planner(*agent_->grid_map, global_occupancy_);
        result = planner.plan_with_waypoint(
            start_pos, task->pickup_location, task->delivery_location,
            start_time, task->task_id);
    } else {
        FastGreedyPlanner planner(*agent_->grid_map);
        result = planner.plan_with_waypoint(
            start_pos, task->pickup_location, task->delivery_location,
            start_time, task->task_id);
    }

    if (!result.success) return std::nullopt;

    return TaskEvaluation{
        task,
        result.path,
        result.cost,
        result.hard_conflicts,
        result.soft_conflicts
    };
}

double RepairOperator::calculate_cost(const TaskEvaluation& eval) const {
    return alpha * eval.cost +
           beta * eval.hard_conflicts +
           gamma * eval.soft_conflicts;
}

Position RepairOperator::get_agent_end_position() const {
    return agent_->get_end_position();
}

int RepairOperator::get_agent_end_time() const {
    return agent_->get_end_time();
}

int RepairOperator::repair_tasks_to_agents(const std::vector<TaskPtr>& destroyed_tasks,
                                            std::vector<std::shared_ptr<Agent>>& agents) {
    int repaired_count = 0;

    for (const auto& task : destroyed_tasks) {
        bool assigned = false;
        std::shared_ptr<Agent> best_agent = nullptr;
        Path best_path;
        double best_cost = std::numeric_limits<double>::infinity();

        set_global_occupancy(agents);

        for (auto& agent : agents) {
            if (!agent->is_active) continue;

            Position start_pos = agent->get_end_position();
            int start_time = agent->get_end_time();

            PlanResult result;

            if (planner_type_ == PathPlannerType::HashSIPP) {
                HashSIPP planner(*agent->grid_map);

                std::vector<std::pair<int, Path>> other_paths;
                for (const auto& other_agent : agents) {
                    if (other_agent->agent_id == agent->agent_id) continue;

                    Path full_path;
                    if (other_agent->current_task) {
                        auto it = other_agent->path_history.find(other_agent->current_task->task_id);
                        if (it != other_agent->path_history.end() && !it->second.empty()) {
                            full_path = it->second;
                        } else if (!other_agent->current_path.empty()) {
                            full_path = other_agent->current_path;
                        }
                    } else if (!other_agent->current_path.empty()) {
                        full_path = other_agent->current_path;
                    }

                    if (!full_path.empty()) {
                        Path future_path;
                        for (const auto& node : full_path) {
                            if (node.t >= start_time) {
                                future_path.push_back(node);
                            }
                        }
                        if (future_path.empty() || future_path.front().t > start_time) {
                            future_path.insert(future_path.begin(),
                                PathNode(other_agent->current_position.x,
                                        other_agent->current_position.y,
                                        start_time,
                                        NodeType::Waypoint, -1));
                        }
                        if (!future_path.empty()) {
                            other_paths.emplace_back(other_agent->agent_id, future_path);
                        }
                    }
                }
                planner.build_from_paths(other_paths, agent->agent_id);

                result = planner.plan_with_waypoint(
                    start_pos, task->pickup_location, task->delivery_location,
                    start_time, task->task_id);
            } else if (initial_solution_type_ == InitialSolutionType::ConflictAware) {
                BasicSpaceTimeAStar planner(*agent->grid_map, global_occupancy_);
                result = planner.plan_with_waypoint(
                    start_pos, task->pickup_location, task->delivery_location,
                    start_time, task->task_id);
            } else {
                FastGreedyPlanner planner(*agent->grid_map);
                result = planner.plan_with_waypoint(
                    start_pos, task->pickup_location, task->delivery_location,
                    start_time, task->task_id);
            }

            if (!result.success) continue;

            if (result.hard_conflicts > 0) continue;

            double cost = alpha * result.cost +
                          beta * result.hard_conflicts +
                          gamma * result.soft_conflicts;

            if (cost < best_cost) {
                best_cost = cost;
                best_agent = agent;
                best_path = result.path;
            }
        }

        if (best_agent) {
            if (!best_agent->current_task) {
                best_agent->current_task = task;
                best_agent->current_path = best_path;
            } else {
                best_agent->future_tasks.push_back(task);
            }

            best_agent->path_history[task->task_id] = best_path;
            best_agent->task_sequence.push_back(task->task_id);
            task->planned_path = best_path;
            task->status = TaskStatus::Assigned;
            assigned = true;
            ++repaired_count;

            std::cout << "  [Repair] task " << task->task_id << " -> agent " << best_agent->agent_id
                      << " (path_length=" << best_path.size() << ")" << std::endl;
        }

        if (!assigned) {
            task_pool_->add_task(task);
            std::cout << "  [Warning] Task " << task->task_id
                      << " could not be assigned and was returned to the pool" << std::endl;
        }
    }

    return repaired_count;
}

int RepairOperator::repair_future_tasks(const std::vector<TaskPtr>& destroyed_tasks) {
    int repaired_count = 0;

    for (const auto& task : destroyed_tasks) {
        auto eval = plan_and_evaluate(task);
        if (eval) {
            agent_->add_future_task(task, eval->path);
            ++repaired_count;
        } else {
            task_pool_->add_task(task);
        }
    }

    return repaired_count;
}

// ==================== TimeAwareRepairOperator ====================

TimeAwareRepairOperator::TimeAwareRepairOperator(Agent* agent, TaskPoolPtr task_pool)
    : RepairOperator(agent, task_pool, InitialSolutionType::ConflictAware) {}

TaskPtr TimeAwareRepairOperator::acquire_new_task() {
    auto available_tasks = task_pool_->get_all_tasks();
    if (available_tasks.empty()) return nullptr;

    auto candidates = prefilter_candidates(available_tasks);
    if (candidates.empty()) return nullptr;

    TaskPtr best_task = nullptr;
    double best_cost = std::numeric_limits<double>::max();
    Path best_path;

    for (const auto& task : candidates) {
        auto eval = plan_and_evaluate(task);
        if (!eval) continue;

        double cost = calculate_time_aware_cost(*eval);
        if (cost < best_cost) {
            best_cost = cost;
            best_task = task;
            best_path = eval->path;
        }
    }

    if (best_task) {
        task_pool_->remove_task(best_task);
        best_task->planned_path = best_path;
        best_task->status = TaskStatus::Assigned;
    }

    return best_task;
}

double TimeAwareRepairOperator::calculate_time_aware_cost(const TaskEvaluation& eval) const {
    double base_cost = calculate_cost(eval);

    if (eval.task->deadline && !eval.path.empty()) {
        int completion_time = eval.path.back().t;
        int violation = eval.task->get_deadline_violation(completion_time);
        base_cost += deadline_penalty * violation;
    }

    return base_cost;
}

}  // namespace lns_mapf
