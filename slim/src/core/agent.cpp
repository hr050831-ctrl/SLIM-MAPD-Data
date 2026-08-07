
#include "core/agent.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <random>
#include <unordered_set>

namespace lns_mapf {

Agent::Agent(int id, Position start_pos, GridMapPtr map, TaskPoolPtr pool, int radius)
    : agent_id(id)
    , start_position(start_pos)
    , current_position(start_pos)
    , comm_radius(radius)
    , grid_map(map)
    , task_pool(pool) {}

void Agent::initialize_operators(RepairOperatorType repair_type) {
    repair_operator_type_ = repair_type;
    destroy_op = std::make_unique<DestroyOperator>(this);

    if (repair_type == RepairOperatorType::TimeAware) {
        repair_op = std::make_unique<TimeAwareRepairOperator>(this, task_pool);
    } else {
        repair_op = std::make_unique<RepairOperator>(this, task_pool);
    }
}

void Agent::set_planner_type(PathPlannerType type) {
    if (repair_op) {
        repair_op->set_planner_type(type);
    }
}

bool Agent::is_neighbor(const std::shared_ptr<Agent>& other) const {
    if (!other || other->agent_id == agent_id) return false;

    double distance = euclidean_distance(current_position, other->current_position);
    return distance <= comm_radius;
}

void Agent::execute_lns() {
    if (!simulation_running) return;

    ++token_rounds;

    bool has_work = current_task || !task_pool->is_empty();
    if (has_work) {
        ++effective_token_rounds;
        if (!silent_mode) {
            std::cout << "[Agent " << agent_id << "] token_round=" << token_rounds
                      << ", starting LNS (mode=" << agent_mode_to_string(mode) << ")" << std::endl;
        }
    }

    gather_neighbor_occupancy();

    if (!all_agents.empty()) {
        destroy_op->set_global_occupancy(all_agents);
        repair_op->set_global_occupancy(all_agents);
    }

    double current_cost = evaluate_current_solution();
    bool task_switched = false;

    if (mode == AgentMode::Planning) {
        if (!task_pool->is_empty()) {
            task_switched = acquire_task_from_pool();
        }
        else if (has_soft_conflicts_to_optimize()) {
            static std::mt19937 rng(std::random_device{}());
            std::uniform_real_distribution<> dist(0.0, 1.0);
            double rand = dist(rng);

            if (rand < 0.50) {
                task_switched = handle_hard_conflicts();
            } else if (rand < 0.95) {
                task_switched = handle_soft_conflicts();
            } else {
                task_switched = handle_random_destroy();
            }
        }
    } else if (mode == AgentMode::Executing) {
        if (!current_task && !task_pool->is_empty()) {
            auto new_task = repair_op->acquire_new_task();
            if (new_task) {
                current_task = new_task;
                if (new_task->planned_path) {
                    current_path = *new_task->planned_path;
                    path_history[new_task->task_id] = current_path;
                }
                task_switched = true;
                ++lns_iterations;
            }
        }
    }

    double new_cost = evaluate_current_solution();
    if (has_work && !silent_mode) {
        std::cout << "[Agent " << agent_id << "] LNS completed: cost "
                  << current_cost << " -> " << new_cost << std::endl;
    }
}

void Agent::transfer_token() {
    if (all_agents.empty()) {
        std::cerr << "[Warning] Agent " << agent_id << " has no all_agents list" << std::endl;
        return;
    }

    bool pool_empty = task_pool->is_empty();
    bool all_idle = std::all_of(all_agents.begin(), all_agents.end(),
        [](const AgentPtr& a) {
            return !a->is_active || (!a->current_task && a->future_tasks.empty());
        });

    if (pool_empty && all_idle) {
        return;
    }

    auto conflicting_agents = destroy_op->get_agents_with_conflicts();

    std::vector<AgentPtr> candidates;
    for (const auto& agent : all_agents) {
        if (agent->agent_id != agent_id && agent->is_active) {
            candidates.push_back(agent);
        }
    }
    if (candidates.empty()) {
        return;
    }

    auto select_min_token_agent = [](const std::vector<AgentPtr>& agent_list) -> AgentPtr {
        if (agent_list.empty()) {
            return nullptr;
        }
        int min_rounds = INT_MAX;
        for (const auto& a : agent_list) {
            if (a->token_rounds < min_rounds) {
                min_rounds = a->token_rounds;
            }
        }
        std::vector<AgentPtr> min_agents;
        for (const auto& a : agent_list) {
            if (a->token_rounds == min_rounds) {
                min_agents.push_back(a);
            }
        }
        static std::mt19937 rng(std::random_device{}());
        std::uniform_int_distribution<size_t> dist(0, min_agents.size() - 1);
        return min_agents[dist(rng)];
    };

    static std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<> dist(0.0, 1.0);
    double strategy_roll = dist(rng);

    AgentPtr next_agent = nullptr;
    std::string strategy;

    if (strategy_roll < 0.7 && !conflicting_agents.empty()) {
        std::vector<AgentPtr> conflict_agent_ptrs;
        for (int aid : conflicting_agents) {
            auto it = std::find_if(all_agents.begin(), all_agents.end(),
                [aid](const AgentPtr& a) { return a->agent_id == aid; });
            if (it != all_agents.end() && (*it)->agent_id != agent_id) {
                conflict_agent_ptrs.push_back(*it);
            }
        }
        next_agent = select_min_token_agent(conflict_agent_ptrs);
        strategy = "conflict-driven";
    } else if (strategy_roll < 0.9) {
        std::vector<AgentPtr> sorted_by_cost = candidates;
        std::sort(sorted_by_cost.begin(), sorted_by_cost.end(),
            [](const AgentPtr& a, const AgentPtr& b) {
                return a->evaluate_current_solution() > b->evaluate_current_solution();
            });
        size_t top_count = std::min(size_t(3), sorted_by_cost.size());
        std::vector<AgentPtr> top_cost_agents(sorted_by_cost.begin(),
                                               sorted_by_cost.begin() + top_count);
        next_agent = select_min_token_agent(top_cost_agents);
        strategy = "cost-driven";
    } else {
        next_agent = select_min_token_agent(candidates);
        strategy = "random";
    }

    if (next_agent) {
        has_token = false;
        next_agent->has_token = true;
        if (!silent_mode) {
            std::cout << "[Token] Agent " << agent_id << " -> agent " << next_agent->agent_id
                      << " (" << strategy << ", round=" << next_agent->token_rounds << ")" << std::endl;
        }
    }
}

void Agent::gather_neighbor_occupancy() {
    neighbor_occupancy.clear();

    std::lock_guard<std::mutex> lock(message_mutex_);
    while (!message_queue_.empty()) {
        auto msg = message_queue_.front();
        message_queue_.pop();
        neighbor_occupancy[msg.agent_id] = msg.path;
    }
}

void Agent::broadcast_occupancy() {
    if (current_path.empty()) return;

    std::vector<SpaceTimePoint> sampled_path;
    for (size_t i = 0; i < current_path.size(); i += 5) {
        sampled_path.push_back(current_path[i].to_tuple());
    }

    OccupancyMessage msg{agent_id, sampled_path, 0.0};

    for (const auto& neighbor : neighbors) {
        neighbor->receive_message(msg);
    }
}

void Agent::receive_message(const OccupancyMessage& msg) {
    std::lock_guard<std::mutex> lock(message_mutex_);
    message_queue_.push(msg);
}

void Agent::execute_current_plan() {
    if (current_path.empty()) {
        if (current_task && current_task->has_picked_up &&
            current_position == current_task->delivery_location) {
            current_task->status = TaskStatus::Completed;
            ++tasks_completed;
            completed_task_ids.push_back(current_task->task_id);
            completed_paths[current_task->task_id] = path_history[current_task->task_id];
            current_task = nullptr;
        }

        if (current_task && mode == AgentMode::Executing) {
            std::cout << "[Agent " << agent_id << "] path exhausted before task "
                      << current_task->task_id << " completed (picked_up="
                      << (current_task->has_picked_up ? "yes" : "no")
                      << ", position=(" << current_position.x << "," << current_position.y << ")"
                      << ", pickup=(" << current_task->pickup_location.x << "," << current_task->pickup_location.y << ")"
                      << ", delivery=(" << current_task->delivery_location.x << "," << current_task->delivery_location.y << "))"
                      << std::endl;
            needs_repair_flag = true;
        }

        if (!current_task && !future_tasks.empty()) {
            current_task = future_tasks.front();
            future_tasks.erase(future_tasks.begin());
            if (current_task && path_history.count(current_task->task_id)) {
                current_path = path_history[current_task->task_id];
                current_task->has_picked_up = false;
                current_task->status = TaskStatus::Assigned;
            }
        }
        return;
    }

    const auto& next_node = current_path.front();
    current_position = next_node.to_position();
    ++current_time;

    if (current_task && !current_task->has_picked_up &&
        current_position == current_task->pickup_location) {
        current_task->has_picked_up = true;
        current_task->status = TaskStatus::PickedUp;
    }

    current_path.erase(current_path.begin());

    if (current_path.empty() && current_task && current_task->has_picked_up &&
        current_position == current_task->delivery_location) {
        current_task->status = TaskStatus::Completed;
        ++tasks_completed;
        completed_task_ids.push_back(current_task->task_id);
        completed_paths[current_task->task_id] = path_history[current_task->task_id];
        current_task = nullptr;

        if (!future_tasks.empty()) {
            current_task = future_tasks.front();
            future_tasks.erase(future_tasks.begin());
            if (current_task && path_history.count(current_task->task_id)) {
                current_path = path_history[current_task->task_id];
                current_task->has_picked_up = false;
                current_task->status = TaskStatus::Assigned;
            }
        }
    }
}

double Agent::evaluate_current_solution() const {
    double total_cost = 0.0;
    int total_path_len = 0;
    int total_hard = 0;
    int total_soft = 0;

    std::vector<std::pair<int, Path>> paths_to_evaluate;
    for (const auto& [task_id, path] : path_history) {
        if (!path.empty()) {
            paths_to_evaluate.emplace_back(task_id, path);
        }
    }

    if (paths_to_evaluate.empty() && !current_path.empty()) {
        paths_to_evaluate.emplace_back(-1, current_path);
    }

    if (paths_to_evaluate.empty()) return 0.0;

    NeighborOccupancy global_occupancy;
    for (const auto& other : all_agents) {
        if (other->agent_id == agent_id) continue;
        std::vector<SpaceTimePoint> occupancy_list;
        for (const auto& [tid, path] : other->path_history) {
            for (const auto& node : path) {
                occupancy_list.push_back(node.to_tuple());
            }
        }
        if (!occupancy_list.empty()) {
            global_occupancy[other->agent_id] = occupancy_list;
        }
    }

    ConflictDetector detector(global_occupancy.empty() ? neighbor_occupancy : global_occupancy);

    for (const auto& [task_id, path] : paths_to_evaluate) {
        total_path_len += static_cast<int>(path.size());
        total_hard += detector.count_hard_conflicts(path);
        total_soft += detector.count_soft_conflicts(path);
    }

    total_cost = alpha * total_path_len + beta * total_hard + gamma * total_soft;
    return total_cost;
}

bool Agent::has_converged() const {
    return !current_task && future_tasks.empty() && task_pool->is_empty();
}

void Agent::add_future_task(TaskPtr task, const Path& path) {
    future_tasks.push_back(task);
    task_sequence.push_back(task->task_id);
    path_history[task->task_id] = path;
    task->planned_path = path;
}

void Agent::release_future_task(TaskPtr task) {
    auto it = std::find(future_tasks.begin(), future_tasks.end(), task);
    if (it != future_tasks.end()) {
        future_tasks.erase(it);
    }

    auto seq_it = std::find(task_sequence.begin(), task_sequence.end(), task->task_id);
    if (seq_it != task_sequence.end()) {
        task_sequence.erase(seq_it);
    }

    path_history.erase(task->task_id);
}

Position Agent::get_end_position() const {
    if (!future_tasks.empty()) {
        return future_tasks.back()->delivery_location;
    }
    if (current_task) {
        return current_task->delivery_location;
    }
    return current_position;
}

int Agent::get_end_time() const {
    if (!task_sequence.empty()) {
        int last_task_id = task_sequence.back();
        auto it = path_history.find(last_task_id);
        if (it != path_history.end() && !it->second.empty()) {
            return it->second.back().t;
        }
    }
    if (!current_path.empty()) {
        return current_path.back().t;
    }
    return current_time;
}

void Agent::set_locked_tasks(const std::unordered_set<int>& locked_ids) {
    locked_task_ids = locked_ids;
    if (destroy_op) {
        destroy_op->set_locked_task_ids(locked_ids);
    }
}

bool Agent::acquire_task_from_pool() {
    auto new_task = repair_op->acquire_new_task();
    if (new_task) {
        if (!current_task) {
            current_task = new_task;
            if (new_task->planned_path) {
                current_path = *new_task->planned_path;
            }
        } else {
            future_tasks.push_back(new_task);
        }

        if (new_task->planned_path) {
            path_history[new_task->task_id] = *new_task->planned_path;
            path_lengths.push_back(static_cast<int>(new_task->planned_path->size()));
            total_path_length += static_cast<int>(new_task->planned_path->size());
        }

        task_sequence.push_back(new_task->task_id);
        ++lns_iterations;
        return true;
    }
    return false;
}

bool Agent::handle_hard_conflicts() {
    auto conflict_info = detect_path_history_conflicts();
    if (!conflict_info) {
        return handle_random_destroy();
    }

    std::unordered_map<int, std::unordered_set<int>> agent_conflicts;
    for (const auto& [aid, tid] : conflict_info->conflicting_agents) {
        agent_conflicts[aid].insert(tid);
    }

    int total_tasks = 0;
    for (const auto& [aid, tids] : agent_conflicts) {
        total_tasks += static_cast<int>(tids.size());
    }
    std::cout << "[Agent " << agent_id << "] hard conflict involves " << agent_conflicts.size()
              << " agents and " << total_tasks << " tasks" << std::endl;

    std::vector<AgentPtr> affected_agents;
    for (const auto& [aid, tids] : agent_conflicts) {
        for (const auto& agent : all_agents) {
            if (agent->agent_id == aid) {
                affected_agents.push_back(agent);
                break;
            }
        }
    }

    std::vector<TaskPtr> released_tasks;
    for (auto& agent : affected_agents) {
        auto it = agent_conflicts.find(agent->agent_id);
        if (it == agent_conflicts.end()) continue;

        for (int task_id : it->second) {
            auto path_it = agent->path_history.find(task_id);
            if (path_it != agent->path_history.end()) {
                TaskPtr task = nullptr;
                if (agent->current_task && agent->current_task->task_id == task_id) {
                    task = agent->current_task;
                    agent->current_task = nullptr;
                    agent->current_path.clear();
                } else {
                    for (auto ft = agent->future_tasks.begin(); ft != agent->future_tasks.end(); ++ft) {
                        if ((*ft)->task_id == task_id) {
                            task = *ft;
                            agent->future_tasks.erase(ft);
                            break;
                        }
                    }
                }

                if (task) {
                    released_tasks.push_back(task);
                }

                agent->path_history.erase(task_id);
                auto seq_it = std::find(agent->task_sequence.begin(), agent->task_sequence.end(), task_id);
                if (seq_it != agent->task_sequence.end()) {
                    agent->task_sequence.erase(seq_it);
                }
            }
        }
    }

    if (released_tasks.empty()) {
        return false;
    }

    std::cout << "  Released " << released_tasks.size() << " tasks for reassignment" << std::endl;

    int repaired = repair_op->repair_tasks_to_agents(released_tasks, all_agents);

    if (repaired > 0) {
        ++lns_iterations;
        return true;
    }

    return false;
}

bool Agent::handle_soft_conflicts() {
    auto destroyed = destroy_op->destroy();
    if (destroyed.empty()) return false;

    for (const auto& task : destroyed) {
        path_history.erase(task->task_id);
        auto seq_it = std::find(task_sequence.begin(), task_sequence.end(), task->task_id);
        if (seq_it != task_sequence.end()) {
            task_sequence.erase(seq_it);
        }
        if (current_task && current_task->task_id == task->task_id) {
            current_task = nullptr;
            current_path.clear();
        }
    }

    std::cout << "[Agent " << agent_id << "] soft-conflict destroy released "
              << destroyed.size() << " tasks" << std::endl;

    int repaired = repair_op->repair_tasks_to_agents(destroyed, all_agents);

    if (repaired > 0) {
        ++lns_iterations;
        return true;
    }

    return false;
}

bool Agent::handle_random_destroy() {
    auto destroyed = destroy_op->destroy();
    if (destroyed.empty()) return false;

    for (const auto& task : destroyed) {
        path_history.erase(task->task_id);
        auto seq_it = std::find(task_sequence.begin(), task_sequence.end(), task->task_id);
        if (seq_it != task_sequence.end()) {
            task_sequence.erase(seq_it);
        }
        if (current_task && current_task->task_id == task->task_id) {
            current_task = nullptr;
            current_path.clear();
        }
    }

    std::cout << "[Agent " << agent_id << "] random destroy released "
              << destroyed.size() << " tasks" << std::endl;

    int repaired = repair_op->repair_tasks_to_agents(destroyed, all_agents);

    if (repaired > 0) {
        ++lns_iterations;
        return true;
    }

    return false;
}

bool Agent::has_soft_conflicts_to_optimize() const {

    if (!task_sequence.empty()) {
        return true;
    }

    if (!path_history.empty()) {
        return true;
    }

    if (!all_agents.empty()) {
        for (const auto& agent : all_agents) {
            if (!agent->task_sequence.empty()) {
                return true;
            }
        }
    }

    return false;
}

std::optional<Agent::ConflictInfo> Agent::detect_path_history_conflicts() const {
    if (path_history.empty()) return std::nullopt;

    std::unordered_map<SpaceTimePoint, std::vector<std::pair<int, int>>, SpaceTimePointHash> global_occupancy;
    for (const auto& other : all_agents) {
        if (other->agent_id == agent_id) continue;
        for (const auto& [tid, path] : other->path_history) {
            for (const auto& node : path) {
                global_occupancy[node.to_tuple()].emplace_back(other->agent_id, tid);
            }
        }
    }

    for (const auto& [my_task_id, my_path] : path_history) {
        for (const auto& node : my_path) {
            auto key = node.to_tuple();
            auto it = global_occupancy.find(key);
            if (it != global_occupancy.end() && !it->second.empty()) {
                ConflictInfo info;
                info.position = key;
                info.conflicting_agents.emplace_back(agent_id, my_task_id);
                for (const auto& [aid, tid] : it->second) {
                    info.conflicting_agents.emplace_back(aid, tid);
                }
                return info;
            }
        }
    }

    return std::nullopt;
}

std::optional<Agent::ConflictInfo> Agent::detect_path_history_soft_conflicts() const {
    if (has_soft_conflicts_to_optimize()) {
        ConflictInfo info;
        info.position = {0, 0, 0};
        return info;
    }
    return std::nullopt;
}

}  // namespace lns_mapf
