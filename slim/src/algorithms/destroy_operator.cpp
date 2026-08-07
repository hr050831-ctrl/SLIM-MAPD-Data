
#include "algorithms/destroy_operator.hpp"
#include "core/agent.hpp"
#include <iostream>
#include <algorithm>

namespace lns_mapf {

DestroyOperator::DestroyOperator(Agent* agent) : agent_(agent) {}

void DestroyOperator::set_global_occupancy(const std::vector<std::shared_ptr<Agent>>& all_agents) {
    global_occupancy_cache_.clear();
    all_agents_ = all_agents;

    for (const auto& agent : all_agents) {
        std::vector<std::pair<PathNode, int>> paths_to_check;  // (node, task_id)

        if (agent->mode == AgentMode::Executing) {
            if (!agent->current_path.empty() && agent->current_task) {
                for (const auto& node : agent->current_path) {
                    paths_to_check.emplace_back(node, agent->current_task->task_id);
                }
            }

            int current_time = agent->current_time;
            for (const auto& future_task : agent->future_tasks) {
                auto it = agent->path_history.find(future_task->task_id);
                if (it != agent->path_history.end()) {
                    for (const auto& node : it->second) {
                        if (node.t > current_time) {
                            paths_to_check.emplace_back(node, future_task->task_id);
                        }
                    }
                }
            }
        } else {
            for (const auto& [task_id, path] : agent->path_history) {
                for (const auto& node : path) {
                    paths_to_check.emplace_back(node, task_id);
                }
            }
        }

        for (const auto& [node, task_id] : paths_to_check) {
            SpaceTimePoint key = node.to_tuple();
            global_occupancy_cache_[key][agent->agent_id] = task_id;
        }
    }

    cache_valid_ = true;
}

std::vector<DestroyOperator::ConflictInfo> DestroyOperator::detect_all_hard_conflicts() const {
    std::vector<ConflictInfo> conflicts;

    for (const auto& [pos, agents_dict] : global_occupancy_cache_) {
        if (agents_dict.size() > 1) {
            ConflictInfo info;
            info.position = pos;
            info.agents = agents_dict;
            conflicts.push_back(info);
        }
    }

    return conflicts;
}

std::unordered_map<int, std::vector<int>> DestroyOperator::destroy_global() {
    if (!cache_valid_) return {};

    auto conflicts = detect_all_hard_conflicts();
    if (conflicts.empty()) return {};

    std::unordered_map<int, std::unordered_set<int>> tasks_to_destroy;

    for (const auto& conflict : conflicts) {
        for (const auto& [agent_id, task_id] : conflict.agents) {
            tasks_to_destroy[agent_id].insert(task_id);
        }
    }

    std::unordered_map<int, std::vector<int>> result;
    for (const auto& [aid, tids] : tasks_to_destroy) {
        result[aid] = std::vector<int>(tids.begin(), tids.end());
    }

    if (!result.empty()) {
        int total_tasks = 0;
        for (const auto& [aid, tids] : result) {
            total_tasks += static_cast<int>(tids.size());
        }
        std::cout << "[Destroy] hard_conflicts=" << conflicts.size()
                  << ", agents=" << result.size() << ", tasks=" << total_tasks << std::endl;
    }

    return result;
}

std::unordered_map<int, std::vector<int>> DestroyOperator::detect_conflicts_for_agent(int target_agent_id) const {
    if (!cache_valid_) return {};

    std::unordered_map<int, std::unordered_set<int>> tasks_to_destroy;

    for (const auto& [pos, agents_dict] : global_occupancy_cache_) {
        if (agents_dict.find(target_agent_id) == agents_dict.end()) continue;

        if (agents_dict.size() > 1) {
            for (const auto& [agent_id, task_id] : agents_dict) {
                tasks_to_destroy[agent_id].insert(task_id);
            }
        }
    }

    std::unordered_map<int, std::vector<int>> result;
    for (const auto& [aid, tids] : tasks_to_destroy) {
        result[aid] = std::vector<int>(tids.begin(), tids.end());
    }

    return result;
}

std::vector<int> DestroyOperator::get_agents_with_conflicts() const {
    if (!cache_valid_) return {};

    std::unordered_set<int> conflicting_agents;

    for (const auto& [pos, agents_dict] : global_occupancy_cache_) {
        if (agents_dict.size() > 1) {
            for (const auto& [agent_id, task_id] : agents_dict) {
                conflicting_agents.insert(agent_id);
            }
        }
    }

    return std::vector<int>(conflicting_agents.begin(), conflicting_agents.end());
}

std::vector<TaskPtr> DestroyOperator::destroy() {
    if (agent_->mode == AgentMode::Planning) {
        return destroy_current_task();
    } else if (agent_->mode == AgentMode::Executing) {
        return destroy_future_tasks();
    }
    return {};
}

std::vector<TaskPtr> DestroyOperator::destroy_current_task() {
    if (agent_->current_task &&
        locked_task_ids_.find(agent_->current_task->task_id) != locked_task_ids_.end()) {
        return {};
    }

    if (should_destroy_task()) {
        if (agent_->current_task) {
            return {agent_->current_task};
        }
    }
    return {};
}

std::vector<TaskPtr> DestroyOperator::destroy_future_tasks() {
    if (agent_->future_tasks.empty()) return {};

    std::vector<TaskPtr> destroyable_tasks;
    for (const auto& task : agent_->future_tasks) {
        if (locked_task_ids_.find(task->task_id) == locked_task_ids_.end()) {
            destroyable_tasks.push_back(task);
        }
    }

    if (destroyable_tasks.empty()) return {};

    if (!should_destroy_future_tasks()) return {};

    std::uniform_int_distribution<size_t> dist(1, destroyable_tasks.size());
    size_t num_destroy = dist(rng_);

    std::shuffle(destroyable_tasks.begin(), destroyable_tasks.end(), rng_);
    destroyable_tasks.resize(num_destroy);

    return destroyable_tasks;
}

bool DestroyOperator::should_destroy_task() {
    if (!agent_->current_task) return false;

    std::uniform_real_distribution<> dist(0.0, 1.0);
    double rand = dist(rng_);

    if (rand < 0.7) {
        return cost_driven_decision();
    } else {
        return dist(rng_) < 0.3;
    }
}

bool DestroyOperator::should_destroy_future_tasks() {
    std::uniform_real_distribution<> dist(0.0, 1.0);
    double rand = dist(rng_);

    if (rand < 0.7) {
        return conflict_driven_decision_future();
    } else if (rand < 0.9) {
        return cost_driven_decision_future();
    } else {
        return dist(rng_) < 0.3;
    }
}

bool DestroyOperator::conflict_driven_decision() {
    double conflict_score = compute_conflict_score();

    if (conflict_score >= 1000) return true;

    if (conflict_score > conflict_threshold) {
        double prob = std::min(0.8, conflict_score / 1000.0);
        std::uniform_real_distribution<> dist(0.0, 1.0);
        return dist(rng_) < prob;
    }

    return false;
}

bool DestroyOperator::cost_driven_decision() {
    int path_length = 0;
    if (agent_->current_task) {
        auto it = agent_->path_history.find(agent_->current_task->task_id);
        if (it != agent_->path_history.end()) {
            path_length = static_cast<int>(it->second.size());
        }
    }

    if (path_length == 0 && !agent_->current_path.empty()) {
        path_length = static_cast<int>(agent_->current_path.size());
    }

    if (path_length == 0) return false;

    if (path_length > path_length_threshold) {
        double prob = std::min(0.6, (path_length - path_length_threshold) / 100.0);
        std::uniform_real_distribution<> dist(0.0, 1.0);
        return dist(rng_) < prob;
    }

    return false;
}

bool DestroyOperator::conflict_driven_decision_future() {
    if (agent_->future_tasks.empty()) return false;

    double total_conflict = 0;
    for (const auto& task : agent_->future_tasks) {
        if (task->planned_path) {
            total_conflict += compute_conflict_score_for_path(*task->planned_path);
        }
    }

    double avg_conflict = total_conflict / agent_->future_tasks.size();

    if (avg_conflict > conflict_threshold) {
        double prob = std::min(0.8, avg_conflict / 1000.0);
        std::uniform_real_distribution<> dist(0.0, 1.0);
        return dist(rng_) < prob;
    }

    return false;
}

bool DestroyOperator::cost_driven_decision_future() {
    if (agent_->future_tasks.empty()) return false;

    int total_length = 0;
    for (const auto& task : agent_->future_tasks) {
        if (task->planned_path) {
            total_length += static_cast<int>(task->planned_path->size());
        }
    }

    double avg_length = static_cast<double>(total_length) / agent_->future_tasks.size();

    if (avg_length > path_length_threshold) {
        double prob = std::min(0.6, (avg_length - path_length_threshold) / 100.0);
        std::uniform_real_distribution<> dist(0.0, 1.0);
        return dist(rng_) < prob;
    }

    return false;
}

double DestroyOperator::compute_conflict_score() const {
    Path path_to_check;

    if (agent_->current_task) {
        auto it = agent_->path_history.find(agent_->current_task->task_id);
        if (it != agent_->path_history.end()) {
            path_to_check = it->second;
        }
    }

    if (path_to_check.empty()) {
        path_to_check = agent_->current_path;
    }

    if (path_to_check.empty()) return 0.0;

    return compute_conflict_score_for_path(path_to_check);
}

double DestroyOperator::compute_conflict_score_for_path(const Path& path) const {
    if (cache_valid_ && !global_occupancy_cache_.empty()) {
        return compute_conflict_with_global_occupancy(path);
    }

    double conflict_score = 0.0;

    for (const auto& node : path) {
        for (const auto& [agent_id, occupancy] : agent_->neighbor_occupancy) {
            for (const auto& [nx, ny, nt] : occupancy) {
                if (node.x == nx && node.y == ny && std::abs(node.t - nt) < 1) {
                    conflict_score += 1000;
                }
                else {
                    int spatial_dist = std::abs(node.x - nx) + std::abs(node.y - ny);
                    int temporal_dist = std::abs(node.t - nt);
                    if (spatial_dist <= 2 && temporal_dist <= 2) {
                        conflict_score += 50;
                    }
                }
            }
        }
    }

    return conflict_score;
}

double DestroyOperator::compute_conflict_with_global_occupancy(const Path& path) const {
    double conflict_score = 0.0;

    for (const auto& node : path) {
        SpaceTimePoint key = node.to_tuple();

        auto it = global_occupancy_cache_.find(key);
        if (it != global_occupancy_cache_.end()) {
            int num_conflicts = static_cast<int>(it->second.size());
            if (it->second.find(agent_->agent_id) != it->second.end()) {
                --num_conflicts;
            }
            conflict_score += 1000 * num_conflicts;
        }

        for (int dx = -2; dx <= 2; ++dx) {
            for (int dy = -2; dy <= 2; ++dy) {
                if (std::abs(dx) + std::abs(dy) > 2) continue;
                for (int dt = -2; dt <= 2; ++dt) {
                    if (dx == 0 && dy == 0 && dt == 0) continue;

                    SpaceTimePoint neighbor_key{node.x + dx, node.y + dy, node.t + dt};
                    auto nit = global_occupancy_cache_.find(neighbor_key);
                    if (nit != global_occupancy_cache_.end()) {
                        int num_soft = static_cast<int>(nit->second.size());
                        if (nit->second.find(agent_->agent_id) != nit->second.end()) {
                            --num_soft;
                        }
                        conflict_score += 50 * num_soft;
                    }
                }
            }
        }
    }

    return conflict_score;
}

}  // namespace lns_mapf
