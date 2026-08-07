
#pragma once

#include "types.hpp"
#include "path_node.hpp"
#include <optional>
#include <memory>
#include <algorithm>
#include <sstream>
#include <climits>

namespace lns_mapf {

class Task {
public:
    int task_id;
    Position pickup_location;
    Position delivery_location;
    Position goal_location;

    int release_time = 0;
    std::optional<int> deadline;
    double slack_factor = 1.5;
    TaskPriority priority = TaskPriority::Normal;

    std::optional<Path> planned_path;
    Path _planned_path;

    TaskStatus status = TaskStatus::Pending;
    std::optional<Position> current_cargo_location;
    bool has_picked_up = false;
    std::optional<int> original_agent_id;

    Task(int id, Position pickup, Position delivery)
        : task_id(id)
        , pickup_location(pickup)
        , delivery_location(delivery)
        , goal_location(delivery) {}

    Task(int id, Position goal)
        : task_id(id)
        , pickup_location(goal)
        , delivery_location(goal)
        , goal_location(goal) {}

    Task() : task_id(-1), pickup_location({0, 0}), delivery_location({0, 0}), goal_location({0, 0}) {}


    int get_min_path_length(const std::optional<Position>& start_position = std::nullopt) const {
        int pd_dist = manhattan_distance(pickup_location, delivery_location);

        if (!start_position) {
            return pd_dist;
        }

        int sp_dist = manhattan_distance(*start_position, pickup_location);
        return sp_dist + pd_dist;
    }

    int compute_deadline(const Position& start_pos, int start_time = 0,
                         std::optional<double> sf = std::nullopt) const {
        double factor = sf.value_or(slack_factor);
        int min_path = get_min_path_length(start_pos);
        return start_time + static_cast<int>(min_path * factor);
    }

    bool is_deadline_feasible(int completion_time) const {
        if (!deadline) return true;
        return completion_time <= *deadline;
    }

    int get_deadline_violation(int completion_time) const {
        if (!deadline) return 0;
        return std::max(0, completion_time - *deadline);
    }

    int get_deadline_slack(int completion_time) const {
        if (!deadline) return INT_MAX;
        return *deadline - completion_time;
    }


    bool operator==(const Task& other) const {
        return task_id == other.task_id;
    }

    bool operator!=(const Task& other) const {
        return task_id != other.task_id;
    }

    struct Hash {
        size_t operator()(const Task& t) const {
            return std::hash<int>()(t.task_id);
        }
    };

    std::string to_string() const {
        std::ostringstream oss;
        oss << "Task" << task_id
            << "(P(" << pickup_location.x << "," << pickup_location.y << ")"
            << "->D(" << delivery_location.x << "," << delivery_location.y << "))";
        if (deadline) {
            oss << "[dl=" << *deadline << "]";
        }
        return oss.str();
    }
};

using TaskPtr = std::shared_ptr<Task>;

inline TaskPtr make_task(int id, Position pickup, Position delivery) {
    return std::make_shared<Task>(id, pickup, delivery);
}

inline TaskPtr make_mapf_task(int id, Position goal) {
    return std::make_shared<Task>(id, goal);
}

}  // namespace lns_mapf
