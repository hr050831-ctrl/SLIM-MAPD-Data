
#pragma once

#include <tuple>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <optional>
#include <functional>
#include <memory>
#include <string>
#include <cmath>

namespace lns_mapf {


struct Position {
    int x = 0;
    int y = 0;

    Position() = default;
    Position(int x_, int y_) : x(x_), y(y_) {}

    bool operator==(const Position& other) const {
        return x == other.x && y == other.y;
    }

    bool operator!=(const Position& other) const {
        return !(*this == other);
    }
};

struct SpaceTimePoint {
    int x = 0;
    int y = 0;
    int t = 0;

    SpaceTimePoint() = default;
    SpaceTimePoint(int x_, int y_, int t_) : x(x_), y(y_), t(t_) {}

    bool operator==(const SpaceTimePoint& other) const {
        return x == other.x && y == other.y && t == other.t;
    }

    bool operator<(const SpaceTimePoint& other) const {
        if (x != other.x) return x < other.x;
        if (y != other.y) return y < other.y;
        return t < other.t;
    }
};


struct PositionHash {
    size_t operator()(const Position& p) const {
        return std::hash<int>()(p.x) ^ (std::hash<int>()(p.y) << 16);
    }
};

struct SpaceTimePointHash {
    size_t operator()(const SpaceTimePoint& p) const {
        auto h1 = std::hash<int>()(p.x);
        auto h2 = std::hash<int>()(p.y);
        auto h3 = std::hash<int>()(p.t);
        return h1 ^ (h2 << 16) ^ (h3 << 8);
    }
};


using OccupancyMap = std::unordered_map<SpaceTimePoint, std::unordered_set<int>, SpaceTimePointHash>;

using DetailedOccupancyMap = std::unordered_map<
    SpaceTimePoint,
    std::unordered_map<int, int>,  // agent_id -> task_id
    SpaceTimePointHash
>;

using NeighborOccupancy = std::unordered_map<int, std::vector<SpaceTimePoint>>;


enum class AgentMode {
    Planning,
    Executing,
    Repairing
};

enum class TaskStatus {
    Pending,
    Assigned,
    PickedUp,
    Completed,
    Invalid,
    Orphan
};

enum class NodeType {
    Start,
    Pickup,
    Delivery,
    Waypoint
};

enum class InitialSolutionType {
    ConflictAware,
    FastGreedy
};

enum class RepairOperatorType {
    Standard,
    TimeAware
};

enum class TaskPriority {
    Urgent,
    Normal,
    Relaxed
};


inline int manhattan_distance(const Position& p1, const Position& p2) {
    return std::abs(p1.x - p2.x) + std::abs(p1.y - p2.y);
}

inline double euclidean_distance(const Position& p1, const Position& p2) {
    double dx = p1.x - p2.x;
    double dy = p1.y - p2.y;
    return std::sqrt(dx * dx + dy * dy);
}

inline AgentMode string_to_agent_mode(const std::string& s) {
    if (s == "planning") return AgentMode::Planning;
    if (s == "executing") return AgentMode::Executing;
    if (s == "repairing") return AgentMode::Repairing;
    return AgentMode::Planning;
}

inline std::string agent_mode_to_string(AgentMode mode) {
    switch (mode) {
        case AgentMode::Planning: return "planning";
        case AgentMode::Executing: return "executing";
        case AgentMode::Repairing: return "repairing";
    }
    return "unknown";
}

inline TaskStatus string_to_task_status(const std::string& s) {
    if (s == "pending") return TaskStatus::Pending;
    if (s == "assigned") return TaskStatus::Assigned;
    if (s == "picked_up") return TaskStatus::PickedUp;
    if (s == "completed") return TaskStatus::Completed;
    if (s == "invalid") return TaskStatus::Invalid;
    if (s == "orphan") return TaskStatus::Orphan;
    return TaskStatus::Pending;
}

inline std::string task_status_to_string(TaskStatus status) {
    switch (status) {
        case TaskStatus::Pending: return "pending";
        case TaskStatus::Assigned: return "assigned";
        case TaskStatus::PickedUp: return "picked_up";
        case TaskStatus::Completed: return "completed";
        case TaskStatus::Invalid: return "invalid";
        case TaskStatus::Orphan: return "orphan";
    }
    return "unknown";
}

}  // namespace lns_mapf
