
#pragma once

#include "types.hpp"
#include <vector>
#include <string>
#include <sstream>

namespace lns_mapf {

struct PathNode {
    int x;
    int y;
    int t;
    NodeType node_type;
    std::optional<int> task_id;

    PathNode()
        : x(0), y(0), t(0), node_type(NodeType::Waypoint), task_id(std::nullopt) {}

    PathNode(int x_, int y_, int t_,
             NodeType type = NodeType::Waypoint,
             std::optional<int> tid = std::nullopt)
        : x(x_), y(y_), t(t_), node_type(type), task_id(tid) {}

    PathNode(const Position& pos, int t_,
             NodeType type = NodeType::Waypoint,
             std::optional<int> tid = std::nullopt)
        : x(pos.x), y(pos.y), t(t_), node_type(type), task_id(tid) {}

    SpaceTimePoint to_tuple() const {
        return {x, y, t};
    }

    Position to_position() const {
        return {x, y};
    }

    static PathNode from_tuple(const SpaceTimePoint& coord,
                               NodeType type = NodeType::Waypoint,
                               std::optional<int> tid = std::nullopt) {
        return PathNode(coord.x, coord.y, coord.t, type, tid);
    }

    bool operator==(const PathNode& other) const {
        return x == other.x && y == other.y && t == other.t;
    }

    bool operator!=(const PathNode& other) const {
        return !(*this == other);
    }

    std::string to_string() const {
        std::ostringstream oss;
        oss << "PathNode(" << x << "," << y << ",t=" << t;
        switch (node_type) {
            case NodeType::Start: oss << ",start"; break;
            case NodeType::Pickup: oss << ",pickup"; break;
            case NodeType::Delivery: oss << ",delivery"; break;
            default: break;
        }
        if (task_id) {
            oss << ",task=" << *task_id;
        }
        oss << ")";
        return oss.str();
    }

    struct Hash {
        size_t operator()(const PathNode& n) const {
            return SpaceTimePointHash()(n.to_tuple());
        }
    };
};

using Path = std::vector<PathNode>;

inline size_t path_length(const Path& path) {
    return path.size();
}

inline std::optional<PathNode> path_start(const Path& path) {
    if (path.empty()) return std::nullopt;
    return path.front();
}

inline std::optional<PathNode> path_end(const Path& path) {
    if (path.empty()) return std::nullopt;
    return path.back();
}

inline std::optional<PathNode> path_at_time(const Path& path, int t) {
    for (const auto& node : path) {
        if (node.t == t) return node;
    }
    return std::nullopt;
}

inline std::vector<SpaceTimePoint> path_to_tuples(const Path& path) {
    std::vector<SpaceTimePoint> result;
    result.reserve(path.size());
    for (const auto& node : path) {
        result.push_back(node.to_tuple());
    }
    return result;
}

}  // namespace lns_mapf
