#pragma once

#include "../core/path_node.hpp"
#include "../core/types.hpp"

#include <cmath>

namespace lns_mapf {

struct ConflictStats {
    int hard = 0;
    int soft = 0;

    int total() const { return hard + soft; }
};

class ConflictDetector {
public:
    explicit ConflictDetector(const NeighborOccupancy& neighbor_occupancy = {})
        : neighbor_occupancy_(neighbor_occupancy) {}

    void set_neighbor_occupancy(const NeighborOccupancy& occupancy) {
        neighbor_occupancy_ = occupancy;
    }

    int count_hard_conflicts(const Path& path) const {
        int hard_conflicts = 0;

        for (const auto& node : path) {
            for (const auto& occupancy_entry : neighbor_occupancy_) {
                const auto& occupancy = occupancy_entry.second;
                for (const auto& [neighbor_x, neighbor_y, neighbor_time] : occupancy) {
                    if (node.x == neighbor_x && node.y == neighbor_y &&
                        std::abs(node.t - neighbor_time) < 1) {
                        ++hard_conflicts;
                    }
                }
            }
        }

        return hard_conflicts;
    }

    int count_soft_conflicts(const Path& path) const {
        int soft_conflicts = 0;

        for (const auto& node : path) {
            for (const auto& occupancy_entry : neighbor_occupancy_) {
                const auto& occupancy = occupancy_entry.second;
                for (const auto& [neighbor_x, neighbor_y, neighbor_time] : occupancy) {
                    if (node.x == neighbor_x && node.y == neighbor_y &&
                        std::abs(node.t - neighbor_time) < 1) {
                        continue;
                    }

                    int spatial_distance =
                        std::abs(node.x - neighbor_x) + std::abs(node.y - neighbor_y);
                    int temporal_distance = std::abs(node.t - neighbor_time);

                    if (spatial_distance <= 2 && temporal_distance <= 2) {
                        ++soft_conflicts;
                    }
                }
            }
        }

        return soft_conflicts;
    }

    ConflictStats detect_all_conflicts(const Path& path) const {
        return {count_hard_conflicts(path), count_soft_conflicts(path)};
    }

    bool has_conflicts(const Path& path) const {
        return detect_all_conflicts(path).total() > 0;
    }

private:
    NeighborOccupancy neighbor_occupancy_;
};

}  // namespace lns_mapf
