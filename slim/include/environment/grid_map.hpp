
#pragma once

#include "../core/types.hpp"
#include <vector>
#include <random>
#include <queue>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <algorithm>
#include <iostream>

namespace lns_mapf {

struct PDLocations {
    std::vector<Position> pickup_locations;
    std::vector<Position> delivery_locations;
    std::vector<Position> start_locations;
};

class GridMap {
public:
    int width;
    int height;
    double obstacle_density;

    GridMap(int w, int h, double density = 0.2, unsigned int seed = 0)
        : width(w)
        , height(h)
        , obstacle_density(density)
        , grid_(h, std::vector<bool>(w, false))
        , rng_(seed == 0 ? std::random_device{}() : seed) {
        generate_obstacles();
    }

    static GridMap from_map_file(const std::string& map_path) {
        std::ifstream file(map_path);
        if (!file.is_open()) {
            throw std::runtime_error("Cannot open map file: " + map_path);
        }

        std::string line;
        int h = 0, w = 0;
        size_t map_start = 0;
        std::vector<std::string> lines;

        while (std::getline(file, line)) {
            lines.push_back(line);
            if (line.find("height") == 0) {
                h = std::stoi(line.substr(7));
            } else if (line.find("width") == 0) {
                w = std::stoi(line.substr(6));
            } else if (line == "map") {
                map_start = lines.size();
            }
        }

        if (h == 0 || w == 0) {
            throw std::runtime_error("Invalid map file format: " + map_path);
        }

        GridMap map(w, h, 0.0);
        map.grid_.assign(h, std::vector<bool>(w, false));
        map.obstacles_.clear();

        for (int y = 0; y < h && map_start + y < lines.size(); ++y) {
            const auto& row = lines[map_start + y];
            for (int x = 0; x < w && x < static_cast<int>(row.size()); ++x) {
                if (row[x] != '.') {
                    map.set_obstacle(x, y);
                }
            }
        }

        map.obstacle_density = static_cast<double>(map.obstacles_.size()) / (w * h);
        return map;
    }

    static PDLocations load_pd_file(const std::string& pd_path) {
        std::ifstream file(pd_path);
        if (!file.is_open()) {
            throw std::runtime_error("Cannot open pd file: " + pd_path);
        }

        PDLocations pd;
        std::string line;
        int y = 0;

        while (std::getline(file, line)) {
            for (int x = 0; x < static_cast<int>(line.size()); ++x) {
                char c = line[x];
                if (c == 's') {
                    pd.pickup_locations.push_back({x, y});
                } else if (c == 'e') {
                    pd.delivery_locations.push_back({x, y});
                }
            }
            ++y;
        }

        std::cout << "[GridMap] Loaded endpoint file: " << pd_path << std::endl;
        std::cout << "  Pickup locations: " << pd.pickup_locations.size() << std::endl;
        std::cout << "  Delivery locations: " << pd.delivery_locations.size() << std::endl;

        return pd;
    }

    static std::pair<GridMap, PDLocations> from_pibt2_format(
            const std::string& map_path,
            const std::string& pd_path = "") {
        GridMap map = from_map_file(map_path);

        std::string actual_pd_path = pd_path.empty() ? (map_path + ".pd") : pd_path;
        PDLocations pd;

        std::ifstream pd_file(actual_pd_path);
        if (pd_file.is_open()) {
            pd_file.close();
            pd = load_pd_file(actual_pd_path);
        } else {
            std::cout << "[GridMap] No endpoint file found; using random locations" << std::endl;
        }

        return {map, pd};
    }

    static GridMap generate_random(int w, int h, double density = 0.2, unsigned int seed = 0) {
        return GridMap(w, h, density, seed);
    }

    bool is_valid(int x, int y) const {
        return x >= 0 && x < width && y >= 0 && y < height;
    }

    bool is_obstacle(int x, int y) const {
        if (!is_valid(x, y)) return true;
        return grid_[y][x];
    }

    bool is_free(int x, int y) const {
        return is_valid(x, y) && !is_obstacle(x, y);
    }

    void set_obstacle(int x, int y) {
        if (is_valid(x, y)) {
            grid_[y][x] = true;
            obstacles_.insert({x, y});
        }
    }

    void clear_obstacle(int x, int y) {
        if (is_valid(x, y)) {
            grid_[y][x] = false;
            obstacles_.erase({x, y});
        }
    }

    std::vector<Position> get_neighbors(int x, int y, bool include_wait = true) const {
        std::vector<Position> neighbors;
        static const int dx[] = {0, 0, 1, -1, 0};
        static const int dy[] = {1, -1, 0, 0, 0};
        int count = include_wait ? 5 : 4;

        for (int i = 0; i < count; ++i) {
            int nx = x + dx[i], ny = y + dy[i];
            if (is_free(nx, ny)) {
                neighbors.emplace_back(nx, ny);
            }
        }
        return neighbors;
    }

    std::vector<Position> get_neighbors(const Position& pos, bool include_wait = true) const {
        return get_neighbors(pos.x, pos.y, include_wait);
    }

    Position get_random_free_position() {
        std::uniform_int_distribution<int> dist_x(0, width - 1);
        std::uniform_int_distribution<int> dist_y(0, height - 1);

        for (int i = 0; i < 1000; ++i) {
            int x = dist_x(rng_);
            int y = dist_y(rng_);
            if (is_free(x, y)) {
                return {x, y};
            }
        }
        throw std::runtime_error("Cannot find free position, map may be too crowded");
    }

    bool is_reachable(const Position& start, const Position& goal) const {
        if (is_obstacle(start.x, start.y) ||
            is_obstacle(goal.x, goal.y)) {
            return false;
        }

        if (start == goal) return true;

        compute_components();
        return component_id_[start.y][start.x] == component_id_[goal.y][goal.x];
    }

    int manhattan_distance(const Position& p1, const Position& p2) const {
        return lns_mapf::manhattan_distance(p1, p2);
    }

    size_t get_obstacle_count() const {
        return obstacles_.size();
    }

    const std::unordered_set<Position, PositionHash>& get_obstacles() const {
        return obstacles_;
    }

    std::vector<Position> get_free_cells() const {
        std::vector<Position> cells;
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                if (is_free(x, y)) {
                    cells.emplace_back(x, y);
                }
            }
        }
        return cells;
    }

    std::string to_string() const {
        std::ostringstream oss;
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                oss << (is_obstacle(x, y) ? '#' : '.');
            }
            oss << '\n';
        }
        return oss.str();
    }

    void set_seed(unsigned int seed) {
        rng_.seed(seed);
    }

private:
    std::vector<std::vector<bool>> grid_;
    std::unordered_set<Position, PositionHash> obstacles_;
    std::mt19937 rng_;

    mutable std::vector<std::vector<int>> component_id_;
    mutable bool components_computed_ = false;

    void compute_components() const {
        if (components_computed_) return;

        component_id_.assign(height, std::vector<int>(width, -1));
        int current_component = 0;

        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                if (grid_[y][x] || component_id_[y][x] >= 0) continue;

                std::queue<Position> queue;
                queue.push({x, y});
                component_id_[y][x] = current_component;

                while (!queue.empty()) {
                    auto [cx, cy] = queue.front();
                    queue.pop();

                    const int dx[] = {0, 0, 1, -1};
                    const int dy[] = {1, -1, 0, 0};
                    for (int d = 0; d < 4; ++d) {
                        int nx = cx + dx[d];
                        int ny = cy + dy[d];
                        if (nx >= 0 && nx < width && ny >= 0 && ny < height &&
                            !grid_[ny][nx] && component_id_[ny][nx] < 0) {
                            component_id_[ny][nx] = current_component;
                            queue.push({nx, ny});
                        }
                    }
                }
                ++current_component;
            }
        }
        components_computed_ = true;
    }

private:

    void generate_obstacles() {
        std::uniform_int_distribution<int> dist_x(0, width - 1);
        std::uniform_int_distribution<int> dist_y(0, height - 1);

        int num_obstacles = static_cast<int>(width * height * obstacle_density);
        int placed = 0;
        int max_attempts = num_obstacles * 10;

        for (int attempt = 0; attempt < max_attempts && placed < num_obstacles; ++attempt) {
            int x = dist_x(rng_);
            int y = dist_y(rng_);
            if (!grid_[y][x]) {
                set_obstacle(x, y);
                ++placed;
            }
        }
    }
};

using GridMapPtr = std::shared_ptr<GridMap>;

}  // namespace lns_mapf
