
#include "utils/movingai_loader.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <iomanip>
#include <cmath>

namespace lns_mapf {

// ==================== MovingAIMapLoader ====================

std::shared_ptr<GridMap> MovingAIMapLoader::load_map(const std::string& map_file) {
    std::ifstream file(map_file);
    if (!file.is_open()) {
        std::cerr << "[MovingAI] Cannot open map file: " << map_file << std::endl;
        return nullptr;
    }

    std::string line;
    std::string type;
    int height = 0, width = 0;

    while (std::getline(file, line)) {
        if (line.empty()) continue;

        std::istringstream iss(line);
        std::string key;
        iss >> key;

        if (key == "type") {
            iss >> type;
        } else if (key == "height") {
            iss >> height;
        } else if (key == "width") {
            iss >> width;
        } else if (key == "map") {
            break;
        }
    }

    if (width <= 0 || height <= 0) {
        std::cerr << "[MovingAI] Invalid map dimensions: " << width << "x" << height << std::endl;
        return nullptr;
    }

    auto grid_map = std::make_shared<GridMap>(width, height, 0.0);

    int row = 0;
    while (std::getline(file, line) && row < height) {
        if (line.empty()) continue;

        for (int col = 0; col < width && col < static_cast<int>(line.size()); ++col) {
            char cell = line[col];
            if (!is_passable(cell)) {
                grid_map->set_obstacle(col, row);
            }
        }
        ++row;
    }

    file.close();

    std::cout << "[MovingAI] Loaded map: " << width << "x" << height
              << ", obstacles=" << grid_map->get_obstacle_count() << std::endl;

    return grid_map;
}

bool MovingAIMapLoader::is_passable(char cell) {
    return (cell == '.' || cell == '@' || cell == 'O' || cell == 'G' || cell == 'S');
}

// ==================== MovingAIScenLoader ====================

std::vector<MovingAIScenLoader::ScenTask> MovingAIScenLoader::load_scen(const std::string& scen_file) {
    std::vector<ScenTask> tasks;

    std::ifstream file(scen_file);
    if (!file.is_open()) {
        std::cerr << "[MovingAI] Cannot open scenario file: " << scen_file << std::endl;
        return tasks;
    }

    std::string line;
    std::getline(file, line);

    while (std::getline(file, line)) {
        if (line.empty()) continue;

        std::istringstream iss(line);
        ScenTask task;

        iss >> task.bucket >> task.map_name >> task.map_width >> task.map_height
            >> task.start.x >> task.start.y >> task.goal.x >> task.goal.y
            >> task.optimal_length;

        tasks.push_back(task);
    }

    file.close();

    std::cout << "[MovingAI] Loaded scenario with " << tasks.size() << " tasks" << std::endl;

    return tasks;
}

std::vector<TaskPtr> MovingAIScenLoader::convert_to_tasks(
    const std::vector<ScenTask>& scen_tasks,
    int start_id
) {
    std::vector<TaskPtr> tasks;
    tasks.reserve(scen_tasks.size());

    for (size_t i = 0; i < scen_tasks.size(); ++i) {
        const auto& scen_task = scen_tasks[i];
        auto task = std::make_shared<Task>(
            start_id + static_cast<int>(i),
            scen_task.start,
            scen_task.goal
        );
        tasks.push_back(task);
    }

    return tasks;
}

// ==================== MovingAILoader ====================

std::pair<std::shared_ptr<GridMap>, std::vector<TaskPtr>>
MovingAILoader::load_benchmark(const std::string& map_file,
                                const std::string& scen_file,
                                int max_tasks) {
    auto grid_map = MovingAIMapLoader::load_map(map_file);
    if (!grid_map) {
        return {nullptr, {}};
    }

    auto scen_tasks = MovingAIScenLoader::load_scen(scen_file);
    if (scen_tasks.empty()) {
        return {grid_map, {}};
    }

    if (max_tasks > 0 && max_tasks < static_cast<int>(scen_tasks.size())) {
        scen_tasks.resize(max_tasks);
    }

    auto tasks = MovingAIScenLoader::convert_to_tasks(scen_tasks);

    tasks = validate_tasks(grid_map, tasks);

    std::cout << "[MovingAI] Benchmark loaded: map=" << grid_map->width << "x" << grid_map->height
              << ", valid_tasks=" << tasks.size() << std::endl;

    return {grid_map, tasks};
}

std::vector<TaskPtr> MovingAILoader::validate_tasks(
    std::shared_ptr<GridMap> map,
    const std::vector<TaskPtr>& tasks
) {
    std::vector<TaskPtr> valid_tasks;
    valid_tasks.reserve(tasks.size());

    int invalid_count = 0;

    for (const auto& task : tasks) {
        const auto& pickup = task->pickup_location;
        const auto& delivery = task->delivery_location;

        if (!map->is_valid(pickup.x, pickup.y) || !map->is_valid(delivery.x, delivery.y)) {
            ++invalid_count;
            continue;
        }

        if (map->is_obstacle(pickup.x, pickup.y) || map->is_obstacle(delivery.x, delivery.y)) {
            ++invalid_count;
            continue;
        }

        valid_tasks.push_back(task);
    }

    if (invalid_count > 0) {
        std::cout << "[MovingAI] Filtered " << invalid_count << " invalid tasks" << std::endl;
    }

    return valid_tasks;
}

bool MovingAILoader::export_scen_with_arrival_times(
    const std::string& output_file,
    const std::string& map_name,
    int map_width,
    int map_height,
    const std::vector<TaskPtr>& tasks,
    const std::vector<double>& arrival_times
) {
    if (tasks.size() != arrival_times.size()) {
        std::cerr << "[MovingAI] Task and arrival-time counts differ: "
                  << tasks.size() << " vs " << arrival_times.size() << std::endl;
        return false;
    }

    std::ofstream file(output_file);
    if (!file.is_open()) {
        std::cerr << "[MovingAI] Cannot create output file: " << output_file << std::endl;
        return false;
    }

    file << "version 1.1\n";
    file << "# Extended format with arrival_time (seconds)\n";
    file << "# bucket map width height start_x start_y goal_x goal_y optimal arrival_time\n";

    for (size_t i = 0; i < tasks.size(); ++i) {
        const auto& task = tasks[i];
        double arrival = arrival_times[i];

        int optimal = std::abs(task->pickup_location.x - task->delivery_location.x)
                    + std::abs(task->pickup_location.y - task->delivery_location.y);

        file << 0 << "\t"                           // bucket
             << map_name << "\t"                    // map
             << map_width << "\t"                   // width
             << map_height << "\t"                  // height
             << task->pickup_location.x << "\t"    // start_x (pickup)
             << task->pickup_location.y << "\t"    // start_y
             << task->delivery_location.x << "\t"  // goal_x (delivery)
             << task->delivery_location.y << "\t"  // goal_y
             << optimal << "\t"                    // optimal_length
             << std::fixed << std::setprecision(6) << arrival  // arrival_time
             << "\n";
    }

    file.close();
    std::cout << "[MovingAI] Exported scenario file: " << output_file
              << " (" << tasks.size() << " tasks)" << std::endl;
    return true;
}

bool MovingAILoader::export_scen(
    const std::string& output_file,
    const std::string& map_name,
    int map_width,
    int map_height,
    const std::vector<TaskPtr>& tasks
) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        std::cerr << "[MovingAI] Cannot create output file: " << output_file << std::endl;
        return false;
    }

    file << "version 1\n";

    for (size_t i = 0; i < tasks.size(); ++i) {
        const auto& task = tasks[i];

        int optimal = std::abs(task->pickup_location.x - task->delivery_location.x)
                    + std::abs(task->pickup_location.y - task->delivery_location.y);

        file << 0 << "\t"                           // bucket
             << map_name << "\t"                    // map
             << map_width << "\t"                   // width
             << map_height << "\t"                  // height
             << task->pickup_location.x << "\t"    // start_x (pickup)
             << task->pickup_location.y << "\t"    // start_y
             << task->delivery_location.x << "\t"  // goal_x (delivery)
             << task->delivery_location.y << "\t"  // goal_y
             << optimal                            // optimal_length
             << "\n";
    }

    file.close();
    std::cout << "[MovingAI] Exported standard scenario file: " << output_file
              << " (" << tasks.size() << " tasks)" << std::endl;
    return true;
}

} // namespace lns_mapf
