
#ifndef LNS_MAPF_MOVINGAI_LOADER_HPP
#define LNS_MAPF_MOVINGAI_LOADER_HPP

#include <string>
#include <vector>
#include <memory>
#include "core/types.hpp"
#include "core/task.hpp"
#include "environment/grid_map.hpp"

namespace lns_mapf {

class MovingAIMapLoader {
public:
    static std::shared_ptr<GridMap> load_map(const std::string& map_file);

private:
    static bool is_passable(char cell);
};

class MovingAIScenLoader {
public:
    struct ScenTask {
        int bucket;
        std::string map_name;
        int map_width;
        int map_height;
        Position start;
        Position goal;
        double optimal_length;
    };

    static std::vector<ScenTask> load_scen(const std::string& scen_file);

    static std::vector<TaskPtr> convert_to_tasks(
        const std::vector<ScenTask>& scen_tasks,
        int start_id = 0
    );
};

class MovingAILoader {
public:
    static std::pair<std::shared_ptr<GridMap>, std::vector<TaskPtr>>
    load_benchmark(const std::string& map_file,
                   const std::string& scen_file,
                   int max_tasks = 0);

    static std::vector<TaskPtr> validate_tasks(
        std::shared_ptr<GridMap> map,
        const std::vector<TaskPtr>& tasks
    );

    static bool export_scen_with_arrival_times(
        const std::string& output_file,
        const std::string& map_name,
        int map_width,
        int map_height,
        const std::vector<TaskPtr>& tasks,
        const std::vector<double>& arrival_times
    );

    static bool export_scen(
        const std::string& output_file,
        const std::string& map_name,
        int map_width,
        int map_height,
        const std::vector<TaskPtr>& tasks
    );
};

} // namespace lns_mapf

#endif // LNS_MAPF_MOVINGAI_LOADER_HPP
