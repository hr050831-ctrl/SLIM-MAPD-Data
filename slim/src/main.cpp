
#include <iostream>
#include <vector>
#include <memory>
#include <random>
#include <algorithm>
#include <chrono>
#include <map>
#include <set>
#include <queue>
#include <iomanip>
#include <cmath>
#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>
#include <unordered_map>
#include <cctype>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <limits>
#include <unordered_set>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#elif defined(__linux__)
#include <malloc.h>
#endif

#include "core/types.hpp"
#include "core/agent.hpp"
#include "core/task.hpp"
#include "core/task_pool.hpp"
#include "environment/grid_map.hpp"
#include "algorithms/conflict_detector.hpp"
#include "algorithms/path_planner.hpp"
#include "algorithms/hash_sipp.hpp"
#include "algorithms/hungarian.hpp"
#include "utils/poisson_task_generator.hpp"
#include "utils/movingai_loader.hpp"
#include "utils/timer.hpp"
#include "metrics/service_time.hpp"

using namespace lns_mapf;


struct LNSConvergenceCollector {
    struct DataPoint {
        int timestep;
        double scheduled_delay;
        int active_agents;
        int hard_conflicts;
        int soft_conflicts;
        bool lns_improved;
    };

    std::vector<DataPoint> data;
    std::mutex mutex;
    bool enabled = false;
    int start_timestep = 100;
    int end_timestep = 500;

    void add(int timestep, double delay, int active_agents, int hard_conf, int soft_conf = 0, bool improved = false) {
        if (!enabled) return;
        if (timestep < start_timestep || timestep > end_timestep) return;
        std::lock_guard<std::mutex> lock(mutex);
        data.push_back({timestep, delay, active_agents, hard_conf, soft_conf, improved});
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex);
        data.clear();
    }

    void enable(int start_ts = 100, int end_ts = 500) {
        enabled = true;
        start_timestep = start_ts;
        end_timestep = end_ts;
    }
    void disable() { enabled = false; }

    bool export_to_csv(const std::string& filename) const {
        std::ofstream file(filename);
        if (!file.is_open()) return false;
        file << "timestep,scheduled_delay,active_agents,hard_conflicts,soft_conflicts,lns_improved\n";
        for (const auto& dp : data) {
            file << dp.timestep << "," << dp.scheduled_delay << ","
                 << dp.active_agents << "," << dp.hard_conflicts << ","
                 << dp.soft_conflicts << "," << (dp.lns_improved ? 1 : 0) << "\n";
        }
        return true;
    }
};

LNSConvergenceCollector g_lns_convergence_collector;


enum class PlannerType {
    SpaceTimeAStar,
    HashSIPP         ///< HashSIPP
};

struct FinalMetrics {
    int completed_tasks = 0;
    int total_tasks = 0;
    int simulation_steps = 0;
    int total_service_time = 0;
    double avg_service_time = 0.0;
    int total_path_length = 0;
    double avg_path_length = 0.0;
    int delivery_path_length = 0;
    double npc_mean = 0.0;
    double npc_std = 0.0;
    double npc_min = 0.0;
    double npc_max = 0.0;
    int npc_count = 0;
    double wall_time_sec = 0.0;
    double peak_memory_mb = -1.0;
};

static double get_current_rss_mb() {
#ifdef _WIN32
    using GetProcessMemoryInfoFn = BOOL(WINAPI *)(HANDLE, PPROCESS_MEMORY_COUNTERS, DWORD);

    static GetProcessMemoryInfoFn get_process_memory_info = []() -> GetProcessMemoryInfoFn {
        if (HMODULE kernel32 = GetModuleHandleA("kernel32.dll")) {
            if (auto fn = reinterpret_cast<GetProcessMemoryInfoFn>(
                    GetProcAddress(kernel32, "K32GetProcessMemoryInfo"))) {
                return fn;
            }
        }

        if (HMODULE psapi = LoadLibraryA("psapi.dll")) {
            if (auto fn = reinterpret_cast<GetProcessMemoryInfoFn>(
                    GetProcAddress(psapi, "GetProcessMemoryInfo"))) {
                return fn;
            }
        }

        return nullptr;
    }();

    if (!get_process_memory_info) {
        return -1.0;
    }

    PROCESS_MEMORY_COUNTERS_EX counters{};
    counters.cb = sizeof(counters);
    if (!get_process_memory_info(
            GetCurrentProcess(),
            reinterpret_cast<PPROCESS_MEMORY_COUNTERS>(&counters),
            sizeof(counters))) {
        return -1.0;
    }

    return static_cast<double>(counters.WorkingSetSize) / (1024.0 * 1024.0);
#else
    std::ifstream status("/proc/self/status");
    std::string key;
    while (status >> key) {
        if (key == "VmRSS:") {
            double kb = 0.0;
            std::string unit;
            status >> kb >> unit;
            return kb / 1024.0;
        }
        std::string rest;
        std::getline(status, rest);
    }
    return -1.0;
#endif
}

struct LifelongMAPDConfig {
    std::string map_file;
    std::string scen_file;
    std::vector<std::string> scen_files;

    int num_agents = 20;
    int comm_radius = 15;

    int num_tasks = 100;
    double lambda_rate = 0.1;

    PlannerType planner_type = PlannerType::HashSIPP;

    int random_seed = 42;

    int get_batch_threshold() const {
        double agent_capacity = num_agents / 100.0;
        double ratio = agent_capacity / lambda_rate;
        if (ratio > 5.0) return 1;
        else if (ratio > 2.0) return 2;
        else if (ratio > 1.0) return 3;
        else if (ratio > 0.5) return 5;
        else return 10;
    }

    int K = 2;

    int max_simulation_steps = 50000;

    int lns_iterations = 10;
    double lns_destroy_ratio = 0.3;
    int lns_safe_window = 5;

    bool enable_pre_plan = true;

    bool enable_lns = true;

    bool quiet = false;

    int task_repeat_cycles = 1;
    std::string checkpoint_output_file;
    int checkpoint_interval = 10;
    int memory_sample_interval = 1;
    bool prune_completed_history = false;
    int compact_state_interval = 0;
    int memory_trim_interval = 0;
    std::string spatial_residual_output_file;
};


class LifelongMAPDSystem {
public:
    LifelongMAPDSystem(const LifelongMAPDConfig& config)
        : config_(config), current_phase_(1), simulation_time_(0) {}

    bool initialize() {
        std::cout << "\n========== Lifelong MAPD initialization ==========\n";

        if (!load_benchmark_data()) {
            return false;
        }

        generate_arrival_times();

        initialize_agents();

        global_occupancy_.clear();

        open_checkpoint_file();
        open_spatial_residual_file();
        update_peak_memory();
        write_checkpoint("initialized");

        std::cout << "[Initialization] completed\n";
        std::cout << "  - agents: " << agents_.size() << "\n";
        std::cout << "  - tasks: " << all_tasks_.size() << "\n";
        std::cout << "  - arrival_rate: " << config_.lambda_rate << "\n";
        std::cout << "  - batch_threshold: " << config_.get_batch_threshold() << "\n";
        std::cout << "  - planner: " << (config_.planner_type == PlannerType::HashSIPP ?
                                        "HashSIPP" : "SpaceTimeAStar") << "\n";
        std::cout << "  - preplanning: " << (config_.enable_pre_plan ? "enabled" : "disabled") << "\n";
        std::cout << "  - LNS: " << (config_.enable_lns ? "enabled" : "disabled") << "\n";
        std::cout << "  - estimated_duration: " << std::fixed << std::setprecision(1)
                  << poisson_generator_->get_total_duration() << " s\n";

        return true;
    }

    void run() {
        std::cout << "\n========== Starting simulation ==========\n";
        std::cout.flush();

        Timer total_timer;
        lns_rng_ = std::mt19937(config_.random_seed);
        start_pre_plan_thread();
        print_status();

        while (true) {
            bool converged = is_converged();
            if (converged || simulation_time_.load() >= config_.max_simulation_steps) {
                break;
            }

            simulation_time_.fetch_add(1);
            int current_time = simulation_time_.load();
            g_safe_interval_gap_collector.set_current_timestep(current_time);
            sync_all_path_timestamps(current_time);
            inject_tasks_at_current_time();

            if (current_time <= 5) {
                phase1_greedy_assign();
            } else {
                apply_preassign_result();
                trigger_preassign_if_needed();
                trigger_hungarian_if_needed();
                if (hungarian_running_.load()) {
                    std::unique_lock<std::mutex> lock(hungarian_result_mutex_);
                    hungarian_cv_.wait_for(lock, std::chrono::seconds(5), [this]() {
                        return !hungarian_running_.load();
                    });
                    if (hungarian_running_.load()) {
                        std::cout << "[Warning] Assignment worker timed out; continuing.\n";
                    }
                }
            }

            apply_hungarian_result();
            update_global_solution();

            if (config_.enable_lns) {
                run_lns_one_iteration(current_time);
            }
            update_global_solution();
            sync_all_path_timestamps(current_time);
            check_and_fix_global_conflicts();
            update_global_solution();
            trigger_pre_planning(current_time);
            execute_all_agents();
            handle_all_idle_agents_escape();
            update_global_solution();

            int checkpoint_interval = std::max(1, config_.checkpoint_interval);
            int memory_sample_interval = std::max(1, config_.memory_sample_interval);
            maybe_compact_and_trim_memory(current_time);
            if (current_time % memory_sample_interval == 0 ||
                current_time % checkpoint_interval == 0) {
                update_peak_memory();
            }
            if (current_time % checkpoint_interval == 0) {
                write_checkpoint("running");
            }

            if (current_time % 10 == 0) {
                print_status();
            }
        }

        stop_pre_plan_thread();
        stop_hungarian_thread();

        total_timer.stop();
        if (config_.prune_completed_history) {
            print_streaming_final_results(total_timer.elapsed());
        } else {
            print_final_results(total_timer.elapsed());
        }
        update_peak_memory();
        write_checkpoint("finished");
    }

    const FinalMetrics& get_final_metrics() const {
        return last_metrics_;
    }

    struct InternalStateStats {
        size_t path_history_tasks = 0;
        size_t path_history_nodes = 0;
        size_t current_path_nodes = 0;
        size_t future_task_count = 0;
        size_t preplan_nodes = 0;
        size_t actual_trajectory_nodes = 0;
        size_t completed_paths_count = 0;
        size_t completed_paths_nodes = 0;
        size_t global_solution_paths = 0;
        size_t global_solution_path_nodes = 0;
        size_t global_solution_occupancy_size = 0;
        size_t global_solution_occupancy_buckets = 0;
        size_t global_solution_edge_size = 0;
        size_t global_solution_edge_buckets = 0;
        size_t global_solution_conflict_points = 0;
        size_t failed_assignments_size = 0;
    };

    InternalStateStats collect_internal_state_stats() {
        InternalStateStats stats;

        for (const auto& agent : agents_) {
            stats.current_path_nodes += agent->current_path.size();
            stats.future_task_count += agent->future_tasks.size();
            stats.preplan_nodes += agent->pre_planned_path.size();
            stats.actual_trajectory_nodes += agent->actual_trajectory.size();
            stats.completed_paths_count += agent->completed_paths.size();
            for (const auto& [tid, path] : agent->completed_paths) {
                (void)tid;
                stats.completed_paths_nodes += path.size();
            }
            stats.path_history_tasks += agent->path_history.size();
            for (const auto& [tid, path] : agent->path_history) {
                (void)tid;
                stats.path_history_nodes += path.size();
            }
        }

        {
            std::lock_guard<std::mutex> lock(global_solution_.mutex);
            stats.global_solution_paths = global_solution_.agent_paths.size();
            for (const auto& [aid, path] : global_solution_.agent_paths) {
                (void)aid;
                stats.global_solution_path_nodes += path.size();
            }
            stats.global_solution_occupancy_size = global_solution_.occupancy.size();
            stats.global_solution_occupancy_buckets = global_solution_.occupancy.bucket_count();
            stats.global_solution_edge_size = global_solution_.edge_occupancy.size();
            stats.global_solution_edge_buckets = global_solution_.edge_occupancy.bucket_count();
            stats.global_solution_conflict_points = global_solution_.conflict_points.size();
        }

        {
            std::lock_guard<std::mutex> lock(failed_assignments_mutex_);
            stats.failed_assignments_size = failed_assignments_.size();
        }

        return stats;
    }

    void open_checkpoint_file() {
        if (config_.checkpoint_output_file.empty()) return;

        std::filesystem::path checkpoint_path(config_.checkpoint_output_file);
        if (!checkpoint_path.parent_path().empty()) {
            std::filesystem::create_directories(checkpoint_path.parent_path());
        }

        checkpoint_file_.open(checkpoint_path, std::ios::out | std::ios::trunc);
        if (!checkpoint_file_.is_open()) {
            std::cerr << "[Warning] Cannot create checkpoint file: "
                      << config_.checkpoint_output_file << "\n";
            return;
        }

        checkpoint_file_
            << "status,timestep,completed_tasks,total_tasks,arrived_tasks,task_pool_size,"
            << "active_agents,idle_agents,current_rss_mb,peak_memory_mb,"
            << "path_history_tasks,path_history_nodes,current_path_nodes,future_task_count,"
            << "preplan_nodes,actual_trajectory_nodes,completed_paths_count,completed_paths_nodes,"
            << "global_solution_paths,global_solution_path_nodes,"
            << "global_solution_occupancy_size,global_solution_occupancy_buckets,"
            << "global_solution_edge_size,global_solution_edge_buckets,"
            << "global_solution_conflict_points,failed_assignments_size\n";
        checkpoint_file_.flush();
    }

    void open_spatial_residual_file() {
        if (config_.spatial_residual_output_file.empty()) return;

        std::filesystem::path output_path(config_.spatial_residual_output_file);
        if (!output_path.parent_path().empty()) {
            std::filesystem::create_directories(output_path.parent_path());
        }

        spatial_residual_file_.open(output_path, std::ios::out | std::ios::trunc);
        if (!spatial_residual_file_.is_open()) {
            std::cerr << "[Warning] Cannot create spatial-residual file: "
                      << config_.spatial_residual_output_file << "\n";
            return;
        }

        spatial_residual_file_
            << "seed,timestep,query_type,agent_id,task_id,start_time,path_start_time,path_end_time,"
            << "start_x,start_y,waypoint_x,waypoint_y,goal_x,goal_y,"
            << "actual_spatial_moves,temporal_wait,static_start_to_waypoint,"
            << "static_waypoint_to_goal,static_distance,spatial_residual,"
            << "relative_spatial_residual,path_cost\n";
        spatial_residual_file_.flush();
    }

    long long static_distance_key(const Position& start, const Position& goal) const {
        long long n = static_cast<long long>(grid_map_->width) * grid_map_->height;
        long long start_id = static_cast<long long>(start.y) * grid_map_->width + start.x;
        long long goal_id = static_cast<long long>(goal.y) * grid_map_->width + goal.x;
        return start_id * n + goal_id;
    }

    int static_shortest_path_distance(const Position& start, const Position& goal) {
        if (!grid_map_) return -1;
        if (!grid_map_->is_free(start.x, start.y) || !grid_map_->is_free(goal.x, goal.y)) {
            return -1;
        }
        if (start == goal) return 0;

        long long key = static_distance_key(start, goal);
        auto cached = static_distance_cache_.find(key);
        if (cached != static_distance_cache_.end()) {
            return cached->second;
        }

        int width = grid_map_->width;
        int height = grid_map_->height;
        auto id = [width](const Position& p) {
            return p.y * width + p.x;
        };

        std::vector<int> dist(width * height, -1);
        std::queue<Position> q;
        dist[id(start)] = 0;
        q.push(start);

        static const int dx[] = {0, 0, 1, -1};
        static const int dy[] = {1, -1, 0, 0};

        while (!q.empty()) {
            Position cur = q.front();
            q.pop();
            int cur_dist = dist[id(cur)];

            for (int i = 0; i < 4; ++i) {
                Position next{cur.x + dx[i], cur.y + dy[i]};
                if (!grid_map_->is_free(next.x, next.y)) continue;
                int next_id = id(next);
                if (dist[next_id] >= 0) continue;

                dist[next_id] = cur_dist + 1;
                if (next == goal) {
                    int result = dist[next_id];
                    static_distance_cache_[key] = result;
                    static_distance_cache_[static_distance_key(goal, start)] = result;
                    return result;
                }
                q.push(next);
            }
        }

        static_distance_cache_[key] = -1;
        return -1;
    }

    void write_spatial_residual_row(const AgentPtr& agent,
                                    const TaskPtr& task,
                                    int finish_time) {
        if (!spatial_residual_file_.is_open() || !agent || !task) return;
        std::lock_guard<std::mutex> lock(spatial_residual_mutex_);

        auto trace_it = active_task_trace_by_agent_.find(agent->agent_id);
        ActiveTaskTrace trace;
        if (trace_it != active_task_trace_by_agent_.end() &&
            trace_it->second.task_id == task->task_id) {
            trace = trace_it->second;
        } else {
            trace.task_id = task->task_id;
            trace.start_position = agent->current_position;
            trace.start_time = task->release_time;
            trace.spatial_moves = 0;
        }

        int d_start_pickup = static_shortest_path_distance(
            trace.start_position, task->pickup_location);
        int d_pickup_delivery = static_shortest_path_distance(
            task->pickup_location, task->delivery_location);

        int static_distance = -1;
        int spatial_residual = -1;
        double relative_residual = 0.0;
        if (d_start_pickup >= 0 && d_pickup_delivery >= 0) {
            static_distance = d_start_pickup + d_pickup_delivery;
            spatial_residual = trace.spatial_moves - static_distance;
            if (static_distance > 0) {
                relative_residual = static_cast<double>(spatial_residual) / static_distance;
            }
        }

        int service_time = service_time_from_release(task->release_time, finish_time);
        spatial_residual_file_
            << config_.random_seed << ","
            << simulation_time_.load() << ","
            << agent->agent_id << ","
            << task->task_id << ","
            << task->release_time << ","
            << trace.start_time << ","
            << finish_time << ","
            << trace.start_position.x << ","
            << trace.start_position.y << ","
            << task->pickup_location.x << ","
            << task->pickup_location.y << ","
            << task->delivery_location.x << ","
            << task->delivery_location.y << ","
            << trace.spatial_moves << ","
            << d_start_pickup << ","
            << d_pickup_delivery << ","
            << static_distance << ","
            << spatial_residual << ","
            << std::fixed << std::setprecision(6) << relative_residual << ","
            << service_time << "\n";
        spatial_residual_file_.flush();
    }

    int count_spatial_moves_in_path(const Path& path) const {
        if (path.size() < 2) return 0;
        int moves = 0;
        for (size_t i = 1; i < path.size(); ++i) {
            if (path[i].x != path[i - 1].x || path[i].y != path[i - 1].y) {
                ++moves;
            }
        }
        return moves;
    }

    void write_spatial_residual_query(const std::string& query_type,
                                      int agent_id,
                                      int task_id,
                                      const Position& start,
                                      const std::optional<Position>& waypoint,
                                      const Position& goal,
                                      int start_time,
                                      const Path& path) {
        if (!spatial_residual_file_.is_open() || path.empty()) return;
        std::lock_guard<std::mutex> lock(spatial_residual_mutex_);

        int d_start_waypoint = -1;
        int d_waypoint_goal = -1;
        int static_distance = -1;
        if (waypoint) {
            d_start_waypoint = static_shortest_path_distance(start, *waypoint);
            d_waypoint_goal = static_shortest_path_distance(*waypoint, goal);
            if (d_start_waypoint >= 0 && d_waypoint_goal >= 0) {
                static_distance = d_start_waypoint + d_waypoint_goal;
            }
        } else {
            d_start_waypoint = static_shortest_path_distance(start, goal);
            if (d_start_waypoint >= 0) {
                static_distance = d_start_waypoint;
            }
        }

        int actual_moves = count_spatial_moves_in_path(path);
        int path_cost = std::max(0, path.back().t - path.front().t);
        int temporal_wait = std::max(0, path_cost - actual_moves);
        int spatial_residual = -1;
        double relative_residual = 0.0;
        if (static_distance >= 0) {
            spatial_residual = actual_moves - static_distance;
            if (static_distance > 0) {
                relative_residual = static_cast<double>(spatial_residual) / static_distance;
            }
        }

        Position waypoint_value = waypoint.value_or(Position{-1, -1});
        spatial_residual_file_
            << config_.random_seed << ","
            << simulation_time_.load() << ","
            << query_type << ","
            << agent_id << ","
            << task_id << ","
            << start_time << ","
            << path.front().t << ","
            << path.back().t << ","
            << start.x << ","
            << start.y << ","
            << waypoint_value.x << ","
            << waypoint_value.y << ","
            << goal.x << ","
            << goal.y << ","
            << actual_moves << ","
            << temporal_wait << ","
            << d_start_waypoint << ","
            << d_waypoint_goal << ","
            << static_distance << ","
            << spatial_residual << ","
            << std::fixed << std::setprecision(6) << relative_residual << ","
            << path_cost << "\n";
        spatial_residual_file_.flush();
    }

    void update_peak_memory() {
        double rss_mb = get_current_rss_mb();
        if (rss_mb > 0) {
            current_rss_mb_ = rss_mb;
            if (rss_mb > peak_memory_mb_) {
                peak_memory_mb_ = rss_mb;
            }
        }
    }

    void count_active_idle_agents(int& active_agents, int& idle_agents) const {
        active_agents = 0;
        idle_agents = 0;
        for (const auto& agent : agents_) {
            if (agent->current_task || !agent->future_tasks.empty()) {
                ++active_agents;
            } else {
                ++idle_agents;
            }
        }
    }

    void write_checkpoint(const std::string& status = "running") {
        if (!checkpoint_file_.is_open()) return;

        int active_agents = 0;
        int idle_agents = 0;
        count_active_idle_agents(active_agents, idle_agents);
        InternalStateStats state_stats = collect_internal_state_stats();

        checkpoint_file_
            << status << ","
            << simulation_time_.load() << ","
            << total_tasks_completed_.load() << ","
            << all_tasks_.size() << ","
            << next_task_index_ << ","
            << (task_pool_ ? task_pool_->size() : 0) << ","
            << active_agents << ","
            << idle_agents << ","
            << std::fixed << std::setprecision(4)
            << current_rss_mb_ << ","
            << peak_memory_mb_ << ","
            << state_stats.path_history_tasks << ","
            << state_stats.path_history_nodes << ","
            << state_stats.current_path_nodes << ","
            << state_stats.future_task_count << ","
            << state_stats.preplan_nodes << ","
            << state_stats.actual_trajectory_nodes << ","
            << state_stats.completed_paths_count << ","
            << state_stats.completed_paths_nodes << ","
            << state_stats.global_solution_paths << ","
            << state_stats.global_solution_path_nodes << ","
            << state_stats.global_solution_occupancy_size << ","
            << state_stats.global_solution_occupancy_buckets << ","
            << state_stats.global_solution_edge_size << ","
            << state_stats.global_solution_edge_buckets << ","
            << state_stats.global_solution_conflict_points << ","
            << state_stats.failed_assignments_size << "\n";
        checkpoint_file_.flush();
    }

    void compact_streaming_state() {
        {
            std::lock_guard<std::mutex> lock(global_solution_.mutex);
            global_solution_.compact_occupancy_from_paths();
        }

        if (global_occupancy_.empty()) {
            OccupancyMap compact_empty;
            global_occupancy_.swap(compact_empty);
        } else {
            update_global_occupancy();
        }

        {
            std::lock_guard<std::mutex> lock(failed_assignments_mutex_);
            if (failed_assignments_.size() > static_cast<size_t>(config_.num_agents * 16)) {
                failed_assignments_.clear();
            }
        }
    }

    void maybe_trim_process_memory() {
#if defined(__linux__)
        malloc_trim(0);
#endif
    }

    void maybe_compact_and_trim_memory(int current_time) {
        if (current_time <= 0) return;

        int compact_interval = config_.compact_state_interval;
        if (compact_interval > 0 && current_time % compact_interval == 0) {
            compact_streaming_state();
        }

        int trim_interval = config_.memory_trim_interval;
        if (trim_interval > 0 && current_time % trim_interval == 0) {
            maybe_trim_process_memory();
            update_peak_memory();
        }
    }

    void record_executed_step(const AgentPtr& agent,
                              const Position& prev_position,
                              bool picked_up_before_step) {
        if (agent->current_position != prev_position) {
            if (!config_.prune_completed_history ||
                agents_with_recorded_trajectory_.count(agent->agent_id) > 0) {
                ++online_total_path_length_;
            }
        }
        agents_with_recorded_trajectory_.insert(agent->agent_id);

        if (!agent->current_task) return;

        if (picked_up_before_step) {
            ++active_delivery_steps_by_agent_[agent->agent_id];
        } else if (agent->current_position == agent->current_task->pickup_location) {
            active_delivery_steps_by_agent_[agent->agent_id] = 1;
        }
    }

    void record_completed_task_metrics(const AgentPtr& agent, const TaskPtr& task) {
        if (!task) return;

        int finish_time = simulation_time_.load();
        online_total_service_time_ +=
            service_time_from_release(task->release_time, finish_time);

        int delivery_steps = 0;
        auto delivery_it = active_delivery_steps_by_agent_.find(agent->agent_id);
        if (delivery_it != active_delivery_steps_by_agent_.end()) {
            delivery_steps = delivery_it->second;
            active_delivery_steps_by_agent_.erase(delivery_it);
        }

        if (delivery_steps <= 0) {
            delivery_steps = std::abs(task->pickup_location.x - task->delivery_location.x)
                           + std::abs(task->pickup_location.y - task->delivery_location.y);
        }

        if (delivery_steps > 0) {
            online_total_delivery_path_length_ += delivery_steps;

            int manhattan = std::abs(task->pickup_location.x - task->delivery_location.x)
                          + std::abs(task->pickup_location.y - task->delivery_location.y);
            if (manhattan > 0) {
                double npc = static_cast<double>(delivery_steps) / manhattan;
                online_npc_sum_ += npc;
                online_npc_sum_sq_ += npc * npc;
                online_npc_min_ = std::min(online_npc_min_, npc);
                online_npc_max_ = std::max(online_npc_max_, npc);
                ++online_npc_count_;
            }
        }

    }

    void populate_streaming_final_metrics(double total_time) {
        int completed = total_tasks_completed_.load();
        int makespan = simulation_time_.load();

        last_metrics_.completed_tasks = completed;
        last_metrics_.total_tasks = static_cast<int>(all_tasks_.size());
        last_metrics_.simulation_steps = makespan;
        last_metrics_.total_service_time = online_total_service_time_;
        last_metrics_.avg_service_time =
            (completed > 0) ? static_cast<double>(online_total_service_time_) / completed : 0.0;
        last_metrics_.total_path_length = online_total_path_length_;
        last_metrics_.avg_path_length =
            (completed > 0) ? static_cast<double>(online_total_path_length_) / completed : 0.0;
        last_metrics_.delivery_path_length = online_total_delivery_path_length_;

        if (online_npc_count_ > 0) {
            double mean = online_npc_sum_ / online_npc_count_;
            double variance = 0.0;
            if (online_npc_count_ > 1) {
                variance = (online_npc_sum_sq_ -
                            online_npc_sum_ * online_npc_sum_ / online_npc_count_) /
                           (online_npc_count_ - 1);
            }
            last_metrics_.npc_mean = mean;
            last_metrics_.npc_std = std::sqrt(std::max(0.0, variance));
            last_metrics_.npc_min = online_npc_min_;
            last_metrics_.npc_max = online_npc_max_;
            last_metrics_.npc_count = online_npc_count_;
        }

        last_metrics_.wall_time_sec = total_time;
        last_metrics_.peak_memory_mb = peak_memory_mb_;
    }

    void print_streaming_final_results(double total_time) {
        update_peak_memory();
        populate_streaming_final_metrics(total_time);

        std::cout << "\n========== Lifelong MAPD results ==========\n";
        std::cout << "[Tasks] completed=" << last_metrics_.completed_tasks
                  << "/" << last_metrics_.total_tasks << "\n";
        std::cout << "[Path] SOC=" << last_metrics_.total_service_time
                  << ", Makespan=" << last_metrics_.simulation_steps
                  << ", AvgServiceTime=" << std::fixed << std::setprecision(2)
                  << last_metrics_.avg_service_time
                  << ", TotalPathLength=" << last_metrics_.total_path_length
                  << ", AvgPathLength=" << std::fixed << std::setprecision(2)
                  << last_metrics_.avg_path_length << "\n";
        std::cout << "[NPC] DeliveryPathLength=" << last_metrics_.delivery_path_length
                  << ", NPC_Mean=" << std::fixed << std::setprecision(4) << last_metrics_.npc_mean
                  << ", NPC_Std=" << std::fixed << std::setprecision(4) << last_metrics_.npc_std
                  << ", NPC_Min=" << std::fixed << std::setprecision(4) << last_metrics_.npc_min
                  << ", NPC_Max=" << std::fixed << std::setprecision(4) << last_metrics_.npc_max
                  << ", NPC_Count=" << last_metrics_.npc_count << "\n";
        if (peak_memory_mb_ > 0) {
            std::cout << "[Memory] PeakRSS=" << std::fixed << std::setprecision(2)
                      << peak_memory_mb_ << " MB\n";
        }
        std::cout << "[Runtime] steps=" << simulation_time_
                  << ", wall_time=" << std::fixed << std::setprecision(3)
                  << total_time << " s\n";
    }

    bool are_all_agents_idle() const {
        for (const auto& agent : agents_) {
            if (agent->current_task || !agent->future_tasks.empty()) {
                return false;
            }
        }
        return true;
    }

    void stop_all_threads() {
        std::cout << "[Shutdown] Stopping background workers...\n";

        pre_plan_should_stop_.store(true);
        pre_plan_cv_.notify_all();
        if (pre_plan_thread_.joinable()) {
            pre_plan_thread_.join();
        }

        preassign_should_stop_.store(true);
        if (preassign_thread_.joinable()) {
            preassign_thread_.join();
        }

        hungarian_should_stop_.store(true);
        if (hungarian_thread_.joinable()) {
            hungarian_thread_.join();
        }

        std::cout << "[Shutdown] All background workers stopped\n";
    }

    ~LifelongMAPDSystem() {
        stop_all_threads();
    }

    bool export_tasks_to_scen(const std::string& output_file) {
        if (all_tasks_.empty() || arrival_times_.empty()) {
            std::cerr << "[Export] Tasks or arrival times are empty\n";
            return false;
        }

        std::string map_name = config_.map_file;
        size_t last_slash = map_name.find_last_of("/\\");
        if (last_slash != std::string::npos) {
            map_name = map_name.substr(last_slash + 1);
        }

        return MovingAILoader::export_scen_with_arrival_times(
            output_file,
            map_name,
            grid_map_->width,
            grid_map_->height,
            all_tasks_,
            arrival_times_
        );
    }

private:
    LifelongMAPDConfig config_;
    FinalMetrics last_metrics_;
    double peak_memory_mb_{-1.0};
    double current_rss_mb_{-1.0};
    std::ofstream checkpoint_file_;
    std::ofstream spatial_residual_file_;
    std::mutex spatial_residual_mutex_;
    int online_total_service_time_{0};
    int online_total_path_length_{0};
    int online_total_delivery_path_length_{0};
    int online_npc_count_{0};
    double online_npc_sum_{0.0};
    double online_npc_sum_sq_{0.0};
    double online_npc_min_{std::numeric_limits<double>::max()};
    double online_npc_max_{0.0};
    std::unordered_map<int, int> active_delivery_steps_by_agent_;
    struct ActiveTaskTrace {
        int task_id = -1;
        Position start_position;
        int start_time = 0;
        int spatial_moves = 0;
    };
    std::unordered_map<int, ActiveTaskTrace> active_task_trace_by_agent_;
    std::unordered_map<long long, int> static_distance_cache_;
    std::unordered_set<int> agents_with_recorded_trajectory_;

    std::shared_ptr<GridMap> grid_map_;
    std::vector<TaskPtr> all_tasks_;
    std::shared_ptr<TaskPool> task_pool_;
    std::vector<AgentPtr> agents_;
    std::unordered_map<int, AgentPtr> agent_map_;

    std::unique_ptr<PoissonTaskGenerator> poisson_generator_;
    std::vector<double> arrival_times_;
    int next_task_index_ = 0;

    OccupancyMap global_occupancy_;
    std::mutex occupancy_mutex_;

    std::set<std::pair<int, int>> failed_assignments_;
    std::mutex failed_assignments_mutex_;

    int current_phase_;
    std::atomic<int> simulation_time_{0};

    std::atomic<int> total_tasks_completed_{0};
    int last_conflict_count_{-1};
    int consecutive_no_improvement_{0};
    static constexpr int OSCILLATION_THRESHOLD = 3;

    static constexpr int PRE_PLAN_THRESHOLD = 1;

    struct PrePlanRequest {
        int agent_id;
        int task_id;
        Position start_pos;
        int start_time;
        Position pickup;
        Position delivery;
        std::vector<std::pair<int, Path>> constraint_snapshot;
    };

    std::thread pre_plan_thread_;
    std::atomic<bool> pre_plan_should_stop_{false};
    std::queue<PrePlanRequest> pre_plan_queue_;
    std::mutex pre_plan_queue_mutex_;
    std::condition_variable pre_plan_cv_;


    std::thread hungarian_thread_;
    std::atomic<bool> hungarian_running_{false};
    std::atomic<bool> hungarian_should_stop_{false};

    struct HungarianResult {
        std::vector<std::pair<int, int>> assignments;  // (agent_id, task_id)
        std::map<int, Path> paths;                     // agent_id -> path
        std::map<int, bool> is_append;
        bool ready = false;
    };
    HungarianResult hungarian_result_;
    std::mutex hungarian_result_mutex_;
    std::condition_variable hungarian_cv_;

    std::thread preassign_thread_;
    std::atomic<bool> preassign_running_{false};
    std::atomic<bool> preassign_should_stop_{false};

    struct PreassignResult {
        std::vector<std::pair<int, int>> assignments;  // (agent_id, task_id)
        int snapshot_time;
        bool ready = false;
    };
    PreassignResult preassign_result_;
    std::mutex preassign_result_mutex_;

    struct PreassignAgentSnapshot {
        int agent_id;
        Position start_pos;
        int estimated_end_time;
    };

    std::mt19937 lns_rng_;

    struct LNSResult {
        std::map<int, Path> improved_paths;
        bool ready = false;
    };
    LNSResult lns_result_;
    std::mutex lns_result_mutex_;

    struct GlobalSolution {
        std::map<int, TaskPtr> agent_tasks;   // agent_id -> task
        std::map<int, Path> agent_paths;      // agent_id -> path
        std::mutex mutex;

        std::unordered_map<SpaceTimePoint, std::vector<int>, SpaceTimePointHash> occupancy;  // (x,y,t) -> [agent_ids]
        std::unordered_map<EdgeKey, std::vector<int>, EdgeKeyHash> edge_occupancy;
        std::unordered_set<int> conflicting_agents;
        std::unordered_set<SpaceTimePoint, SpaceTimePointHash> conflict_points;

        void remove_path(int agent_id) {
            auto it = agent_paths.find(agent_id);
            if (it == agent_paths.end()) return;

            const auto& path = it->second;
            for (size_t i = 0; i < path.size(); ++i) {
                const auto& node = path[i];

                SpaceTimePoint key{node.x, node.y, node.t};
                auto occ_it = occupancy.find(key);
                if (occ_it != occupancy.end()) {
                    auto& vec = occ_it->second;
                    vec.erase(std::remove(vec.begin(), vec.end(), agent_id), vec.end());
                    if (vec.empty()) {
                        occupancy.erase(occ_it);
                        conflict_points.erase(key);
                    } else if (vec.size() == 1) {
                        conflict_points.erase(key);
                    }
                }

                if (i > 0) {
                    const auto& prev = path[i - 1];
                    if (prev.x != node.x || prev.y != node.y) {
                        EdgeKey edge_key(node.x, node.y, prev.x, prev.y, prev.t);
                        auto edge_it = edge_occupancy.find(edge_key);
                        if (edge_it != edge_occupancy.end()) {
                            auto& vec = edge_it->second;
                            vec.erase(std::remove(vec.begin(), vec.end(), agent_id), vec.end());
                            if (vec.empty()) {
                                edge_occupancy.erase(edge_it);
                            }
                        }
                    }
                }
            }
        }

        std::unordered_set<int> add_path(int agent_id, const Path& path) {
            std::unordered_set<int> conflicts;
            for (size_t i = 0; i < path.size(); ++i) {
                const auto& node = path[i];

                SpaceTimePoint key{node.x, node.y, node.t};
                auto& agents_at_point = occupancy[key];
                if (!agents_at_point.empty()) {
                    for (int other_id : agents_at_point) {
                        if (other_id != agent_id) {
                            conflicts.insert(other_id);
                            conflicts.insert(agent_id);
                        }
                    }
                    if (std::find(agents_at_point.begin(), agents_at_point.end(), agent_id) == agents_at_point.end()) {
                        conflict_points.insert(key);
                    }
                }
                if (std::find(agents_at_point.begin(), agents_at_point.end(), agent_id) == agents_at_point.end()) {
                    agents_at_point.push_back(agent_id);
                }

                if (i > 0) {
                    const auto& prev = path[i - 1];
                    if (prev.x != node.x || prev.y != node.y) {
                        EdgeKey edge_key(node.x, node.y, prev.x, prev.y, prev.t);
                        auto& agents_at_edge = edge_occupancy[edge_key];
                        if (std::find(agents_at_edge.begin(), agents_at_edge.end(), agent_id) == agents_at_edge.end()) {
                            agents_at_edge.push_back(agent_id);
                        }
                    }
                }
            }
            return conflicts;
        }

        std::unordered_set<int> update_path(int agent_id, const Path& new_path) {
            remove_path(agent_id);
            agent_paths[agent_id] = new_path;
            return add_path(agent_id, new_path);
        }

        void rebuild_conflicts() {
            conflicting_agents.clear();
            for (const auto& key : conflict_points) {
                auto it = occupancy.find(key);
                if (it != occupancy.end() && it->second.size() > 1) {
                    conflicting_agents.insert(it->second.begin(), it->second.end());
                }
            }
        }

        void compact_occupancy_from_paths() {
            std::unordered_map<SpaceTimePoint, std::vector<int>, SpaceTimePointHash> new_occupancy;
            std::unordered_map<EdgeKey, std::vector<int>, EdgeKeyHash> new_edge_occupancy;
            std::unordered_set<SpaceTimePoint, SpaceTimePointHash> new_conflict_points;

            size_t vertex_reserve = 0;
            size_t edge_reserve = 0;
            for (const auto& [aid, path] : agent_paths) {
                (void)aid;
                vertex_reserve += path.size();
                if (!path.empty()) edge_reserve += path.size() - 1;
            }
            new_occupancy.reserve(vertex_reserve);
            new_edge_occupancy.reserve(edge_reserve);

            for (const auto& [aid, path] : agent_paths) {
                for (size_t i = 0; i < path.size(); ++i) {
                    const auto& node = path[i];
                    SpaceTimePoint key{node.x, node.y, node.t};
                    auto& agents_at_point = new_occupancy[key];
                    if (!agents_at_point.empty() &&
                        std::find(agents_at_point.begin(), agents_at_point.end(), aid) == agents_at_point.end()) {
                        new_conflict_points.insert(key);
                    }
                    if (std::find(agents_at_point.begin(), agents_at_point.end(), aid) == agents_at_point.end()) {
                        agents_at_point.push_back(aid);
                    }

                    if (i > 0) {
                        const auto& prev = path[i - 1];
                        if (prev.x != node.x || prev.y != node.y) {
                            EdgeKey edge_key(node.x, node.y, prev.x, prev.y, prev.t);
                            auto& agents_at_edge = new_edge_occupancy[edge_key];
                            if (std::find(agents_at_edge.begin(), agents_at_edge.end(), aid) == agents_at_edge.end()) {
                                agents_at_edge.push_back(aid);
                            }
                        }
                    }
                }
            }

            occupancy.swap(new_occupancy);
            edge_occupancy.swap(new_edge_occupancy);
            conflict_points.swap(new_conflict_points);
            rebuild_conflicts();
        }

        int count_hard_conflicts() const {
            int count = 0;
            for (const auto& key : conflict_points) {
                auto it = occupancy.find(key);
                if (it != occupancy.end() && it->second.size() > 1) {
                    int n = static_cast<int>(it->second.size());
                    count += n * (n - 1) / 2;
                }
            }
            return count;
        }

        std::vector<std::tuple<int,int,int,std::vector<int>>> get_conflict_details() const {
            std::vector<std::tuple<int,int,int,std::vector<int>>> details;
            for (const auto& key : conflict_points) {
                auto it = occupancy.find(key);
                if (it != occupancy.end() && it->second.size() > 1) {
                    details.emplace_back(key.x, key.y, key.t, it->second);
                }
            }
            return details;
        }
    };
    GlobalSolution global_solution_;


    bool load_benchmark_data() {
        std::cout << "[Load] map: " << config_.map_file << "\n";

        auto [map, first_tasks] = MovingAILoader::load_benchmark(
            config_.map_file, config_.scen_files[0], config_.num_tasks);

        if (!map) {
            std::cerr << "[Error] Failed to load map\n";
            return false;
        }
        grid_map_ = map;

        all_tasks_.clear();
        int task_id_offset = 0;

        int repeat_cycles = std::max(1, config_.task_repeat_cycles);
        for (int cycle = 0; cycle < repeat_cycles; ++cycle) {
            if (repeat_cycles > 1) {
                std::cout << "[Load] Task-file cycle " << (cycle + 1)
                          << "/" << repeat_cycles << "\n";
            }

            for (size_t file_idx = 0; file_idx < config_.scen_files.size(); ++file_idx) {
                const auto& scen_file = config_.scen_files[file_idx];
                std::cout << "[Load] Scenario file " << (file_idx + 1) << "/"
                          << config_.scen_files.size() << ": " << scen_file << "\n";

                auto [_, tasks] = MovingAILoader::load_benchmark(
                    config_.map_file, scen_file, config_.num_tasks);

                if (tasks.empty()) {
                    std::cerr << "[Warning] Scenario file  " << scen_file << " failed to load or is empty; skipping\n";
                    continue;
                }

                for (auto& task : tasks) {
                    task->task_id = task_id_offset++;
                    task->status = TaskStatus::Pending;
                    task->release_time = 0;
                    task->deadline.reset();
                    task->planned_path.reset();
                    task->_planned_path.clear();
                    task->has_picked_up = false;
                    task->original_agent_id.reset();
                    task->current_cargo_location.reset();
                    all_tasks_.push_back(task);
                }

                std::cout << "  - Loaded " << tasks.size() << " tasks (total: "
                          << all_tasks_.size() << ")\n";
            }
        }

        if (all_tasks_.empty()) {
            std::cerr << "[Error] No tasks were loaded\n";
            return false;
        }

        std::cout << "[Load] Loaded " << all_tasks_.size() << " tasks in total\n";

        task_pool_ = std::make_shared<TaskPool>();

        for (const auto& task : all_tasks_) {
            task_pool_->register_task(task);
        }

        return true;
    }

    void generate_arrival_times() {
        poisson_generator_ = std::make_unique<PoissonTaskGenerator>(
            static_cast<int>(all_tasks_.size()),
            config_.lambda_rate,
            config_.random_seed
        );

        arrival_times_ = poisson_generator_->generate_arrival_times();

        auto stats = poisson_generator_->get_statistics();
        std::cout << "[Poisson] Arrival times generated\n";
        std::cout << "  - Mean interval: " << std::fixed << std::setprecision(2)
                  << stats.avg_interval << " s\n";
        std::cout << "  - Minimum interval: " << stats.min_interval << " s\n";
        std::cout << "  - Maximum interval: " << stats.max_interval << " s\n";
    }

    void initialize_agents() {
        auto free_cells = grid_map_->get_free_cells();

        std::mt19937 rng(config_.random_seed + 1000);
        std::shuffle(free_cells.begin(), free_cells.end(), rng);

        agents_.clear();
        for (int i = 0; i < config_.num_agents && i < static_cast<int>(free_cells.size()); ++i) {
            auto agent = std::make_shared<Agent>(
                i, free_cells[i], grid_map_, task_pool_, config_.comm_radius);
            agent->initialize_operators(RepairOperatorType::Standard);

            if (config_.planner_type == PlannerType::HashSIPP) {
                agent->set_planner_type(PathPlannerType::HashSIPP);
            } else {
                agent->set_planner_type(PathPlannerType::SpaceTimeAStar);
            }

            agent->mode = AgentMode::Executing;
            agent->silent_mode = true;
            agents_.push_back(agent);
            agent_map_[agent->agent_id] = agent;
        }

        for (auto& agent : agents_) {
            agent->all_agents = agents_;
        }

        if (!agents_.empty()) {
            agents_[0]->has_token = true;
        }
    }


    static constexpr int DELIVERY_WAIT_STEPS = 0;

    void add_wait_at_end(Path& path, int wait_steps = DELIVERY_WAIT_STEPS) {
        if (path.empty() || wait_steps <= 0) return;

        const PathNode& last = path.back();
        for (int i = 1; i <= wait_steps; ++i) {
            path.emplace_back(last.x, last.y, last.t + i,
                             NodeType::Waypoint, last.task_id);
        }
    }



    void inject_tasks_at_current_time() {
        while (next_task_index_ < static_cast<int>(arrival_times_.size())) {
            double arrival_time = arrival_times_[next_task_index_];
            int arrival_step = static_cast<int>(std::ceil(arrival_time));

            if (arrival_step <= simulation_time_) {
                TaskPtr task = all_tasks_[next_task_index_];
                task->release_time = simulation_time_;
                task_pool_->add_task(task);
                ++next_task_index_;
            } else {
                break;
            }
        }
    }

    bool all_tasks_arrived() const {
        return next_task_index_ >= static_cast<int>(all_tasks_.size());
    }


    void phase1_greedy_assign() {
        std::vector<AgentPtr> idle_agents;
        for (const auto& agent : agents_) {
            if (!agent->current_task && agent->future_tasks.empty()) {
                idle_agents.push_back(agent);
            }
        }

        if (idle_agents.empty() || task_pool_->is_empty()) {
            return;
        }

        std::sort(idle_agents.begin(), idle_agents.end(),
            [](const AgentPtr& a, const AgentPtr& b) {
                return a->agent_id < b->agent_id;
            });

        update_global_occupancy();

        for (const auto& agent : idle_agents) {
            if (task_pool_->is_empty()) break;

            TaskPtr best_task = find_nearest_task(agent);
            if (!best_task) continue;

            bool success = plan_task_for_agent(agent, best_task);

            if (success) {
                task_pool_->remove_task(best_task);

                add_path_to_occupancy(agent->agent_id, agent->current_path);
            }
        }
    }

    TaskPtr find_nearest_task(const AgentPtr& agent) {
        auto available_tasks = task_pool_->get_all_tasks();
        if (available_tasks.empty()) return nullptr;

        TaskPtr best_task = nullptr;
        int best_distance = std::numeric_limits<int>::max();

        Position agent_pos = agent->current_position;

        for (const auto& task : available_tasks) {
            int dist = manhattan_distance(agent_pos, task->pickup_location);
            if (dist < best_distance) {
                best_distance = dist;
                best_task = task;
            }
        }

        return best_task;
    }

    bool plan_task_for_agent(const AgentPtr& agent, const TaskPtr& task) {
        Position start = agent->current_position;
        Position pickup = task->pickup_location;
        Position delivery = task->delivery_location;

        if (!config_.quiet) {
            std::cout << "    [Planning] Agent " << agent->agent_id
                      << " plans task " << task->task_id
                      << " (" << start.x << "," << start.y
                      << ") -> (" << pickup.x << "," << pickup.y
                      << ") -> (" << delivery.x << "," << delivery.y << ")\n";
        }

        bool start_free = grid_map_->is_free(start.x, start.y);
        bool pickup_free = grid_map_->is_free(pickup.x, pickup.y);
        bool delivery_free = grid_map_->is_free(delivery.x, delivery.y);

        if (!start_free || !pickup_free || !delivery_free) {
            if (!config_.quiet) {
                std::cout << "    [Planning] Invalid position! start_free=" << start_free
                          << ", pickup_free=" << pickup_free
                          << ", delivery_free=" << delivery_free << "\n";
                std::cout.flush();
            }
            return false;
        }

        FastGreedyPlanner simple_planner(*grid_map_);
        auto simple_result = simple_planner.plan_with_waypoint(
            start, pickup, delivery, simulation_time_, task->task_id);

        if (!simple_result.success) {
            if (!config_.quiet) {
                std::cout << "    [Planning] The spatial A* check also failed; no path exists!\n";
                std::cout.flush();
            }
            return false;
        }

        if (!config_.quiet) {
            std::cout << "    [Planning] Spatial A* succeeded, path_length=" << simple_result.path.size() << "\n";
            std::cout.flush();
        }

        PlanResult result;

        if (config_.planner_type == PlannerType::HashSIPP) {
            HashSIPP planner(*grid_map_);

            std::vector<std::pair<int, Path>> other_paths;
            for (const auto& other_agent : agents_) {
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
                        if (node.t >= simulation_time_) {
                            future_path.push_back(node);
                        }
                    }
                    if (future_path.empty() || future_path.front().t > simulation_time_) {
                        future_path.insert(future_path.begin(),
                            PathNode(other_agent->current_position.x,
                                    other_agent->current_position.y,
                                    simulation_time_,
                                    NodeType::Waypoint, -1));
                    }
                    if (!future_path.empty()) {
                        other_paths.emplace_back(other_agent->agent_id, future_path);
                    }
                }
            }
            planner.build_from_paths(other_paths, agent->agent_id);

            result = planner.plan_with_waypoint(
                agent->current_position,
                task->pickup_location,
                task->delivery_location,
                simulation_time_,
                task->task_id
            );
        } else {
            BasicSpaceTimeAStar planner(*grid_map_, global_occupancy_);

            result = planner.plan_with_waypoint(
                agent->current_position,
                task->pickup_location,
                task->delivery_location,
                simulation_time_,
                task->task_id
            );
        }

        if (!config_.quiet) {
            std::cout << "    [Planning] success=" << (result.success ? "yes" : "no")
                      << ", path length=" << result.path.size() << "\n";
            std::cout.flush();
        }

        if (result.success && !result.path.empty()) {
            add_wait_at_end(result.path);
            write_spatial_residual_query(
                "initial", agent->agent_id, task->task_id,
                start, pickup, delivery, simulation_time_.load(), result.path);

            agent->current_task = task;
            agent->current_path = result.path;
            agent->path_history[task->task_id] = result.path;


            return true;
        }

        return false;
    }

    void sync_all_path_timestamps(int current_time) {
        for (auto& agent : agents_) {
            if (!agent->current_task || agent->current_path.empty()) continue;

            if (agent->current_path.front().t != current_time) {
                int delta = current_time - agent->current_path.front().t;
                for (auto& node : agent->current_path) {
                    node.t += delta;
                }
                auto it = agent->path_history.find(agent->current_task->task_id);
                if (it != agent->path_history.end()) {
                    for (auto& node : it->second) {
                        node.t += delta;
                    }
                }
            }
        }

        update_global_solution();
    }

    void trigger_hungarian_if_needed() {
        if (hungarian_running_.load()) return;

        std::vector<AgentPtr> idle_agents;

        for (const auto& agent : agents_) {
            if (!agent->current_task && agent->future_tasks.empty()) {
                idle_agents.push_back(agent);
            }
        }

        auto available_tasks = task_pool_->get_all_tasks();

        if (available_tasks.empty() || idle_agents.empty()) return;

        const int IDLE_BATCH_THRESHOLD = 3;

        bool should_trigger = false;
        if (idle_agents.size() >= IDLE_BATCH_THRESHOLD) {
            should_trigger = true;
        } else if (all_tasks_arrived()) {
            should_trigger = true;
        }

        if (!should_trigger) return;

        if (!config_.quiet) {
            std::cout << "[Trigger] T=" << simulation_time_.load()
                      << ", idle=" << idle_agents.size()
                      << ", tasks=" << available_tasks.size() << "\n";
        }
        start_hungarian_thread(idle_agents, available_tasks);
    }

    void trigger_preassign_if_needed() {
        if (!config_.enable_pre_plan) return;

        if (preassign_running_.load()) return;

        std::vector<AgentPtr> appendable_agents;

        for (const auto& agent : agents_) {
            if (agent->current_task) {
                int current_load = 1 + static_cast<int>(agent->future_tasks.size());
                if (current_load < config_.K) {
                    appendable_agents.push_back(agent);
                }
            }
        }

        auto available_tasks = task_pool_->get_all_tasks();

        const int TASK_THRESHOLD = 10;
        const int AGENT_THRESHOLD = 3;

        if (available_tasks.size() < TASK_THRESHOLD ||
            appendable_agents.size() < AGENT_THRESHOLD) {
            return;
        }

        start_preassign_thread(appendable_agents, available_tasks);
    }

    void start_preassign_thread(const std::vector<AgentPtr>& appendable_agents,
                                const std::vector<TaskPtr>& available_tasks) {
        if (preassign_thread_.joinable()) {
            preassign_thread_.join();
        }

        preassign_running_.store(true);

        int snapshot_time = simulation_time_.load();

        std::vector<PreassignAgentSnapshot> agent_snapshots;

        for (const auto& agent : appendable_agents) {
            PreassignAgentSnapshot snap;
            snap.agent_id = agent->agent_id;

            TaskPtr last_task = agent->future_tasks.empty() ?
                                agent->current_task :
                                agent->future_tasks.back();
            snap.start_pos = last_task->delivery_location;

            int estimated_end_time = snapshot_time;
            if (agent->current_task) {
                auto ct_path_it = agent->path_history.find(agent->current_task->task_id);
                if (ct_path_it != agent->path_history.end() && !ct_path_it->second.empty()) {
                    estimated_end_time = ct_path_it->second.back().t;
                } else {
                    estimated_end_time += grid_map_->manhattan_distance(
                        agent->current_position, agent->current_task->pickup_location);
                    estimated_end_time += grid_map_->manhattan_distance(
                        agent->current_task->pickup_location, agent->current_task->delivery_location);
                }
            }
            Position prev_delivery = agent->current_task ?
                agent->current_task->delivery_location : agent->current_position;
            for (const auto& ft : agent->future_tasks) {
                estimated_end_time += grid_map_->manhattan_distance(prev_delivery, ft->pickup_location);
                estimated_end_time += grid_map_->manhattan_distance(ft->pickup_location, ft->delivery_location);
                prev_delivery = ft->delivery_location;
            }
            snap.estimated_end_time = estimated_end_time;

            agent_snapshots.push_back(snap);
        }

        std::vector<int> task_ids;
        std::vector<TaskPtr> task_snapshots;
        for (const auto& task : available_tasks) {
            task_ids.push_back(task->task_id);
            task_snapshots.push_back(task);
        }

        preassign_thread_ = std::thread([this, agent_snapshots, task_snapshots, task_ids, snapshot_time]() {
            run_preassign_thread(agent_snapshots, task_snapshots, task_ids, snapshot_time);
        });
    }

    void run_preassign_thread(const std::vector<PreassignAgentSnapshot>& agent_snapshots,
                              const std::vector<TaskPtr>& task_snapshots,
                              const std::vector<int>& task_ids,
                              int snapshot_time) {
        int n_agents = static_cast<int>(agent_snapshots.size());
        int n_tasks = static_cast<int>(task_snapshots.size());

        std::vector<std::vector<double>> cost_matrix(n_agents, std::vector<double>(n_tasks));

        for (int i = 0; i < n_agents; ++i) {
            const auto& snap = agent_snapshots[i];
            for (int j = 0; j < n_tasks; ++j) {
                const auto& task = task_snapshots[j];
                double dist = grid_map_->manhattan_distance(snap.start_pos, task->pickup_location)
                            + grid_map_->manhattan_distance(task->pickup_location, task->delivery_location);
                cost_matrix[i][j] = dist;

                if (!grid_map_->is_reachable(snap.start_pos, task->pickup_location) ||
                    !grid_map_->is_reachable(task->pickup_location, task->delivery_location)) {
                    cost_matrix[i][j] = HungarianSolver::INF;
                }
            }
        }

        std::vector<int> assignment = HungarianSolver::solve(cost_matrix);

        std::vector<std::pair<int, int>> assignments;  // (agent_id, task_id)
        for (int i = 0; i < n_agents; ++i) {
            int task_idx = assignment[i];
            if (task_idx >= 0 && task_idx < n_tasks &&
                cost_matrix[i][task_idx] < HungarianSolver::INF) {
                assignments.emplace_back(agent_snapshots[i].agent_id, task_ids[task_idx]);
            }
        }

        {
            std::lock_guard<std::mutex> lock(preassign_result_mutex_);
            preassign_result_.assignments = std::move(assignments);
            preassign_result_.snapshot_time = snapshot_time;
            preassign_result_.ready = true;
        }

        preassign_running_.store(false);
    }

    void apply_preassign_result() {
        std::lock_guard<std::mutex> lock(preassign_result_mutex_);

        if (!preassign_result_.ready) return;
        preassign_result_.ready = false;

        int applied_count = 0;
        int discarded_count = 0;

        for (const auto& [agent_id, task_id] : preassign_result_.assignments) {
            if (!task_pool_->contains(task_id)) {
                ++discarded_count;
                continue;
            }

            AgentPtr agent = nullptr;
            for (const auto& a : agents_) {
                if (a->agent_id == agent_id) {
                    agent = a;
                    break;
                }
            }

            if (!agent || !agent->current_task) {
                ++discarded_count;
                continue;
            }

            int current_load = 1 + static_cast<int>(agent->future_tasks.size());
            if (current_load >= config_.K) {
                ++discarded_count;
                continue;
            }

            TaskPtr task = task_pool_->get_task_by_id(task_id);
            if (task) {
                task_pool_->remove_task_by_id(task_id);
                agent->future_tasks.push_back(task);
                ++applied_count;
            } else {
                ++discarded_count;
            }
        }

        if (applied_count > 0) {
            if (!config_.quiet) {
                std::cout << "[Preassignment] applied, appended=" << applied_count
                          << ", discarded=" << discarded_count << "\n";
            }
        }
    }

    void start_hungarian_thread(const std::vector<AgentPtr>& assignable_agents,
                                const std::vector<TaskPtr>& available_tasks) {
        if (hungarian_thread_.joinable()) {
            hungarian_thread_.join();
        }

        hungarian_running_.store(true);

        if (!config_.quiet) {
            std::cout << "[Assignment] started, assignable_agents=" << assignable_agents.size()
                      << ", tasks=" << available_tasks.size() << "\n";
        }

        hungarian_thread_ = std::thread([this, assignable_agents, available_tasks]() {
            run_hungarian_thread(assignable_agents, available_tasks);
        });
    }

    void run_hungarian_thread(const std::vector<AgentPtr>& assignable_agents,
                              const std::vector<TaskPtr>& available_tasks) {
        int n_agents = static_cast<int>(assignable_agents.size());
        int n_tasks = static_cast<int>(available_tasks.size());

        std::vector<Position> agent_start_positions(n_agents);
        std::vector<int> agent_end_times(n_agents);

        for (int i = 0; i < n_agents; ++i) {
            const auto& agent = assignable_agents[i];
            if (!agent->current_task && agent->future_tasks.empty()) {
                agent_start_positions[i] = agent->current_position;
                agent_end_times[i] = simulation_time_.load();
            } else {
                TaskPtr last_task = agent->future_tasks.empty() ?
                                    agent->current_task :
                                    agent->future_tasks.back();
                agent_start_positions[i] = last_task->delivery_location;

                int estimated_end_time = simulation_time_.load();

                if (agent->current_task) {
                    auto ct_path_it = agent->path_history.find(agent->current_task->task_id);
                    if (ct_path_it != agent->path_history.end() && !ct_path_it->second.empty()) {
                        estimated_end_time = ct_path_it->second.back().t;
                    } else {
                        estimated_end_time += grid_map_->manhattan_distance(
                            agent->current_position, agent->current_task->pickup_location);
                        estimated_end_time += grid_map_->manhattan_distance(
                            agent->current_task->pickup_location, agent->current_task->delivery_location);
                    }
                }

                Position prev_delivery = agent->current_task ?
                    agent->current_task->delivery_location : agent->current_position;

                for (const auto& ft : agent->future_tasks) {
                    estimated_end_time += grid_map_->manhattan_distance(
                        prev_delivery, ft->pickup_location);
                    estimated_end_time += grid_map_->manhattan_distance(
                        ft->pickup_location, ft->delivery_location);
                    prev_delivery = ft->delivery_location;
                }

                agent_end_times[i] = estimated_end_time;
            }
        }
        std::vector<std::vector<double>> cost_matrix(n_agents, std::vector<double>(n_tasks));

        std::set<std::pair<int, int>> failed_snapshot;
        {
            std::lock_guard<std::mutex> lock(failed_assignments_mutex_);
            failed_snapshot = failed_assignments_;
        }

        for (int i = 0; i < n_agents; ++i) {
            Position start_pos = agent_start_positions[i];
            int agent_id = assignable_agents[i]->agent_id;
            for (int j = 0; j < n_tasks; ++j) {
                if (agent_end_times[i] < 0) {
                    cost_matrix[i][j] = HungarianSolver::INF;
                    continue;
                }

                TaskPtr task = available_tasks[j];

                if (failed_snapshot.count({agent_id, task->task_id})) {
                    cost_matrix[i][j] = HungarianSolver::INF;
                    continue;
                }

                double dist = grid_map_->manhattan_distance(start_pos, task->pickup_location)
                            + grid_map_->manhattan_distance(task->pickup_location, task->delivery_location);
                cost_matrix[i][j] = dist;

                if (!grid_map_->is_reachable(start_pos, task->pickup_location) ||
                    !grid_map_->is_reachable(task->pickup_location, task->delivery_location)) {
                    cost_matrix[i][j] = HungarianSolver::INF;
                }
            }
        }
        std::vector<int> assignment = HungarianSolver::solve(cost_matrix);

        struct AssignmentInfo {
            AgentPtr agent;
            TaskPtr task;
            Position start_pos;
            int start_time;
            bool is_append;
        };
        std::vector<AssignmentInfo> valid_assignments;

        for (int i = 0; i < n_agents; ++i) {
            int task_idx = assignment[i];
            if (task_idx >= 0 && task_idx < n_tasks &&
                cost_matrix[i][task_idx] < HungarianSolver::INF) {
                AssignmentInfo info;
                info.agent = assignable_agents[i];
                info.task = available_tasks[task_idx];
                info.start_pos = agent_start_positions[i];
                info.start_time = agent_end_times[i];
                info.is_append = (info.agent->current_task != nullptr);
                valid_assignments.push_back(info);
            }
        }

        std::vector<AssignmentInfo> idle_assignments;
        std::vector<AssignmentInfo> append_assignments;

        for (const auto& info : valid_assignments) {
            if (info.is_append) {
                append_assignments.push_back(info);
            } else {
                idle_assignments.push_back(info);
            }
        }

        if (!config_.quiet) {
            std::cout << "  [Assignment] assignment complete, idle_agents=" << idle_assignments.size()
                      << ", appended_tasks=" << append_assignments.size() << "\n";
        }

        if (valid_assignments.empty()) {
            hungarian_running_.store(false);
            return;
        }

        int current_time = simulation_time_.load();
        std::map<int, Path> planned_paths;
        std::map<int, int> planned_task_ids;  // agent_id -> task_id
        std::map<int, bool> is_append_map;    // agent_id -> is_append
        std::mutex paths_mutex;

        std::vector<std::pair<int, Path>> existing_paths;
        {
            std::lock_guard<std::mutex> lock(global_solution_.mutex);

            for (const auto& [aid, path] : global_solution_.agent_paths) {
                if (!path.empty()) {
                    Path future_path;
                    for (const auto& node : path) {
                        if (node.t >= current_time) {
                            future_path.push_back(node);
                        }
                    }
                    if (!future_path.empty()) {
                        existing_paths.emplace_back(aid, future_path);
                    }
                }
            }
        }

        HashSIPP shared_planner(*grid_map_);
        shared_planner.build_from_paths(existing_paths, -1);

        int plan_success = 0;
        int plan_fail = 0;
        for (const auto& info : idle_assignments) {
            if (hungarian_should_stop_.load()) break;

            shared_planner.set_excluded_agent(info.agent->agent_id);

            auto result = shared_planner.plan_with_waypoint(
                info.start_pos,
                info.task->pickup_location,
                info.task->delivery_location,
                info.start_time,
                info.task->task_id
            );

            if (result.success && !result.path.empty()) {
                add_wait_at_end(result.path);
                write_spatial_residual_query(
                    "hungarian", info.agent->agent_id, info.task->task_id,
                    info.start_pos, info.task->pickup_location, info.task->delivery_location,
                    info.start_time, result.path);

                shared_planner.add_path_constraint(info.agent->agent_id, result.path);

                std::lock_guard<std::mutex> lock(paths_mutex);
                planned_paths[info.agent->agent_id] = result.path;
                planned_task_ids[info.agent->agent_id] = info.task->task_id;
                is_append_map[info.agent->agent_id] = false;
                ++plan_success;
            } else {
                {
                    std::lock_guard<std::mutex> lock(failed_assignments_mutex_);
                    failed_assignments_.insert({info.agent->agent_id, info.task->task_id});
                }
                ++plan_fail;
                if (plan_fail <= 5) {
                    std::cout << "  [Planning failed] Agent " << info.agent->agent_id
                              << " from (" << info.start_pos.x << "," << info.start_pos.y << ")"
                              << " to task " << info.task->task_id
                              << " pickup(" << info.task->pickup_location.x << "," << info.task->pickup_location.y << ")"
                              << " delivery(" << info.task->delivery_location.x << "," << info.task->delivery_location.y << ")"
                              << " t=" << info.start_time << " [idle, marked as non-retryable]\n";
                }
            }
        }
        if (!config_.quiet) {
            std::cout << "  [Assignment] idle-agent planning completed, success=" << plan_success
                      << "/" << idle_assignments.size() << "\n";
        }

        int conflicts_resolved = 0;
        if (!planned_paths.empty()) {
            conflicts_resolved = detect_and_resolve_conflicts(planned_paths, existing_paths, current_time);
            if (!config_.quiet) {
                std::cout << "  [Assignment] conflict repair, resolved=" << conflicts_resolved << "\n";
            }
        }
        {
            std::lock_guard<std::mutex> lock(hungarian_result_mutex_);
            hungarian_result_.assignments.clear();
            hungarian_result_.paths.clear();
            hungarian_result_.is_append.clear();

            for (const auto& info : idle_assignments) {
                auto it = planned_paths.find(info.agent->agent_id);
                if (it != planned_paths.end() && !it->second.empty()) {
                    hungarian_result_.assignments.emplace_back(info.agent->agent_id, info.task->task_id);
                    hungarian_result_.paths[info.agent->agent_id] = it->second;
                    hungarian_result_.is_append[info.agent->agent_id] = false;
                }
            }

            for (const auto& info : append_assignments) {
                hungarian_result_.assignments.emplace_back(info.agent->agent_id, info.task->task_id);
                hungarian_result_.paths[info.agent->agent_id] = {};
                hungarian_result_.is_append[info.agent->agent_id] = true;
            }

            hungarian_result_.ready = true;
        }

        if (!config_.quiet) {
            std::cout << "[Assignment] completed="
                      << hungarian_result_.assignments.size() << "\n";
        }

        hungarian_running_.store(false);
        hungarian_cv_.notify_one();
    }

    int detect_and_resolve_conflicts(std::map<int, Path>& paths,
                                     const std::vector<std::pair<int, Path>>& existing_paths,
                                     int current_time) {
        int total_conflicts = 0;
        const int MAX_RETRIES = 3;

        std::unordered_map<SpaceTimePoint, int, SpaceTimePointHash> occupancy;

        for (const auto& [aid, path] : existing_paths) {
            for (const auto& node : path) {
                occupancy[{node.x, node.y, node.t}] = aid;
            }
        }

        for (int retry = 0; retry < MAX_RETRIES; ++retry) {
            std::vector<int> conflict_agents;
            for (const auto& [aid, path] : paths) {
                bool has_conflict = false;
                for (const auto& node : path) {
                    SpaceTimePoint key{node.x, node.y, node.t};
                    auto it = occupancy.find(key);
                    if (it != occupancy.end() && it->second != aid) {
                        conflict_agents.push_back(aid);
                        ++total_conflicts;
                        has_conflict = true;
                        break;
                    }
                }
                if (!has_conflict) {
                    for (const auto& node : path) {
                        occupancy[{node.x, node.y, node.t}] = aid;
                    }
                }
            }

            if (conflict_agents.empty()) break;

            for (int aid : conflict_agents) {
                paths.erase(aid);

                auto agent_it = agent_map_.find(aid);
                if (agent_it == agent_map_.end()) continue;
                AgentPtr agent = agent_it->second;

            }
        }

        return total_conflicts;
    }

    void apply_hungarian_result() {
        std::lock_guard<std::mutex> lock(hungarian_result_mutex_);

        if (!hungarian_result_.ready) return;

        std::unordered_map<SpaceTimePoint, int, SpaceTimePointHash> global_occupancy;
        int current_time = simulation_time_.load();


        for (const auto& agent : agents_) {
            if (!agent->current_task) continue;
            for (const auto& node : agent->current_path) {
                global_occupancy[{node.x, node.y, node.t}] = agent->agent_id;
            }
        }


        std::vector<std::pair<int, int>> valid_assignments;  // (agent_id, task_id)
        std::vector<std::pair<int, int>> append_only_assignments;
        int conflict_count = 0;

        for (const auto& [agent_id, task_id] : hungarian_result_.assignments) {
            bool is_append = hungarian_result_.is_append.count(agent_id) &&
                             hungarian_result_.is_append[agent_id];

            auto path_it = hungarian_result_.paths.find(agent_id);
            bool has_path = (path_it != hungarian_result_.paths.end() && !path_it->second.empty());

            if (is_append && !has_path) {
                append_only_assignments.emplace_back(agent_id, task_id);
                continue;
            }

            if (!has_path) continue;

            bool has_conflict = false;
            for (const auto& node : path_it->second) {
                SpaceTimePoint key{node.x, node.y, node.t};
                auto it = global_occupancy.find(key);
                if (it != global_occupancy.end() && it->second != agent_id) {
                    has_conflict = true;
                    ++conflict_count;
                    break;
                }
            }

            if (!has_conflict) {
                valid_assignments.emplace_back(agent_id, task_id);
                for (const auto& node : path_it->second) {
                    global_occupancy[{node.x, node.y, node.t}] = agent_id;
                }
            }
        }

        if (!config_.quiet && conflict_count > 0) {
            std::cout << "[Main] detected " << conflict_count << " conflicting paths; filtered\n";
        }

        int applied_new = 0;
        int applied_append = 0;

        for (const auto& [agent_id, task_id] : valid_assignments) {
            auto agent_it = agent_map_.find(agent_id);
            if (agent_it == agent_map_.end()) continue;
            AgentPtr agent = agent_it->second;

            TaskPtr task = task_pool_->get_task_by_id(task_id);
            if (!task) continue;

            auto path_it = hungarian_result_.paths.find(agent_id);
            if (path_it == hungarian_result_.paths.end() || path_it->second.empty()) continue;

            if (agent->current_task) continue;

            agent->current_task = task;
            agent->current_path = path_it->second;
            agent->path_history[task_id] = path_it->second;


            task_pool_->remove_task(task);
            ++applied_new;
        }

        for (const auto& [agent_id, task_id] : append_only_assignments) {
            auto agent_it = agent_map_.find(agent_id);
            if (agent_it == agent_map_.end()) continue;
            AgentPtr agent = agent_it->second;

            TaskPtr task = task_pool_->get_task_by_id(task_id);
            if (!task) continue;

            agent->future_tasks.push_back(task);
            task_pool_->remove_task(task);
            ++applied_append;
        }

        if (!config_.quiet && (applied_new > 0 || applied_append > 0)) {
            std::cout << "[Main] applied assignment result, new=" << applied_new
                      << ", appended=" << applied_append << " (deferred planning)\n";
        }

        hungarian_result_.ready = false;
        hungarian_result_.assignments.clear();
        hungarian_result_.paths.clear();
        hungarian_result_.is_append.clear();
    }

    void stop_hungarian_thread() {
        std::cout << "[Shutdown] Stopping assignment worker...\n";
        hungarian_should_stop_.store(true);
        if (hungarian_thread_.joinable()) {
            hungarian_thread_.join();
        }
        std::cout << "[Shutdown] Assignment worker stopped\n";
    }

    void run_lns_one_iteration(int current_time) {
        std::map<int, Path> snapshot_paths;
        std::unordered_set<int> conflicting_agents;
        int hard_conflict_count = 0;

        {
            std::lock_guard<std::mutex> lock(global_solution_.mutex);
            snapshot_paths = global_solution_.agent_paths;
            conflicting_agents = global_solution_.conflicting_agents;
            hard_conflict_count = global_solution_.count_hard_conflicts();
        }

        std::vector<int> optimizable_agents;
        optimizable_agents.reserve(snapshot_paths.size());
        for (const auto& [aid, path] : snapshot_paths) {
            if (path.size() > static_cast<size_t>(config_.lns_safe_window + 10)) {
                optimizable_agents.push_back(aid);
            }
        }

        if (optimizable_agents.size() < 2) {
            return;
        }

        bool improved = false;

        if (hard_conflict_count > 0 && !conflicting_agents.empty()) {
            if (last_conflict_count_ >= 0 && hard_conflict_count >= last_conflict_count_) {
                ++consecutive_no_improvement_;
            } else {
                consecutive_no_improvement_ = 0;
            }
            last_conflict_count_ = hard_conflict_count;

            if (consecutive_no_improvement_ >= OSCILLATION_THRESHOLD) {
                if (!config_.quiet) {
                    std::cout << "[LNS] oscillation detected (after " << consecutive_no_improvement_
                              << " rounds without improvement), switching to random destroy\n";
                }
                improved = run_random_lns(optimizable_agents, snapshot_paths,
                                          current_time, lns_rng_);
                consecutive_no_improvement_ = 0;
            } else {
                improved = run_conflict_driven_lns(optimizable_agents, snapshot_paths,
                                                   conflicting_agents, current_time, lns_rng_);
            }
        } else {
            last_conflict_count_ = -1;
            consecutive_no_improvement_ = 0;
            improved = run_random_lns(optimizable_agents, snapshot_paths,
                                      current_time, lns_rng_);
        }

        apply_lns_result();

        if (g_lns_convergence_collector.enabled) {
            double total_delay = 0;
            int active_agents = 0;
            int final_hard_conflicts = 0;
            {
                std::lock_guard<std::mutex> lock(global_solution_.mutex);
                for (const auto& agent : agents_) {
                    if (!agent->current_task) continue;

                    auto it = global_solution_.agent_paths.find(agent->agent_id);
                    if (it == global_solution_.agent_paths.end() || it->second.size() < 2) continue;

                    const auto& path = it->second;
                    active_agents++;

                    int ideal_distance = 0;
                    Position current_pos = {path.front().x, path.front().y};

                    if (agent->current_task->has_picked_up) {
                        ideal_distance = std::abs(current_pos.x - agent->current_task->delivery_location.x) +
                                        std::abs(current_pos.y - agent->current_task->delivery_location.y);
                    } else {
                        int to_pickup = std::abs(current_pos.x - agent->current_task->pickup_location.x) +
                                       std::abs(current_pos.y - agent->current_task->pickup_location.y);
                        int pickup_to_delivery = std::abs(agent->current_task->pickup_location.x - agent->current_task->delivery_location.x) +
                                                std::abs(agent->current_task->pickup_location.y - agent->current_task->delivery_location.y);
                        ideal_distance = to_pickup + pickup_to_delivery;
                    }

                    int actual_length = static_cast<int>(path.size()) - 1;
                    int delay = actual_length - ideal_distance;
                    if (delay > 0) {
                        total_delay += delay;
                    }
                }
                final_hard_conflicts = global_solution_.count_hard_conflicts();
            }
            g_lns_convergence_collector.add(current_time, total_delay, active_agents, final_hard_conflicts, 0, improved);
        }

    }

    bool run_conflict_driven_lns(const std::vector<int>& agent_ids,
                                  const std::map<int, Path>& current_paths,
                                  const std::unordered_set<int>& conflicting_agents,
                                  int current_time,
                                  std::mt19937& rng) {
        std::vector<int> destroy_agents;

        for (int aid : conflicting_agents) {
            if (std::find(agent_ids.begin(), agent_ids.end(), aid) != agent_ids.end()) {
                destroy_agents.push_back(aid);
            }
        }

        if (destroy_agents.size() < 2) {
            return false;
        }

        std::shuffle(destroy_agents.begin(), destroy_agents.end(), rng);

        if (!config_.quiet) {
            std::cout << "[LNS] conflict-driven destroy, agents" << destroy_agents.size()
                      << " agents (conflicts=" << conflicting_agents.size() << ")\n";
        }

        return replan_destroyed_agents(destroy_agents, current_paths, current_time, rng);
    }

    bool run_random_lns(const std::vector<int>& agent_ids,
                        const std::map<int, Path>& current_paths,
                        int current_time,
                        std::mt19937& rng) {
        int num_destroy = std::max(1, static_cast<int>(agent_ids.size() * config_.lns_destroy_ratio));
        std::vector<int> destroy_agents = agent_ids;
        std::shuffle(destroy_agents.begin(), destroy_agents.end(), rng);
        destroy_agents.resize(num_destroy);

        return replan_destroyed_agents(destroy_agents, current_paths, current_time, rng);
    }

    bool replan_destroyed_agents(const std::vector<int>& destroy_agents,
                                  const std::map<int, Path>& current_paths,
                                  int current_time,
                                  std::mt19937& rng) {
        if (destroy_agents.empty()) return false;

        double old_cost = 0;
        int old_conflicts = 0;
        for (int aid : destroy_agents) {
            auto it = current_paths.find(aid);
            if (it != current_paths.end()) {
                old_cost += it->second.size();
            }
        }
        {
            std::lock_guard<std::mutex> lock(global_solution_.mutex);
            old_conflicts = global_solution_.count_hard_conflicts();
        }
        old_cost += old_conflicts * 10000;
        int safe_window = config_.lns_safe_window;

        std::map<int, Path> new_paths;
        std::vector<std::pair<int, Path>> constraints;

        for (const auto& [aid, path] : current_paths) {
            if (std::find(destroy_agents.begin(), destroy_agents.end(), aid) == destroy_agents.end()) {
                constraints.emplace_back(aid, path);
            }
        }

        std::unordered_map<int, Path> locked_prefixes;
        for (int aid : destroy_agents) {
            auto path_it = current_paths.find(aid);
            if (path_it == current_paths.end() || path_it->second.empty()) continue;
            const Path& old_path = path_it->second;
            if (old_path.size() <= static_cast<size_t>(safe_window)) continue;

            Path locked_prefix(old_path.begin(), old_path.begin() + safe_window);
            locked_prefixes[aid] = locked_prefix;
            constraints.emplace_back(aid, locked_prefix);
        }


        if (config_.planner_type == PlannerType::HashSIPP) {
            HashSIPP planner(*grid_map_);
            planner.build_from_paths(constraints, -1);

            for (int aid : destroy_agents) {
                auto prefix_it = locked_prefixes.find(aid);
                if (prefix_it == locked_prefixes.end()) continue;
                const Path& locked_prefix = prefix_it->second;

                auto path_it = current_paths.find(aid);
                if (path_it == current_paths.end() || path_it->second.empty()) continue;
                const Path& old_path = path_it->second;

                Position replan_start = {locked_prefix.back().x, locked_prefix.back().y};
                int replan_time = locked_prefix.back().t;

                Position goal = {old_path.back().x, old_path.back().y};

                auto agent_it = agent_map_.find(aid);
                if (agent_it == agent_map_.end()) continue;
                AgentPtr agent = agent_it->second;
                if (!agent->current_task) continue;


                planner.set_excluded_agent(aid);

                auto result = planner.plan(replan_start, goal, replan_time, agent->current_task->task_id);

                if (result.success && !result.path.empty()) {
                    write_spatial_residual_query(
                        "lns_suffix", aid, agent->current_task->task_id,
                        replan_start, std::nullopt, goal, replan_time, result.path);
                    Path full_path = locked_prefix;
                    full_path.insert(full_path.end(), result.path.begin(), result.path.end());

                    add_wait_at_end(full_path);

                    new_paths[aid] = full_path;

                    planner.add_path_constraint(aid, full_path);
                }
            }
        } else {
            OccupancyMap local_occupancy;
            for (const auto& [caid, cpath] : constraints) {
                for (const auto& node : cpath) {
                    SpaceTimePoint key{node.x, node.y, node.t};
                    local_occupancy[key].insert(caid);
                }
            }
            for (int aid : destroy_agents) {
                auto prefix_it = locked_prefixes.find(aid);
                if (prefix_it == locked_prefixes.end()) continue;
                const Path& locked_prefix = prefix_it->second;

                auto path_it = current_paths.find(aid);
                if (path_it == current_paths.end() || path_it->second.empty()) continue;
                const Path& old_path = path_it->second;

                Position replan_start = {locked_prefix.back().x, locked_prefix.back().y};
                int replan_time = locked_prefix.back().t;

                Position goal = {old_path.back().x, old_path.back().y};

                auto agent_it = agent_map_.find(aid);
                if (agent_it == agent_map_.end()) continue;
                AgentPtr agent = agent_it->second;
                if (!agent->current_task) continue;


                OccupancyMap plan_occupancy = local_occupancy;
                for (const auto& node : locked_prefix) {
                    SpaceTimePoint key{node.x, node.y, node.t};
                    auto it = plan_occupancy.find(key);
                    if (it != plan_occupancy.end()) {
                        it->second.erase(aid);
                        if (it->second.empty()) {
                            plan_occupancy.erase(it);
                        }
                    }
                }

                BasicSpaceTimeAStar planner(*grid_map_, plan_occupancy);
                auto result = planner.plan(replan_start, goal, replan_time, agent->current_task->task_id);

                if (result.success && !result.path.empty()) {
                    Path full_path = locked_prefix;
                    full_path.insert(full_path.end(), result.path.begin(), result.path.end());

                    add_wait_at_end(full_path);

                    new_paths[aid] = full_path;

                    for (const auto& node : full_path) {
                        SpaceTimePoint key{node.x, node.y, node.t};
                        local_occupancy[key].insert(aid);
                    }
                }
            }
        }

        double new_cost = 0;
        int new_conflicts = 0;

        std::unordered_map<SpaceTimePoint, std::set<int>, SpaceTimePointHash> temp_occupancy;

        for (const auto& [aid, path] : current_paths) {
            if (std::find(destroy_agents.begin(), destroy_agents.end(), aid) == destroy_agents.end()) {
                for (const auto& node : path) {
                    temp_occupancy[{node.x, node.y, node.t}].insert(aid);
                }
            }
        }



        for (int aid : destroy_agents) {
            auto it = new_paths.find(aid);
            if (it != new_paths.end()) {
                new_cost += it->second.size();
                for (const auto& node : it->second) {
                    SpaceTimePoint key{node.x, node.y, node.t};
                    auto& agents_at_point = temp_occupancy[key];
                    if (!agents_at_point.empty() && agents_at_point.find(aid) == agents_at_point.end()) {
                        ++new_conflicts;
                    }
                    agents_at_point.insert(aid);
                }
            } else {
                auto old_it = current_paths.find(aid);
                if (old_it != current_paths.end()) {
                    new_cost += old_it->second.size();
                }
            }
        }
        new_cost += new_conflicts * 10000;

        if ((new_cost < old_cost || new_conflicts < old_conflicts) && !new_paths.empty()) {
            std::lock_guard<std::mutex> lock(lns_result_mutex_);
            lns_result_.improved_paths = new_paths;
            lns_result_.ready = true;
            return true;
        }

        return false;
    }

    void apply_lns_result() {
        std::lock_guard<std::mutex> lock(lns_result_mutex_);

        if (!lns_result_.ready) return;

        std::unordered_set<int> agents_to_replace;
        agents_to_replace.reserve(lns_result_.improved_paths.size());
        for (const auto& [agent_id, new_path] : lns_result_.improved_paths) {
            agents_to_replace.insert(agent_id);
        }

        std::unordered_map<SpaceTimePoint, int, SpaceTimePointHash> global_occupancy;


        for (const auto& agent : agents_) {
            if (agents_to_replace.count(agent->agent_id)) continue;
            if (!agent->current_task) continue;
            for (const auto& node : agent->current_path) {
                global_occupancy[{node.x, node.y, node.t}] = agent->agent_id;
            }
        }


        std::unordered_map<int, Path> valid_paths;
        std::unordered_set<int> conflict_agents;

        for (const auto& [agent_id, new_path] : lns_result_.improved_paths) {
            bool has_conflict = false;
            int conflict_with = -1;
            for (const auto& node : new_path) {
                SpaceTimePoint key{node.x, node.y, node.t};
                auto it = global_occupancy.find(key);
                if (it != global_occupancy.end() && it->second != agent_id) {
                    has_conflict = true;
                    conflict_with = it->second;
                    break;
                }
            }

            if (!has_conflict) {
                valid_paths[agent_id] = new_path;
                for (const auto& node : new_path) {
                    global_occupancy[{node.x, node.y, node.t}] = agent_id;
                }
            } else {
                conflict_agents.insert(agent_id);
                if (conflict_with >= 0) {
                    conflict_agents.insert(conflict_with);
                }
            }
        }

        if (!conflict_agents.empty()) {
            if (!config_.quiet) {
                std::cout << "[LNS] detected " << conflict_agents.size() << " conflicting agents; repairing immediately\n";
            }
            fix_conflicting_agents_with_history(conflict_agents);
        }

        int applied = 0;
        for (const auto& [agent_id, new_path] : valid_paths) {
            auto agent_it = agent_map_.find(agent_id);
            if (agent_it == agent_map_.end()) continue;
            AgentPtr agent = agent_it->second;
            if (!agent->current_task) continue;

            int safe_window = config_.lns_safe_window;

            if (new_path.size() > static_cast<size_t>(safe_window) &&
                agent->current_path.size() > static_cast<size_t>(safe_window)) {

                int old_end_time = agent->current_path.empty() ? 0 : agent->current_path.back().t;
                int new_end_time = new_path.empty() ? 0 : new_path.back().t;
                int delta = new_end_time - old_end_time;

                agent->current_path = new_path;
                agent->path_history[agent->current_task->task_id] = new_path;


                agent->clear_pre_plan();

                if (delta != 0) {
                    agent->update_future_paths_timestamps(delta);
                }

                ++applied;
            }
        }

        if (applied > 0) {
            if (!config_.quiet) {
                std::cout << "[LNS] hot-swapped paths, improved=" << applied << "\n";
            }

            for (auto& agent : agents_) {
                if (!agent->pre_plan_valid) continue;

                bool should_invalidate = false;
                for (const auto& [constraint_agent_id, _] : agent->pre_plan_constraint_versions) {
                    if (valid_paths.count(constraint_agent_id)) {
                        should_invalidate = true;
                        break;
                    }
                }

                if (should_invalidate) {
                    agent->clear_pre_plan();
                }
            }
        }

        lns_result_.ready = false;
        lns_result_.improved_paths.clear();
    }


    void check_and_fix_global_conflicts() {
        const int MAX_FIX_ROUNDS = 5;

        for (int round = 0; round < MAX_FIX_ROUNDS; ++round) {
            std::map<std::tuple<int,int,int>, std::set<int>> occupancy;  // (x,y,t) -> {agent_ids}

            for (const auto& agent : agents_) {
                if (!agent->current_task) continue;
                for (const auto& node : agent->current_path) {
                    occupancy[{node.x, node.y, node.t}].insert(agent->agent_id);
                }
            }

            std::unordered_set<int> conflict_agents;

            for (const auto& [key, agents_set] : occupancy) {
                if (agents_set.size() > 1) {
                    for (int aid : agents_set) {
                        conflict_agents.insert(aid);
                    }
                }
            }

            if (conflict_agents.empty()) {
                if (!config_.quiet && round > 0) {
                    std::cout << "[Main] conflict repair completed in " << round << " rounds\n";
                }
                break;
            }

            if (!config_.quiet) {
                std::cout << "[Main] global conflict detected (round " << (round+1) << " rounds),  involving "
                          << conflict_agents.size() << " agents, repairing immediately\n";
            }

            fix_conflicting_agents_with_history(conflict_agents);

            update_global_solution();
        }
    }

    void fix_conflicting_agents_with_history(const std::unordered_set<int>& conflict_agents) {
        if (conflict_agents.empty()) return;

        int current_time = simulation_time_.load();

        std::vector<std::pair<int, Path>> constraints;

        for (const auto& agent : agents_) {
            if (!agent->current_task) continue;

            if (conflict_agents.count(agent->agent_id) > 0) continue;

            Path full_path;
            auto it = agent->path_history.find(agent->current_task->task_id);
            if (it != agent->path_history.end() && !it->second.empty()) {
                full_path = it->second;
            } else if (!agent->current_path.empty()) {
                full_path = agent->current_path;
            }

            if (!full_path.empty()) {
                constraints.emplace_back(agent->agent_id, full_path);
            }
        }

        std::vector<int> conflict_list(conflict_agents.begin(), conflict_agents.end());
        std::shuffle(conflict_list.begin(), conflict_list.end(), lns_rng_);

        int fixed = 0;
        for (int aid : conflict_list) {
            auto agent_it = agent_map_.find(aid);
            if (agent_it == agent_map_.end()) continue;
            AgentPtr agent = agent_it->second;
            if (!agent->current_task) continue;

            Position start = agent->current_position;
            Position pickup = agent->current_task->pickup_location;
            Position delivery = agent->current_task->delivery_location;

            PlanResult result;

            if (config_.planner_type == PlannerType::HashSIPP) {
                HashSIPP planner(*grid_map_);
                planner.build_from_paths(constraints, aid);

                if (agent->current_task->has_picked_up) {
                    result = planner.plan(start, delivery, current_time, agent->current_task->task_id);
                } else {
                    result = planner.plan_with_waypoint(start, pickup, delivery, current_time,
                                                         agent->current_task->task_id);
                }
            } else {
                OccupancyMap local_occupancy;
                for (const auto& [caid, cpath] : constraints) {
                    if (caid == aid) continue;
                    for (const auto& node : cpath) {
                        SpaceTimePoint key{node.x, node.y, node.t};
                        local_occupancy[key].insert(caid);
                    }
                }

                BasicSpaceTimeAStar planner(*grid_map_, local_occupancy);
                Position goal = agent->current_task->has_picked_up ? delivery : pickup;
                result = planner.plan(start, goal, current_time, agent->current_task->task_id);
            }

                if (result.success && !result.path.empty()) {
                    add_wait_at_end(result.path);
                    bool already_picked = agent->current_task->has_picked_up;
                    write_spatial_residual_query(
                        "conflict_repair", aid, agent->current_task->task_id,
                        start, already_picked ? std::nullopt : std::optional<Position>(pickup),
                        delivery, current_time, result.path);

                    int old_end_time = agent->current_path.empty() ? 0 : agent->current_path.back().t;
                    int new_end_time = result.path.back().t;
                int delta = new_end_time - old_end_time;

                agent->current_path = result.path;
                agent->path_history[agent->current_task->task_id] = result.path;

                if (delta != 0) {
                    agent->update_future_paths_timestamps(delta);
                }

                constraints.emplace_back(aid, result.path);
                ++fixed;
            }
        }

        if (!config_.quiet && fixed > 0) {
            std::cout << "[Main] conflict repair completed, fixed=" << fixed << "/" << conflict_agents.size() << "\n";
        }
    }

    void update_global_solution() {
        std::lock_guard<std::mutex> lock(global_solution_.mutex);

        std::unordered_set<int> current_agent_ids;
        for (const auto& agent : agents_) {
            if (agent->current_task) {
                current_agent_ids.insert(agent->agent_id);
            }
        }

        std::vector<int> to_remove;
        for (const auto& [aid, path] : global_solution_.agent_paths) {
            if (current_agent_ids.find(aid) == current_agent_ids.end()) {
                to_remove.push_back(aid);
            }
        }

        bool need_rebuild = !to_remove.empty();
        for (int aid : to_remove) {
            global_solution_.remove_path(aid);
            global_solution_.agent_paths.erase(aid);
            global_solution_.agent_tasks.erase(aid);
        }

        for (const auto& agent : agents_) {
            if (agent->current_task) {
                auto old_it = global_solution_.agent_paths.find(agent->agent_id);
                bool do_update = false;

                if (old_it == global_solution_.agent_paths.end()) {
                    do_update = true;
                } else {
                    const Path& old_path = old_it->second;
                    const Path& new_path = agent->current_path;

                    if (old_path.size() != new_path.size()) {
                        do_update = true;
                    } else if (!old_path.empty()) {
                        if (old_path.front().x != new_path.front().x ||
                            old_path.front().y != new_path.front().y ||
                            old_path.back().x != new_path.back().x ||
                            old_path.back().y != new_path.back().y) {
                            do_update = true;
                        }
                        else if (old_path.front().t != new_path.front().t) {
                            do_update = true;
                        }
                    }
                }

                if (do_update) {
                    auto new_conflicts = global_solution_.update_path(agent->agent_id, agent->current_path);
                    global_solution_.agent_tasks[agent->agent_id] = agent->current_task;

                    if (!new_conflicts.empty()) {
                        global_solution_.conflicting_agents.insert(new_conflicts.begin(), new_conflicts.end());
                    }
                    need_rebuild = true;
                }
            }
        }

        if (need_rebuild) {
            global_solution_.rebuild_conflicts();
        }
    }




    void start_pre_plan_thread() {
        if (!config_.enable_pre_plan) {
            std::cout << "[preplanning] disabled; worker not started\n";
            return;
        }
        pre_plan_should_stop_ = false;
        pre_plan_thread_ = std::thread([this]() { run_pre_plan_thread(); });
        std::cout << "[preplanning] worker started\n";
    }

    void stop_pre_plan_thread() {
        if (!config_.enable_pre_plan) return;
        pre_plan_should_stop_ = true;
        pre_plan_cv_.notify_all();
        if (pre_plan_thread_.joinable()) {
            pre_plan_thread_.join();
        }
        std::cout << "[preplanning] worker stopped\n";
    }

    void run_pre_plan_thread() {
        while (!pre_plan_should_stop_.load()) {
            PrePlanRequest req;

            {
                std::unique_lock<std::mutex> lock(pre_plan_queue_mutex_);
                pre_plan_cv_.wait_for(lock, std::chrono::milliseconds(50), [this]() {
                    return !pre_plan_queue_.empty() || pre_plan_should_stop_.load();
                });

                if (pre_plan_should_stop_.load()) break;
                if (pre_plan_queue_.empty()) continue;

                req = std::move(pre_plan_queue_.front());
                pre_plan_queue_.pop();
            }

            PlanResult result;
            if (config_.planner_type == PlannerType::HashSIPP) {
                HashSIPP planner(*grid_map_);
                planner.build_from_paths(req.constraint_snapshot, req.agent_id);

                result = planner.plan_with_waypoint(
                    req.start_pos,
                    req.pickup,
                    req.delivery,
                    req.start_time,
                    req.task_id
                );
            } else {
                OccupancyMap local_occupancy;
                for (const auto& [caid, cpath] : req.constraint_snapshot) {
                    if (caid == req.agent_id) continue;
                    for (const auto& node : cpath) {
                        SpaceTimePoint key{node.x, node.y, node.t};
                        local_occupancy[key].insert(caid);
                    }
                }

                BasicSpaceTimeAStar planner(*grid_map_, local_occupancy);
                auto pickup_result = planner.plan(req.start_pos, req.pickup, req.start_time, req.task_id);
                if (pickup_result.success && !pickup_result.path.empty()) {
                    int pickup_time = pickup_result.path.back().t;
                    auto delivery_result = planner.plan(req.pickup, req.delivery, pickup_time, req.task_id);
                    if (delivery_result.success && !delivery_result.path.empty()) {
                        result.success = true;
                        result.path = pickup_result.path;
                        for (size_t i = 1; i < delivery_result.path.size(); ++i) {
                            result.path.push_back(delivery_result.path[i]);
                        }
                    }
                }
            }

            auto agent_it = agent_map_.find(req.agent_id);
            if (agent_it != agent_map_.end()) {
                AgentPtr agent = agent_it->second;

                std::lock_guard<std::mutex> lock(agent->pre_plan_mutex);

                if (!agent->future_tasks.empty() &&
                    agent->future_tasks.front()->task_id == req.task_id) {

                    if (result.success && !result.path.empty()) {
                        add_wait_at_end(result.path);
                        write_spatial_residual_query(
                            "preplan", req.agent_id, req.task_id,
                            req.start_pos, req.pickup, req.delivery,
                            req.start_time, result.path);

                        agent->pre_planned_path = result.path;
                        agent->pre_plan_task_id = req.task_id;
                        agent->pre_plan_start_time = req.start_time;
                        agent->pre_plan_valid = true;

                        agent->pre_plan_constraint_versions.clear();
                        for (const auto& [aid, path] : req.constraint_snapshot) {
                            agent->pre_plan_constraint_versions.emplace_back(aid, path.size());
                        }

                    }
                }

                agent->pre_plan_pending = false;
            }
        }
    }

    void trigger_pre_planning(int current_time) {
        if (!config_.enable_pre_plan) return;
        for (auto& agent : agents_) {
            if (!agent->is_active) continue;
            if (!agent->current_task) continue;
            if (agent->future_tasks.empty()) continue;

            {
                std::lock_guard<std::mutex> lock(agent->pre_plan_mutex);
                if (agent->pre_plan_valid) continue;
            }
            if (agent->pre_plan_pending.load()) continue;

            int remaining_steps = 0;
            if (!agent->current_path.empty()) {
                remaining_steps = agent->current_path.back().t - current_time;
            }

            if (remaining_steps > PRE_PLAN_THRESHOLD) continue;

            TaskPtr future_task = agent->future_tasks.front();

            int start_time = current_time;
            if (!agent->current_path.empty()) {
                start_time = agent->current_path.back().t;
            }

            Position start_pos = agent->current_task->delivery_location;

            std::vector<std::pair<int, Path>> constraint_snapshot;

            for (const auto& other : agents_) {
                if (other->agent_id == agent->agent_id) continue;

                Path constraint_path;

                if (other->current_task) {
                    auto it = other->path_history.find(other->current_task->task_id);
                    if (it != other->path_history.end() && !it->second.empty()) {
                        for (const auto& node : it->second) {
                            if (node.t >= start_time) {
                                constraint_path.push_back(node);
                            }
                        }
                    }
                }

                for (const auto& ft : other->future_tasks) {
                    auto it = other->path_history.find(ft->task_id);
                    if (it != other->path_history.end() && !it->second.empty()) {
                        for (const auto& node : it->second) {
                            if (node.t >= start_time) {
                                constraint_path.push_back(node);
                            }
                        }
                    }
                }

                if (!constraint_path.empty()) {
                    constraint_snapshot.emplace_back(other->agent_id, constraint_path);
                }
            }

            PrePlanRequest req{
                agent->agent_id,
                future_task->task_id,
                start_pos,
                start_time,
                future_task->pickup_location,
                future_task->delivery_location,
                std::move(constraint_snapshot)
            };

            agent->pre_plan_pending = true;

            {
                std::lock_guard<std::mutex> lock(pre_plan_queue_mutex_);
                pre_plan_queue_.push(std::move(req));
            }
            pre_plan_cv_.notify_one();
        }
    }

    // - trigger_task_pre_planning()
    // - trigger_escape_pre_planning()
    // - collect_constraint_snapshot()
    // - will_block_others_at_position()

    bool validate_pre_plan(AgentPtr& agent, int current_time) {
        if (!agent->pre_plan_valid) return false;

        std::lock_guard<std::mutex> lock(global_solution_.mutex);

        auto check_vertex_occupied = [&](int x, int y, int t) -> bool {
            SpaceTimePoint key{x, y, t};
            auto it = global_solution_.occupancy.find(key);
            if (it != global_solution_.occupancy.end()) {
                for (int other_id : it->second) {
                    if (other_id != agent->agent_id) {
                        return true;
                    }
                }
            }
            return false;
        };

        auto check_edge_occupied = [&](int x1, int y1, int x2, int y2, int t) -> bool {
            EdgeKey key(x1, y1, x2, y2, t);
            auto it = global_solution_.edge_occupancy.find(key);
            if (it != global_solution_.edge_occupancy.end()) {
                for (int other_id : it->second) {
                    if (other_id != agent->agent_id) {
                        return true;
                    }
                }
            }
            return false;
        };

        const auto& path = agent->pre_planned_path;
        for (size_t i = 0; i < path.size(); ++i) {
            const auto& node = path[i];

            if (check_vertex_occupied(node.x, node.y, node.t)) {
                return false;
            }

            if (i > 0) {
                const auto& prev = path[i - 1];
                if (prev.x != node.x || prev.y != node.y) {
                    if (check_edge_occupied(prev.x, prev.y, node.x, node.y, prev.t)) {
                        return false;
                    }
                }
            }
        }

        return true;
    }


    void execute_all_agents() {
        std::vector<AgentPtr> agents_need_replan;

        for (auto& agent : agents_) {
            if (!agent->is_active) continue;

            bool need_replan = execute_agent_step_phase1(agent);
            if (need_replan) {
                agents_need_replan.push_back(agent);
            }
        }

        if (!agents_need_replan.empty()) {
            if (!config_.quiet) {
                std::cout << "[Execution] T=" << simulation_time_ << " agents_requiring_replan: "
                          << agents_need_replan.size() << "\n";
            }

            std::vector<std::pair<int, Path>> new_constraints;

            for (auto& agent : agents_need_replan) {
                replan_for_agent_with_constraints(agent, new_constraints);
                if (!agent->current_path.empty()) {
                    new_constraints.emplace_back(agent->agent_id, agent->current_path);
                }
            }
        }
    }

    bool execute_agent_step_phase1(AgentPtr& agent) {
        if (!agent->current_task && agent->current_path.empty()) {
            return false;
        }

        if (agent->current_task && agent->current_path.empty()) {
            Position delivery = agent->current_task->delivery_location;
            if (agent->current_position == delivery) {
                complete_task_phase1(agent);
                return agent->current_task != nullptr && agent->current_path.empty();
            } else {
                return true;
            }
        }

        if (agent->current_path.empty()) {
            return false;
        }

        int sim_time = simulation_time_.load();

        if (agent->current_path.front().t != sim_time) {
            int delta = sim_time - agent->current_path.front().t;
            for (auto& node : agent->current_path) {
                node.t += delta;
            }
            if (agent->current_task) {
                auto it = agent->path_history.find(agent->current_task->task_id);
                if (it != agent->path_history.end()) {
                    for (auto& node : it->second) {
                        node.t += delta;
                    }
                }
            }
        }

        const PathNode& next_node = agent->current_path.front();
        Position prev_position = agent->current_position;
        bool picked_up_before_step = agent->current_task && agent->current_task->has_picked_up;

        agent->current_position = {next_node.x, next_node.y};
        agent->current_time = sim_time;
        agent->current_path.erase(agent->current_path.begin());

        record_executed_step(agent, prev_position, picked_up_before_step);

        if (!config_.prune_completed_history) {
            agent->actual_trajectory.emplace_back(
                agent->current_position.x, agent->current_position.y,
                simulation_time_.load(), NodeType::Waypoint,
                agent->current_task ? agent->current_task->task_id : -1);
        }

        if (agent->current_task) {
            if (!agent->current_task->has_picked_up &&
                agent->current_position == agent->current_task->pickup_location) {
                agent->current_task->has_picked_up = true;
            }

            if (agent->current_task->has_picked_up &&
                agent->current_position == agent->current_task->delivery_location) {
                if (!agent->future_tasks.empty() || agent->current_path.empty()) {
                    complete_task_phase1(agent);
                    return agent->current_task != nullptr && agent->current_path.empty();
                }
            }
        }

        return false;
    }

    void complete_task_phase1(AgentPtr& agent) {
        if (!agent->current_task) return;

        TaskPtr completed_task = agent->current_task;
        int completed_task_id = completed_task->task_id;
        record_completed_task_metrics(agent, completed_task);

        if (config_.prune_completed_history) {
            agent->path_history.erase(completed_task_id);
            agent->completed_paths.erase(completed_task_id);
        } else {
            agent->completed_paths[completed_task_id] =
                agent->path_history[completed_task_id];
            agent->completed_task_ids.push_back(completed_task_id);
        }
        agent->tasks_completed++;
        ++total_tasks_completed_;

        agent->current_task = nullptr;
        agent->current_path.clear();

        if (!agent->future_tasks.empty()) {
            agent->current_task = agent->future_tasks.front();
            agent->future_tasks.erase(agent->future_tasks.begin());

            {
                std::lock_guard<std::mutex> lock(agent->pre_plan_mutex);

                if (agent->pre_plan_valid &&
                    agent->pre_plan_task_id == agent->current_task->task_id) {

                    int current_time = simulation_time_.load();
                    if (validate_pre_plan(agent, current_time)) {
                        agent->current_path = agent->pre_planned_path;
                        agent->path_history[agent->current_task->task_id] = agent->pre_planned_path;


                        agent->clear_pre_plan_unlocked();
                        return;
                    } else {
                        agent->clear_pre_plan_unlocked();
                    }
                }
            }

            auto it = agent->path_history.find(agent->current_task->task_id);
            if (it != agent->path_history.end() && !it->second.empty()) {
                agent->current_path = it->second;
            }
        } else {
            std::lock_guard<std::mutex> lock(agent->pre_plan_mutex);
            if (agent->pre_plan_valid) {
                agent->clear_pre_plan_unlocked();
            }
        }
    }

    bool check_path_conflict(const AgentPtr& agent) {
        if (agent->current_path.empty()) return false;

        for (const auto& other : agents_) {
            if (other->agent_id == agent->agent_id) continue;

            if (other->current_task) {
                for (const auto& node : agent->current_path) {
                    for (const auto& other_node : other->current_path) {
                        if (node.x == other_node.x && node.y == other_node.y &&
                            node.t == other_node.t) {
                            return true;
                        }
                    }
                }
            }

        }
        return false;
    }

    void replan_for_agent_with_constraints(AgentPtr& agent,
                                           const std::vector<std::pair<int, Path>>& extra_constraints) {
        if (!agent->current_task) return;

        Position start = agent->current_position;
        Position pickup = agent->current_task->pickup_location;
        Position delivery = agent->current_task->delivery_location;
        int current_time = simulation_time_.load();

        PlanResult result;

        if (config_.planner_type == PlannerType::HashSIPP) {
            HashSIPP planner(*grid_map_);

            std::vector<std::pair<int, Path>> all_paths;

            for (const auto& [aid, path] : extra_constraints) {
                if (aid != agent->agent_id) {
                    Path future_path;
                    for (const auto& node : path) {
                        if (node.t >= current_time) {
                            future_path.push_back(node);
                        }
                    }
                    if (!future_path.empty()) {
                        all_paths.emplace_back(aid, future_path);
                    }
                }
            }

            std::set<int> extra_agent_ids;
            for (const auto& [aid, _] : extra_constraints) {
                extra_agent_ids.insert(aid);
            }

            for (const auto& other_agent : agents_) {
                if (other_agent->agent_id == agent->agent_id) continue;
                if (extra_agent_ids.count(other_agent->agent_id)) continue;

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
                        if (node.t >= current_time) {
                            future_path.push_back(node);
                        }
                    }
                    if (!future_path.empty()) {
                        all_paths.emplace_back(other_agent->agent_id, future_path);
                    }
                }
            }

            planner.build_from_paths(all_paths, agent->agent_id);

            // 4. Plan a replacement path.
            bool already_picked = agent->current_task->has_picked_up;
            if (agent->current_task->has_picked_up) {
                result = planner.plan(start, delivery, current_time,
                                      agent->current_task->task_id);
            } else {
                result = planner.plan_with_waypoint(start, pickup, delivery, current_time,
                                                     agent->current_task->task_id);
            }
            if (result.success && !result.path.empty()) {
                write_spatial_residual_query(
                    "main_replan", agent->agent_id, agent->current_task->task_id,
                    start, already_picked ? std::nullopt : std::optional<Position>(pickup),
                    delivery, current_time, result.path);
            }

        } else {
            update_global_occupancy();

            for (const auto& [aid, path] : extra_constraints) {
                if (aid != agent->agent_id) {
                    for (const auto& node : path) {
                        if (node.t >= current_time) {
                            SpaceTimePoint key{node.x, node.y, node.t};
                            global_occupancy_[key].insert(aid);
                        }
                    }
                }
            }

            BasicSpaceTimeAStar planner(*grid_map_, global_occupancy_);
            Position goal = agent->current_task->has_picked_up ? delivery : pickup;
            result = planner.plan(start, goal, current_time,
                                  agent->current_task->task_id);
        }

        if (result.success) {
            add_wait_at_end(result.path);

            int old_end_time = agent->current_path.empty() ? 0 : agent->current_path.back().t;
            int new_end_time = result.path.empty() ? 0 : result.path.back().t;
            int delta = new_end_time - old_end_time;

            agent->current_path = result.path;
            agent->path_history[agent->current_task->task_id] = result.path;


            if (delta != 0) {
                agent->update_future_paths_timestamps(delta);
            }
        }
    }



    enum class EscapeReason {
        NONE = 0,
        SAME_POSITION = 1,
        ON_TARGET = 2,
        PATH_COMING = 3
    };

    EscapeReason idle_agent_needs_escape_reason(const AgentPtr& agent) {
        if (agent->current_task) return EscapeReason::NONE;

        Position pos = agent->current_position;
        int current_time = simulation_time_.load();

        for (const auto& other : agents_) {
            if (other->agent_id == agent->agent_id) continue;
            if (!other->current_task &&
                other->current_position.x == pos.x &&
                other->current_position.y == pos.y) {
                return EscapeReason::SAME_POSITION;
            }
        }

        for (const auto& other : agents_) {
            if (other->agent_id == agent->agent_id) continue;
            if (!other->current_task) continue;

            if (other->current_task->pickup_location.x == pos.x &&
                other->current_task->pickup_location.y == pos.y) {
                return EscapeReason::ON_TARGET;
            }
            if (other->current_task->delivery_location.x == pos.x &&
                other->current_task->delivery_location.y == pos.y) {
                return EscapeReason::ON_TARGET;
            }
        }

        const int look_ahead = 10;
        for (const auto& other : agents_) {
            if (other->agent_id == agent->agent_id) continue;
            if (other->current_path.empty()) continue;

            for (const auto& node : other->current_path) {
                if (node.t > current_time + look_ahead) break;
                if (node.t >= current_time &&
                    node.x == pos.x && node.y == pos.y) {
                    return EscapeReason::PATH_COMING;
                }
            }
        }

        return EscapeReason::NONE;
    }

    bool idle_agent_needs_escape(const AgentPtr& agent) {
        if (agent->current_task) return false;

        Position pos = agent->current_position;
        int current_time = simulation_time_.load();

        for (const auto& other : agents_) {
            if (other->agent_id == agent->agent_id) continue;
            if (!other->current_task &&
                other->current_position.x == pos.x &&
                other->current_position.y == pos.y) {
                return true;
            }
        }

        for (const auto& other : agents_) {
            if (other->agent_id == agent->agent_id) continue;
            if (!other->current_task) continue;

            if (other->current_task->pickup_location.x == pos.x &&
                other->current_task->pickup_location.y == pos.y) {
                return true;
            }
            if (other->current_task->delivery_location.x == pos.x &&
                other->current_task->delivery_location.y == pos.y) {
                return true;
            }
        }

        const int look_ahead = 10;
        for (const auto& other : agents_) {
            if (other->agent_id == agent->agent_id) continue;
            if (other->current_path.empty()) continue;

            for (const auto& node : other->current_path) {
                if (node.t > current_time + look_ahead) break;
                if (node.t >= current_time &&
                    node.x == pos.x && node.y == pos.y) {
                    return true;
                }
            }
        }

        return false;
    }

    Position find_nearest_free_cell(Position start, int time, int max_dist = 10,
                                    const std::vector<std::pair<int, Path>>& escape_constraints = {}) {
        std::queue<std::pair<Position, int>> q;
        std::set<std::pair<int,int>> visited;
        q.push({start, 0});
        visited.insert({start.x, start.y});

        const int dx[] = {0, 0, 1, -1};
        const int dy[] = {1, -1, 0, 0};

        std::set<std::tuple<int,int,int>> escape_occupied;
        for (const auto& [aid, path] : escape_constraints) {
            for (const auto& node : path) {
                escape_occupied.insert({node.x, node.y, node.t});
            }
            if (!path.empty()) {
                const auto& last = path.back();
                for (int t = last.t; t <= last.t + 10; ++t) {
                    escape_occupied.insert({last.x, last.y, t});
                }
            }
        }

        while (!q.empty()) {
            auto [pos, dist] = q.front();
            q.pop();

            if (dist > max_dist) continue;

            if (pos.x != start.x || pos.y != start.y) {
                bool is_safe = true;
                for (int t = time; t <= time + 10 && is_safe; ++t) {
                    SpaceTimePoint key{pos.x, pos.y, t};
                    auto it = global_solution_.occupancy.find(key);
                    if (it != global_solution_.occupancy.end() && !it->second.empty()) {
                        is_safe = false;
                    }
                    if (escape_occupied.count({pos.x, pos.y, t})) {
                        is_safe = false;
                    }
                }
                for (const auto& other : agents_) {
                    if (!other->current_task &&
                        other->current_position.x == pos.x &&
                        other->current_position.y == pos.y) {
                        is_safe = false;
                        break;
                    }
                }
                if (is_safe) {
                    return pos;
                }
            }

            for (int i = 0; i < 4; ++i) {
                Position neighbor{pos.x + dx[i], pos.y + dy[i]};
                if (visited.find({neighbor.x, neighbor.y}) == visited.end() &&
                    grid_map_->is_valid(neighbor.x, neighbor.y) &&
                    !grid_map_->is_obstacle(neighbor.x, neighbor.y)) {
                    visited.insert({neighbor.x, neighbor.y});
                    q.push({neighbor, dist + 1});
                }
            }
        }

        return start;
    }

    Path plan_escape_path(const AgentPtr& agent, Position target) {
        int current_time = simulation_time_.load();
        Position start = agent->current_position;

        if (start.x == target.x && start.y == target.y) {
            return {};
        }

        FastGreedyPlanner planner(*grid_map_);
        auto result = planner.plan(start, target, current_time, 50);

        if (!result.path.empty() && result.path.size() > 1 &&
            result.path[0].x == start.x && result.path[0].y == start.y) {
            result.path.erase(result.path.begin());
        }

        return result.path;
    }

    bool handle_idle_agent_escape(AgentPtr& agent,
                                  std::vector<std::pair<int, Path>>& escape_constraints) {
        if (agent->current_task) return false;

        if (!idle_agent_needs_escape(agent)) {
            return false;
        }

        int current_time = simulation_time_.load();

        const int initial_dist = 10;
        const int step_dist = 5;
        const int max_dist = 50;

        for (int dist = initial_dist; dist <= max_dist; dist += step_dist) {
            Position target = find_nearest_free_cell(agent->current_position, current_time,
                                                     dist, escape_constraints);

            if (target.x == agent->current_position.x &&
                target.y == agent->current_position.y) {
                continue;
            }

            Path escape_path = plan_escape_path(agent, target);

            if (escape_path.empty()) {
                continue;
            }

            agent->current_path = escape_path;

            {
                std::lock_guard<std::mutex> lock(global_solution_.mutex);
                for (const auto& node : escape_path) {
                    SpaceTimePoint key{node.x, node.y, node.t};
                    global_solution_.occupancy[key].push_back(agent->agent_id);
                }
            }

            escape_constraints.emplace_back(agent->agent_id, escape_path);

            if (!config_.quiet) {
                std::cout << "[Escape] Agent " << agent->agent_id
                          << " from (" << agent->current_position.x << "," << agent->current_position.y << ")"
                          << "  moves to (" << target.x << "," << target.y << ")"
                          << " path_length=" << escape_path.size()
                          << " search_radius=" << dist << "\n";
            }

            return true;
        }

        if (!config_.quiet) {
            std::cout << "[Escape failed] Agent " << agent->agent_id
                      << " at (" << agent->current_position.x << "," << agent->current_position.y << ")"
                      << " cannot find a safe location (search radius reached " << max_dist << ")\n";
        }
        return false;
    }

    void handle_all_idle_agents_escape() {
        int escape_count = 0;
        int fail_count = 0;

        std::vector<std::pair<int, Path>> escape_constraints;

        for (auto& agent : agents_) {
            if (!agent->current_task) {
                if (agent->current_path.empty()) {
                    EscapeReason reason = idle_agent_needs_escape_reason(agent);
                    if (reason != EscapeReason::NONE) {
                        if (handle_idle_agent_escape(agent, escape_constraints)) {
                            ++escape_count;
                        } else {
                            ++fail_count;
                        }
                    }
                }
            }
        }

        if (!config_.quiet && (escape_count > 0 || fail_count > 0)) {
            std::cout << "[Escape] success_this_round=" << escape_count
                      << ", failed=" << fail_count << "\n";
        }
    }



    void update_global_occupancy() {
        global_occupancy_.clear();
        int current_time = simulation_time_.load();

        std::set<std::pair<int,int>> task_target_points;
        for (const auto& agent : agents_) {
            if (agent->current_task) {
                task_target_points.insert({agent->current_task->pickup_location.x,
                                           agent->current_task->pickup_location.y});
                task_target_points.insert({agent->current_task->delivery_location.x,
                                           agent->current_task->delivery_location.y});
            }
        }

        for (const auto& agent : agents_) {
            if (!agent->current_path.empty()) {
                add_path_to_occupancy(agent->agent_id, agent->current_path);
            } else {
                Position pos = agent->current_position;
                bool is_on_target = task_target_points.count({pos.x, pos.y}) > 0;

                if (!is_on_target) {
                    for (int t = current_time; t <= current_time + 10; ++t) {
                        SpaceTimePoint key{pos.x, pos.y, t};
                        global_occupancy_[key].insert(agent->agent_id);
                    }
                }
            }
        }
    }

    void add_path_to_occupancy(int agent_id, const Path& path) {
        for (const auto& node : path) {
            SpaceTimePoint key{node.x, node.y, node.t};
            global_occupancy_[key].insert(agent_id);
        }
    }


    bool is_converged() const {
        if (!all_tasks_arrived()) return false;

        if (!task_pool_->is_empty()) return false;

        for (const auto& agent : agents_) {
            if (agent->current_task || !agent->future_tasks.empty()) {
                return false;
            }
        }

        return true;
    }


    void print_status() {
        if (config_.quiet) return;

        int active_tasks = 0;
        int idle_agents = 0;

        for (const auto& agent : agents_) {
            if (agent->current_task) ++active_tasks;
            active_tasks += static_cast<int>(agent->future_tasks.size());
            if (!agent->current_task && agent->future_tasks.empty()) ++idle_agents;
        }

        std::cout << "[T=" << simulation_time_ << "] "
                  << "phase=" << current_phase_
                  << ", completed=" << total_tasks_completed_ << "/" << all_tasks_.size()
                  << ", task_pool=" << task_pool_->size()
                  << ", active=" << active_tasks
                  << ", idle_agents=" << idle_agents
                  << ", released=" << next_task_index_ << "/" << all_tasks_.size()
                  << "\n";
    }

    void print_final_results(double total_time) {
        std::cout << "\n========== Lifelong MAPD results ==========\n";

        std::cout << "[Tasks] completed=" << total_tasks_completed_
                  << "/" << all_tasks_.size() << "\n";

        int total_service_time = 0;
        int task_count = 0;
        int makespan = simulation_time_;

        int total_path_length = 0;
        for (const auto& agent : agents_) {
            if (agent->actual_trajectory.size() > 1) {
                for (size_t i = 1; i < agent->actual_trajectory.size(); i++) {
                    if (agent->actual_trajectory[i].x != agent->actual_trajectory[i-1].x ||
                        agent->actual_trajectory[i].y != agent->actual_trajectory[i-1].y) {
                        total_path_length++;
                    }
                }
            }
        }

        int total_delivery_path_length = 0;
        std::vector<double> npc_per_task;

        std::unordered_map<int, int> task_delivery_steps;

        std::unordered_map<int, TaskPtr> task_map;
        for (const auto& task : all_tasks_) {
            task_map[task->task_id] = task;
        }

        for (const auto& agent : agents_) {
            int current_task_id = -1;
            int steps_for_current_task = 0;
            int steps_after_pickup = 0;
            bool has_picked_up = false;

            for (const auto& node : agent->actual_trajectory) {
                int node_task_id = node.task_id.value_or(-1);

                if (node_task_id != current_task_id) {
                    if (current_task_id >= 0 && has_picked_up && steps_after_pickup > 0) {
                        task_delivery_steps[current_task_id] += steps_after_pickup;
                    }

                    current_task_id = node_task_id;
                    steps_for_current_task = (node_task_id >= 0) ? 1 : 0;
                    steps_after_pickup = 0;
                    has_picked_up = false;
                } else {
                    if (current_task_id >= 0) {
                        ++steps_for_current_task;
                        if (has_picked_up) {
                            ++steps_after_pickup;
                        }
                    }
                }

                if (current_task_id >= 0 && !has_picked_up) {
                    auto it = task_map.find(current_task_id);
                    if (it != task_map.end()) {
                        const auto& task = it->second;
                        if (node.x == task->pickup_location.x &&
                            node.y == task->pickup_location.y) {
                            has_picked_up = true;
                            steps_after_pickup = 1;
                        }
                    }
                }
            }
            if (current_task_id >= 0 && has_picked_up && steps_after_pickup > 0) {
                task_delivery_steps[current_task_id] += steps_after_pickup;
            }
        }

        for (const auto& task : all_tasks_) {
            for (const auto& agent : agents_) {
                auto it = agent->completed_paths.find(task->task_id);
                if (it != agent->completed_paths.end() && !it->second.empty()) {
                    const auto& path = it->second;
                    int finish_time = path.back().t;
                    int service_time =
                        service_time_from_release(task->release_time, finish_time);
                    total_service_time += service_time;

                    auto delivery_it = task_delivery_steps.find(task->task_id);
                    int delivery_steps = 0;
                    if (delivery_it != task_delivery_steps.end() && delivery_it->second > 0) {
                        delivery_steps = delivery_it->second;
                    } else {
                        delivery_steps = std::abs(task->pickup_location.x - task->delivery_location.x)
                                       + std::abs(task->pickup_location.y - task->delivery_location.y);
                    }

                    if (delivery_steps > 0) {
                        total_delivery_path_length += delivery_steps;

                        int manhattan = std::abs(task->pickup_location.x - task->delivery_location.x)
                                      + std::abs(task->pickup_location.y - task->delivery_location.y);
                        if (manhattan > 0) {
                            double npc = static_cast<double>(delivery_steps) / manhattan;
                            npc_per_task.push_back(npc);
                        }
                    }

                    ++task_count;
                    break;
                }
            }
        }

        double avg_service_time = (task_count > 0) ?
            static_cast<double>(total_service_time) / task_count : 0.0;
        double avg_path_length = (task_count > 0) ?
            static_cast<double>(total_path_length) / task_count : 0.0;

        double npc_mean = 0.0, npc_std = 0.0, npc_min = 999999.0, npc_max = 0.0;
        if (!npc_per_task.empty()) {
            for (double npc : npc_per_task) {
                npc_mean += npc;
                if (npc < npc_min) npc_min = npc;
                if (npc > npc_max) npc_max = npc;
            }
            npc_mean /= npc_per_task.size();

            if (npc_per_task.size() > 1) {
                double sum_sq_diff = 0.0;
                for (double npc : npc_per_task) {
                    double diff = npc - npc_mean;
                    sum_sq_diff += diff * diff;
                }
                npc_std = std::sqrt(sum_sq_diff / (npc_per_task.size() - 1));
            }
        }

        std::cout << "[Path] SOC=" << total_service_time
                  << ", Makespan=" << makespan
                  << ", AvgServiceTime=" << std::fixed << std::setprecision(2)
                  << avg_service_time
                  << ", TotalPathLength=" << total_path_length
                  << ", AvgPathLength=" << std::fixed << std::setprecision(2)
                  << avg_path_length << "\n";

        std::cout << "[NPC] DeliveryPathLength=" << total_delivery_path_length
                  << ", NPC_Mean=" << std::fixed << std::setprecision(4) << npc_mean
                  << ", NPC_Std=" << std::fixed << std::setprecision(4) << npc_std
                  << ", NPC_Min=" << std::fixed << std::setprecision(4) << npc_min
                  << ", NPC_Max=" << std::fixed << std::setprecision(4) << npc_max
                  << ", NPC_Count=" << npc_per_task.size() << "\n";

        update_peak_memory();
        if (peak_memory_mb_ > 0) {
            std::cout << "[Memory] PeakRSS=" << std::fixed << std::setprecision(2)
                      << peak_memory_mb_ << " MB\n";
        }

        last_metrics_.completed_tasks = total_tasks_completed_.load();
        last_metrics_.total_tasks = static_cast<int>(all_tasks_.size());
        last_metrics_.simulation_steps = makespan;
        last_metrics_.total_service_time = total_service_time;
        last_metrics_.avg_service_time = avg_service_time;
        last_metrics_.total_path_length = total_path_length;
        last_metrics_.avg_path_length = avg_path_length;
        last_metrics_.delivery_path_length = total_delivery_path_length;
        last_metrics_.npc_mean = npc_mean;
        last_metrics_.npc_std = npc_std;
        last_metrics_.npc_min = npc_min;
        last_metrics_.npc_max = npc_max;
        last_metrics_.npc_count = static_cast<int>(npc_per_task.size());
        last_metrics_.wall_time_sec = total_time;
        last_metrics_.peak_memory_mb = peak_memory_mb_;

        double throughput = (simulation_time_ > 0)
            ? static_cast<double>(total_tasks_completed_) / simulation_time_
            : 0.0;
        std::cout << "[Runtime] steps=" << simulation_time_
                  << ", wall_time_sec=" << std::fixed << std::setprecision(3)
                  << total_time << "\n";
        std::cout << "[Performance] throughput=" << std::fixed << std::setprecision(3)
                  << throughput << " tasks/step\n";
    }
};


void print_usage(const char* program) {
    std::cout << "Usage: " << program << " [options]\n"
              << "Options:\n"
              << "  --map <file>       MovingAI map file (required)\n"
              << "  --scen <file>      MovingAI scenario file (required)\n"
              << "  --scen-count <n>   Load consecutively numbered scenario files (default: 1)\n"
              << "  --agents <n>       Number of agents (default: 20)\n"
              << "  --tasks <n>        Tasks loaded from each scenario (default: 100)\n"
              << "  --lambda <rate>    Poisson arrival rate (default: 0.1)\n"
              << "  --makespan <n>     Maximum simulation steps (default: 50000)\n"
              << "  --seed <n>         Random seed (default: 42)\n"
              << "  --seed-start <n>   First seed in batch mode\n"
              << "  --seed-end <n>     Last seed in batch mode, inclusive\n"
              << "  --batch-output-dir <dir>  Batch output directory (default: batch_runs)\n"
              << "  --task-repeat-cycles <n> Repeat the scenario stream N times (default: 1)\n"
              << "  --checkpoint-output <file>  Checkpoint CSV path\n"
              << "  --checkpoint-interval <n> Checkpoint interval in steps (default: 10)\n"
              << "  --memory-sample-interval <n> Peak-memory sampling interval (default: 1)\n"
              << "  --spatial-residual-output <file> Per-task spatial-residual CSV\n"
              << "  --prune-completed-history Release completed paths in streaming runs\n"
              << "  --compact-state-interval <n> Rebuild online hash state periodically; 0 disables\n"
              << "  --memory-trim-interval <n> Ask the allocator to release memory periodically; 0 disables\n"
              << "  --planner <type>   astar or sipp (default: sipp)\n"
              << "  --no-preplan       Disable asynchronous pre-planning\n"
              << "  --no-lns           Disable LNS optimization\n"
              << "  --quiet            Reduce console output\n"
              << "  --export <file>    Export tasks with Poisson release times\n"
              << "  --export-only      Export tasks without running the simulation\n"
              << "  --collect-gap      Collect safe-interval gap samples\n"
              << "  --collect-lns      Collect LNS convergence samples\n"
              << "  --gap-start <n>    First gap-sampling step (default: 100)\n"
              << "  --gap-end <n>      Last gap-sampling step (default: 400)\n"
              << "  --lns-start <n>    First LNS-sampling step (default: 150)\n"
              << "  --lns-end <n>      Last LNS-sampling step (default: 250)\n"
              << "  --gap-output <f>   Gap CSV (default: gap_data.csv)\n"
              << "  --lns-output <f>   LNS CSV (default: lns_convergence.csv)\n"
              << "  --help             Show this message\n"
              << "\nExamples:\n"
              << "  " << program << " --map map.map --scen warehouse-random-1.scen --scen-count 5 --tasks 1000\n"
              << "\n  " << program << " --map map.map --scen test.scen --collect-gap --collect-lns\n"
              << "\n";
}

class ScopedStreamRedirect {
public:
    explicit ScopedStreamRedirect(const std::filesystem::path& log_path)
        : old_cout_(std::cout.rdbuf()), old_cerr_(std::cerr.rdbuf()) {
        log_file_.open(log_path, std::ios::out | std::ios::trunc);
        if (log_file_.is_open()) {
            std::cout.rdbuf(log_file_.rdbuf());
            std::cerr.rdbuf(log_file_.rdbuf());
        }
    }

    ~ScopedStreamRedirect() {
        std::cout.rdbuf(old_cout_);
        std::cerr.rdbuf(old_cerr_);
        if (log_file_.is_open()) {
            log_file_.flush();
            log_file_.close();
        }
    }

    bool ok() const {
        return log_file_.is_open();
    }

private:
    std::ofstream log_file_;
    std::streambuf* old_cout_;
    std::streambuf* old_cerr_;
};

static std::string csv_escape(const std::string& value) {
    bool need_quote = value.find(',') != std::string::npos ||
                      value.find('"') != std::string::npos ||
                      value.find('\n') != std::string::npos ||
                      value.find('\r') != std::string::npos;
    if (!need_quote) return value;
    std::string escaped = "\"";
    for (char c : value) {
        if (c == '"') escaped += "\"\"";
        else escaped += c;
    }
    escaped += "\"";
    return escaped;
}

static std::string join_scen_files(const std::vector<std::string>& files) {
    std::ostringstream oss;
    for (size_t i = 0; i < files.size(); ++i) {
        if (i > 0) oss << ";";
        oss << files[i];
    }
    return oss.str();
}

static std::string planner_name(PlannerType type) {
    return type == PlannerType::HashSIPP ? "HashSIPP" : "SpaceTimeAStar";
}

static void write_batch_header(std::ofstream& csv) {
    csv << "status,seed,map,scen_files,agents,tasks_per_scen,total_loaded_tasks,lambda,makespan,"
        << "planner,preplan,lns,completed_tasks,total_tasks,simulation_steps,total_service_time,"
        << "avg_service_time,total_path_length,avg_path_length,delivery_path_length,npc_mean,npc_std,"
        << "npc_min,npc_max,npc_count,wall_time_sec,peak_memory_mb,log_file\n";
}

static void write_batch_row(std::ofstream& csv,
                            const std::string& status,
                            const LifelongMAPDConfig& config,
                            const FinalMetrics& metrics,
                            const std::string& log_file) {
    csv << csv_escape(status) << ","
        << config.random_seed << ","
        << csv_escape(config.map_file) << ","
        << csv_escape(join_scen_files(config.scen_files)) << ","
        << config.num_agents << ","
        << config.num_tasks << ","
        << metrics.total_tasks << ","
        << config.lambda_rate << ","
        << config.max_simulation_steps << ","
        << planner_name(config.planner_type) << ","
        << (config.enable_pre_plan ? 1 : 0) << ","
        << (config.enable_lns ? 1 : 0) << ","
        << metrics.completed_tasks << ","
        << metrics.total_tasks << ","
        << metrics.simulation_steps << ","
        << metrics.total_service_time << ","
        << std::fixed << std::setprecision(4)
        << metrics.avg_service_time << ","
        << metrics.total_path_length << ","
        << metrics.avg_path_length << ","
        << metrics.delivery_path_length << ","
        << metrics.npc_mean << ","
        << metrics.npc_std << ","
        << metrics.npc_min << ","
        << metrics.npc_max << ","
        << metrics.npc_count << ","
        << metrics.wall_time_sec << ","
        << metrics.peak_memory_mb << ","
        << csv_escape(log_file) << "\n";
}

static std::string shell_quote(const std::string& value) {
    std::string quoted = "\"";
    for (char c : value) {
        if (c == '"') quoted += "\\\"";
        else quoted += c;
    }
    quoted += "\"";
    return quoted;
}

static bool option_takes_value(const std::string& arg) {
    return arg == "--map" || arg == "--scen" || arg == "--scen-count" ||
           arg == "--agents" || arg == "--tasks" || arg == "--lambda" ||
           arg == "--makespan" || arg == "--seed" || arg == "--seed-start" ||
           arg == "--seed-end" || arg == "--batch-output-dir" ||
           arg == "--task-repeat-cycles" ||
           arg == "--planner" || arg == "--export" ||
           arg == "--gap-start" || arg == "--gap-end" ||
           arg == "--lns-start" || arg == "--lns-end" ||
           arg == "--gap-output" || arg == "--lns-output" ||
           arg == "--metrics-output" || arg == "--metrics-log-file" ||
           arg == "--checkpoint-output" || arg == "--checkpoint-interval" ||
           arg == "--memory-sample-interval" ||
           arg == "--spatial-residual-output" ||
           arg == "--compact-state-interval" ||
           arg == "--memory-trim-interval";
}

static std::string build_single_seed_command(int argc,
                                             char* argv[],
                                             int seed,
                                             const std::filesystem::path& metrics_path,
                                             const std::filesystem::path& checkpoint_path,
                                             const std::filesystem::path& log_path) {
    std::ostringstream cmd;
#ifdef _WIN32
    cmd << "call ";
#endif
    cmd << shell_quote(argv[0]);

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        bool drop = (arg == "--seed-start" || arg == "--seed-end" ||
                     arg == "--batch-output-dir" || arg == "--seed" ||
                     arg == "--metrics-output" || arg == "--metrics-log-file" ||
                     arg == "--checkpoint-output");

        if (drop) {
            if (option_takes_value(arg) && i + 1 < argc) {
                ++i;
            }
            continue;
        }

        cmd << " " << shell_quote(arg);
        if (option_takes_value(arg) && i + 1 < argc) {
            cmd << " " << shell_quote(argv[++i]);
        }
    }

    cmd << " --seed " << seed
        << " --metrics-output " << shell_quote(metrics_path.string())
        << " --checkpoint-output " << shell_quote(checkpoint_path.string())
        << " --metrics-log-file " << shell_quote(log_path.string())
        << " > " << shell_quote(log_path.string()) << " 2>&1";

    return cmd.str();
}

static bool append_metrics_row(std::ofstream& summary,
                               const std::filesystem::path& metrics_path) {
    std::ifstream in(metrics_path);
    if (!in.is_open()) {
        return false;
    }

    std::string header;
    std::string row;
    std::getline(in, header);
    std::getline(in, row);
    if (row.empty()) {
        return false;
    }

    summary << row << "\n";
    return true;
}

int main(int argc, char* argv[]) {
    LifelongMAPDConfig config;
    std::string export_file;
    bool export_only = false;
    int scen_count = 1;
    bool batch_mode = false;
    int seed_start = 0;
    int seed_end = 0;
    std::string batch_output_dir = "batch_runs";
    std::string metrics_output_file;
    std::string metrics_log_file;

    bool collect_gap_data = false;
    bool collect_lns_data = false;
    int gap_start_timestep = 100;
    int gap_end_timestep = 400;
    int lns_start_timestep = 150;
    int lns_end_timestep = 250;
    std::string gap_output_file = "gap_data.csv";
    std::string lns_output_file = "lns_convergence.csv";

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            return 0;
        } else if (arg == "--map" && i + 1 < argc) {
            config.map_file = argv[++i];
        } else if (arg == "--scen" && i + 1 < argc) {
            config.scen_files.push_back(argv[++i]);
        } else if (arg == "--scen-count" && i + 1 < argc) {
            scen_count = std::stoi(argv[++i]);
        } else if (arg == "--agents" && i + 1 < argc) {
            config.num_agents = std::stoi(argv[++i]);
        } else if (arg == "--tasks" && i + 1 < argc) {
            config.num_tasks = std::stoi(argv[++i]);
        } else if (arg == "--lambda" && i + 1 < argc) {
            config.lambda_rate = std::stod(argv[++i]);
        } else if (arg == "--makespan" && i + 1 < argc) {
            config.max_simulation_steps = std::stoi(argv[++i]);
        } else if (arg == "--seed" && i + 1 < argc) {
            config.random_seed = std::stoi(argv[++i]);
        } else if (arg == "--seed-start" && i + 1 < argc) {
            seed_start = std::stoi(argv[++i]);
            batch_mode = true;
        } else if (arg == "--seed-end" && i + 1 < argc) {
            seed_end = std::stoi(argv[++i]);
            batch_mode = true;
        } else if (arg == "--batch-output-dir" && i + 1 < argc) {
            batch_output_dir = argv[++i];
            batch_mode = true;
        } else if (arg == "--task-repeat-cycles" && i + 1 < argc) {
            config.task_repeat_cycles = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--metrics-output" && i + 1 < argc) {
            metrics_output_file = argv[++i];
        } else if (arg == "--metrics-log-file" && i + 1 < argc) {
            metrics_log_file = argv[++i];
        } else if (arg == "--checkpoint-output" && i + 1 < argc) {
            config.checkpoint_output_file = argv[++i];
        } else if (arg == "--checkpoint-interval" && i + 1 < argc) {
            config.checkpoint_interval = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--memory-sample-interval" && i + 1 < argc) {
            config.memory_sample_interval = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--spatial-residual-output" && i + 1 < argc) {
            config.spatial_residual_output_file = argv[++i];
        } else if (arg == "--prune-completed-history") {
            config.prune_completed_history = true;
        } else if (arg == "--compact-state-interval" && i + 1 < argc) {
            config.compact_state_interval = std::max(0, std::stoi(argv[++i]));
        } else if (arg == "--memory-trim-interval" && i + 1 < argc) {
            config.memory_trim_interval = std::max(0, std::stoi(argv[++i]));
        } else if (arg == "--planner" && i + 1 < argc) {
            std::string planner_str = argv[++i];
            if (planner_str == "sipp" || planner_str == "hashsipp") {
                config.planner_type = PlannerType::HashSIPP;
            } else {
                config.planner_type = PlannerType::SpaceTimeAStar;
            }
        } else if (arg == "--export" && i + 1 < argc) {
            export_file = argv[++i];
        } else if (arg == "--export-only") {
            export_only = true;
        } else if (arg == "--no-preplan") {
            config.enable_pre_plan = false;
        } else if (arg == "--no-lns") {
            config.enable_lns = false;
        } else if (arg == "--quiet" || arg == "-q") {
            config.quiet = true;
        }
        else if (arg == "--collect-gap") {
            collect_gap_data = true;
        } else if (arg == "--collect-lns") {
            collect_lns_data = true;
        } else if (arg == "--gap-start" && i + 1 < argc) {
            gap_start_timestep = std::stoi(argv[++i]);
        } else if (arg == "--gap-end" && i + 1 < argc) {
            gap_end_timestep = std::stoi(argv[++i]);
        } else if (arg == "--lns-start" && i + 1 < argc) {
            lns_start_timestep = std::stoi(argv[++i]);
        } else if (arg == "--lns-end" && i + 1 < argc) {
            lns_end_timestep = std::stoi(argv[++i]);
        } else if (arg == "--gap-output" && i + 1 < argc) {
            gap_output_file = argv[++i];
        } else if (arg == "--lns-output" && i + 1 < argc) {
            lns_output_file = argv[++i];
        }
    }

    if (config.map_file.empty() || config.scen_files.empty()) {
        std::cerr << "[Error] --map and at least one --scen argument are required\n\n";
        print_usage(argv[0]);
        return 1;
    }

    if (scen_count > 1 && config.scen_files.size() == 1) {
        std::string first_file = config.scen_files[0];

        size_t dot_pos = first_file.rfind('.');
        if (dot_pos == std::string::npos) {
            std::cerr << "[Error] Invalid scenario filename; missing extension: " << first_file << "\n";
            return 1;
        }

        std::string suffix = first_file.substr(dot_pos);  // ".scen"
        std::string name_part = first_file.substr(0, dot_pos);  // "warehouse-random-1"

        size_t num_end = name_part.length();
        size_t num_start = num_end;
        while (num_start > 0 && std::isdigit(name_part[num_start - 1])) {
            num_start--;
        }

        if (num_start == num_end) {
            std::cerr << "[Error] Invalid scenario filename; no trailing number: " << first_file << "\n";
            return 1;
        }

        std::string prefix = name_part.substr(0, num_start);  // "warehouse-random-"
        int start_num = std::stoi(name_part.substr(num_start));  // 1

        std::cout << "[Multi-file] Starting from " << first_file << "; loading " << scen_count << " files\n";

        config.scen_files.clear();
        for (int i = 0; i < scen_count; ++i) {
            std::string file_name = prefix + std::to_string(start_num + i) + suffix;
            config.scen_files.push_back(file_name);
        }
    }

    config.scen_file = config.scen_files[0];

    auto run_once = [&](const LifelongMAPDConfig& run_config,
                        FinalMetrics* metrics_out) -> int {
        LifelongMAPDSystem system(run_config);

        if (!system.initialize()) {
            return 1;
        }

        if (!export_file.empty()) {
            if (system.export_tasks_to_scen(export_file)) {
                std::cout << "[Export] Tasks exported to: " << export_file << "\n";
                if (export_only) {
                    std::cout << "[Export] Export-only mode; simulation skipped\n";
                    if (metrics_out) *metrics_out = system.get_final_metrics();
                    return 0;
                }
            } else {
                std::cerr << "[Export] Export failed\n";
                return 1;
            }
        }

        system.run();
        if (metrics_out) {
            *metrics_out = system.get_final_metrics();
        }
        return 0;
    };

    if (batch_mode) {
        if (collect_gap_data || collect_lns_data) {
            std::cerr << "[Error] Batch seed mode does not support --collect-gap or --collect-lns, "
                      << "Collect diagnostics for one seed at a time.\n";
            return 1;
        }
        if (!export_file.empty() || export_only) {
            std::cerr << "[Error] Batch seed mode does not support --export/--export-only.\n";
            return 1;
        }
        if (!config.spatial_residual_output_file.empty()) {
            std::cerr << "[Error] Batch seed mode does not support --spatial-residual-output, "
                      << "Write spatial residuals for one seed at a time.\n";
            return 1;
        }

        if (seed_start == 0 && seed_end == 0) {
            seed_start = 1;
            seed_end = 20;
        } else if (seed_start == 0) {
            seed_start = seed_end;
        } else if (seed_end == 0) {
            seed_end = seed_start;
        }
        if (seed_start > seed_end) {
            std::cerr << "[Error] --seed-start must not exceed --seed-end\n";
            return 1;
        }

        std::filesystem::path out_dir(batch_output_dir);
        std::filesystem::create_directories(out_dir);
        std::filesystem::path summary_path = out_dir / "batch_summary.csv";
        std::ofstream summary(summary_path, std::ios::out | std::ios::trunc);
        if (!summary.is_open()) {
            std::cerr << "[Error] Cannot create batch summary file: " << summary_path << "\n";
            return 1;
        }
        write_batch_header(summary);
        summary.flush();

        std::cout << "[Batch] seed range: " << seed_start << "--" << seed_end << "\n";
        std::cout << "[Batch] output directory: " << out_dir << "\n";
        std::cout << "[Batch] summary file: " << summary_path << "\n";

        int failures = 0;
        for (int seed = seed_start; seed <= seed_end; ++seed) {
            std::ostringstream stem;
            stem << "seed_" << std::setw(3) << std::setfill('0') << seed;
            std::filesystem::path log_path = out_dir / (stem.str() + ".log");
            std::filesystem::path metrics_path = out_dir / (stem.str() + "_metrics.csv");
            std::filesystem::path checkpoint_path = out_dir / (stem.str() + "_checkpoint.csv");

            std::filesystem::remove(metrics_path);
            std::filesystem::remove(checkpoint_path);

            std::cout << "[Batch] starting seed=" << seed
                      << ", separate process, log=" << log_path << "\n";

            std::string command = build_single_seed_command(
                argc, argv, seed, metrics_path, checkpoint_path, log_path);
            int code = std::system(command.c_str());

            bool appended = append_metrics_row(summary, metrics_path);
            if (!appended) {
                ++failures;
                std::cerr << "[Batch] seed=" << seed
                          << " did not produce a valid metrics file, exit_code=" << code << "\n";
            } else if (code != 0) {
                ++failures;
                std::cerr << "[Batch] seed=" << seed
                          << " child process returned a nonzero status, exit_code=" << code << "\n";
            }
            summary.flush();

            if (appended) {
                std::ifstream metrics_in(metrics_path);
                std::string header;
                std::string row;
                std::getline(metrics_in, header);
                std::getline(metrics_in, row);
                std::cout << "[Batch] completed seed=" << seed
                          << ", metrics written to " << metrics_path
                          << ", checkpoint=" << checkpoint_path << "\n";
            }
        }

        std::cout << "[Batch] all runs completed, failures=" << failures << "\n";
        return failures == 0 ? 0 : 1;
    }

    if (collect_gap_data) {
        g_safe_interval_gap_collector.enable(gap_start_timestep, gap_end_timestep);
        std::cout << "[Diagnostics] enabled gap collection, window: [" << gap_start_timestep
                  << ", " << gap_end_timestep << "], output: " << gap_output_file << "\n";
    }
    if (collect_lns_data) {
        g_lns_convergence_collector.enable(lns_start_timestep, lns_end_timestep);
        std::cout << "[Diagnostics] enabled LNS convergence collection, window: [" << lns_start_timestep
                  << ", " << lns_end_timestep << "], output: " << lns_output_file << "\n";
    }

    FinalMetrics metrics;
    int code = run_once(config, &metrics);

    if (code == 0 && collect_gap_data) {
        if (g_safe_interval_gap_collector.export_to_csv(gap_output_file)) {
            auto stats = g_safe_interval_gap_collector.get_statistics();
            std::cout << "[Diagnostics] gap data exported to: " << gap_output_file << "\n";
            std::cout << "       samples: " << stats.count << ", mean: " << stats.mean
                      << ", median: " << stats.median << ", 95th percentile: " << stats.percentile_95 << "\n";
        } else {
            std::cerr << "[Diagnostics] Failed to export gap data\n";
        }
    }
    if (code == 0 && collect_lns_data) {
        if (g_lns_convergence_collector.export_to_csv(lns_output_file)) {
            std::cout << "[Diagnostics] LNS convergence data exported to: " << lns_output_file << "\n";
            std::cout << "       data points: " << g_lns_convergence_collector.data.size() << "\n";
        } else {
            std::cerr << "[Diagnostics] Failed to export LNS convergence data\n";
        }
    }

    if (!metrics_output_file.empty()) {
        std::ofstream metrics_csv(metrics_output_file, std::ios::out | std::ios::trunc);
        if (!metrics_csv.is_open()) {
            std::cerr << "[Error] Cannot write metrics file: " << metrics_output_file << "\n";
            return code == 0 ? 1 : code;
        }
        write_batch_header(metrics_csv);
        write_batch_row(metrics_csv, code == 0 ? "OK" : "RUN_FAILED",
                        config, metrics, metrics_log_file);
        metrics_csv.flush();
    }

    return code;
}
