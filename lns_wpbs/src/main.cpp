#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <optional>
#include <queue>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace lns_wpbs {

constexpr int INF = 1'000'000'000;
constexpr double INF_COST = 1e100;

struct Position {
    int x = 0;
    int y = 0;

    bool operator==(const Position& other) const {
        return x == other.x && y == other.y;
    }
    bool operator!=(const Position& other) const {
        return !(*this == other);
    }
};

struct PositionHash {
    std::size_t operator()(const Position& p) const {
        return (static_cast<std::size_t>(p.x) << 32) ^ static_cast<std::size_t>(p.y);
    }
};

int manhattan(Position a, Position b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

struct Step {
    Position pos;
    int t = 0; // relative timestep from the current replanning time
};

using Path = std::vector<Step>;

enum class TaskStatus {
    Unreleased,
    Available,
    Assigned,
    Executing,
    Completed
};

struct Task {
    int id = -1;
    Position pickup;
    Position delivery;
    int release_time = 0;
    int start_time = -1;
    int completion_time = -1;
    int assigned_agent = -1;
    TaskStatus status = TaskStatus::Unreleased;
};

struct Agent {
    int id = -1;
    Position start;
    Position pos;
    Position dummy;
    std::vector<int> sequence; // task ids; executing task, if any, is first
    int locked_task = -1;      // task already picked up and therefore not reassigned
    Path path;
    int path_index = 0;
    int distance_travelled = 0;

    bool is_free() const {
        return locked_task < 0 && sequence.empty();
    }
};

class GridMap {
public:
    void load_movingai(const std::string& path) {
        std::ifstream in(path);
        if (!in) {
            throw std::runtime_error("Cannot open map: " + path);
        }
        std::string line;
        std::getline(in, line); // type
        std::getline(in, line); // height
        height_ = parse_last_int(line);
        std::getline(in, line); // width
        width_ = parse_last_int(line);
        std::getline(in, line); // map

        cells_.clear();
        free_.clear();
        cells_.reserve(height_);
        for (int y = 0; y < height_; ++y) {
            if (!std::getline(in, line)) {
                throw std::runtime_error("Malformed map: insufficient rows");
            }
            if (static_cast<int>(line.size()) < width_) {
                throw std::runtime_error("Malformed map row");
            }
            cells_.push_back(line.substr(0, width_));
            for (int x = 0; x < width_; ++x) {
                if (is_free_char(cells_[y][x])) {
                    free_.push_back({x, y});
                }
            }
        }
        if (free_.empty()) {
            throw std::runtime_error("Map has no free cells");
        }
    }

    bool in_bounds(Position p) const {
        return p.x >= 0 && p.x < width_ && p.y >= 0 && p.y < height_;
    }

    bool traversable(Position p) const {
        return in_bounds(p) && is_free_char(cells_[p.y][p.x]);
    }

    std::vector<Position> neighbors_with_wait(Position p) const {
        static const int dx[4] = {1, -1, 0, 0};
        static const int dy[4] = {0, 0, 1, -1};
        std::vector<Position> out;
        out.reserve(5);
        out.push_back(p);
        for (int i = 0; i < 4; ++i) {
            Position q{p.x + dx[i], p.y + dy[i]};
            if (traversable(q)) {
                out.push_back(q);
            }
        }
        return out;
    }

    int width() const { return width_; }
    int height() const { return height_; }
    const std::vector<Position>& free_cells() const { return free_; }

    std::vector<Position> cells_with_chars(const std::string& chars) const {
        std::vector<Position> out;
        for (int y = 0; y < height_; ++y) {
            for (int x = 0; x < width_; ++x) {
                if (chars.find(cells_[y][x]) != std::string::npos) {
                    out.push_back({x, y});
                }
            }
        }
        return out;
    }

    int cell_id(Position p) const {
        return p.y * width_ + p.x;
    }

    Position from_id(int id) const {
        return {id % width_, id / width_};
    }

    const std::vector<int>& distances_from(Position source) const {
        int sid = cell_id(source);
        auto it = dist_cache_.find(sid);
        if (it != dist_cache_.end()) {
            return it->second;
        }

        std::vector<int> dist(width_ * height_, INF);
        std::queue<Position> q;
        dist[sid] = 0;
        q.push(source);
        while (!q.empty()) {
            Position u = q.front();
            q.pop();
            int du = dist[cell_id(u)];
            for (Position v : neighbors_no_wait(u)) {
                int vid = cell_id(v);
                if (dist[vid] == INF) {
                    dist[vid] = du + 1;
                    q.push(v);
                }
            }
        }
        auto inserted = dist_cache_.emplace(sid, std::move(dist));
        return inserted.first->second;
    }

    int shortest_distance(Position a, Position b) const {
        if (!traversable(a) || !traversable(b)) {
            return INF;
        }
        return distances_from(a)[cell_id(b)];
    }

private:
    int width_ = 0;
    int height_ = 0;
    std::vector<std::string> cells_;
    std::vector<Position> free_;
    mutable std::unordered_map<int, std::vector<int>> dist_cache_;

    static bool is_free_char(char c) {
        return c == '.' || c == 'G' || c == 'S' || c == 'E';
    }

    static int parse_last_int(const std::string& line) {
        std::istringstream iss(line);
        std::string tmp;
        int value = 0;
        while (iss >> tmp) {
            try {
                value = std::stoi(tmp);
            } catch (...) {
            }
        }
        return value;
    }

    std::vector<Position> neighbors_no_wait(Position p) const {
        static const int dx[4] = {1, -1, 0, 0};
        static const int dy[4] = {0, 0, 1, -1};
        std::vector<Position> out;
        out.reserve(4);
        for (int i = 0; i < 4; ++i) {
            Position q{p.x + dx[i], p.y + dy[i]};
            if (traversable(q)) {
                out.push_back(q);
            }
        }
        return out;
    }
};

Position path_pos_at(const Path& path, int t) {
    if (path.empty()) {
        return {};
    }
    if (t < 0) {
        return path.front().pos;
    }
    if (t < static_cast<int>(path.size())) {
        return path[t].pos;
    }
    return path.back().pos;
}

class Hungarian {
public:
    // Rectangular min-cost assignment. Every row receives one column.
    // Dummy columns should be supplied by the caller when rows may stay unassigned.
    static std::vector<int> solve(const std::vector<std::vector<double>>& cost) {
        int n = static_cast<int>(cost.size());
        if (n == 0) {
            return {};
        }
        int m = static_cast<int>(cost[0].size());
        if (m < n) {
            throw std::runtime_error("Hungarian requires columns >= rows");
        }
        std::vector<double> u(n + 1), v(m + 1);
        std::vector<int> p(m + 1), way(m + 1);

        for (int i = 1; i <= n; ++i) {
            p[0] = i;
            int j0 = 0;
            std::vector<double> minv(m + 1, INF_COST);
            std::vector<char> used(m + 1, false);
            do {
                used[j0] = true;
                int i0 = p[j0];
                double delta = INF_COST;
                int j1 = 0;
                for (int j = 1; j <= m; ++j) {
                    if (used[j]) {
                        continue;
                    }
                    double cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                    if (cur < minv[j]) {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
                for (int j = 0; j <= m; ++j) {
                    if (used[j]) {
                        u[p[j]] += delta;
                        v[j] -= delta;
                    } else {
                        minv[j] -= delta;
                    }
                }
                j0 = j1;
            } while (p[j0] != 0);

            do {
                int j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0 != 0);
        }

        std::vector<int> assignment(n, -1);
        for (int j = 1; j <= m; ++j) {
            if (p[j] != 0) {
                assignment[p[j] - 1] = j - 1;
            }
        }
        return assignment;
    }
};

struct Estimator {
    const GridMap& map;
    const std::vector<Task>& tasks;
    int now = 0;

    struct EvalResult {
        double total_service = 0;
        std::unordered_map<int, std::pair<int, int>> times; // task id -> pickup, completion
    };

    EvalResult evaluate(const std::vector<Agent>& agents) const {
        EvalResult result;
        for (const Agent& agent : agents) {
            Position cur = agent.pos;
            int t = now;
            for (int task_id : agent.sequence) {
                const Task& task = tasks[task_id];
                if (task.status == TaskStatus::Completed) {
                    continue;
                }
                int pickup_time = -1;
                if (task.status == TaskStatus::Executing || agent.locked_task == task_id) {
                    pickup_time = std::max(task.start_time, task.release_time);
                    int d2 = distance(cur, task.delivery);
                    if (d2 >= INF) {
                        result.total_service += INF_COST / 4;
                        continue;
                    }
                    t += d2;
                } else {
                    int d1 = distance(cur, task.pickup);
                    int d2 = distance(task.pickup, task.delivery);
                    if (d1 >= INF || d2 >= INF) {
                        result.total_service += INF_COST / 4;
                        continue;
                    }
                    t += d1;
                    if (t < task.release_time) {
                        t = task.release_time;
                    }
                    pickup_time = t;
                    t += d2;
                }
                result.total_service += static_cast<double>(t - task.release_time);
                result.times[task_id] = {pickup_time, t};
                cur = task.delivery;
            }
        }
        return result;
    }

    int distance(Position a, Position b) const {
        return map.shortest_distance(a, b);
    }
};

class LNSAssignment {
public:
    LNSAssignment(const GridMap& map, std::vector<Agent>& agents, std::vector<Task>& tasks,
                  int now, int sequence_cap, int removal_count, unsigned seed)
        : map_(map), agents_(agents), tasks_(tasks), now_(now), sequence_cap_(sequence_cap),
          removal_count_(removal_count), rng_(seed) {}

    void assign(const std::vector<int>& candidate_task_ids, double time_limit_seconds) {
        if (candidate_task_ids.empty()) {
            refresh_estimated_times();
            return;
        }

        build_initial_solution(candidate_task_ids);
        refresh_estimated_times();

        double best_cost = estimated_total_cost();
        std::vector<std::vector<int>> best_sequences = snapshot_sequences();
        auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration<double>(time_limit_seconds);

        while (std::chrono::steady_clock::now() < deadline) {
            std::vector<std::vector<int>> before = snapshot_sequences();
            auto removed = shaw_removal();
            if (removed.empty()) {
                restore_sequences(before);
                break;
            }
            regret_reinsert(removed);
            refresh_estimated_times();
            double cost = estimated_total_cost();
            if (cost < best_cost) {
                best_cost = cost;
                best_sequences = snapshot_sequences();
            } else {
                restore_sequences(before);
                refresh_estimated_times();
            }
        }

        restore_sequences(best_sequences);
        refresh_estimated_times();
        update_task_assignment_status();
    }

private:
    const GridMap& map_;
    std::vector<Agent>& agents_;
    std::vector<Task>& tasks_;
    int now_;
    int sequence_cap_;
    int removal_count_;
    std::mt19937 rng_;
    std::unordered_map<int, std::pair<int, int>> estimated_times_;

    void build_initial_solution(std::vector<int> remaining) {
        for (Agent& agent : agents_) {
            std::vector<int> keep;
            if (agent.locked_task >= 0) {
                keep.push_back(agent.locked_task);
            }
            agent.sequence = keep;
        }

        while (!remaining.empty()) {
            std::vector<int> row_to_agent;
            for (int i = 0; i < static_cast<int>(agents_.size()); ++i) {
                if (static_cast<int>(agents_[i].sequence.size()) < sequence_cap_) {
                    row_to_agent.push_back(i);
                }
            }
            if (row_to_agent.empty()) {
                break;
            }

            int rows = static_cast<int>(row_to_agent.size());
            int real_cols = static_cast<int>(remaining.size());
            int cols = real_cols + rows; // dummy columns
            std::vector<std::vector<double>> cost(rows, std::vector<double>(cols, 0.0));
            for (int r = 0; r < rows; ++r) {
                int agent_idx = row_to_agent[r];
                for (int c = 0; c < real_cols; ++c) {
                    cost[r][c] = insertion_completion_time(agent_idx, remaining[c],
                                                           static_cast<int>(agents_[agent_idx].sequence.size()));
                }
                for (int c = real_cols; c < cols; ++c) {
                    cost[r][c] = INF_COST / 16;
                }
            }

            auto assignment = Hungarian::solve(cost);
            std::vector<int> assigned;
            for (int r = 0; r < rows; ++r) {
                int c = assignment[r];
                if (c >= 0 && c < real_cols && cost[r][c] < INF_COST / 8) {
                    int agent_idx = row_to_agent[r];
                    agents_[agent_idx].sequence.push_back(remaining[c]);
                    assigned.push_back(remaining[c]);
                }
            }
            if (assigned.empty()) {
                break;
            }
            for (int task_id : assigned) {
                remaining.erase(std::remove(remaining.begin(), remaining.end(), task_id), remaining.end());
            }
        }
    }

    double insertion_completion_time(int agent_idx, int task_id, int pos) {
        std::vector<int> old = agents_[agent_idx].sequence;
        pos = std::max(0, std::min(pos, static_cast<int>(old.size())));
        agents_[agent_idx].sequence.insert(agents_[agent_idx].sequence.begin() + pos, task_id);
        Estimator estimator{map_, tasks_, now_};
        auto result = estimator.evaluate(agents_);
        double completion = INF_COST / 4;
        auto it = result.times.find(task_id);
        if (it != result.times.end()) {
            completion = it->second.second;
        }
        agents_[agent_idx].sequence = old;
        return completion;
    }

    double estimated_total_cost() const {
        Estimator estimator{map_, tasks_, now_};
        return estimator.evaluate(agents_).total_service;
    }

    void refresh_estimated_times() {
        Estimator estimator{map_, tasks_, now_};
        estimated_times_ = estimator.evaluate(agents_).times;
    }

    std::vector<int> shaw_removal() {
        std::vector<int> removable;
        for (const Agent& agent : agents_) {
            for (int task_id : agent.sequence) {
                if (agent.locked_task != task_id && tasks_[task_id].status != TaskStatus::Executing) {
                    removable.push_back(task_id);
                }
            }
        }
        if (removable.empty()) {
            return {};
        }
        std::uniform_int_distribution<int> dist(0, static_cast<int>(removable.size()) - 1);
        int seed_task = removable[dist(rng_)];

        std::vector<std::pair<double, int>> scored;
        for (int task_id : removable) {
            if (task_id == seed_task) {
                continue;
            }
            scored.push_back({relatedness(seed_task, task_id), task_id});
        }
        std::sort(scored.begin(), scored.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });

        std::vector<int> removed{seed_task};
        for (const auto& [score, task_id] : scored) {
            (void)score;
            if (static_cast<int>(removed.size()) >= removal_count_) {
                break;
            }
            removed.push_back(task_id);
        }
        for (int task_id : removed) {
            remove_task(task_id);
        }
        return removed;
    }

    double relatedness(int a, int b) const {
        const Task& ta = tasks_[a];
        const Task& tb = tasks_[b];
        double spatial = estimate_distance(ta.delivery, tb.delivery) +
                         estimate_distance(ta.pickup, tb.pickup);
        auto ita = estimated_times_.find(a);
        auto itb = estimated_times_.find(b);
        double temporal = 0.0;
        if (ita != estimated_times_.end() && itb != estimated_times_.end()) {
            temporal = std::abs(ita->second.first - itb->second.first) +
                       std::abs(ita->second.second - itb->second.second);
        }
        return 9.0 * spatial + 3.0 * temporal;
    }

    int estimate_distance(Position a, Position b) const {
        return map_.shortest_distance(a, b);
    }

    void regret_reinsert(std::vector<int> removed) {
        while (!removed.empty()) {
            struct Option {
                int task = -1;
                int agent = -1;
                int pos = -1;
                double best = INF_COST;
                double regret = -INF_COST;
            };
            Option chosen;
            for (int task_id : removed) {
                std::vector<std::tuple<double, int, int>> options;
                for (int a = 0; a < static_cast<int>(agents_.size()); ++a) {
                    if (static_cast<int>(agents_[a].sequence.size()) >= sequence_cap_) {
                        continue;
                    }
                    int start_pos = agents_[a].locked_task >= 0 ? 1 : 0;
                    for (int pos = start_pos; pos <= static_cast<int>(agents_[a].sequence.size()); ++pos) {
                        auto snap = agents_[a].sequence;
                        agents_[a].sequence.insert(agents_[a].sequence.begin() + pos, task_id);
                        double cost = estimated_total_cost();
                        agents_[a].sequence = snap;
                        options.emplace_back(cost, a, pos);
                    }
                }
                if (options.empty()) {
                    continue;
                }
                std::sort(options.begin(), options.end(),
                          [](const auto& x, const auto& y) { return std::get<0>(x) < std::get<0>(y); });
                double best = std::get<0>(options[0]);
                double second = options.size() >= 2 ? std::get<0>(options[1]) : best;
                double regret = second - best;
                if (regret > chosen.regret) {
                    chosen = {task_id, std::get<1>(options[0]), std::get<2>(options[0]), best, regret};
                }
            }
            if (chosen.task < 0) {
                break;
            }
            agents_[chosen.agent].sequence.insert(agents_[chosen.agent].sequence.begin() + chosen.pos, chosen.task);
            removed.erase(std::remove(removed.begin(), removed.end(), chosen.task), removed.end());
        }
    }

    void remove_task(int task_id) {
        for (Agent& agent : agents_) {
            if (agent.locked_task == task_id) {
                continue;
            }
            agent.sequence.erase(std::remove(agent.sequence.begin(), agent.sequence.end(), task_id),
                                 agent.sequence.end());
        }
    }

    std::vector<std::vector<int>> snapshot_sequences() const {
        std::vector<std::vector<int>> out;
        out.reserve(agents_.size());
        for (const Agent& agent : agents_) {
            out.push_back(agent.sequence);
        }
        return out;
    }

    void restore_sequences(const std::vector<std::vector<int>>& seqs) {
        for (int i = 0; i < static_cast<int>(agents_.size()); ++i) {
            agents_[i].sequence = seqs[i];
        }
    }

    void update_task_assignment_status() {
        for (Task& task : tasks_) {
            if (task.status == TaskStatus::Assigned) {
                task.status = TaskStatus::Available;
                task.assigned_agent = -1;
            }
        }
        for (const Agent& agent : agents_) {
            for (int task_id : agent.sequence) {
                Task& task = tasks_[task_id];
                if (task.status == TaskStatus::Available) {
                    task.status = TaskStatus::Assigned;
                    task.assigned_agent = agent.id;
                }
            }
        }
    }
};

struct PriorityConstraint {
    int high = -1;
    int low = -1;
};

struct Conflict {
    int a = -1;
    int b = -1;
    int t = 0;
    bool edge = false;
};

struct PBSNode {
    std::vector<PriorityConstraint> constraints;
    std::vector<Path> paths;
};

class WPBS {
public:
    WPBS(const GridMap& map, const std::vector<Task>& tasks, int window)
        : map_(map), tasks_(tasks), window_(window) {}

    bool plan(std::vector<Agent>& agents) {
        int n = static_cast<int>(agents.size());
        PBSNode root;
        root.paths.resize(n);
        for (int i = 0; i < n; ++i) {
            root.paths[i] = plan_single(agents[i], goal_sequence(agents[i]), {}, {});
            if (root.paths[i].empty()) {
                return false;
            }
        }

        std::vector<PBSNode> stack;
        stack.push_back(root);
        while (!stack.empty()) {
            PBSNode node = std::move(stack.back());
            stack.pop_back();
            auto conflict = first_conflict(node.paths);
            if (!conflict) {
                for (int i = 0; i < n; ++i) {
                    agents[i].path = node.paths[i];
                    agents[i].path_index = 0;
                }
                return true;
            }
            add_child(node, conflict->a, conflict->b, agents, stack);
            add_child(node, conflict->b, conflict->a, agents, stack);
        }
        return false;
    }

private:
    const GridMap& map_;
    const std::vector<Task>& tasks_;
    int window_;

    std::vector<Position> goal_sequence(const Agent& agent) const {
        std::vector<Position> goals;
        for (int task_id : agent.sequence) {
            const Task& task = tasks_[task_id];
            if (task.status == TaskStatus::Executing || agent.locked_task == task_id) {
                goals.push_back(task.delivery);
            } else {
                goals.push_back(task.pickup);
                goals.push_back(task.delivery);
            }
        }
        goals.push_back(agent.dummy);
        return goals;
    }

    std::optional<Conflict> first_conflict(const std::vector<Path>& paths) const {
        int n = static_cast<int>(paths.size());
        for (int t = 0; t <= window_; ++t) {
            for (int i = 0; i < n; ++i) {
                Position pi = path_pos_at(paths[i], t);
                for (int j = i + 1; j < n; ++j) {
                    Position pj = path_pos_at(paths[j], t);
                    if (pi == pj) {
                        return Conflict{i, j, t, false};
                    }
                    if (t > 0) {
                        Position pi0 = path_pos_at(paths[i], t - 1);
                        Position pj0 = path_pos_at(paths[j], t - 1);
                        if (pi0 == pj && pj0 == pi) {
                            return Conflict{i, j, t, true};
                        }
                    }
                }
            }
        }
        return std::nullopt;
    }

    bool reaches(const std::vector<std::vector<int>>& graph, int src, int dst) const {
        std::queue<int> q;
        std::vector<char> seen(graph.size(), false);
        q.push(src);
        seen[src] = true;
        while (!q.empty()) {
            int u = q.front();
            q.pop();
            for (int v : graph[u]) {
                if (v == dst) {
                    return true;
                }
                if (!seen[v]) {
                    seen[v] = true;
                    q.push(v);
                }
            }
        }
        return false;
    }

    std::vector<std::vector<int>> priority_graph(const std::vector<PriorityConstraint>& constraints,
                                                 int n) const {
        std::vector<std::vector<int>> graph(n);
        for (auto c : constraints) {
            graph[c.high].push_back(c.low);
        }
        return graph;
    }

    void add_child(const PBSNode& node, int high, int low, const std::vector<Agent>& agents,
                   std::vector<PBSNode>& stack) {
        int n = static_cast<int>(agents.size());
        auto graph = priority_graph(node.constraints, n);
        if (reaches(graph, low, high)) {
            return; // cycle
        }

        PBSNode child = node;
        child.constraints.push_back({high, low});
        graph[high].push_back(low);

        std::vector<int> affected;
        std::queue<int> q;
        std::vector<char> seen(n, false);
        q.push(low);
        seen[low] = true;
        while (!q.empty()) {
            int u = q.front();
            q.pop();
            affected.push_back(u);
            for (int v : graph[u]) {
                if (!seen[v]) {
                    seen[v] = true;
                    q.push(v);
                }
            }
        }

        std::sort(affected.begin(), affected.end(), [&](int a, int b) {
            return reaches(graph, a, b);
        });

        for (int agent_id : affected) {
            std::vector<int> higher;
            for (int h = 0; h < n; ++h) {
                if (h != agent_id && reaches(graph, h, agent_id)) {
                    higher.push_back(h);
                }
            }
            Path replanned = plan_single(agents[agent_id], goal_sequence(agents[agent_id]),
                                         child.paths, higher);
            if (replanned.empty()) {
                return;
            }
            child.paths[agent_id] = replanned;
        }
        stack.push_back(std::move(child));
    }

    struct AState {
        Position pos;
        int t = 0;
        int goal_idx = 0;
    };

    struct AStateHash {
        std::size_t operator()(const AState& s) const {
            std::size_t h = static_cast<std::size_t>(s.pos.x);
            h = h * 1'000'003u + static_cast<std::size_t>(s.pos.y);
            h = h * 1'000'003u + static_cast<std::size_t>(s.t);
            h = h * 1'000'003u + static_cast<std::size_t>(s.goal_idx);
            return h;
        }
    };

    struct AStateEq {
        bool operator()(const AState& a, const AState& b) const {
            return a.pos == b.pos && a.t == b.t && a.goal_idx == b.goal_idx;
        }
    };

    int heuristic(Position p, int goal_idx, const std::vector<Position>& goals) const {
        if (goal_idx >= static_cast<int>(goals.size())) {
            return 0;
        }
        int h = manhattan(p, goals[goal_idx]);
        for (int i = goal_idx; i + 1 < static_cast<int>(goals.size()); ++i) {
            h += manhattan(goals[i], goals[i + 1]);
        }
        return h;
    }

    bool violates_higher(Position from, Position to, int t,
                         const std::vector<Path>& paths,
                         const std::vector<int>& higher) const {
        if (t > window_) {
            return false;
        }
        for (int h : higher) {
            Position hp = path_pos_at(paths[h], t);
            if (to == hp) {
                return true;
            }
            if (t > 0) {
                Position hp0 = path_pos_at(paths[h], t - 1);
                if (from == hp && to == hp0) {
                    return true;
                }
            }
        }
        return false;
    }

    Path plan_single(const Agent& agent, const std::vector<Position>& goals,
                     const std::vector<Path>& current_paths,
                     const std::vector<int>& higher) const {
        int target_lb = 0;
        Position cur = agent.pos;
        for (Position g : goals) {
            int segment = map_.shortest_distance(cur, g);
            if (segment >= INF) {
                return {};
            }
            target_lb += segment;
            cur = g;
        }
        int max_t = std::max(window_ + 1, target_lb + window_ + 64);

        struct QueueNode {
            int f = 0;
            int g = 0;
            AState s;
            bool operator<(const QueueNode& other) const {
                if (f != other.f) {
                    return f > other.f;
                }
                return g < other.g;
            }
        };

        AState start{agent.pos, 0, 0};
        if (!goals.empty() && start.pos == goals[0]) {
            start.goal_idx = 1;
        }

        std::priority_queue<QueueNode> open;
        std::unordered_map<AState, int, AStateHash, AStateEq> best;
        std::unordered_map<AState, AState, AStateHash, AStateEq> parent;
        open.push({heuristic(start.pos, start.goal_idx, goals), 0, start});
        best[start] = 0;

        std::optional<AState> goal_state;
        while (!open.empty()) {
            auto cur_node = open.top();
            open.pop();
            AState s = cur_node.s;
            auto bit = best.find(s);
            if (bit != best.end() && bit->second < cur_node.g) {
                continue;
            }
            if (s.goal_idx >= static_cast<int>(goals.size()) && s.t >= window_) {
                goal_state = s;
                break;
            }
            if (s.t >= max_t) {
                continue;
            }
            for (Position np : map_.neighbors_with_wait(s.pos)) {
                int nt = s.t + 1;
                if (violates_higher(s.pos, np, nt, current_paths, higher)) {
                    continue;
                }
                int ngidx = s.goal_idx;
                while (ngidx < static_cast<int>(goals.size()) && np == goals[ngidx]) {
                    ++ngidx;
                }
                AState ns{np, nt, ngidx};
                int ng = cur_node.g + 1;
                auto it = best.find(ns);
                if (it == best.end() || ng < it->second) {
                    best[ns] = ng;
                    parent[ns] = s;
                    int f = ng + heuristic(ns.pos, ns.goal_idx, goals);
                    open.push({f, ng, ns});
                }
            }
        }

        if (!goal_state) {
            return {};
        }
        std::vector<AState> states;
        AState s = *goal_state;
        states.push_back(s);
        while (!(s.pos == start.pos && s.t == start.t && s.goal_idx == start.goal_idx)) {
            s = parent[s];
            states.push_back(s);
        }
        std::reverse(states.begin(), states.end());

        Path path;
        path.reserve(states.size());
        for (const AState& st : states) {
            path.push_back({st.pos, st.t});
        }
        return path;
    }
};

struct Config {
    std::string map_path;
    std::string scen_path;
    std::string task_scen_path;
    std::string task_endpoints_path;
    int agents = 20;
    int tasks = 200;
    double lambda = 1.0;
    int seed = 42;
    int window = 10;
    int sequence_cap = 2;
    int removal_count = 2;
    double lns_time = 1.0;
    int max_timesteps = 100000;
    bool task_endpoints_from_scen = false;
    bool task_endpoints_from_map = false;
    bool quiet = false;
};

class Simulator {
public:
    explicit Simulator(Config cfg) : cfg_(std::move(cfg)), rng_(cfg_.seed) {
        map_.load_movingai(cfg_.map_path);
        init_agents();
        if (!cfg_.task_scen_path.empty()) {
            load_preloaded_tasks(cfg_.task_scen_path);
        }
    }

    void run() {
        int steps_since_replan = cfg_.window;
        bool agent_became_free = true;
        auto start_wall = std::chrono::steady_clock::now();

        for (int t = 0; t < cfg_.max_timesteps; ++t) {
            now_ = t;
            bool new_tasks = release_tasks();

            if (new_tasks || agent_became_free || steps_since_replan >= cfg_.window) {
                replan(t);
                steps_since_replan = 0;
                agent_became_free = false;
            }

            bool free_now = move_one_step(t + 1);
            agent_became_free = agent_became_free || free_now;
            ++steps_since_replan;

            if (!cfg_.quiet && t % 100 == 0) {
                std::cerr << "t=" << t << " generated=" << generated_
                          << " completed=" << completed_ << "\r";
            }
            if (completed_ >= cfg_.tasks && static_cast<int>(tasks_.size()) >= cfg_.tasks &&
                all_agents_done()) {
                makespan_ = t + 1;
                break;
            }
        }
        auto end_wall = std::chrono::steady_clock::now();
        wall_seconds_ = std::chrono::duration<double>(end_wall - start_wall).count();
        if (!cfg_.quiet) {
            std::cerr << "\n";
        }
        print_summary();
    }

private:
    Config cfg_;
    GridMap map_;
    std::mt19937 rng_;
    std::vector<Agent> agents_;
    std::vector<Task> tasks_;
    std::vector<Position> task_endpoints_;
    int now_ = 0;
    int completed_ = 0;
    int generated_ = 0;
    int makespan_ = -1;
    int replans_ = 0;
    int wpbs_failures_ = 0;
    double total_assignment_seconds_ = 0.0;
    double total_planning_seconds_ = 0.0;
    double wall_seconds_ = 0.0;
    std::vector<int> service_times_;

    void init_agents() {
        std::vector<Position> starts;
        if (!cfg_.scen_path.empty()) {
            starts = read_scen_starts(cfg_.scen_path);
        }
        if (static_cast<int>(starts.size()) < cfg_.agents) {
            starts = default_start_positions(cfg_.agents);
        }
        agents_.clear();
        for (int i = 0; i < cfg_.agents; ++i) {
            Agent a;
            a.id = i;
            a.start = starts[i];
            a.pos = starts[i];
            a.dummy = starts[i];
            a.path = {{a.pos, 0}};
            agents_.push_back(a);
        }
        init_task_endpoints();
    }

    std::vector<Position> read_scen_starts(const std::string& scen_path) {
        std::ifstream in(scen_path);
        std::vector<Position> starts;
        if (!in) {
            return starts;
        }
        std::string line;
        std::getline(in, line); // version
        std::unordered_set<Position, PositionHash> used;
        while (std::getline(in, line) && static_cast<int>(starts.size()) < cfg_.agents) {
            std::istringstream iss(line);
            std::vector<std::string> fields;
            std::string f;
            while (iss >> f) {
                fields.push_back(f);
            }
            if (fields.size() < 9) {
                continue;
            }
            Position p{std::stoi(fields[4]), std::stoi(fields[5])};
            if (map_.traversable(p) && !used.count(p)) {
                starts.push_back(p);
                used.insert(p);
            }
        }
        return starts;
    }

    void init_task_endpoints() {
        if (!cfg_.task_endpoints_path.empty()) {
            task_endpoints_ = read_xy_positions(cfg_.task_endpoints_path);
        } else if (cfg_.task_endpoints_from_map) {
            task_endpoints_ = map_.cells_with_chars("SG");
        } else if (cfg_.task_endpoints_from_scen) {
            if (cfg_.scen_path.empty()) {
                throw std::runtime_error("--task-endpoints-from-scen requires --scen");
            }
            task_endpoints_ = read_scen_goals(cfg_.scen_path);
        } else {
            task_endpoints_ = map_.free_cells();
            std::cerr << "Warning: no task endpoint source was supplied; sampling task goals from all free cells. "
                         "For paper-style LNS-wPBS experiments, pass --task-endpoints or --task-endpoints-from-scen.\n";
        }

        std::vector<Position> unique;
        std::unordered_set<Position, PositionHash> seen;
        for (Position p : task_endpoints_) {
            if (map_.traversable(p) && !seen.count(p)) {
                seen.insert(p);
                unique.push_back(p);
            }
        }
        task_endpoints_ = std::move(unique);
        if (task_endpoints_.size() < 2) {
            throw std::runtime_error("Need at least two valid task endpoints");
        }
    }

    std::vector<Position> read_xy_positions(const std::string& path) {
        std::ifstream in(path);
        if (!in) {
            throw std::runtime_error("Cannot open task endpoints file: " + path);
        }
        std::vector<Position> out;
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#') {
                continue;
            }
            std::istringstream iss(line);
            int x = 0;
            int y = 0;
            if (iss >> x >> y) {
                out.push_back({x, y});
            }
        }
        return out;
    }

    std::vector<Position> read_scen_goals(const std::string& scen_path) {
        std::ifstream in(scen_path);
        std::vector<Position> goals;
        if (!in) {
            throw std::runtime_error("Cannot open scenario file: " + scen_path);
        }
        std::string line;
        std::getline(in, line); // version
        while (std::getline(in, line)) {
            std::istringstream iss(line);
            std::vector<std::string> fields;
            std::string f;
            while (iss >> f) {
                fields.push_back(f);
            }
            if (fields.size() < 9) {
                continue;
            }
            Position p{std::stoi(fields[6]), std::stoi(fields[7])};
            if (map_.traversable(p)) {
                goals.push_back(p);
            }
        }
        return goals;
    }

    void load_preloaded_tasks(const std::string& scen_path) {
        std::ifstream in(scen_path);
        if (!in) {
            throw std::runtime_error("Cannot open task scenario file: " + scen_path);
        }

        tasks_.clear();
        generated_ = 0;

        std::string line;
        std::getline(in, line);
        bool has_arrival_time = line.find("1.1") != std::string::npos;

        while (std::getline(in, line) && static_cast<int>(tasks_.size()) < cfg_.tasks) {
            if (line.empty() || line[0] == '#') {
                continue;
            }
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }

            std::istringstream iss(line);
            std::vector<std::string> fields;
            std::string f;
            while (iss >> f) {
                fields.push_back(f);
            }
            if (fields.size() < 9) {
                continue;
            }

            Position pickup{std::stoi(fields[4]), std::stoi(fields[5])};
            Position delivery{std::stoi(fields[6]), std::stoi(fields[7])};
            if (!map_.traversable(pickup) || !map_.traversable(delivery) || pickup == delivery) {
                continue;
            }

            double arrival = 0.0;
            if (has_arrival_time && fields.size() >= 10) {
                arrival = std::stod(fields[9]);
            }

            Task task;
            task.id = static_cast<int>(tasks_.size());
            task.pickup = pickup;
            task.delivery = delivery;
            task.release_time = std::max(0, static_cast<int>(std::ceil(arrival)));
            task.status = TaskStatus::Unreleased;
            tasks_.push_back(task);
        }

        if (tasks_.empty()) {
            throw std::runtime_error("Task scenario contains no valid tasks: " + scen_path);
        }
        cfg_.tasks = static_cast<int>(tasks_.size());
    }

    std::vector<Position> random_distinct_positions(int count) {
        auto cells = map_.free_cells();
        std::shuffle(cells.begin(), cells.end(), rng_);
        if (static_cast<int>(cells.size()) < count) {
            throw std::runtime_error("Not enough free cells for agents");
        }
        cells.resize(count);
        return cells;
    }

    std::vector<Position> default_start_positions(int count) {
        auto endpoints = map_.cells_with_chars("E");
        if (static_cast<int>(endpoints.size()) >= count) {
            std::shuffle(endpoints.begin(), endpoints.end(), rng_);
            endpoints.resize(count);
            return endpoints;
        }
        return random_distinct_positions(count);
    }

    bool release_tasks() {
        if (!cfg_.task_scen_path.empty()) {
            bool released = false;
            while (generated_ < static_cast<int>(tasks_.size()) &&
                   tasks_[generated_].release_time <= now_) {
                tasks_[generated_].status = TaskStatus::Available;
                ++generated_;
                released = true;
            }
            return released;
        }

        if (generated_ >= cfg_.tasks) {
            return false;
        }
        std::poisson_distribution<int> poisson(cfg_.lambda);
        int count = poisson(rng_);
        if (now_ == 0 && count == 0) {
            count = std::min(cfg_.tasks, std::max(1, static_cast<int>(std::round(cfg_.lambda))));
        }
        count = std::min(count, cfg_.tasks - generated_);
        if (count <= 0) {
            return false;
        }

        std::uniform_int_distribution<int> dist(0, static_cast<int>(task_endpoints_.size()) - 1);
        for (int i = 0; i < count; ++i) {
            Position pickup = task_endpoints_[dist(rng_)];
            Position delivery = task_endpoints_[dist(rng_)];
            while (delivery == pickup) {
                delivery = task_endpoints_[dist(rng_)];
            }
            Task task;
            task.id = static_cast<int>(tasks_.size());
            task.pickup = pickup;
            task.delivery = delivery;
            task.release_time = now_;
            task.status = TaskStatus::Available;
            tasks_.push_back(task);
            ++generated_;
        }
        return true;
    }

    void replan(int t) {
        ++replans_;
        for (Agent& agent : agents_) {
            std::vector<int> keep;
            if (agent.locked_task >= 0) {
                keep.push_back(agent.locked_task);
            }
            for (int task_id : agent.sequence) {
                if (task_id != agent.locked_task && tasks_[task_id].status == TaskStatus::Assigned) {
                    tasks_[task_id].status = TaskStatus::Available;
                    tasks_[task_id].assigned_agent = -1;
                }
            }
            agent.sequence = keep;
        }

        std::vector<int> candidates;
        for (Task& task : tasks_) {
            if ((task.status == TaskStatus::Available || task.status == TaskStatus::Assigned) &&
                task.release_time <= t) {
                candidates.push_back(task.id);
            }
        }
        auto ta0 = std::chrono::steady_clock::now();
        LNSAssignment lns(map_, agents_, tasks_, t, cfg_.sequence_cap, cfg_.removal_count,
                          cfg_.seed + 7919 * replans_);
        lns.assign(candidates, cfg_.lns_time);
        auto ta1 = std::chrono::steady_clock::now();
        total_assignment_seconds_ += std::chrono::duration<double>(ta1 - ta0).count();
        assign_dummy_endpoints();

        auto pf0 = std::chrono::steady_clock::now();
        WPBS planner(map_, tasks_, cfg_.window);
        bool ok = planner.plan(agents_);
        auto pf1 = std::chrono::steady_clock::now();
        total_planning_seconds_ += std::chrono::duration<double>(pf1 - pf0).count();
        if (!ok) {
            ++wpbs_failures_;
            for (Agent& agent : agents_) {
                agent.path = {{agent.pos, 0}};
                agent.path_index = 0;
            }
        }
    }

    void assign_dummy_endpoints() {
        std::unordered_set<Position, PositionHash> used;
        const auto& cells = task_endpoints_;
        for (Agent& agent : agents_) {
            Position base = agent.pos;
            if (!agent.sequence.empty()) {
                int last_task = agent.sequence.back();
                base = tasks_[last_task].delivery;
            }
            Position best = agent.start;
            int best_d = INF;
            for (Position cell : cells) {
                if (used.count(cell)) {
                    continue;
                }
                int d = map_.shortest_distance(base, cell);
                if (d < best_d) {
                    best_d = d;
                    best = cell;
                }
            }
            agent.dummy = best;
            used.insert(best);
        }
    }

    bool move_one_step(int absolute_time) {
        bool became_free = false;
        for (Agent& agent : agents_) {
            Position old = agent.pos;
            if (agent.path.size() > 1 && agent.path_index + 1 < static_cast<int>(agent.path.size())) {
                ++agent.path_index;
                agent.pos = agent.path[agent.path_index].pos;
            }
            if (agent.pos != old) {
                ++agent.distance_travelled;
            }
        }

        for (Agent& agent : agents_) {
            while (!agent.sequence.empty()) {
                int task_id = agent.sequence.front();
                Task& task = tasks_[task_id];
                if (task.status == TaskStatus::Assigned && agent.pos == task.pickup &&
                    absolute_time >= task.release_time) {
                    task.status = TaskStatus::Executing;
                    task.start_time = absolute_time;
                    agent.locked_task = task_id;
                    continue;
                }
                if (task.status == TaskStatus::Executing && agent.pos == task.delivery) {
                    task.status = TaskStatus::Completed;
                    task.completion_time = absolute_time;
                    task.assigned_agent = agent.id;
                    service_times_.push_back(task.completion_time - task.release_time);
                    ++completed_;
                    agent.sequence.erase(agent.sequence.begin());
                    if (agent.locked_task == task_id) {
                        agent.locked_task = -1;
                    }
                    became_free = true;
                    continue;
                }
                break;
            }
        }
        return became_free;
    }

    bool all_agents_done() const {
        for (const Agent& agent : agents_) {
            if (!agent.sequence.empty() || agent.locked_task >= 0) {
                return false;
            }
        }
        for (const Task& task : tasks_) {
            if (task.status != TaskStatus::Completed) {
                return false;
            }
        }
        return true;
    }

    void print_summary() const {
        double avg_service = 0.0;
        if (!service_times_.empty()) {
            avg_service = std::accumulate(service_times_.begin(), service_times_.end(), 0.0) /
                          static_cast<double>(service_times_.size());
        }
        double total_dist = 0.0;
        for (const Agent& agent : agents_) {
            total_dist += agent.distance_travelled;
        }
        double avg_path_per_task = completed_ > 0 ? total_dist / completed_ : 0.0;
        double avg_rt_ms = makespan_ > 0 ? (wall_seconds_ * 1000.0 / makespan_) : 0.0;

        std::cout << std::fixed << std::setprecision(3);
        std::cout << "algorithm,agents,tasks,lambda,completed,makespan,avg_service_time,"
                     "avg_path_per_task,replans,wpbs_failures,assignment_s,pathfinding_s,wall_s,avg_runtime_ms\n";
        std::cout << "LNS-wPBS," << cfg_.agents << ',' << cfg_.tasks << ',' << cfg_.lambda << ','
                  << completed_ << ',' << makespan_ << ',' << avg_service << ','
                  << avg_path_per_task << ',' << replans_ << ',' << wpbs_failures_ << ','
                  << total_assignment_seconds_ << ',' << total_planning_seconds_ << ','
                  << wall_seconds_ << ',' << avg_rt_ms << "\n";
    }
};

void usage(const char* exe) {
    std::cerr << "Usage: " << exe << " --map file.map [options]\n"
              << "Options:\n"
              << "  --scen file.scen\n"
              << "  --task-scen file.scen  read pickup/delivery and optional arrival times from MovingAI scenario\n"
              << "  --task-endpoints file.txt  x y task endpoint coordinates, one pair per line\n"
              << "  --task-endpoints-from-map  use S/G cells in the map as task endpoint pool\n"
              << "  --task-endpoints-from-scen use MovingAI scenario goal cells as task endpoint pool\n"
              << "  --agents N          default 20\n"
              << "  --tasks N           default 200\n"
              << "  --lambda X          default 1.0\n"
              << "  --seed N            default 42\n"
              << "  --window N          default 10\n"
              << "  --seq-cap N         default 2\n"
              << "  --lns-time X        default 1.0 seconds\n"
              << "  --max-timesteps N   default 100000\n"
              << "  --quiet\n";
}

Config parse_args(int argc, char** argv) {
    Config cfg;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto need_value = [&](const std::string& name) -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error("Missing value for " + name);
            }
            return argv[++i];
        };
        if (arg == "--map") {
            cfg.map_path = need_value(arg);
        } else if (arg == "--scen") {
            cfg.scen_path = need_value(arg);
        } else if (arg == "--task-scen") {
            cfg.task_scen_path = need_value(arg);
        } else if (arg == "--task-endpoints") {
            cfg.task_endpoints_path = need_value(arg);
        } else if (arg == "--task-endpoints-from-map") {
            cfg.task_endpoints_from_map = true;
        } else if (arg == "--task-endpoints-from-scen") {
            cfg.task_endpoints_from_scen = true;
        } else if (arg == "--agents") {
            cfg.agents = std::stoi(need_value(arg));
        } else if (arg == "--tasks") {
            cfg.tasks = std::stoi(need_value(arg));
        } else if (arg == "--lambda") {
            cfg.lambda = std::stod(need_value(arg));
        } else if (arg == "--seed") {
            cfg.seed = std::stoi(need_value(arg));
        } else if (arg == "--window") {
            cfg.window = std::stoi(need_value(arg));
        } else if (arg == "--seq-cap") {
            cfg.sequence_cap = std::stoi(need_value(arg));
        } else if (arg == "--lns-time") {
            cfg.lns_time = std::stod(need_value(arg));
        } else if (arg == "--max-timesteps") {
            cfg.max_timesteps = std::stoi(need_value(arg));
        } else if (arg == "--quiet") {
            cfg.quiet = true;
        } else if (arg == "--help" || arg == "-h") {
            usage(argv[0]);
            std::exit(0);
        } else {
            throw std::runtime_error("Unknown argument: " + arg);
        }
    }
    if (cfg.map_path.empty()) {
        throw std::runtime_error("--map is required");
    }
    if (cfg.sequence_cap < 1) {
        throw std::runtime_error("--seq-cap must be positive");
    }
    if (cfg.window < 1) {
        throw std::runtime_error("--window must be positive");
    }
    return cfg;
}

} // namespace lns_wpbs

int main(int argc, char** argv) {
    try {
        auto cfg = lns_wpbs::parse_args(argc, argv);
        lns_wpbs::Simulator sim(cfg);
        sim.run();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        lns_wpbs::usage(argv[0]);
        return 1;
    }
}
