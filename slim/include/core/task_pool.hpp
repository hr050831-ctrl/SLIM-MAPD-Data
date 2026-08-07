
#pragma once

#include "task.hpp"
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <mutex>
#include <algorithm>

namespace lns_mapf {

class TaskPool {
public:
    TaskPool() = default;

    void add_task(TaskPtr task) {
        std::lock_guard<std::mutex> lock(mutex_);
        all_tasks_[task->task_id] = task;
        if (task_set_.find(task->task_id) == task_set_.end()) {
            tasks_.push_back(task);
            task_set_.insert(task->task_id);
        }
    }

    void remove_task(TaskPtr task) {
        std::lock_guard<std::mutex> lock(mutex_);
        remove_task_internal(task);
    }

    void remove_task_by_id(int task_id) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = std::find_if(tasks_.begin(), tasks_.end(),
            [task_id](const TaskPtr& t) { return t->task_id == task_id; });
        if (it != tasks_.end()) {
            tasks_.erase(it);
            task_set_.erase(task_id);
        }
    }

    std::vector<TaskPtr> get_all_tasks() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return tasks_;
    }

    size_t get_task_count() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return tasks_.size();
    }

    size_t size() const {
        return get_task_count();
    }

    bool is_empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return tasks_.empty();
    }

    TaskPtr get_task_by_id(int task_id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& task : tasks_) {
            if (task->task_id == task_id) {
                return task;
            }
        }
        return nullptr;
    }

    TaskPtr restore_task(int task_id) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = all_tasks_.find(task_id);
        if (it != all_tasks_.end()) {
            if (task_set_.find(task_id) == task_set_.end()) {
                tasks_.push_back(it->second);
                task_set_.insert(task_id);
            }
            return it->second;
        }
        return nullptr;
    }

    void register_task(TaskPtr task) {
        std::lock_guard<std::mutex> lock(mutex_);
        all_tasks_[task->task_id] = task;
    }

    bool contains(int task_id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return task_set_.find(task_id) != task_set_.end();
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        tasks_.clear();
        task_set_.clear();
    }

    std::unordered_map<int, TaskPtr> get_all_registered_tasks() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return all_tasks_;
    }

private:
    mutable std::mutex mutex_;
    std::vector<TaskPtr> tasks_;
    std::unordered_set<int> task_set_;
    std::unordered_map<int, TaskPtr> all_tasks_;

    void remove_task_internal(TaskPtr task) {
        auto it = std::find(tasks_.begin(), tasks_.end(), task);
        if (it != tasks_.end()) {
            tasks_.erase(it);
            task_set_.erase(task->task_id);
        }
    }
};

using TaskPoolPtr = std::shared_ptr<TaskPool>;

}  // namespace lns_mapf
