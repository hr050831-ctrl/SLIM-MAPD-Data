
#pragma once

#include <chrono>
#include <string>
#include <iostream>
#include <iomanip>

namespace lns_mapf {

class Timer {
public:
    using Clock = std::chrono::high_resolution_clock;
    using TimePoint = Clock::time_point;
    using Duration = std::chrono::duration<double>;

    Timer() : start_time_(Clock::now()), running_(true) {}

    void reset() {
        start_time_ = Clock::now();
        running_ = true;
    }

    void stop() {
        if (running_) {
            end_time_ = Clock::now();
            running_ = false;
        }
    }

    double elapsed() const {
        TimePoint end = running_ ? Clock::now() : end_time_;
        return Duration(end - start_time_).count();
    }

    double elapsed_ms() const {
        return elapsed() * 1000.0;
    }

    std::string format() const {
        double secs = elapsed();
        if (secs < 1.0) {
            return std::to_string(static_cast<int>(secs * 1000)) + "ms";
        } else if (secs < 60.0) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2) << secs << "s";
            return oss.str();
        } else {
            int mins = static_cast<int>(secs / 60);
            double remaining_secs = secs - mins * 60;
            std::ostringstream oss;
            oss << mins << "m " << std::fixed << std::setprecision(1) << remaining_secs << "s";
            return oss.str();
        }
    }

private:
    TimePoint start_time_;
    TimePoint end_time_;
    bool running_;
};

class ScopedTimer {
public:
    explicit ScopedTimer(const std::string& name, bool print_on_destruct = true)
        : name_(name), print_(print_on_destruct) {}

    ~ScopedTimer() {
        if (print_) {
            std::cout << "[" << name_ << "] " << timer_.format() << std::endl;
        }
    }

    double elapsed() const { return timer_.elapsed(); }

private:
    std::string name_;
    Timer timer_;
    bool print_;
};

}  // namespace lns_mapf
