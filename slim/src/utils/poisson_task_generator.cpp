
#include "utils/poisson_task_generator.hpp"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <limits>

namespace lns_mapf {

PoissonTaskGenerator::PoissonTaskGenerator(int num_tasks, double lambda_rate, int random_seed)
    : num_tasks_(num_tasks), lambda_rate_(lambda_rate), random_seed_(random_seed), rng_(random_seed) {
}

std::vector<double> PoissonTaskGenerator::generate_arrival_times() {
    arrival_times_.clear();
    arrival_times_.reserve(num_tasks_);

    std::exponential_distribution<double> exp_dist(lambda_rate_);

    double cumulative_time = 0.0;
    for (int i = 0; i < num_tasks_; ++i) {
        double interval = exp_dist(rng_);
        cumulative_time += interval;
        arrival_times_.push_back(cumulative_time);
    }

    return arrival_times_;
}

double PoissonTaskGenerator::get_arrival_time(int index) const {
    if (index < 0 || index >= static_cast<int>(arrival_times_.size())) {
        return -1.0;
    }
    return arrival_times_[index];
}

double PoissonTaskGenerator::get_total_duration() const {
    if (arrival_times_.empty()) {
        return 0.0;
    }
    return arrival_times_.back();
}

PoissonTaskGenerator::Statistics PoissonTaskGenerator::get_statistics() const {
    Statistics stats{0.0, 0.0, 0.0, 0.0};

    if (arrival_times_.size() < 2) {
        return stats;
    }

    std::vector<double> intervals;
    intervals.reserve(arrival_times_.size() - 1);
    for (size_t i = 1; i < arrival_times_.size(); ++i) {
        intervals.push_back(arrival_times_[i] - arrival_times_[i - 1]);
    }

    stats.avg_interval = std::accumulate(intervals.begin(), intervals.end(), 0.0) / intervals.size();
    stats.min_interval = *std::min_element(intervals.begin(), intervals.end());
    stats.max_interval = *std::max_element(intervals.begin(), intervals.end());
    stats.total_duration = get_total_duration();

    return stats;
}

} // namespace lns_mapf
