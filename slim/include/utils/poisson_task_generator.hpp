
#ifndef LNS_MAPF_POISSON_TASK_GENERATOR_HPP
#define LNS_MAPF_POISSON_TASK_GENERATOR_HPP

#include <vector>
#include <random>

namespace lns_mapf {

class PoissonTaskGenerator {
public:
    PoissonTaskGenerator(int num_tasks, double lambda_rate, int random_seed = 42);

    std::vector<double> generate_arrival_times();

    double get_arrival_time(int index) const;

    int get_num_tasks() const { return num_tasks_; }

    double get_lambda_rate() const { return lambda_rate_; }

    double get_total_duration() const;

    struct Statistics {
        double avg_interval;
        double min_interval;
        double max_interval;
        double total_duration;
    };
    Statistics get_statistics() const;

private:
    int num_tasks_;
    double lambda_rate_;
    int random_seed_;
    std::vector<double> arrival_times_;
    std::mt19937 rng_;
};

} // namespace lns_mapf

#endif // LNS_MAPF_POISSON_TASK_GENERATOR_HPP
