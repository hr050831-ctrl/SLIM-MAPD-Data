
#pragma once

#include <vector>
#include <limits>
#include <algorithm>

namespace lns_mapf {

class HungarianSolver {
public:
    static constexpr double INF = std::numeric_limits<double>::max() / 2;

    static std::vector<int> solve(const std::vector<std::vector<double>>& cost_matrix) {
        if (cost_matrix.empty()) return {};

        int n = static_cast<int>(cost_matrix.size());
        int m = static_cast<int>(cost_matrix[0].size());

        int size = std::max(n, m);
        std::vector<std::vector<double>> cost(size, std::vector<double>(size, 0.0));

        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < m; ++j) {
                cost[i][j] = cost_matrix[i][j];
            }
        }

        std::vector<double> u(size + 1, 0), v(size + 1, 0);
        std::vector<int> p(size + 1, 0), way(size + 1, 0);

        for (int i = 1; i <= size; ++i) {
            p[0] = i;
            int j0 = 0;
            std::vector<double> minv(size + 1, INF);
            std::vector<bool> used(size + 1, false);

            do {
                used[j0] = true;
                int i0 = p[j0], j1 = 0;
                double delta = INF;

                for (int j = 1; j <= size; ++j) {
                    if (!used[j]) {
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
                }

                for (int j = 0; j <= size; ++j) {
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
            } while (j0);
        }

        std::vector<int> assignment(n, -1);
        for (int j = 1; j <= size; ++j) {
            if (p[j] > 0 && p[j] <= n && j <= m) {
                assignment[p[j] - 1] = j - 1;
            }
        }

        return assignment;
    }

    static double calculate_total_cost(
        const std::vector<std::vector<double>>& cost_matrix,
        const std::vector<int>& assignment) {

        double total = 0.0;
        for (size_t i = 0; i < assignment.size(); ++i) {
            if (assignment[i] >= 0 && assignment[i] < static_cast<int>(cost_matrix[i].size())) {
                total += cost_matrix[i][assignment[i]];
            }
        }
        return total;
    }
};

}  // namespace lns_mapf
