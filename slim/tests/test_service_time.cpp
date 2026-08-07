#include "metrics/service_time.hpp"

#include <cassert>

int main() {
    constexpr int release_time = 10;
    constexpr int assignment_time = 15;
    constexpr int completion_time = 30;

    const int service_time =
        lns_mapf::service_time_from_release(release_time, completion_time);

    assert(service_time == 20);
    assert(service_time != completion_time - assignment_time);
    assert(lns_mapf::service_time_from_release(12, 10) == 0);
    return 0;
}
