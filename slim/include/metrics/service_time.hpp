#pragma once

#include <algorithm>

namespace lns_mapf {

inline int service_time_from_release(int release_time, int completion_time) {
    return std::max(0, completion_time - release_time);
}

}  // namespace lns_mapf
