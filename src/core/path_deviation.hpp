#pragma once

#include "toolpath.hpp"
#include <functional>

namespace pathrefine {

inline constexpr double min_deviation_scale_mm = 0.001;

struct DeviationSample {
    Point position;
    double distance;
};
using DeviationProfile = std::vector<std::vector<DeviationSample>>;

DeviationProfile sample_path_deviation(const std::vector<Segment>& current,const Toolpath& imported,
    const std::function<bool()>& canceled = {});

} // namespace pathrefine
