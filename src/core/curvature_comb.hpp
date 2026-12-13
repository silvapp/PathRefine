#pragma once

#include "toolpath.hpp"
#include <functional>

namespace pathrefine {

struct CombSample { Point position, curvature; };
using CurvatureComb = std::vector<std::vector<CombSample>>;
CurvatureComb calculate_curvature_comb(const std::vector<Segment>& segments, double spacing,
                                       const std::vector<CornerIndices>& corner_indices = {},
                                       const std::function<bool()>& canceled = {});
}
