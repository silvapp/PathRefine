#pragma once

#include "toolpath.hpp"
#include <QPointF>
#include <QList>

namespace pathrefine {

struct SelectedInterval {
    std::size_t segment_index = 0,edge_index = 0;
    double t0 = 0,t1 = 1;
};

struct PathSelection {
    std::vector<StoredPoints> highlights;
    std::vector<SelectedInterval> intervals;
    void append(const PathSelection& other);
    bool empty() const { return intervals.empty(); }
};

PathSelection select_lasso(const Toolpath& path,const std::vector<std::vector<QPointF>>& projected,const QList<QPointF>& polygon);
Toolpath delete_selection(const Toolpath& path,const std::vector<SelectedInterval>& intervals);
PathSelection invert_selection(const Toolpath& path,const std::vector<SelectedInterval>& intervals);
PathSelection select_around_hit(const Toolpath& path,std::size_t segment,std::size_t edge,double fraction,double radius);

} // namespace pathrefine
