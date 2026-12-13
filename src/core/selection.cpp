#include "selection.hpp"
#include <map>

namespace pathrefine {
namespace {
StoredPoint interpolate(StoredPoint a,StoredPoint b,double t) {
    if (t<=1e-9) { return a; }
    if (t>=1-1e-9) { return b; }
    const float weight=static_cast<float>(t);
    return {a.x+(b.x-a.x)*weight,a.y+(b.y-a.y)*weight,a.z+(b.z-a.z)*weight};
}

bool near(StoredPoint a,StoredPoint b) {
    const float x=a.x-b.x,y=a.y-b.y,z=a.z-b.z;
    return std::sqrt(x*x+y*y+z*z)<=1e-7;
}

std::vector<std::pair<double,double>> keep_intervals(std::vector<std::pair<double,double>> removed) {
    for (auto& [a,b] : removed) { const double low=std::max(0.,std::min(a,b)); b=std::min(1.,std::max(a,b)); a=low; }
    std::sort(removed.begin(),removed.end());
    std::vector<std::pair<double,double>> keep;
    double cursor=0;
    for (const auto [a,b] : removed) {
        if (b-a<=1e-9) { continue; }
        if (a>cursor+1e-9) { keep.push_back({cursor,a}); }
        cursor=std::max(cursor,b);
    }
    if (cursor<1-1e-9) { keep.push_back({cursor,1}); }
    return keep;
}
} // namespace

void PathSelection::append(const PathSelection& other) {
    highlights.insert(highlights.end(),other.highlights.begin(),other.highlights.end());
    intervals.insert(intervals.end(),other.intervals.begin(),other.intervals.end());
}

PathSelection select_lasso(const Toolpath& path,const std::vector<std::vector<QPointF>>& projected,const QList<QPointF>& polygon) {
    PathSelection selection;
    if (polygon.size()<3) { return selection; }
    for (const auto& p : polygon) {
        if (!std::isfinite(p.x()) || !std::isfinite(p.y())) { return selection; }
    }
    const auto contains=[&](QPointF p) {
        bool inside=false;
        for (qsizetype i=0,j=polygon.size()-1; i<polygon.size(); j=i++) {
            const auto a=polygon[i],b=polygon[j];
            if ((a.y()>p.y())!=(b.y()>p.y()) && p.x()<(b.x()-a.x())*(p.y()-a.y())/(b.y()-a.y())+a.x()) { inside=!inside; }
        }
        return inside;
    };
    const auto cross=[](QPointF a,QPointF b) { return a.x()*b.y()-a.y()*b.x(); };
    for (std::size_t s=0; s<std::min(path.segments.size(),projected.size()); ++s) {
        const auto& points=path.segments[s].points;
        if (points.size()!=projected[s].size()) { continue; }
        for (std::size_t i=1; i<points.size(); ++i) {
            const auto a=projected[s][i-1],b=projected[s][i],d=b-a;
            if (!std::isfinite(a.x()) || !std::isfinite(a.y()) || !std::isfinite(b.x()) || !std::isfinite(b.y())) { continue; }
            std::vector<double> cuts{0,1};
            for (qsizetype j=0; j<polygon.size(); ++j) {
                const auto c=polygon[j],e=polygon[(j+1)%polygon.size()]-c;
                const double denominator=cross(d,e);
                if (std::abs(denominator)<=1e-12) { continue; }
                const double t=cross(c-a,e)/denominator,u=cross(c-a,d)/denominator;
                if (t>0 && t<1 && u>=0 && u<=1) { cuts.push_back(t); }
            }
            std::sort(cuts.begin(),cuts.end());
            for (std::size_t j=1; j<cuts.size(); ++j) {
                const double low=cuts[j-1],high=cuts[j];
                if (high-low<=1e-9 || !contains(a+d*((low+high)*.5))) { continue; }
                const auto first=interpolate(points[i-1],points[i],low),last=interpolate(points[i-1],points[i],high);
                if (norm(last.precise()-first.precise())<=1e-9) { continue; }
                selection.highlights.push_back({first,last});
                selection.intervals.push_back({s,i-1,low,high});
            }
        }
    }
    return selection;
}

PathSelection select_around_hit(const Toolpath& path,std::size_t segment,std::size_t edge,double fraction,double radius) {
    const auto& points=path.segments[segment].points;
    std::vector<double> arc(points.size());
    for (std::size_t i=1; i<points.size(); ++i) {
        arc[i]=arc[i-1]+norm(points[i].precise()-points[i-1].precise());
    }
    const double center=arc[edge]+fraction*(arc[edge+1]-arc[edge]);
    const double begin=center-radius,end=center+radius,total=arc.back();
    PathSelection selection;
    auto add_span=[&](double low,double high) {
        for (std::size_t i=1; i<arc.size(); ++i) {
            const double a=std::max(low,arc[i-1]),b=std::min(high,arc[i]);
            if (a>=b) { continue; }
            const double length=arc[i]-arc[i-1];
            const double t0=(a-arc[i-1])/length,t1=(b-arc[i-1])/length;
            selection.intervals.push_back({segment,i-1,t0,t1});
            selection.highlights.push_back({interpolate(points[i-1],points[i],t0),interpolate(points[i-1],points[i],t1)});
        }
    };
    if (near(points.front(),points.back())) {
        if (total<=2*radius) { add_span(0,total); return selection; }
        if (begin<0) { add_span(total+begin,total); }
        if (end>total) { add_span(0,end-total); }
    }
    add_span(begin,end);
    return selection;
}

static auto group_intervals(const std::vector<SelectedInterval>& intervals) {
    std::map<std::pair<std::size_t,std::size_t>,std::vector<std::pair<double,double>>> removals;
    for (const auto& interval : intervals) {
        if (std::isfinite(interval.t0) && std::isfinite(interval.t1)) {
            removals[{interval.segment_index,interval.edge_index}].push_back({interval.t0,interval.t1});
        }
    }
    return removals;
}

PathSelection invert_selection(const Toolpath& path,const std::vector<SelectedInterval>& intervals) {
    auto selected=group_intervals(intervals);
    PathSelection inverse;
    for (std::size_t s=0; s<path.segments.size(); ++s) {
        const auto& points=path.segments[s].points;
        for (std::size_t i=1; i<points.size(); ++i) {
            auto edge=selected.extract({s,i-1});
            const auto add=[&](double low,double high) {
                const auto a=interpolate(points[i-1],points[i],low),b=interpolate(points[i-1],points[i],high);
                if (near(a,b)) { return; }
                inverse.highlights.push_back({a,b});
                inverse.intervals.push_back({s,i-1,low,high});
            };
            if (edge.empty()) { add(0,1); }
            else {
                for (const auto [low,high] : keep_intervals(std::move(edge.mapped()))) { add(low,high); }
            }
        }
    }
    return inverse;
}

Toolpath delete_selection(const Toolpath& path,const std::vector<SelectedInterval>& intervals) {
    if (intervals.empty()) { return path; }
    auto removals=group_intervals(intervals);
    Toolpath result=path;
    result.segments.clear();
    for (std::size_t s=0; s<path.segments.size(); ++s) {
        const auto& source=path.segments[s];
        StoredPoints current;
        SplineRanges curves;
        std::size_t curve_index=0;
        auto finish=[&]() {
            if (current.size()>=2) { result.segments.push_back({std::move(current),source.metadata,std::move(curves)}); }
            current.clear(); curves.clear();
        };
        for (std::size_t i=1; i<source.points.size(); ++i) {
            while (curve_index<source.curves.size() && source.curves[curve_index].end<=i-1) { ++curve_index; }
            const auto* curve=curve_index<source.curves.size() && source.curves[curve_index].begin<=i-1 ?
                &source.curves[curve_index] : nullptr;
            const auto kept=keep_intervals(removals[{s,i-1}]);
            if (kept.empty()) { finish(); continue; }
            for (const auto [t0,t1] : kept) {
                const auto point_at=[&](double t) {
                    if (curve && t>0 && t<1) {
                        return store_point(curve->geometry->origin+curve->geometry->curve.evaluate(curve->parameter(i-1+t)));
                    }
                    return interpolate(source.points[i-1],source.points[i],t);
                };
                const auto a=point_at(t0),b=point_at(t1);
                if (near(a,b)) { continue; }
                if (current.empty()) { current={a,b}; }
                else if (near(current.back(),a)) { if (near(current.back(),b)) { continue; } current.push_back(b); }
                else { finish(); current={a,b}; }
                if (curve) {
                    const double begin=double(current.size()-2);
                    curves.push_back({begin,begin+1,curve->id,curve->geometry,
                        curve->sample_begin+(i-1+t0-curve->begin)*curve->sample_scale,(t1-t0)*curve->sample_scale});
                }
            }
        }
        finish();
    }
    rebuild_rapids(result);
    return result;
}
} // namespace pathrefine
