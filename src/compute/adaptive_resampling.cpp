#include "filters.hpp"
#include "polyline.hpp"
#include <limits>

namespace pathrefine {
namespace {

double length(Point p) { return std::hypot(p.x,p.y,p.z); }

std::size_t nearest_vertex(const std::vector<double>& arc, std::size_t first, std::size_t end, double target) {
    auto vertex=std::size_t(std::lower_bound(arc.begin()+first,arc.begin()+end,target)-arc.begin());
    if (vertex==end || (vertex>first && target-arc[vertex-1]<arc[vertex]-target)) { --vertex; }
    return vertex;
}

struct Samples {
    Points points;
    std::vector<double> positions;
};

struct Certification {
    bool global_fits;
    Samples repaired;
};

// A zero repair limit checks only the global proposal. Otherwise retain a
// local repair only if it can beat the best certified point count so far.
Certification certify(const Points& source, const std::vector<double>& arc, const Samples& proposal,
    double tolerance, std::size_t repair_limit=0) {
    const auto& [candidate,positions]=proposal;
    struct Span { Point a,b; double start,end; std::size_t first,past; };
    std::vector<Span> pending;
    Samples repaired;
    std::size_t minimum_size=candidate.size();
    const auto split=[&](const Span& span) {
        if (++minimum_size>=repair_limit || span.first>=span.past) { return false; }
        const double middle=span.start+.5*(span.end-span.start);
        const auto k=nearest_vertex(arc,span.first,span.past,middle);
        pending.push_back({source[k],span.b,arc[k],span.end,k+1,span.past});
        pending.push_back({span.a,source[k],span.start,arc[k],span.first,k});
        return true;
    };

    std::size_t vertex=1;
    for (std::size_t edge=1;edge<candidate.size();++edge) {
        const auto start=positions[edge-1],end=positions[edge];
        while (vertex<source.size() && arc[vertex]<=start) { ++vertex; }
        const auto first=vertex;
        while (vertex<source.size() && arc[vertex]<end) { ++vertex; }
        if (chord_fits(source,first,vertex,candidate[edge-1],candidate[edge],tolerance)) {
            if (!repaired.points.empty()) {
                repaired.points.push_back(candidate[edge]);
                repaired.positions.push_back(end);
            }
            continue;
        }
        if (!split({candidate[edge-1],candidate[edge],start,end,first,vertex})) { return {false,{}}; }
        if (repaired.points.empty()) {
            repaired.points.assign(candidate.begin(),candidate.begin()+edge);
            repaired.positions.assign(positions.begin(),positions.begin()+edge);
        }
        while (!pending.empty()) {
            const auto child=pending.back(); pending.pop_back();
            if (chord_fits(source,child.first,child.past,child.a,child.b,tolerance)) {
                repaired.points.push_back(child.b);
                repaired.positions.push_back(child.end);
            } else if (!split(child)) { return {false,{}}; }
        }
    }
    return {repaired.points.empty(),std::move(repaired)};
}

// A tolerance-scale outline is only a predictor, not the certification source.
// Prefer the greatest deviation within the middle half of each arc range.
// This keeps supports on geometric bends, but avoids peeling off one endpoint
// vertex at a time on long shallow zigzags as unrestricted RDP can do.
std::vector<std::size_t> curvature_outline(const Points& source,
    const std::vector<double>& arc, double tolerance) {
    std::vector<std::size_t> outline{0};
    std::vector<std::pair<std::size_t,std::size_t>> pending{{0,source.size()-1}};
    while (!pending.empty()) {
        const auto [begin,end]=pending.back(); pending.pop_back();
        const double span=arc[end]-arc[begin];
        const double lower=arc[begin]+.25*span,upper=arc[end]-.25*span;
        bool fits=true;
        double greatest=-1;
        std::size_t split=begin;
        for (auto i=begin+1;i<end;++i) {
            if (!fits && arc[i]>upper) { break; }
            const double deviation=point_to_segment_distance_sq(source[i],source[begin],source[end],0);
            if (deviation>tolerance*tolerance) { fits=false; }
            if (arc[i]>=lower && arc[i]<=upper && deviation>greatest) {
                greatest=deviation; split=i;
            }
        }
        if (fits) { outline.push_back(end); continue; }
        if (split==begin) {
            // A long individual source edge may cover the whole middle half.
            const double middle=arc[begin]+.5*span;
            split=nearest_vertex(arc,begin+1,end,middle);
        }
        pending.push_back({split,end});
        pending.push_back({begin,split});
    }
    return outline;
}

Samples resample_span(const Points& source, const AdaptiveOptions& options, bool closed, std::vector<double>& arc) {
    if (source.size()<3) { return {source,{}}; }
    const std::size_t last=source.size()-1;
    arc.resize(source.size(),0);
    for (std::size_t i=1;i<=last;++i) {
        arc[i]=arc[i-1]+length(source[i]-source[i-1]);
        if (!std::isfinite(arc[i]) || arc[i]<=arc[i-1]) {
            throw std::invalid_argument("Adaptive resampling requires representable positive path lengths.");
        }
    }
    double scale=options.tolerance;
    for (const auto& p : source) { scale=std::max({scale,std::abs(p.x),std::abs(p.y),std::abs(p.z)}); }
    const double budget=options.tolerance-64*(std::nextafter(scale,std::numeric_limits<double>::infinity())-scale);
    if (budget<=0) { return {source,{}}; }

    // Estimate curvature at the geometric resolution the caller requested.
    // Neighboring input samples can be arbitrarily close on the same polyline;
    // their finite-difference curvature must not seed artificial density spikes.
    const auto outline=curvature_outline(source,arc,budget);
    std::vector<double> step(source.size(),arc.back());
    const auto propose=[&](std::size_t vertex, std::size_t before, std::size_t after, double span) {
        if (same_point(source[vertex],source[before]) || same_point(source[vertex],source[after])) { return; }
        const double curvature=direction_angle(source[vertex]-source[before],source[after]-source[vertex])/span;
        if (curvature>0) {
            // Predict half the allowed chord error on smooth curves. The
            // reserve reduces polygonal turning without a separate angle limit;
            // certification below still uses the full user tolerance.
            step[vertex]=std::min(arc.back(),std::sqrt(4*budget/curvature));
        }
    };
    for (std::size_t i=1;i+1<outline.size();++i) {
        propose(outline[i],outline[i-1],outline[i+1],.5*(arc[outline[i+1]]-arc[outline[i-1]]));
    }
    if (outline.size()>2) {
        const auto first=outline[1],before_last=outline[outline.size()-2];
        if (closed) {
            propose(0,before_last,first,.5*(arc.back()-arc[before_last]+arc[first]));
            step[last]=step[0];
        } else { step[0]=step[first]; step[last]=step[before_last]; }
    }
    for (std::size_t k=1;k<outline.size();++k) {
        const auto begin=outline[k-1],end=outline[k];
        for (auto i=begin+1;i<end;++i) {
            const double t=(arc[i]-arc[begin])/(arc[end]-arc[begin]);
            step[i]=step[begin]*(1-t)+step[end]*t;
        }
    }
    const auto grade=[&](double growth) {
        const auto sweep=[&] {
            for (std::size_t i=1;i<=last;++i) { step[i]=std::min(step[i],step[i-1]+growth*(arc[i]-arc[i-1])); }
            for (std::size_t i=last;i>0;--i) { step[i-1]=std::min(step[i-1],step[i]+growth*(arc[i]-arc[i-1])); }
        };
        sweep();
        if (closed) { step[0]=step[last]=std::min(step[0],step[last]); sweep(); }
    };
    std::vector<double> mass(source.size(),0);
    const auto measure_density=[&](double multiplier) {
        double previous=.5/step.front();
        double roundoff=0;
        for (std::size_t i=1;i<=last;++i) {
            // A sharp turn cannot be resolved by subdividing its straight input
            // edges. Cap each edge's density at one input interval, including
            // during refinement, instead of requesting microscopic segments.
            const double current=.5/step[i];
            const double density=(arc[i]-arc[i-1])*(previous+current)*multiplier;
            previous=current;
            const double increment=std::min(1.,density)-roundoff;
            mass[i]=mass[i-1]+increment;
            roundoff=(mass[i]-mass[i-1])-increment;
        }
        return std::max(closed ? 3. : 1.,std::ceil(mass.back()));
    };

    const auto sample=[&](std::size_t count) {
        Samples candidate{{source.front()},{0}};
        candidate.points.reserve(count+1); candidate.positions.reserve(count+1);
        std::size_t edge=1;
        for (std::size_t i=1;i<count;++i) {
            const double target=mass.back()*(double(i)/count);
            while (edge<last && mass[edge]<target) { ++edge; }
            const double t=clamp((target-mass[edge-1])/(mass[edge]-mass[edge-1]),0.,1.);
            candidate.points.push_back(source[edge-1]+(source[edge]-source[edge-1])*t);
            candidate.positions.push_back(arc[edge-1]+(arc[edge]-arc[edge-1])*t);
        }
        candidate.points.push_back(source.back()); candidate.positions.push_back(arc.back());
        return candidate;
    };

    // Use the local curvature profile to budget chords. Try redistributing
    // that budget more evenly before refining around any unresolved bends.
    grade(.10);
    const double initial_count=measure_density(1.);
    if (initial_count>=double(last)) { return {source,{}}; }
    {
        auto local_step=step;
        grade(.02);
        measure_density(1.);
        auto smooth=sample(static_cast<std::size_t>(initial_count));
        if (certify(source,arc,smooth,budget).global_fits) { return smooth; }
        step.swap(local_step);
    }

    Samples best;
    std::size_t last_failed_count=0;
    for (int attempt=0;attempt<8;++attempt) {
        const double count=measure_density(double(1u<<attempt));
        if (!std::isfinite(count) || count>=double(last)) { break; }
        const auto intervals=static_cast<std::size_t>(count);
        auto candidate=sample(intervals);
        auto certificate=certify(source,arc,candidate,budget,
                                 best.points.empty() ? source.size() : best.points.size());
        if (certificate.global_fits) {
            // Doubling finds a valid upper bound, not necessarily a useful
            // final density. Check intermediate interval counts to avoid an
            // almost twofold jump for a marginally failed first proposal.
            // Acceptance is not assumed monotone: every retained trial passes
            // all certificates, and this is not a minimum-count guarantee.
            auto lower=last_failed_count,upper=intervals;
            while (lower>0 && upper-lower>1) {
                const auto middle=lower+(upper-lower)/2;
                auto trial=sample(middle);
                if (certify(source,arc,trial,budget).global_fits) { upper=middle; candidate=std::move(trial); }
                else { lower=middle; }
            }
            if (!best.points.empty() && best.points.size()<candidate.points.size()) { return best; }
            return candidate;
        }
        last_failed_count=intervals;
        if (!certificate.repaired.points.empty()) { best=std::move(certificate.repaired); }
        // Compare local repairs across density proposals rather than accepting
        // a dense global result solely because it needs no repair.
    }
    if (best.points.empty()) { return {source,{}}; }
    return best;
}

// Ranges are in traversal order, including repeated visits to the same XYZ.
// Collapse zero-length edges before resampling without moving a boundary to
// another occurrence of its position.
void compact_range_indices(SplineRanges& ranges, const Points& source) {
    std::size_t original=0, compacted=0;
    const auto compact=[&](double index) {
        const auto vertex=static_cast<std::size_t>(index);
        while (original<vertex) {
            if (!same_point(source[original],source[original+1])) { ++compacted; }
            ++original;
        }
        const double fraction=index-double(vertex);
        if (fraction>0 && !same_point(source[vertex],source[vertex+1])) { return double(compacted)+fraction; }
        return double(compacted);
    };
    for (auto& range : ranges) {
        range.begin=compact(range.begin);
        range.end=compact(range.end);
    }
}

double output_index(double input, const std::vector<double>& arc, const std::vector<double>& positions) {
    if (arc.empty()) { return input; } // A two-vertex span is returned verbatim.
    const auto vertex=static_cast<std::size_t>(input);
    const double fraction=input-double(vertex);
    const double at=fraction==0 ? arc[vertex] : arc[vertex]+fraction*(arc[vertex+1]-arc[vertex]);
    const auto next=std::lower_bound(positions.begin(),positions.end(),at);
    if (next==positions.end()) { return double(positions.size()-1); }
    const double index=double(next-positions.begin());
    if (*next==at || next==positions.begin()) { return index; }
    return index-1+(at-next[-1])/(*next-next[-1]);
}
} // namespace

void validate_options(const AdaptiveOptions& options) {
    if (!std::isfinite(options.tolerance) || options.tolerance<0) {
        throw std::invalid_argument("Path tolerance must be finite and >= 0.");
    }
}

Points adaptive_resample_polyline(Points points, const AdaptiveOptions& options, CornerIndices* protected_corners,
                                  SplineRanges* splines) {
    validate_options(options);
    validate_points(points);
    if (options.tolerance==0 || points.size()<3) { return points; }
    if (std::all_of(points.begin(),points.end(),[&](const Point& p) { return same_point(p,points.front()); })) { return points; }
    SplineRanges ranges;
    if (splines) {
        ranges=*splines;
        compact_range_indices(ranges,points);
    }
    auto corners = remove_consecutive_duplicates(points, protected_corners);
    const bool closed = same_point(points.front(), points.back());
    std::size_t input_offset=0, output_offset=0, next_boundary=0;
    const auto filter_span = [&](const Points& source, bool closed_span) {
        std::vector<double> arc;
        auto output = resample_span(source, options, closed_span, arc);
        if (!ranges.empty() && output.positions.empty()) { output.positions=arc; }
        const auto end=input_offset+source.size()-1;
        while (next_boundary/2<ranges.size()) {
            auto& range=ranges[next_boundary/2];
            double& boundary=next_boundary%2 ? range.end : range.begin;
            if (boundary>double(end)) { break; }
            boundary=double(output_offset)+output_index(boundary-double(input_offset),arc,output.positions);
            ++next_boundary;
        }
        input_offset=end;
        output_offset+=output.points.size()-1;
        return std::move(output.points);
    };
    Points result;
    if (corners.empty() || (corners.size() == 1 && corners.front() == 0)) {
        result = filter_span(points, closed);
    } else {
        CornerIndices original_corners;
        SplineRanges original_ranges;
        if (closed) { original_corners = corners; original_ranges=ranges; }
        result = filter_between_corners(points, corners, [&](std::size_t start, std::size_t end) {
            return filter_span(Points(points.begin() + start, points.begin() + end + 1), false);
        });
        if (closed && result.size() < 4) {
            result = std::move(points);
            corners = std::move(original_corners);
            ranges = std::move(original_ranges);
        }
    }
    if (protected_corners) { *protected_corners = std::move(corners); }
    if (splines) {
        ranges.erase(std::remove_if(ranges.begin(),ranges.end(),[](const auto& range) {
            return range.end<=range.begin;
        }),ranges.end());
        *splines=std::move(ranges);
    }
    return result;
}
} // namespace pathrefine
