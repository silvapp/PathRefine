#include "filter_pipeline.hpp"
#include "compute/spline_sampling.hpp"
#include <QCryptographicHash>
#include <QDataStream>
#include <QElapsedTimer>
#include <QJsonDocument>
#include <QIODevice>
#include <QtConcurrent/QtConcurrentMap>

namespace pathrefine {

// A deletion can make a trimmed analytic curve the new source. Sample its
// retained parameter interval directly, including any protected vertices.
static Points sample_existing_curves(const Points& source, SplineRanges& ranges, CornerIndices& corners,
                                     const AdaptiveOptions& options) {
    Points points{source.front()};
    SplineRanges output_ranges;
    CornerIndices mapped;
    std::size_t edge=0, r=0, c=0;
    while (edge+1<source.size()) {
        while (c<corners.size() && corners[c]==edge) { mapped.push_back(points.size()-1); ++c; }
        const auto limit=c<corners.size() ? corners[c] : source.size()-1;
        if (r==ranges.size() || ranges[r].begin>edge) {
            const auto end=r==ranges.size() ? limit : std::min(limit,std::size_t(ranges[r].begin));
            auto part=adaptive_resample_polyline(Points(source.begin()+edge,source.begin()+end+1),options);
            points.insert(points.end(),part.begin()+1,part.end());
            edge=end;
            continue;
        }
        const auto first=r;
        const auto geometry=ranges[r].geometry;
        const double start=ranges[r].parameter(edge);
        auto end=std::min(limit,std::size_t(ranges[r].end));
        while (end<limit && r+1<ranges.size() && ranges[r+1].geometry==geometry &&
               ranges[r+1].begin==end && ranges[r+1].parameter(end)==ranges[r].parameter(end)) {
            ++r;
            end=std::min(limit,std::size_t(ranges[r].end));
        }
        const double stop=ranges[r].parameter(end);
        const auto part=sample_spline(geometry->curve,geometry->curve.derivative(),options.tolerance,{start,stop},
            {source[edge],source[end]},geometry->origin,edge==0 && end+1==source.size() && same_point(source.front(),source.back()),.02);
        const auto index_at=[&](double t) {
            const auto it=std::lower_bound(part.parameters.begin(),part.parameters.end(),t);
            if (it==part.parameters.begin()) { return double(points.size()-1); }
            const auto i=it-part.parameters.begin();
            return double(points.size()-1)+i-1+(t-it[-1])/(*it-it[-1]);
        };
        for (auto k=first;k<=r;++k) {
            const auto& span=ranges[k];
            output_ranges.push_back({index_at(span.parameter(std::max(double(edge),span.begin))),
                index_at(span.parameter(std::min(double(end),span.end))),span.id});
        }
        if (end==ranges[r].end) { ++r; }
        points.insert(points.end(),part.points.begin()+1,part.points.end());
        edge=end;
    }
    if (c<corners.size()) { mapped.push_back(points.size()-1); }
    corners=std::move(mapped);
    ranges=std::move(output_ranges);
    return points;
}

FilterResult filter_path(const Toolpath& source,const std::vector<FilterStage>& stages,const Progress& progress) {
    for (const auto& stage : stages) { validate_stage(stage); }
    FilterResult result;
    result.path=source;
    struct WorkingSegment {
        Points points;
        CornerIndices corners;
        SplineRanges splines;
        CornerRoundingStats rounding{};
    };
    std::vector<WorkingSegment> precise;
    precise.reserve(source.segments.size());
    for (const auto& segment : source.segments) { precise.push_back({precise_points(segment.points),{}, segment.curves}); }
    if (std::any_of(source.segments.begin(),source.segments.end(),[](const Segment& s){ return !s.curves.empty(); })) {
        result.spline_spans.resize(precise.size());
    }
    for (std::size_t i=0; i<stages.size(); ++i) {
        const auto& stage=stages[i];
        if (stage.bypassed()) { continue; }
        const AdaptiveOptions* adaptive=nullptr;
        if (stage.is_noise() && i+1<stages.size() && !stages[i+1].bypassed()) {
            adaptive=std::get_if<AdaptiveOptions>(&stages[i+1].options);
        }
        const auto timing_key=adaptive ? QStringLiteral("spline_adaptive") : stage.type();
        if (progress) { progress("Filtering: "+filter_label(timing_key)); }
        QElapsedTimer timer; timer.start();
        if (stage.is_detector()) { result.detected_corners.emplace(); }
        if (stage.is_rounding()) { result.rounding.emplace(); }
        if (stage.is_noise()) { result.spline_spans.resize(precise.size()); }
        auto apply = [&](WorkingSegment& segment) {
            auto& [points,corners,splines,rounding] = segment;
            if (stage.is_detector()) {
                corners=detect_corners(points,std::get<CornerDetectionOptions>(stage.options));
            } else if (const auto* options=std::get_if<CornerRoundingOptions>(&stage.options)) {
                points=round_corners(std::move(points),*options,&corners,&rounding,&splines);
            } else if (const auto* options=std::get_if<CollinearOptions>(&stage.options)) {
                points=remove_collinear_points(std::move(points),*options,&corners,&splines);
            } else if (!splines.empty() && splines.front().geometry) {
                const auto* options=adaptive ? adaptive : std::get_if<AdaptiveOptions>(&stage.options);
                if (options) { points=sample_existing_curves(points,splines,corners,*options); }
            } else if (stage.is_noise()) {
                points=smooth_polyline(std::move(points),std::get<NoiseOptions>(stage.options),&corners,&splines,adaptive);
            } else {
                points=adaptive_resample_polyline(std::move(points),std::get<AdaptiveOptions>(stage.options),&corners,
                                                  splines.empty() ? nullptr : &splines);
            }
        };
        // Cutting segments own independent geometry and anchors. Workers never
        // touch the result diagnostics or GUI, which are assembled afterwards.
        if (precise.size() > 1 && (stage.is_noise() || stage.is_rounding())) { QtConcurrent::blockingMap(precise, apply); }
        else { for (auto& segment : precise) { apply(segment); } }
        result.seconds[timing_key]+=double(timer.nsecsElapsed())/1e9;
        if (adaptive) { ++i; }
    }
    // Deliberately quantize once after the whole pipeline, never between stages.
    for (std::size_t i=0; i<precise.size(); ++i) {
        auto& [points,corners,splines,rounding]=precise[i];
        if (result.rounding) {
            result.rounding->rounded+=rounding.rounded;
            result.rounding->protected_count+=rounding.protected_count;
            result.rounding->skipped+=rounding.skipped;
        }
        result.path.segments[i].points=store_points(points);
        result.path.segments[i].curves.clear();
        for (const auto& range : splines) {
            if (range.geometry) { result.path.segments[i].curves.push_back(range); }
        }
        if (!result.spline_spans.empty()) { result.spline_spans[i]=std::move(splines); }
        if (result.detected_corners) {
            for (const auto index : corners) { result.detected_corners->push_back(points[index]); }
            result.corner_indices.push_back(std::move(corners));
        }
    }
    return result;
}

QByteArray filter_signature(const Toolpath& source,const std::vector<FilterStage>& stages) {
    QByteArray data;
    QDataStream stream(&data,QIODevice::WriteOnly);
    stream.setVersion(QDataStream::Qt_6_8);
    auto optional=[&](const auto& value) { stream << bool(value); if (value) { stream << double(*value); } };
    auto points=[&](const StoredPoints& values) {
        stream << quint64(values.size());
        for (const auto p : values) { stream << p.x << p.y << p.z; }
    };
    stream << quint64(source.segments.size());
    for (const auto& segment : source.segments) {
        points(segment.points);
        stream << quint64(segment.curves.size());
        const DisplaySpline* previous=nullptr;
        for (const auto& range : segment.curves) {
            stream << range.begin << range.end << range.sample_begin << range.sample_scale << quint64(range.id);
            const auto* curve=range.geometry.get();
            stream << (curve!=previous);
            if (curve!=previous) {
                stream << curve->origin.x << curve->origin.y << curve->origin.z;
                stream << quint64(curve->curve.knots.size());
                for (double t : curve->curve.knots) { stream << t; }
                for (Point p : curve->curve.control) { stream << p.x << p.y << p.z; }
                stream << quint64(curve->parameters.size());
                for (double t : curve->parameters) { stream << t; }
                previous=curve;
            }
        }
        const auto& m=segment.metadata;
        stream << m.source_block << m.tool_description << quint64(m.imported_segment);
        optional(m.tool_number); optional(m.spindle); optional(m.feed); optional(m.plunge_feed);
    }
    stream << quint64(source.rapid_segments.size());
    for (const auto& rapid : source.rapid_segments) { points(rapid); }
    points(source.rapid_entry); points(source.rapid_exit);
    optional(source.z_safe); optional(source.feed); optional(source.plunge_feed); optional(source.spindle); optional(source.tool);
    stream << QJsonDocument(stages_to_json(stages)).toJson(QJsonDocument::Compact);
    return QCryptographicHash::hash(data,QCryptographicHash::Sha256);
}
} // namespace pathrefine
