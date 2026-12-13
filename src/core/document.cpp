#include "document.hpp"
#include "io/file.hpp"
#include "io/profile_store.hpp"

namespace pathrefine {

Document Document::import_file(const QString& filename) {
    auto parsed=detect_program(read_program(filename),starter_profiles());
    if (!parsed.ambiguity.isEmpty()) { throw std::invalid_argument(parsed.ambiguity.toStdString()); }
    return from_program(filename,std::move(parsed));
}

Document Document::from_program(const QString& filename,ParseResult parsed) {
    if (!parsed.program || parsed.path.segments.empty()) { throw std::invalid_argument("No linear path was recognized."); }
    Document document;
    document.current=std::move(parsed.path);
    document.source=document.current;
    document.imported_original_=std::make_shared<const Toolpath>(document.current);
    document.program_=std::move(parsed.program);
    document.material=parsed.material;
    document.source_filename=filename;
    document.name="Imported";
    return document;
}

bool Document::can_update_rules(const Document& other) const {
    if (!program_ || program_->bytes!=other.program_->bytes || program_->spans.size()!=other.program_->spans.size() ||
        !equal_geometry(*imported_original_,*other.imported_original_)) { return false; }
    for (std::size_t i=0;i<program_->spans.size();++i) {
        const auto& a=program_->spans[i];
        const auto& b=other.program_->spans[i];
        const auto& ma=imported_original_->segments[i].metadata;
        const auto& mb=other.imported_original_->segments[i].metadata;
        if (a.first!=b.first || a.last!=b.last || a.fixed!=b.fixed || ma.feed!=mb.feed ||
            ma.plunge_feed!=mb.plunge_feed || ma.tool_number!=mb.tool_number || ma.spindle!=mb.spindle) { return false; }
    }
    return true;
}

bool Document::update_rules(const Document& other) {
    if (!can_update_rules(other)) { return false; }
    material=other.material;
    program_=other.program_;
    return true;
}

void Document::filter(const std::vector<FilterStage>& stages,const Progress& progress) {
    if (source.segments.empty()) { throw std::invalid_argument("Import G-code first."); }
    for (const auto& stage : stages) { validate_stage(stage); }
    const auto signature=filter_signature(source,stages);
    const bool cache_hit=cache_ && cache_->signature==signature;
    if (!cache_hit) {
        // Commit only after all stages succeed. A failed fit cannot replace the
        // current document, previous timings, or a valid cached result.
        auto result=filter_path(source,stages,progress);
        cache_=CachedFilter{signature,std::move(result)};
    }
    current=cache_->result.path;
    timings=cache_->result.seconds;
    detected_corners=cache_->result.detected_corners;
    cached=cache_hit;
    if (!name.endsWith(" (filtered)")) { name+=" (filtered)"; }
}

const std::vector<SplineRanges>& Document::spline_spans() const {
    static const std::vector<SplineRanges> empty;
    return cache_ ? cache_->result.spline_spans : empty;
}

const std::vector<CornerIndices>& Document::corner_indices() const {
    static const std::vector<CornerIndices> empty;
    return cache_ ? cache_->result.corner_indices : empty;
}

void Document::invalidate_filter_result() {
    cache_.reset();
    detected_corners.reset();
    timings.clear();
    cached=false;
}

void Document::erase_selection(const std::vector<SelectedInterval>& intervals) {
    if (intervals.empty()) { return; }
    auto result=delete_selection(current,intervals);
    // A gap is not a rapid move. Only the verified export may propose new travel.
    if (program_) {
        result.rapid_entry.clear();
        result.rapid_exit.clear();
        result.rapid_segments.assign(result.segments.empty() ? 0 : result.segments.size()-1,{});
        for (std::size_t i=0;i<result.segments.size();++i) {
            const auto& seg=result.segments[i];
            const auto id=seg.metadata.imported_segment;
            const auto& original=imported_original_->segments;
            const auto same_start=same_point(seg.points.front().precise(),original[id].points.front().precise());
            if (!i && !id && same_start) { result.rapid_entry=imported_original_->rapid_entry; }
            if (i && id && same_start && result.segments[i-1].metadata.imported_segment==id-1 &&
                same_point(result.segments[i-1].points.back().precise(),original[id-1].points.back().precise())) {
                result.rapid_segments[i-1]=imported_original_->rapid_segments.at(id-1);
            }
            if (i+1==result.segments.size() && id+1==original.size() &&
                same_point(seg.points.back().precise(),original[id].points.back().precise())) {
                result.rapid_exit=imported_original_->rapid_exit;
            }
        }
    }
    undo_=UndoState{source,current,name};
    current=std::move(result); source=current;
    invalidate_filter_result();
    if (!name.endsWith(" (edited)")) { name+=" (edited)"; }
}

bool Document::undo_delete() {
    if (!undo_) { return false; }
    source=std::move(undo_->source); current=std::move(undo_->current); name=std::move(undo_->name);
    undo_.reset();
    invalidate_filter_result();
    return true;
}

void Document::require_exportable() const {
    require_linear_toolpath(current);
}

ProgramExport Document::prepare_export() const {
    require_exportable();
    if (!program_ || !imported_original_) { throw std::invalid_argument("Open a source program before exporting."); }
    return render_changes(*program_,*imported_original_,current);
}

void Document::export_file(const QString& filename) const {
    const auto output=prepare_export();
    if (!output.travel_code.isEmpty()) { throw std::invalid_argument("Review and confirm new travel moves before saving."); }
    write_file_atomically(filename,output.bytes);
}
} // namespace pathrefine
