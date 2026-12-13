#pragma once

#include "filter_pipeline.hpp"
#include "selection.hpp"
#include "io/gcode.hpp"
#include <memory>

namespace pathrefine {

class Document {
public:
    Toolpath source;
    Toolpath current;
    MaterialSize material;
    QString source_filename;
    QString name = "Toolpath";
    QMap<QString,double> timings;
    std::optional<Points> detected_corners;
    bool cached = false;

    static Document import_file(const QString& filename);
    static Document from_program(const QString& filename,ParseResult parsed);
    std::shared_ptr<const SourceProgram> program() const { return program_; }
    bool can_update_rules(const Document& other) const;
    bool update_rules(const Document& other);
    void filter(const std::vector<FilterStage>& stages,const Progress& progress = {});
    void erase_selection(const std::vector<SelectedInterval>& intervals);
    bool undo_delete();
    bool can_undo() const { return undo_.has_value(); }
    void require_exportable() const;
    ProgramExport prepare_export() const;
    void export_file(const QString& filename) const;
    bool empty() const { return current.segments.empty(); }
    const std::vector<SplineRanges>& spline_spans() const;
    const std::vector<CornerIndices>& corner_indices() const;
    std::optional<CornerRoundingStats> rounding_stats() const {
        return cache_ ? cache_->result.rounding : std::nullopt;
    }
    std::shared_ptr<const Toolpath> imported_original() const { return imported_original_; }

private:
    void invalidate_filter_result();

    struct UndoState { Toolpath source,current; QString name; };
    struct CachedFilter { QByteArray signature; FilterResult result; };
    std::optional<UndoState> undo_;
    std::optional<CachedFilter> cache_;
    std::shared_ptr<const Toolpath> imported_original_;
    std::shared_ptr<const SourceProgram> program_;
};

} // namespace pathrefine
