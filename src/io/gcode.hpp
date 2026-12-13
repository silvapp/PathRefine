#pragma once

#include "core/toolpath.hpp"
#include "gcode_profile.hpp"
#include <QByteArray>
#include <memory>

namespace pathrefine {

struct SourceLine {
    qsizetype offset=0;
    int size=0,ending=0,number=-1;
    bool checksum=false,checksum_valid=false,excluded=false;
    Command motion=Command::None;
    std::optional<double> feed;
    bool relative=false,inches=false;
    Point end{};
};

struct ProgramSpan {
    std::size_t first=0,last=0;
    Point start{},end{};
    bool incremental=false,inches=false,has_feed=false,fixed=false;
    int decimals=0;
    bool modal_moves=false,partial_axes=false;
    std::optional<double> initial_feed;
    bool feed_on_every_move=true;
};

struct SourceProgram {
    QByteArray bytes;
    // The indexed text shares storage with bytes except for BOM-marked UTF-16.
    QByteArray indexed;
    QByteArray encode(const QByteArray& text) const;
    GcodeProfile profile;
    std::vector<SourceLine> lines;
    std::vector<ProgramSpan> spans;
    QStringList diagnostics;
    int excluded=0;
    QByteArrayView line(std::size_t i) const;
    QByteArrayView ending(std::size_t i) const;
    QString text(std::size_t i) const;
};

struct ParseResult {
    std::shared_ptr<const SourceProgram> program;
    Toolpath path;
    MaterialSize material;
    QString ambiguity;
};

struct Mark {
    int start,length;
    int role; // Commands, then fields in profile order.
};

struct ProgramExport {
    QByteArray bytes;
    QStringList travel_code;
    Toolpath travel;
};

QByteArray read_program(const QString& filename);
ParseResult parse_gcode(const QByteArray& bytes,const GcodeProfile& profile);
ParseResult detect_program(const QByteArray& bytes,const std::vector<GcodeProfile>& profiles);
std::vector<Mark> mark_fields(QStringView line,const GcodeProfile& profile);
int checksum(QByteArrayView line);
ProgramExport render_changes(const SourceProgram& program,const Toolpath& original,const Toolpath& current);
QStringList preview_lines(const ParseResult& parsed);

} // namespace pathrefine
