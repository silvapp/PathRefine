#include "gcode.hpp"
#include <climits>

namespace pathrefine {
namespace {

[[noreturn]] void reject(std::size_t line,const QString& error) {
    throw std::invalid_argument(QString("Line %1: %2").arg(line+1).arg(error).toStdString());
}

double component(Point p,int i) { return i==0 ? p.x : i==1 ? p.y : p.z; }

struct FormattedMove {
    QString text;
    Point position;
    Command motion;
    std::optional<double> feed;
    bool travel=false;
};

class Formatter {
public:
    Formatter(const SourceProgram& program,const ProgramSpan& span,const SegmentMetadata& meta)
        : p(program.profile),run(span),metadata(meta),position(span.start),linear(p.command(Command::Linear)),active_feed(span.initial_feed) {
        const auto first=program.text(run.first);
        const auto marks=mark_fields(first,p);
        for (const auto& m : marks) {
            if (m.role==int(Command::Linear)) { linear=first.mid(m.start,m.length); }
        }
        digits=p.decimals>=0 ? p.decimals : std::clamp(run.decimals,6,12);
        // Keep the local word order and compact style of standard programs.
        if (p.separator==" " && p.fields[0]=="X" && p.fields[1]=="Y" && p.fields[2]=="Z") {
            QString order;
            bool spaced=false;
            for (const auto& m : marks) {
                if (m.start && first[m.start-1].isSpace()) { spaced=true; }
                if (m.role>=8 && m.role<=11) { order+=QStringLiteral("XYZF")[m.role-8]; }
            }
            if (!spaced && marks.size()>1) { p.separator.clear(); }
            if (order.size()>=3 && p.order=="XYZF") {
                for (auto c : p.order) { if (!order.contains(c)) { order+=c; } }
                p.order=order;
            }
        }
    }

    FormattedMove move(Point target,Command motion,bool write_feed=false,bool travel=false) {
        const auto command=motion==Command::Linear ? linear : p.command(motion);
        if (command.isEmpty()) { reject(run.first,"Assign the missing motion command."); }
        QStringList words;
        if (!p.modal || !run.modal_moves || travel || previous!=motion) { words.append(command); }
        std::array<double,3> actual{};
        const auto feed=travel && (motion==Command::Linear || motion==Command::Plunge)
            ? (p.plunge_feed ? p.plunge_feed : metadata.plunge_feed) : metadata.feed;
        bool wrote_axis=false;
        for (QChar key : p.order) {
            const int j=int(QStringLiteral("XYZF").indexOf(key));
            const auto& tag=p.fields[j];
            const bool column=tag.startsWith('@');
            const auto prefix=column ? QString() : tag;
            if (j==3) {
                if (write_feed || (!travel && run.feed_on_every_move) || (column && feed)) {
                    if (!feed || tag.isEmpty()) { reject(run.first,"The feed rate cannot be restored."); }
                    active_feed=feed;
                    words.append(prefix+number(*feed/p.scale[j],12,true));
                }
                continue;
            }
            const double before=component(position,j),after=component(target,j);
            const double unit=p.scale[j]*(run.inches ? 25.4 : 1);
            const auto numeric=number((after-(run.incremental ? before : 0))/unit,digits,false);
            bool ok=false;
            const double recorded=QString(numeric).replace(p.decimal,".").toDouble(&ok);
            actual[j]=(run.incremental ? before : 0)+recorded*unit;
            if (!ok || !std::isfinite(actual[j]) || std::abs(actual[j]-after)>std::abs(unit)*.50001*std::pow(10.,-digits)+1e-9) {
                reject(run.first,"Coordinate precision is insufficient for this move.");
            }
            if (!column && !travel && p.omit_axes && run.partial_axes && actual[j]==before) { continue; }
            words.append(prefix+numeric);
            wrote_axis=true;
        }
        if (!wrote_axis || same_point(position,{actual[0],actual[1],actual[2]})) {
            reject(run.first,"Rounding removes a move. Increase coordinate precision.");
        }
        position={actual[0],actual[1],actual[2]};
        previous=motion;
        return {words.join(p.separator),position,motion,active_feed,travel};
    }

    FormattedMove restore(bool travel) {
        QString text=linear;
        if (travel || run.has_feed) {
            if (!metadata.feed || p.fields[3].isEmpty() || p.fields[3].startsWith('@')) {
                reject(run.first,"A named feed field is required to restore the cutting feed.");
            }
            text+=p.separator+p.fields[3]+number(*metadata.feed/p.scale[3],12,true);
        }
        active_feed=metadata.feed;
        previous=Command::None;
        return {text,position,Command::Linear,active_feed,travel};
    }

    void bridge(Point target,std::vector<FormattedMove>& lines,Toolpath& preview) {
        if (same_point(position,target)) { return; }
        if (!p.clearance_mm || *p.clearance_mm<=std::max(position.z,target.z) || p.commands[0].isEmpty() ||
            (!p.plunge_feed && !metadata.plunge_feed) || !metadata.feed || *metadata.feed<=0 ||
            p.fields[3].isEmpty() || (!p.plunge_feed && *metadata.plunge_feed<=0)) {
            reject(run.first,"Set a clearance Z above both endpoints, a rapid command and a plunge feed. A known cutting feed is required.");
        }
        const auto from=position;
        const auto lift=p.commands[3].isEmpty() ? Command::Rapid : Command::Retract;
        const auto lower=p.commands[2].isEmpty() ? Command::Linear : Command::Plunge;
        const auto begin=lines.size();
        lines.push_back(move({from.x,from.y,*p.clearance_mm},lift,false,true));
        if (from.x!=target.x || from.y!=target.y) {
            lines.push_back(move({target.x,target.y,*p.clearance_mm},Command::Rapid,false,true));
        }
        lines.push_back(move(target,lower,true,true));
        StoredPoints points{store_point(from)};
        for (auto n=begin;n<lines.size();++n) { points.push_back(store_point(lines[n].position)); }
        preview.segments.push_back({std::move(points),{}});
        // Restore the cutting mode even when the gap ends at a span boundary.
        lines.push_back(restore(true));
    }

private:
    QString number(double value,int places,bool trim) const {
        auto word=QString::number(value,'f',places);
        if (trim && places) {
            while (word.endsWith('0')) { word.chop(1); }
            if (word.endsWith('.')) { word.chop(1); }
        }
        if (p.explicit_plus && !word.startsWith('-')) { word.prepend('+'); }
        return word.replace(".",p.decimal);
    }
    GcodeProfile p;
    const ProgramSpan& run;
    const SegmentMetadata& metadata;
    Point position;
    QString linear;
    std::optional<double> active_feed;
    Command previous=Command::None;
    int digits=0;
};

// Keep inserted numbers between adjacent source labels, including the gap before N0.
std::vector<int> resized_numbers(const SourceProgram& program,const ProgramSpan& span,std::size_t count) {
    const auto& rows=program.lines;
    const auto first=rows[span.first].number;
    const auto step=program.profile.number_step;
    const auto gaps=span.last-span.first;
    const auto intervals=count-1;
    if (!gaps) { reject(span.first,"No free line numbers inside this block."); }

    int stride=0;
    qint64 modulus=0;
    bool regular=true;
    for (auto i=span.first+1;i<=span.last;++i) {
        const auto previous=rows[i-1].number;
        const auto current=rows[i].number;
        if (current>previous) {
            if (!stride) { stride=current-previous; }
            regular=regular && current-previous==stride;
        } else {
            // Accept only a uniform decimal counter rolling over exactly to zero.
            qint64 limit=10;
            while (limit<=previous) { limit*=10; }
            if (step || current!=0 || previous==0 || limit>INT_MAX || (modulus && modulus!=limit)) {
                reject(i,"Cannot renumber a non-increasing block.");
            }
            modulus=limit;
        }
    }
    if (!step && (!regular || !stride)) {
        reject(span.first,"Irregular numbering. Set a line number step for this block.");
    }
    std::vector<int> numbers;
    numbers.reserve(count);
    if (step) {
        for (std::size_t j=0;j<count;++j) {
            const auto n=first+qint64(j)*step;
            if (n>rows[span.last].number) { reject(span.first,"Not enough free line numbers inside the changed block."); }
            numbers.push_back(int(n));
        }
        return numbers;
    }
    if (intervals/gaps + (intervals%gaps!=0)>std::size_t(stride)) {
        reject(span.first,"Not enough free line numbers inside the changed block.");
    }
    // Distribute the output intervals evenly without multiplying two large row counts.
    std::size_t remainder=gaps-1;
    for (auto i=span.first;i<span.last;++i) {
        const auto n=rows[i].number;
        const auto next=rows[i+1].number;
        if ((modulus && next>=modulus) || qint64(n)+stride!=(next==0 ? modulus : next)) {
            reject(i+1,"Inconsistent line number rollover.");
        }
        remainder+=intervals;
        const auto pieces=remainder/gaps;
        remainder%=gaps;
        for (std::size_t j=0;j<pieces;++j) {
            numbers.push_back(n+int(qint64(j)*stride/qint64(pieces)));
        }
    }
    numbers.push_back(intervals ? rows[span.last].number : first);
    return numbers;
}

QByteArray output_line(const SourceProgram& program,const ProgramSpan& span,const QString& text,
                       std::size_t offset,const std::vector<int>& numbers) {
    auto line=text.toUtf8();
    const auto index=numbers.empty() && span.first+offset<=span.last ? span.first+offset : span.first;
    const auto& row=program.lines[index];
    const auto& profile=program.profile;
    if (row.number>=0) {
        const auto n=numbers.empty() ? row.number : numbers[offset];
        const auto raw=program.line(index).trimmed();
        const auto prefix=profile.fields[6].toUtf8();
        if (raw.size()<=prefix.size() || raw.first(prefix.size()).compare(prefix,Qt::CaseInsensitive)!=0) {
            reject(index,"The line number must be the first word.");
        }
        int width=0;
        const auto value=raw.sliced(prefix.size());
        while (width<value.size() && value[width]>='0' && value[width]<='9') { ++width; }
        if (!numbers.empty() && !value.startsWith('0')) { width=0; }
        line.prepend(prefix+QByteArray::number(n).rightJustified(width,'0')+profile.separator.toUtf8());
    }
    if (row.checksum) {
        if (!profile.xor_checksum || !row.checksum_valid) {
            reject(index,"Enable the matching checksum rule before editing this block.");
        }
        line+='*'+QByteArray::number(checksum(line));
    }
    return line;
}

struct Check {
    std::size_t output,source;
    Point point;
    Command motion;
    std::optional<double> feed;
};

void check_program(const SourceProgram& source,const QByteArray& bytes,const std::vector<Check>& checks) {
    const auto parsed=parse_gcode(bytes,source.profile);
    const auto& rows=parsed.program->lines;
    for (const auto& check : checks) {
        if (check.output>=rows.size()) { reject(check.source,"Missing output line."); }
        const auto& actual=rows[check.output];
        const auto& original=source.lines[check.source];
        if (actual.excluded || actual.motion!=check.motion || actual.relative!=original.relative ||
            actual.inches!=original.inches || !points_close(actual.end,check.point,1e-8) ||
            actual.feed.has_value()!=check.feed.has_value() ||
            (actual.feed && std::abs(*actual.feed-*check.feed)>1e-8) || (actual.checksum && !actual.checksum_valid)) {
            reject(check.source,QString("Output line %1 failed position, mode, feed or checksum verification.").arg(check.output+1));
        }
    }
}

} // namespace

QStringList preview_lines(const ParseResult& parsed) {
    QStringList lines;
    for (std::size_t i=0;i<parsed.path.segments.size() && lines.size()<5;++i) {
        const auto& span=parsed.program->spans[i];
        if (span.fixed) { continue; }
        const auto& segment=parsed.path.segments[i];
        Formatter writer(*parsed.program,span,segment.metadata);
        for (std::size_t j=1;j<segment.points.size() && lines.size()<5;++j) {
            const auto point=j+1==segment.points.size() ? span.end : segment.points[j].precise();
            const auto move=writer.move(point,Command::Linear,j==1 && span.has_feed);
            lines.append(QString::fromUtf8(output_line(*parsed.program,span,move.text,j-1,{})));
        }
    }
    return lines;
}

ProgramExport render_changes(const SourceProgram& program,const Toolpath& original,const Toolpath& current) {
    require_linear_toolpath(current);
    if (current.segments.empty()) { throw std::invalid_argument("No cutting moves remain for export."); }
    ProgramExport result;
    std::vector<Check> checks;
    qsizetype start=0;
    std::size_t next=0;
    qint64 shift=0;
    bool jumps_checked=false;
    for (std::size_t id=0;id<program.spans.size();++id) {
        const auto& span=program.spans[id];
        const auto& source=original.segments.at(id);
        const auto begin=next;
        while (next<current.segments.size() && current.segments[next].metadata.imported_segment==id) { ++next; }
        if (next==begin+1 && equal_points(source.points,current.segments[begin].points)) { continue; }
        if (span.fixed) { reject(span.first,"This motion contains an anchored comment or command. Undo the deletion."); }
        const auto& first=program.lines[span.first];
        const auto& last=program.lines[span.last];
        const auto count=span.last-span.first+1;
        const bool numbered=first.number>=0;
        for (auto i=span.first;i<=span.last;++i) {
            const auto& row=program.lines[i];
            if (numbered!=(row.number>=0) || row.checksum!=first.checksum || (row.checksum && !row.checksum_valid)) {
                reject(i,"Inconsistent numbering or unsupported checksum in this block.");
            }
        }
        Formatter writer(program,span,source.metadata);
        std::vector<FormattedMove> moves;
        moves.reserve(count);
        Point previous=span.start;
        for (auto i=begin;i<next;++i) {
            const auto& pts=current.segments[i].points;
            if (pts.size()<2) { reject(span.first,"A cutting path is incomplete."); }
            const auto head=i==begin && same_point(pts.front().precise(),source.points.front().precise()) ? span.start : pts.front().precise();
            if (!same_point(previous,head)) { writer.bridge(head,moves,result.travel); }
            for (std::size_t j=1;j<pts.size();++j) {
                previous=i+1==next && j+1==pts.size() && same_point(pts[j].precise(),source.points.back().precise())
                    ? span.end : pts[j].precise();
                moves.push_back(writer.move(previous,Command::Linear,moves.empty() && span.has_feed));
            }
        }
        if (!same_point(previous,span.end)) { writer.bridge(span.end,moves,result.travel); }
        if (moves.empty()) { moves.push_back(writer.restore(false)); }
        if (!points_close(moves.back().position,span.end,1e-8)) {
            reject(span.last,"Cannot preserve the original endpoint. Increase precision.");
        }
        if (moves.back().motion!=last.motion || moves.back().feed!=last.feed) {
            reject(span.last,"Cannot restore the original motion and feed.");
        }
        std::vector<int> numbers;
        if (numbered && moves.size()!=count) {
            if (!jumps_checked) {
                if (program.indexed.toUpper().contains("GOTO")) { reject(span.first,"Cannot renumber a program with jump targets."); }
                jumps_checked=true;
            }
            numbers=resized_numbers(program,span,moves.size());
        }
        result.bytes.append(program.indexed.constData()+start,first.offset-start);
        start=last.offset+last.size+last.ending;
        for (std::size_t j=0;j<moves.size();++j) {
            const auto& moved=moves[j];
            const auto line=output_line(program,span,moved.text,j,numbers);
            if (moved.travel) { result.travel_code.append(QString::fromUtf8(line)); }
            result.bytes+=line;
            auto eol=program.ending(j+1==moves.size() ? span.last : std::min(span.first+j,span.last));
            if (eol.isEmpty() && j+1!=moves.size()) {
                eol=span.first ? program.ending(span.first-1) : QByteArrayView("\n");
            }
            result.bytes.append(eol);
            checks.push_back({std::size_t(qint64(span.first+j)+shift),span.first,moved.position,moved.motion,moved.feed});
        }
        shift+=qint64(moves.size())-qint64(count);
    }
    if (next!=current.segments.size()) { throw std::invalid_argument("The edited path lost its source mapping."); }
    if (checks.empty()) { result.bytes=program.bytes; return result; }
    result.bytes+=QByteArrayView(program.indexed).sliced(start);
    result.bytes=program.encode(result.bytes);
    check_program(program,result.bytes,checks);
    return result;
}
} // namespace pathrefine
