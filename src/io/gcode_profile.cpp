#include "gcode_profile.hpp"
#include <QRegularExpression>
#include <QSet>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pathrefine {

QStringList command_names() {
    return {"Rapid move","Linear move","Plunge","Retract","Absolute","Incremental","Millimeters","Inches"};
}

QStringList field_names() {
    return {"X coordinate","Y coordinate","Z coordinate","Feed rate","Spindle","Tool","Line number"};
}

QString GcodeProfile::error() const {
    if (name.trimmed().isEmpty()) { return "Enter a profile name."; }
    for (const auto& items : {header_prefixes,reset_lines,recognition_markers}) {
        for (const auto& value : items) {
            if (value.trimmed().isEmpty() || value.contains('\n') || value.contains('\r')) {
                return "Use nonempty, single-line header rules.";
            }
        }
    }
    if (commands[1].isEmpty()) { return "Assign a linear move command."; }
    if (decimal!="." && decimal!=",") { return "Use a decimal point or comma."; }
    if (separator.contains('\n') || separator.contains('\r') || comment.contains('\n') || comment.contains('\r')) {
        return "Delimiters must fit on one line.";
    }
    if (separator.contains(decimal) || (!comment.isEmpty() && separator.contains(comment))) {
        return "Choose separate field, decimal and comment delimiters.";
    }
    if (decimals < -1 || decimals>12 || number_step<0) { return "Invalid precision or line number step."; }
    if ((clearance_mm && !std::isfinite(*clearance_mm)) ||
        (plunge_feed && (!std::isfinite(*plunge_feed) || *plunge_feed<=0))) { return "Invalid travel settings."; }
    for (double s : scale) {
        if (!std::isfinite(s) || s==0) { return "Scale factors must be finite and nonzero."; }
    }
    if (scale[3]<0 || scale[4]<0) { return "Feed and spindle scales must be positive."; }
    QSet<QString> assigned;
    const auto unique=[&](QString token) {
        if (token.isEmpty()) { return true; }
        token=token.toUpper();
        if (token.startsWith('G')) { token.replace(QRegularExpression("^G0+(?=[0-9])"),"G"); }
        if (assigned.contains(token) || token.contains(QRegularExpression("[\\s\\x00-\\x1f]"))) { return false; }
        assigned.insert(token);
        return true;
    };
    for (const auto& cmd : commands) {
        if (!unique(cmd)) { return "Each command needs a unique single token."; }
    }
    for (int i=0;i<7;++i) {
        const auto& f=fields[i];
        if (i<3 && f.isEmpty()) { return "Assign all three axes."; }
        if (!unique(f)) { return "Field labels and commands must be unique."; }
        if (f.startsWith('@') && (!QRegularExpression("^@[1-6]$").match(f).hasMatch() || i==6)) {
            return "Use @1 through @6 for numeric columns. Line numbers require a prefix.";
        }
    }
    if (order.size()!=4 || !order.contains('X') || !order.contains('Y') || !order.contains('Z') || !order.contains('F')) {
        return "Field order must contain X, Y, Z and F once each.";
    }
    int column=1;
    for (QChar key : order) {
        const auto& label=fields[QStringLiteral("XYZF").indexOf(key)];
        if (label.startsWith('@') && (separator.isEmpty() || label.mid(1).toInt()!=column++)) {
            return "Numeric columns must follow the field order and use a separator.";
        }
    }
    return {};
}

void learn_example(GcodeProfile& p,QStringView line,QStringView selection,int role,int start) {
    auto token=selection.trimmed().toString();
    if (token.isEmpty()) { throw std::invalid_argument("Select a command or field in the source first."); }
    const auto sample=line.trimmed().toString();
    static const QRegularExpression suffix(R"(([+-]?(?:[0-9]+[.,]?[0-9]*|[.,][0-9]+)(?:[eE][+-]?[0-9]+)?)$)");
    // Delimiters in an example take precedence over the previous profile's defaults.
    if (sample.contains('\t')) { p.separator="\t"; }
    else if (sample.contains(' ')) { p.separator=" "; }
    else { p.separator.clear(); }
    for (QChar c : QStringLiteral("|;,:")) {
        if (sample.count(c)<2) { continue; }
        if (c==',' && (sample.contains(' ') || sample.contains('|') || sample.contains(';')) &&
            !sample.contains(", ") && !sample.contains('.')) { continue; }
        p.separator=c;
        if (p.comment==p.separator) { p.comment.clear(); }
        if (p.decimal==p.separator) { p.decimal="."; }
        break;
    }
    const auto parts=sample.split(p.separator.isEmpty() ? QString(" ") : p.separator,Qt::SkipEmptyParts);
    if (role<8) {
        const bool whole=token==sample;
        if (whole) {
            token=parts.first().trimmed();
            static const QRegularExpression leading_g(R"(^[Gg][0-9]+(?:\.[0-9]+)?)");
            const auto code=leading_g.match(token);
            if (code.hasMatch()) { token=code.captured(); }
        }
        p.commands.at(role)=token;
        // A whole motion row supplies a tentative XYZ layout. Individual assignments override it.
        if (whole && role<=3 && parts.size()>=4) {
            std::array<QString,3> tags;
            int column=0;
            bool infer=true;
            for (int j=0;j<3;++j) {
                const auto part=parts[j+1].trimmed();
                const auto m=suffix.match(part);
                if (!m.hasMatch()) { infer=false; break; }
                auto tag=part.left(m.capturedStart());
                if (m.captured().contains(',')) { p.decimal=","; }
                if (m.captured().startsWith('+')) { p.explicit_plus=true; }
                if (tag.isEmpty()) { tag="@"+QString::number(++column); }
                if (tag.size()==1 && QStringLiteral("XYZFSTN").contains(tag,Qt::CaseInsensitive)) { infer=false; }
                tags[j]=tag;
            }
            if (infer) { std::copy(tags.begin(),tags.end(),p.fields.begin()); }
        }
    } else {
        const auto match=suffix.match(token);
        QString prefix=match.hasMatch() ? token.left(match.capturedStart()).trimmed() : token;
        const auto value=match.captured();
        if (value.contains(',')) { p.decimal=","; }
        if (value.startsWith('+')) { p.explicit_plus=true; }
        if (prefix.isEmpty()) {
            const auto before=line.left(start>=0 ? start : line.indexOf(selection)).toString();
            const auto preceding=before.split(p.separator.isEmpty() ? QString(" ") : p.separator,Qt::SkipEmptyParts);
            int column=1;
            for (const auto& part : preceding) {
                if (suffix.match(part.trimmed()).capturedLength()==part.trimmed().size()) { ++column; }
            }
            prefix="@"+QString::number(column);
        }
        p.fields.at(role-8)=prefix;
    }
    std::array<std::pair<int,QChar>,4> positions;
    for (int i=0;i<4;++i) {
        const auto& f=p.fields[i];
        int pos=f.startsWith('@') ? f.mid(1).toInt() : int(sample.indexOf(f,0,Qt::CaseInsensitive));
        positions[i]={pos<0 || f.isEmpty() ? int(sample.size())+10 : pos,QStringLiteral("XYZF")[i]};
    }
    std::stable_sort(positions.begin(),positions.end(),[](auto a,auto b) { return a.first<b.first; });
    p.order.clear();
    for (auto item : positions) { p.order+=item.second; }
}
} // namespace pathrefine
