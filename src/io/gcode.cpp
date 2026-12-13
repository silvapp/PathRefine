#include "gcode.hpp"
#include <QFile>
#include <QRegularExpression>
#include <QStringConverter>
#include <climits>

namespace pathrefine {
namespace {
struct Block {
    Command motion=Command::None;
    std::optional<bool> incremental,inches;
    std::array<std::optional<double>,7> values{};
    bool fixed=false,invalid=false,arc=false,cycle=false,cancel_cycle=false,stop=false;
    bool reset_position=false;
    int decimals=0,check_at=-1,check_value=-1;
};

int number_length(QStringView s,QChar decimal) {
    int i=0;
    if (i<s.size() && (s[i]=='+' || s[i]=='-')) { ++i; }
    const int first=i;
    while (i<s.size() && s[i].isDigit()) { ++i; }
    bool digits=i>first;
    if (i<s.size() && s[i]==decimal) {
        const int start=++i;
        while (i<s.size() && s[i].isDigit()) { ++i; }
        digits|=i>start;
    }
    if (!digits) { return 0; }
    if (i<s.size() && (s[i]=='E' || s[i]=='e')) {
        int end=i+1;
        if (end<s.size() && (s[end]=='+' || s[end]=='-')) { ++end; }
        if (end<s.size() && s[end].isDigit()) {
            while (end<s.size() && s[end].isDigit()) { ++end; }
            i=end;
        }
    }
    return i;
}

Block scan(QStringView text,const GcodeProfile& profile,std::vector<Mark>* marks=nullptr) {
    Block b;
    int column=0;
    const auto decimal=profile.decimal.at(0);
    for (int i=0;i<text.size();) {
        auto rest=text.sliced(i);
        if (rest.front().isSpace()) { ++i; continue; }
        if (!profile.comment.isEmpty() && rest.startsWith(profile.comment)) { b.fixed=true; break; }
        if (!profile.separator.isEmpty() && rest.startsWith(profile.separator)) { i+=profile.separator.size(); continue; }
        if (profile.parentheses && rest.front()=='(') {
            b.fixed=true;
            int depth=1;
            while (++i<text.size()) {
                if (text[i]=='(') { ++depth; }
                if (text[i]==')' && --depth==0) { ++i; break; }
            }
            if (depth) { b.invalid=true; }
            continue;
        }
        if (rest.front()=='*') {
            b.check_at=i;
            bool ok=false;
            b.check_value=rest.sliced(1).trimmed().toInt(&ok);
            if (!ok) { b.check_value=-1; }
            break;
        }
        const int start=i;
        auto consume=[&](int size,int role) {
            if (marks) { marks->push_back({start,size,role}); }
            i+=size;
        };
        // Compare a complete numeric command, so G1 can never consume G10 or G1.1.
        int g=-1,gsize=0;
        if (rest.size()>1 && rest[0].toUpper()=='G' && rest[1].isDigit()) {
            gsize=number_length(rest.sliced(1),'.');
            bool ok=false;
            g=rest.sliced(1,gsize).toInt(&ok);
            if (!ok) { g=-1; }
            ++gsize;
        }
        int best=-1,length=0;
        for (int j=0;j<8;++j) {
            const auto& code=profile.commands[j];
            if (code.isEmpty()) { continue; }
            int size=0;
            if (gsize && code.size()>1 && code[0].toUpper()=='G' && code[1].isDigit()) {
                bool ok=false;
                const auto n=QStringView(code).sliced(1).toInt(&ok);
                if ((ok && g>=0 && n==g) || (!ok && rest.left(gsize).compare(code,Qt::CaseInsensitive)==0)) {
                    size=gsize;
                }
            } else if (rest.startsWith(code,Qt::CaseInsensitive)) { size=int(code.size()); }
            if (size>length) { length=size; best=j; }
        }
        if (best>=0) {
            consume(length,best);
            if (best<=3) {
                if (b.motion!=Command::None) { b.invalid=true; }
                b.motion=Command(best);
            } else {
                b.fixed=true;
                auto& setting=best<=5 ? b.incremental : b.inches;
                if (setting.has_value()) { b.invalid=true; }
                setting=(best&1)!=0;
            }
            continue;
        }
        if (gsize) {
            b.fixed=true;
            i+=gsize;
            if (g==80) { b.cancel_cycle=true; continue; }
            if (g>=54 && g<=59) { b.reset_position=true; continue; }
            if (g==17 || g==18 || g==19 || g==40 || g==49 || g==94) { continue; }
            b.arc=g==2 || g==3;
            b.cycle=g>=81 && g<=89;
            b.invalid=true;
            break;
        }
        if (rest.front().toUpper()=='M' && rest.size()>1 && rest[1].isDigit() &&
            std::none_of(profile.fields.begin(),profile.fields.end(),[](const auto& f) { return f.compare("M",Qt::CaseInsensitive)==0; })) {
            int n=1;
            while (n<rest.size() && rest[n].isDigit()) { ++n; }
            const auto m=rest.sliced(1,n-1).toInt();
            b.fixed=true;
            b.stop|=m==2 || m==30;
            if (m>9 && !b.stop) { b.invalid=true; break; }
            i+=n;
            continue;
        }
        int field=-1,prefix=0;
        for (int j=0;j<7;++j) {
            const auto& tag=profile.fields[j];
            if (tag.size()>prefix && !tag.startsWith('@') && rest.startsWith(tag,Qt::CaseInsensitive)) {
                field=j;
                prefix=int(tag.size());
            }
        }
        if (field<0) {
            ++column;
            for (int j=0;j<6;++j) {
                const auto& tag=profile.fields[j];
                if (tag.startsWith('@') && tag.mid(1).toInt()==column) { field=j; break; }
            }
        }
        while (prefix<rest.size() && rest[prefix].isSpace()) { ++prefix; }
        const auto size=number_length(rest.sliced(prefix),decimal);
        if (field<0 || !size || b.values[field]) { b.invalid=true; break; }
        auto number=rest.sliced(prefix,size);
        bool ok=false;
        const double value=decimal=='.' ? number.toDouble(&ok) : number.toString().replace(decimal,'.').toDouble(&ok);
        if (!ok || !std::isfinite(value) || (field>=5 && (value<0 || value>INT_MAX || value!=std::floor(value)))) {
            b.invalid=true; break;
        }
        if (field<3) {
            const int pos=int(number.indexOf(decimal));
            if (pos>=0) { b.decimals=std::max(b.decimals,int(number.size())-pos-1); }
        }
        if (field==4 || field==5) { b.fixed=true; }
        b.values[field]=value;
        consume(prefix+size,field+8);
    }
    return b;
}

bool read_header(QStringView line,const GcodeProfile& profile,MaterialSize& material) {
    double* dimensions[]={&material.x,&material.y,&material.z};
    for (int j=0;j<3;++j) {
        const auto& tag=profile.material_xyz[j];
        if (tag.isEmpty() || !line.startsWith(tag) || line.size()==tag.size() || !line[tag.size()].isSpace()) { continue; }
        bool ok=false;
        const double value=line.sliced(tag.size()).trimmed().toDouble(&ok);
        if (ok && std::isfinite(value)) { *dimensions[j]=value; }
        return true;
    }
    for (const auto& prefix : profile.header_prefixes) {
        if (line.startsWith(prefix)) { return true; }
    }
    return false;
}

void append_unique(StoredPoints& points,Point p) {
    const auto value=store_point(p);
    if (points.empty() || !same_point(value.precise(),points.back().precise())) { points.push_back(value); }
}

} // namespace

QByteArray read_program(const QString& filename) {
    QFile file(filename);
    if (!file.exists()) { throw std::invalid_argument(("File not found: "+filename).toStdString()); }
    if (!file.open(QIODevice::ReadOnly)) { throw std::invalid_argument(("Cannot open file: "+filename).toStdString()); }
    auto bytes=file.readAll();
    if (file.error()!=QFile::NoError) { throw std::runtime_error("Cannot read the complete G-code file."); }
    if (bytes.isEmpty()) { throw std::invalid_argument("The selected file is empty."); }
    return bytes;
}

static std::optional<QStringConverter::Encoding> utf16(const QByteArray& bytes) {
    if (bytes.startsWith("\xFF\xFE")) { return QStringConverter::Utf16LE; }
    if (bytes.startsWith("\xFE\xFF")) { return QStringConverter::Utf16BE; }
    return {};
}

QByteArray SourceProgram::encode(const QByteArray& text) const {
    if (const auto encoding=utf16(bytes)) {
        QStringEncoder encoder(*encoding,QStringConverter::Flag::WriteBom);
        return encoder(QString::fromUtf8(text));
    }
    return text;
}

QByteArrayView SourceProgram::line(std::size_t i) const {
    const auto& row=lines.at(i);
    return QByteArrayView(indexed).sliced(row.offset,row.size);
}

QByteArrayView SourceProgram::ending(std::size_t i) const {
    const auto& row=lines.at(i);
    return QByteArrayView(indexed).sliced(row.offset+row.size,row.ending);
}

QString SourceProgram::text(std::size_t i) const {
    const auto raw=line(i);
    return raw.isValidUtf8() ? QString::fromUtf8(raw) : QString::fromLatin1(raw);
}

int checksum(QByteArrayView line) {
    unsigned char result=0;
    for (auto c : line) { result^=static_cast<unsigned char>(c); }
    return result;
}

std::vector<Mark> mark_fields(QStringView line,const GcodeProfile& profile) {
    std::vector<Mark> result;
    if (!profile.decimal.isEmpty()) { scan(line,profile,&result); }
    return result;
}

static ParseResult parse_input(const QByteArray& input,const GcodeProfile& profile,bool index_only) {
    const auto error=profile.error();
    if (!index_only && !error.isEmpty()) { throw std::invalid_argument(error.toStdString()); }
    ParseResult result;
    auto source=std::make_shared<SourceProgram>();
    source->bytes=input;
    source->indexed=input;
    if (const auto encoding=utf16(input)) {
        QStringDecoder decoder(*encoding,QStringConverter::Flag::Stateless);
        const QString decoded=decoder(input);
        source->indexed=decoded.toUtf8();
        if (decoder.hasError() || source->encode(source->indexed)!=input) {
            throw std::invalid_argument("Invalid UTF-16 program. Check the file encoding.");
        }
    }
    const auto& bytes=source->indexed;
    if (bytes.contains('\0')) { throw std::invalid_argument("Open an ASCII-compatible or BOM-marked UTF-16 text program."); }
    source->profile=profile;
    result.program=source;
    auto& path=result.path;
    std::array<double,3> xyz{};
    int known=0,block=0;
    bool relative=profile.incremental,inches=profile.inches,cycle=false,stopped=false;
    bool position_mode_known=true,units_known=true,after_rapid=false;
    Command motion=Command::None;
    std::optional<double> plunge;
    QString description;
    StoredPoints travel;
    bool active=false;
    const QRegularExpression tool_comment("\\(\\s*Tool\\s*(Number)?\\s*:\\s*([^)]*)\\)",QRegularExpression::CaseInsensitiveOption);
    const auto position=[&]() { return Point{xyz[0],xyz[1],xyz[2]}; };
    const auto reset=[&] {
        known=0; motion=Command::None; after_rapid=false; active=false; plunge.reset(); travel.clear();
    };
    source->lines.reserve(bytes.count('\n')+1);
    qsizetype offset=bytes.startsWith("\xEF\xBB\xBF") ? 3 : 0;
    while (offset<bytes.size()) {
        const auto index=source->lines.size();
        auto& row=source->lines.emplace_back();
        row.offset=offset;
        while (offset<bytes.size() && bytes[offset]!='\r' && bytes[offset]!='\n') { ++offset; }
        row.size=int(offset-row.offset);
        if (offset<bytes.size()) {
            row.ending=(bytes[offset]=='\r' && offset+1<bytes.size() && bytes[offset+1]=='\n') ? 2 : 1;
            offset+=row.ending;
        }
        if (index_only) { continue; }
        const auto skip=[&](const QString& message) {
            active=false;
            row.excluded=true;
            ++source->excluded;
            if (source->diagnostics.size()<200) {
                source->diagnostics.append(QString("Line %1  ·  %2").arg(index+1).arg(message));
            }
        };
        const QString raw=source->text(index);
        const auto line=QStringView(raw).trimmed();
        if (stopped || line.isEmpty() || line==u"%") { active=false; continue; }
        if (!known && path.segments.empty() && line.startsWith('O',Qt::CaseInsensitive) && line.size()>1 &&
            std::all_of(line.begin()+1,line.end(),[](QChar c) { return c.isDigit(); })) { continue; }
        if (!profile.reset_lines.isEmpty() && profile.reset_lines.contains(line.toString())) {
            reset();
            continue;
        }
        if (read_header(line,profile,result.material)) { active=false; continue; }
        if (profile.parentheses && line.contains('(')) {
            auto matches=tool_comment.globalMatchView(line);
            while (matches.hasNext()) {
                const auto m=matches.next();
                if (m.captured(1).isEmpty()) { description=m.captured(2).trimmed(); }
                else {
                    bool ok=false;
                    const auto n=m.captured(2).trimmed().toInt(&ok);
                    if (ok) { path.tool=n; }
                }
            }
        }
        const auto b=scan(raw,profile);
        if (b.values[6]) { row.number=int(*b.values[6]); }
        if (b.check_at>=0) {
            row.checksum=true;
            row.checksum_valid=checksum(source->line(index).first(source->line(index).lastIndexOf('*')))==b.check_value;
            if ((!profile.xor_checksum || !row.checksum_valid) && source->diagnostics.size()<200) {
                source->diagnostics.append(QString("Line %1  ·  %2").arg(index+1).arg(row.checksum_valid ?
                    "Enable XOR checksums to edit this line" : "Unverified checksum. Editing is blocked"));
            }
        }
        if (b.incremental) { relative=*b.incremental; position_mode_known=true; }
        if (b.inches) { inches=*b.inches; units_known=true; }
        if (b.cancel_cycle) { cycle=false; reset(); }
        if (b.reset_position) { reset(); }
        if (b.invalid || cycle) {
            if (b.cycle) { cycle=true; }
            // Opaque motion can set a new feed without giving us a usable position.
            path.feed.reset();
            if (b.invalid && !b.arc && !b.cycle) {
                position_mode_known=false; units_known=false;
                path.spindle.reset(); path.tool.reset(); description.clear();
            }
            reset();
            skip(b.arc ? "Arc preserved" : cycle ? "Cycle preserved" : "Unrecognized instruction preserved");
            continue;
        }
        stopped=b.stop;
        if (b.values[5] || b.values[4]) { ++block; }
        if (b.values[5]) { path.tool=int(*b.values[5]); }
        if (b.values[4]) { path.spindle=*b.values[4]*profile.scale[4]; }
        const auto old_feed=path.feed;
        if (b.values[3]) { path.feed=*b.values[3]*profile.scale[3]; }
        if (b.motion!=Command::None) { motion=b.motion; }
        row.feed=path.feed;
        row.relative=relative;
        row.inches=inches;
        row.motion=motion;
        row.end=position();
        if (!b.values[0] && !b.values[1] && !b.values[2]) { active=false; continue; }
        if ((!profile.modal && b.motion==Command::None) || motion==Command::None || !position_mode_known || !units_known) {
            reset(); skip("Waiting for a known motion, units and positioning mode"); continue;
        }
        const auto start=position();
        const bool positioned=known==7;
        for (int j=0;j<3;++j) {
            if (!b.values[j]) { continue; }
            const double coord=*b.values[j]*profile.scale[j]*(inches ? 25.4 : 1);
            if (relative) { xyz[j]+=coord; }
            else { xyz[j]=coord; known|=1<<j; }
        }
        row.end=position();
        row.motion=motion;
        if (!finite_point(row.end)) { throw std::invalid_argument("Coordinates exceed the supported numeric range."); }
        const bool rapid=motion==Command::Rapid || motion==Command::Retract;
        if (rapid && (known&4)) {
            path.z_safe=std::max(path.z_safe.value_or(xyz[2]),xyz[2]);
        }
        if (!positioned || known!=7) {
            active=false;
            if (rapid) { after_rapid=true; }
            if (known==7) { append_unique(travel,row.end); }
            if (!rapid || relative) { skip("Waiting for an absolute XYZ position"); }
            continue;
        }
        const bool vertical=xyz[0]==start.x && xyz[1]==start.y && xyz[2]!=start.z;
        if (rapid || motion==Command::Plunge || (after_rapid && vertical && xyz[2]<start.z)) {
            active=false;
            append_unique(travel,start);
            append_unique(travel,row.end);
            after_rapid=rapid;
            if (!rapid) {
                plunge=path.feed;
                if (!path.plunge_feed) { path.plunge_feed=plunge; }
            } else { plunge.reset(); }
            continue;
        }
        after_rapid=false;
        if (same_point(start,row.end)) { active=false; continue; }
        if (b.fixed || old_feed!=path.feed) { active=false; }
        if (!active) {
            if (path.segments.empty()) { path.rapid_entry=std::move(travel); }
            else { path.rapid_segments.push_back(std::move(travel)); }
            travel.clear();
            const auto id=path.segments.size();
            path.segments.push_back({{store_point(start)},{block,path.tool,description,path.spindle,path.feed,plunge,id}});
            source->spans.push_back({index,index,start,row.end,relative,inches,b.values[3].has_value(),
                                     b.fixed,b.decimals,false,false,old_feed});
        }
        path.segments.back().points.push_back(store_point(row.end));
        auto& span=source->spans.back();
        span.modal_moves|=b.motion==Command::None;
        span.partial_axes|=!b.values[0] || !b.values[1] || !b.values[2];
        span.feed_on_every_move&=b.values[3].has_value();
        span.last=index;
        span.end=row.end;
        span.decimals=std::max(span.decimals,b.decimals);
        active=!b.fixed;
    }
    path.rapid_exit=std::move(travel);
    if (source->diagnostics.size()==200) { source->diagnostics.append("Showing the first 200 diagnostics."); }
    if (path.segments.empty()) { result.ambiguity="No complete linear XYZ path was recognized."; }
    return result;
}

ParseResult parse_gcode(const QByteArray& input,const GcodeProfile& profile) {
    return parse_input(input,profile,false);
}

ParseResult detect_program(const QByteArray& bytes,const std::vector<GcodeProfile>& profiles) {
    if (profiles.empty()) {
        auto result=parse_input(bytes,{},true);
        result.ambiguity="No profiles available. Create a profile to interpret this program.";
        return result;
    }
    ParseResult best;
    bool conflict=false;
    for (const auto& profile : profiles) {
        auto next=parse_gcode(bytes,profile);
        if (!best.program) { best=std::move(next); continue; }
        if (next.path.segments.empty()) { continue; }
        if (best.path.segments.empty()) { best=std::move(next); continue; }
        const auto& a=best.program->profile;
        if (!equal_geometry(next.path,best.path) || a.scale!=profile.scale || a.commands!=profile.commands ||
            a.fields!=profile.fields || a.order!=profile.order || a.decimals!=profile.decimals ||
            a.clearance_mm!=profile.clearance_mm || a.plunge_feed!=profile.plunge_feed ||
            a.number_step!=profile.number_step || a.xor_checksum!=profile.xor_checksum || a.separator!=profile.separator ||
            a.decimal!=profile.decimal || a.comment!=profile.comment || a.parentheses!=profile.parentheses ||
            a.modal!=profile.modal || a.omit_axes!=profile.omit_axes || a.explicit_plus!=profile.explicit_plus ||
            a.incremental!=profile.incremental || a.inches!=profile.inches || a.material_xyz!=profile.material_xyz ||
            a.header_prefixes!=profile.header_prefixes || a.reset_lines!=profile.reset_lines) {
            conflict=true;
        }
    }
    const auto& markers=best.program->profile.recognition_markers;
    if (!best.path.segments.empty() && !markers.isEmpty() &&
        std::none_of(markers.begin(),markers.end(),[&](const QString& m) { return best.program->indexed.contains(m.toUtf8()); })) {
        best.ambiguity="Profile markers are missing. Confirm the profile and axis directions.";
    }
    if (conflict) { best.ambiguity="Multiple profiles match with different interpretations. Choose a profile."; }
    return best;
}
} // namespace pathrefine
