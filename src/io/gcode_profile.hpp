#pragma once

#include <QStringList>
#include <array>
#include <optional>
#include <vector>

namespace pathrefine {

enum class Command { Rapid, Linear, Plunge, Retract, Absolute, Incremental, Millimeters, Inches, None };
enum class Field { X, Y, Z, Feed, Spindle, Tool, Number, None };

struct GcodeProfile {
    QString name;
    std::array<QString,8> commands{};
    // A numeric column such as @1 counts bare numbers after the command.
    std::array<QString,7> fields{};
    std::array<double,5> scale{1,1,1,1,1};
    QString order="XYZF",separator=" ",decimal=".",comment=";";
    bool parentheses=true,modal=true,omit_axes=true,explicit_plus=false;
    bool incremental=false,inches=false;
    QStringList header_prefixes,reset_lines,recognition_markers;
    std::array<QString,3> material_xyz{};
    int decimals=-1,number_step=0;
    bool xor_checksum=false;
    std::optional<double> clearance_mm,plunge_feed;

    QString command(Command c) const { return commands.at(int(c)); }
    QString field(Field f) const { return fields.at(int(f)); }
    QString error() const;
};

QStringList command_names();
QStringList field_names();
void learn_example(GcodeProfile& profile,QStringView line,QStringView selection,int role,int start=-1);

} // namespace pathrefine
