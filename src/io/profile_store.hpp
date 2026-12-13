#pragma once

#include "gcode_profile.hpp"
#include <QMap>

namespace pathrefine {

struct ProfileCatalog {
    QString directory;
    std::vector<GcodeProfile> profiles;
    QStringList warnings;
    QMap<QString,QByteArray> originals;

    void save(const std::vector<GcodeProfile>& edited) const;
};

QString profile_filename(const QString& name);
ProfileCatalog open_profiles(const QString& config_path);
std::vector<GcodeProfile> starter_profiles();

} // namespace pathrefine
