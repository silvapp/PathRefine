#include "profile_store.hpp"
#include "file.hpp"

#include <QCoreApplication>
#include <QDir>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLockFile>
#include <QRegularExpression>
#include <QSet>
#include <QTemporaryDir>

namespace pathrefine {
namespace {

void require(bool ok,const QString& message) {
    if (!ok) { throw std::runtime_error(message.toStdString()); }
}

QJsonObject profile_data(const GcodeProfile& p) {
    const auto array=[](const auto& items) {
        QJsonArray result;
        for (const auto& item : items) { result.append(item); }
        return result;
    };
    QJsonObject data{{"name",p.name},{"commands",array(p.commands)},{"fields",array(p.fields)},{"scale",array(p.scale)},
        {"order",p.order},{"separator",p.separator},{"decimal",p.decimal},{"comment",p.comment},
        {"parentheses",p.parentheses},{"modal",p.modal},{"omit_axes",p.omit_axes},{"explicit_plus",p.explicit_plus},
        {"incremental",p.incremental},{"inches",p.inches},{"decimals",p.decimals},{"number_step",p.number_step},
        {"xor_checksum",p.xor_checksum},{"header_prefixes",array(p.header_prefixes)},{"reset_lines",array(p.reset_lines)},
        {"material_xyz",array(p.material_xyz)},{"recognition_markers",array(p.recognition_markers)}};
    if (p.clearance_mm) { data["clearance_mm"]=*p.clearance_mm; }
    if (p.plunge_feed) { data["plunge_feed"]=*p.plunge_feed; }
    return data;
}

GcodeProfile decode(const QByteArray& bytes) {
    const auto json=QJsonDocument::fromJson(bytes);
    require(json.isObject(),"Expected a JSON object.");
    const auto data=json.object();
    const auto list=[&](const QString& key) {
        const auto array=data[key].toArray();
        require(data[key].isArray(),"Expected a list for "+key);
        QStringList result;
        for (const auto& item : array) {
            require(item.isString(),"Expected text in "+key);
            result.append(item.toString());
        }
        return result;
    };
    const auto strings=[&](const QString& key,auto& destination) {
        const auto values=list(key);
        require(values.size()==qsizetype(destination.size()),"Wrong number of entries in "+key);
        std::copy(values.begin(),values.end(),destination.begin());
    };
    GcodeProfile p;
    strings("commands",p.commands);
    strings("fields",p.fields);
    strings("material_xyz",p.material_xyz);
    p.header_prefixes=list("header_prefixes");
    p.reset_lines=list("reset_lines");
    p.recognition_markers=list("recognition_markers");
    const auto scale=data["scale"].toArray();
    require(scale.size()==5,"Expected five scale factors.");
    for (int j=0;j<5;++j) { p.scale[j]=scale[j].toDouble(); }
    p.name=data["name"].toString();
    p.order=data["order"].toString();
    p.separator=data["separator"].toString();
    p.decimal=data["decimal"].toString();
    p.comment=data["comment"].toString();
    p.parentheses=data["parentheses"].toBool();
    p.modal=data["modal"].toBool();
    p.omit_axes=data["omit_axes"].toBool();
    p.explicit_plus=data["explicit_plus"].toBool();
    p.incremental=data["incremental"].toBool();
    p.inches=data["inches"].toBool();
    p.decimals=data["decimals"].toInt();
    p.number_step=data["number_step"].toInt();
    p.xor_checksum=data["xor_checksum"].toBool();
    if (data.contains("clearance_mm")) { p.clearance_mm=data["clearance_mm"].toDouble(); }
    if (data.contains("plunge_feed")) { p.plunge_feed=data["plunge_feed"].toDouble(); }
    // A missing or mistyped field must never silently change the machine rules.
    require(profile_data(p)==data,"Incomplete profile, unknown key or invalid field type.");
    const auto error=p.error();
    require(error.isEmpty(),error);
    return p;
}

QString templates_path() {
    return QDir(QCoreApplication::applicationDirPath()).filePath("profile-templates");
}

ProfileCatalog read_directory(const QDir& dir) {
    require(dir.exists() && dir.isReadable(),"Cannot read profile folder "+dir.path());
    ProfileCatalog result;
    result.directory=dir.absolutePath();
    QSet<QString> names;
    for (const auto& file : dir.entryList({"*.prp"},QDir::Files|QDir::NoSymLinks,QDir::Name|QDir::IgnoreCase)) {
        try {
            QFile input(dir.filePath(file));
            require(input.open(QIODevice::ReadOnly),"Cannot read file.");
            const auto bytes=input.readAll();
            auto p=decode(bytes);
            const auto key=profile_filename(p.name).toCaseFolded();
            require(!names.contains(key),"Duplicate profile name or filename.");
            names.insert(key);
            result.originals.insert(file,bytes);
            result.profiles.push_back(std::move(p));
        } catch (const std::exception& e) {
            result.warnings.append(file+" — "+QString::fromUtf8(e.what()));
        }
    }
    return result;
}
} // namespace

QString profile_filename(const QString& name) {
    auto stem=name.trimmed().normalized(QString::NormalizationForm_C);
    stem.replace(QRegularExpression(R"([<>:"/\\|?*\x00-\x1f])"),"-");
    stem.remove(QRegularExpression("[. ]+$"));
    if (stem.isEmpty() || stem.startsWith('.') ||
        stem.contains(QRegularExpression(R"(^(CON|PRN|AUX|NUL|COM[1-9]|LPT[1-9])(\.|$))",QRegularExpression::CaseInsensitiveOption))) {
        stem.prepend('_');
    }
    return stem+".prp";
}

std::vector<GcodeProfile> starter_profiles() {
    auto templates=read_directory(QDir(templates_path()));
    require(templates.warnings.isEmpty(),templates.warnings.join('\n'));
    require(!templates.profiles.empty(),"Missing starter profile files.");
    return std::move(templates.profiles);
}

ProfileCatalog open_profiles(const QString& config_path) {
    const QDir parent=QFileInfo(config_path).absoluteDir();
    const QDir dir(parent.filePath("profiles"));
    if (!dir.exists()) {
        require(QDir().mkpath(parent.path()),"Cannot create settings folder.");
        QTemporaryDir stage(parent.filePath(".profiles-XXXXXX"));
        require(stage.isValid(),"Cannot create the profiles folder.");
        for (const auto& p : starter_profiles()) {
            write_file_atomically(stage.filePath(profile_filename(p.name)),QJsonDocument(profile_data(p)).toJson());
        }
        require(QDir().rename(stage.path(),dir.path()) || dir.exists(),"Cannot initialize profiles.");
    }
    return read_directory(dir);
}

void ProfileCatalog::save(const std::vector<GcodeProfile>& edited) const {
    const QDir dir(directory);
    QLockFile lock(dir.filePath(".profiles.lock"));
    require(lock.tryLock(),"Cannot lock the profiles folder. Check permissions or close other editors.");
    const auto latest=read_directory(dir);
    require(latest.originals==originals,"Profile files changed on disk. Reopen the configurator.");
    QMap<QString,QByteArray> files;
    QSet<QString> names;
    for (const auto& p : edited) {
        const auto error=p.error();
        require(error.isEmpty(),error);
        const auto file=profile_filename(p.name);
        require(!names.contains(file.toCaseFolded()),"Choose unique profile names and filenames.");
        names.insert(file.toCaseFolded());
        const auto data=profile_data(p);
        // Keep hand-formatted JSON byte-for-byte when the rules did not change.
        const auto original=originals.constFind(file);
        files.insert(file,original!=originals.cend() && QJsonDocument::fromJson(*original).object()==data
            ? *original : QJsonDocument(data).toJson());
    }

    // Only move files successfully loaded by this editor. Keep unreadable,
    // unrelated and newly added files intact, including on partial failures.
    QTemporaryDir stage(dir.filePath(".save-XXXXXX"));
    require(stage.isValid(),"Cannot stage profile changes.");
    QStringList moved,written;
    try {
        for (auto it=originals.begin();it!=originals.end();++it) {
            if (files.value(it.key())==it.value()) { files.remove(it.key()); continue; }
            require(QFile::rename(dir.filePath(it.key()),stage.filePath(it.key())),"Cannot replace "+it.key());
            moved.append(it.key());
        }
        for (auto it=files.begin();it!=files.end();++it) {
            const auto path=dir.filePath(it.key());
            require(!QFileInfo::exists(path) && !QFileInfo(path).isSymLink(),"File already exists: "+it.key());
            write_file_atomically(path,it.value());
            written.append(it.key());
        }
    } catch (...) {
        for (const auto& file : written) { QFile::remove(dir.filePath(file)); }
        for (const auto& file : moved) {
            if (!QFile::rename(stage.filePath(file),dir.filePath(file))) { stage.setAutoRemove(false); }
        }
        require(stage.autoRemove(),"Could not restore every profile. Backups are in "+stage.path());
        throw;
    }
}

} // namespace pathrefine
