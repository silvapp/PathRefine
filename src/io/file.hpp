#pragma once

#include <QSaveFile>
#include <stdexcept>

namespace pathrefine {

// Keep file errors in English even when the OS returns localized diagnostics.
inline void write_file_atomically(const QString& filename,const QByteArray& contents) {
    QSaveFile file(filename);
    if (!file.open(QIODevice::WriteOnly)) {
        throw std::runtime_error(QString("Cannot open \"%1\" for writing. Check the folder and write permissions.").arg(filename).toStdString());
    }
    if (file.write(contents)!=contents.size()) {
        throw std::runtime_error(QString("Cannot write \"%1\". Check the available disk space.").arg(filename).toStdString());
    }
    if (!file.commit()) {
        throw std::runtime_error(QString("Cannot save \"%1\". Check whether another program has locked the file.").arg(filename).toStdString());
    }
}

} // namespace pathrefine
