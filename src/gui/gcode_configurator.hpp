#pragma once

#include "io/gcode.hpp"
#include "io/profile_store.hpp"
#include <QDialog>

namespace pathrefine {

class GcodeConfigurator final : public QDialog {
public:
    GcodeConfigurator(QWidget* parent,std::shared_ptr<const SourceProgram> program,
                      const ProfileCatalog& catalog,const QString& reason);
    ~GcodeConfigurator() override;
    bool applied() const;
    const ParseResult& program() const;
    std::vector<GcodeProfile> profiles() const;

private:
    struct Editor;
    std::unique_ptr<Editor> editor_;
};

bool confirm_travel(QWidget& parent,const ProgramExport& output);

} // namespace pathrefine
