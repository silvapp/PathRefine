#include "gui/main_window.hpp"
#include "gui/controller.hpp"
#include "gui/theme.hpp"
#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QFileInfo>
#include <QMessageBox>
#include <QTimer>

int main(int argc,char* argv[]) {
    QApplication app(argc,argv);
    QCoreApplication::setApplicationName("PathRefine");
    QCoreApplication::setOrganizationName("PathRefine");
    QCoreApplication::setApplicationVersion(PATHREFINE_VERSION);
    pathrefine::configure_appearance(app);
    QCommandLineParser parser; parser.setApplicationDescription("Native G-code toolpath refinement");
    parser.addHelpOption(); parser.addVersionOption();
    parser.addOption({"config","Read and save settings in this JSON file.","file"});
    parser.addPositionalArgument("file","G-code file to open.","[file]"); parser.process(app);
#ifdef PATHREFINE_APPIMAGE
    const QFileInfo image(qEnvironmentVariable("APPIMAGE"));
    if (!image.isAbsolute()) {
        QMessageBox::critical(nullptr,"PathRefine","Cannot locate the AppImage. Launch the .AppImage file directly.");
        return 1;
    }
    const auto directory=image.absoluteDir();
    const auto config=parser.isSet("config") ? parser.value("config") : directory.filePath("config.json");
    if (!QFileInfo::exists(config)) {
        try { pathrefine::save_config(config,{}); }
        catch (const std::exception& error) {
            QMessageBox::critical(nullptr,"PathRefine",QString("Cannot create %1\n%2").arg(config,QString::fromUtf8(error.what())));
            return 1;
        }
    }
#else
    const auto config=parser.isSet("config") ? parser.value("config") : pathrefine::default_config_path();
#endif
    pathrefine::MainWindow window(config);
    window.show();
    if (!parser.positionalArguments().isEmpty()) {
        const auto filename=parser.positionalArguments().front();
        QTimer::singleShot(0,&window,[&window,filename] { window.controller()->import_file(filename); });
    }
    return app.exec();
}
