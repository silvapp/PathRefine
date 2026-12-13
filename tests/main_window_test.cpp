#include "gui/main_window.hpp"

#include <QLabel>
#include <QtTest>

class MainWindowTest : public QObject {
    Q_OBJECT

private slots:
    void application_name_and_version() {
        QTemporaryDir directory;
        QVERIFY(directory.isValid());
        QCoreApplication::setApplicationName("PathRefine");
        QCoreApplication::setApplicationVersion("1.23");
        pathrefine::MainWindow window(directory.filePath("config.json"));
        QCOMPARE(window.windowTitle(),"PathRefine 1.23");
        const auto* caption=window.findChild<QLabel*>("windowTitle");
        const auto* brand=window.findChild<QLabel*>("brand");
        QVERIFY(caption && brand);
        QCOMPARE(caption->text(),window.windowTitle());
        QCOMPARE(brand->text(),"PathRefine");
    }
};

QTEST_MAIN(MainWindowTest)
#include "main_window_test.moc"
