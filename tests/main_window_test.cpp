#include "gui/main_window.hpp"

#include <QLabel>
#include <QtTest>

class MainWindowTest : public QObject {
    Q_OBJECT

private slots:
    void curvature_comb_direction() {
        QTemporaryDir directory;
        QVERIFY(directory.isValid());
        pathrefine::MainWindow window(directory.filePath("config.json"));
        auto* inward=window.findChild<QPushButton*>("combInward");
        auto* outward=window.findChild<QPushButton*>("combOutward");
        auto* scale=window.findChild<QDoubleSpinBox*>("combScale");
        auto* aa=window.findChild<QComboBox*>("antialiasing");
        QVERIFY(inward && outward && scale && aa);
        QVERIFY(outward->isChecked() && !inward->isChecked());
        QCOMPARE(window.view()->comb_scale(),-100.f);
        scale->setValue(3.);
        QCOMPARE(window.view()->comb_scale(),-3.f);
        inward->click();
        QVERIFY(inward->isChecked() && !outward->isChecked());
        QCOMPARE(window.view()->comb_scale(),3.f);
        aa->setCurrentIndex(0); // Recreate the viewport with the current direction.
        QCOMPARE(window.view()->comb_scale(),3.f);
        outward->click();
        QCOMPARE(window.view()->comb_scale(),-3.f);
        QCOMPARE(scale->value(),3.);
    }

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
