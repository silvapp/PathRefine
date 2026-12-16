#include "gui/controller.hpp"
#include "gui/main_window.hpp"

#include <QLabel>
#include <QtTest>

class MainWindowTest : public QObject {
    Q_OBJECT

private slots:
    void checked_comb_refreshes_after_filtering_and_loading() {
        QTemporaryDir directory;
        QVERIFY(directory.isValid());
        pathrefine::MainWindow window(directory.filePath("config.json"));
        auto* show=window.findChild<QCheckBox*>("showCurvatureComb");
        auto* calculate=window.findChild<QPushButton*>("calculateCurvatureComb");
        QVERIFY(show && calculate);
        QSignalSpy finished(&window,&pathrefine::MainWindow::operation_finished);
        window.controller()->import_file(QFINDTESTDATA("../Toolpath_Testing/noisy_3d_bowed_square.prg"));
        QTRY_COMPARE(finished.size(),1);
        QVERIFY(finished.last().first().toBool());
        calculate->click();
        QTRY_VERIFY(show->isChecked());
        QSignalSpy toggled(show,&QCheckBox::toggled);
        std::size_t path_vertices=0;
        connect(&window,&pathrefine::MainWindow::operation_finished,this,[&] {
            path_vertices=window.view()->vertex_count();
        });
        for (int run=0; run<2; ++run) {
            window.controller()->filter();
            QTRY_COMPARE(finished.size(),run+2);
            QVERIFY(finished.last().first().toBool());
            QTRY_VERIFY(window.view()->vertex_count()>path_vertices);
            QVERIFY(show->isChecked() && show->isEnabled());
            QCOMPARE(toggled.size(),0);
        }
        QVERIFY(window.document().cached);
        const auto previous_vertices=window.view()->vertex_count();
        window.controller()->import_file(QFINDTESTDATA("../Toolpath_Testing/planar_wave_g2_continuity.nc"));
        QTRY_COMPARE(finished.size(),4);
        QVERIFY(finished.last().first().toBool());
        QTRY_VERIFY(window.view()->vertex_count()>path_vertices);
        QVERIFY(window.view()->vertex_count()!=previous_vertices);
        QVERIFY(show->isChecked() && show->isEnabled());
        QCOMPARE(toggled.size(),0);

        show->click();
        window.controller()->filter();
        QTRY_COMPARE(finished.size(),5);
        QVERIFY(finished.last().first().toBool());
        QVERIFY(!show->isChecked() && !show->isEnabled());
        QCOMPARE(calculate->text(),QString("Calculate comb"));
    }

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
