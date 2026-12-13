#include "core/config.hpp"

#include <QtTest>

using namespace pathrefine;

class ConfigTest : public QObject {
    Q_OBJECT

private slots:
    void default_pipeline() {
        const std::vector<FilterStage> expected{
            {true,CornerDetectionOptions{.025,30}},
            {false,CornerRoundingOptions{.01,.001}},
            {true,NoiseOptions{.025}},
            {true,AdaptiveOptions{.001}},
            {true,CollinearOptions{.001}}
        };
        QCOMPARE(stages_to_json(config_from_json({}).stages),stages_to_json(expected));
    }

    void saved_pipeline_overrides_defaults() {
        AppConfig config;
        config.stages[0].enabled=false;
        config.stages[1].enabled=true;
        config.stages[2].options=NoiseOptions{.01};
        const auto restored=config_from_json(config_to_json(config));
        QCOMPARE(stages_to_json(restored.stages),stages_to_json(config.stages));
    }
};

QTEST_APPLESS_MAIN(ConfigTest)
#include "config_test.moc"
