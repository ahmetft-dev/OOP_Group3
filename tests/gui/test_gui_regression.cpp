#include <QtTest/QtTest>
#include <QCheckBox>
#include <QDir>
#include <QSlider>

#include "gui/ControlPanelDock.h"
#include "gui/CoreEngineAdapter.h"
#include "gui/MainWindow.h"
#include "gui/TacticalMapScene.h"

class GuiRegressionTest : public QObject {
    Q_OBJECT

private slots:
    void testScenarioLoading() {
        CoreEngineAdapter engine;
        QString err;

        QVERIFY(!engine.loadScenario("", err));
        QVERIFY(!err.isEmpty());

        err.clear();
        QVERIFY(!engine.loadScenario("non_existent_scenario_12345.json", err));
        QVERIFY(!err.isEmpty());

#ifdef AEROGRID_SOURCE_DIR
        QDir scenarioDir(QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios");
        const QStringList jsonFiles = scenarioDir.entryList({"*.json"}, QDir::Files);
        if (!jsonFiles.isEmpty()) {
            err.clear();
            const QString validPath = scenarioDir.filePath(jsonFiles.first());
            QVERIFY2(engine.loadScenario(validPath, err), qPrintable(err));
            QVERIFY(!engine.getSnapshot().uavs.isEmpty());
        }
#endif
    }

    void testFormationSwitching() {
        CoreEngineAdapter engine;

        engine.setFormation("V-Formation");
        QCOMPARE(engine.currentFormation(), QStringLiteral("V-Formation"));

        engine.setFormation("Circle");
        QCOMPARE(engine.currentFormation(), QStringLiteral("Circle"));

        engine.setFormation("None");
        QCOMPARE(engine.currentFormation(), QStringLiteral("None"));
    }

    void testReplaySeekAndConsistency() {
        CoreEngineAdapter engine;
        engine.start();
        for (int i = 0; i < 10; ++i) {
            engine.step(0.05);
        }
        engine.pause();

        QVERIFY(engine.replayFrameCount() >= 2);
        QVERIFY(engine.enterReplayMode());
        QVERIFY(engine.isInReplayMode());

        QVERIFY(engine.seekReplay(0));
        const auto firstSnap = engine.currentReplaySnapshot();
        QVERIFY(firstSnap.has_value());

        const std::size_t lastIdx = engine.replayFrameCount() - 1;
        QVERIFY(engine.seekReplay(lastIdx));
        const auto lastSnap = engine.currentReplaySnapshot();
        QVERIFY(lastSnap.has_value());
        QVERIFY(lastSnap->simTime >= firstSnap->simTime);

        // Replay sırasında MainWindow seçimi canlı veriye dönmemeli
        MainWindow window;
        window.bindEngine(&engine);
        auto* scene = window.findChild<TacticalMapScene*>();
        QVERIFY(scene != nullptr);

        emit scene->uavSelected(1);
        QVERIFY(engine.isInReplayMode());

        engine.exitReplayMode();
        QVERIFY(!engine.isInReplayMode());
    }

    void testResetState() {
        CoreEngineAdapter engine;
        engine.start();
        for (int i = 0; i < 6; ++i) {
            engine.step(0.05);
        }
        QVERIFY(engine.enterReplayMode());

        engine.reset();
        QVERIFY(!engine.isRunning());
        QVERIFY(!engine.isInReplayMode());
        QCOMPARE(engine.getSnapshot().simTime, 0.0);
    }

    void testUavSelectionAndMapLayers() {
        CoreEngineAdapter engine;
        MainWindow window;
        window.bindEngine(&engine);

        auto* scene = window.findChild<TacticalMapScene*>();
        auto* panel = window.findChild<ControlPanelDock*>();
        auto* slider = window.findChild<QSlider*>();
        QVERIFY(scene != nullptr);
        QVERIFY(panel != nullptr);
        QVERIFY(slider != nullptr);

        // İHA seçimi
        scene->setSelectedUavId(1);
        emit scene->uavSelected(1);

        // Harita katman checkbox'larını kapat/aç
        const auto checkboxes = panel->findChildren<QCheckBox*>();
        QVERIFY(!checkboxes.isEmpty());
        for (auto* cb : checkboxes) {
            const bool initial = cb->isChecked();
            cb->setChecked(!initial);
            cb->setChecked(initial);
        }

        // Aktif mod değişimi
        panel->setActiveMode(InteractionMode::Pan);
        panel->setActiveMode(InteractionMode::SetWaypoint);
        panel->setActiveMode(InteractionMode::Select);
    }
};

QTEST_MAIN(GuiRegressionTest)
#include "test_gui_regression.moc"