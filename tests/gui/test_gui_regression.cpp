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
void testReplayDataPreservationAndSingleRenderFlow() {
        CoreEngineAdapter engine;
        QCOMPARE(engine.replayFrameCount(), static_cast<std::size_t>(1));

        // 1. İlk koşu -> Duraklat -> Tekrar Başlat: geçmiş kareler silinmemeli
        engine.start();
        for (int i = 0; i < 10; ++i) {
            engine.step(0.05);
        }
        engine.pause();
        const std::size_t countAfterFirstRun = engine.replayFrameCount();
        QVERIFY(countAfterFirstRun >= 4);

        engine.start();
        QCOMPARE(engine.replayFrameCount(), countAfterFirstRun);
        for (int i = 0; i < 10; ++i) {
            engine.step(0.05);
        }
        engine.pause();
        const std::size_t countAfterSecondRun = engine.replayFrameCount();
        QVERIFY(countAfterSecondRun > countAfterFirstRun);
        QCOMPARE(engine.replayFrameAt(0)->timestampSec, 0.0);

        // 2. Replay girişi son karede başlamalı, çıkış + devamda kayıtlar korunmalı
        QVERIFY(engine.enterReplayMode());
        QCOMPARE(engine.currentReplayIndex(), countAfterSecondRun - 1);
        QVERIFY(engine.seekReplay(0));
        QCOMPARE(engine.currentReplaySnapshot()->simTime, 0.0);

        engine.exitReplayMode();
        QCOMPARE(engine.replayFrameCount(), countAfterSecondRun);

        engine.start();
        for (int i = 0; i < 6; ++i) {
            engine.step(0.05);
        }
        engine.pause();
        QVERIFY(engine.replayFrameCount() > countAfterSecondRun);
        QCOMPARE(engine.replayFrameAt(0)->timestampSec, 0.0);

        // 3. MainWindow tek çizim akışı + geri sarma grafik tutarlılığı
        MainWindow window;
        window.bindEngine(&engine);
        auto* slider = window.findChild<QSlider*>();
        QVERIFY(slider != nullptr);
        QVERIFY(slider->isEnabled());

        const int lastIdx = static_cast<int>(engine.replayFrameCount() - 1);
        QVERIFY(lastIdx >= 1);

        // bindEngine sonrası slider zaten lastIdx konumunda; 0'a çekerek Replay'i tetikle
        slider->setValue(0);
        QVERIFY(engine.isInReplayMode());
        QCOMPARE(engine.currentReplayIndex(), static_cast<std::size_t>(0));

#ifdef AEROGRID_HAS_TELEMETRY_QT
        auto* charts = window.findChild<ChartDashboard*>();
        QVERIFY(charts != nullptr);
        QCOMPARE(charts->batteryPointCount(), 1);

        // İleri sar: grafik tüm geçmişi yeniden kurmalı
        slider->setValue(lastIdx);
        const int pointsAtEnd = charts->batteryPointCount();
        QVERIFY(pointsAtEnd > 1);

        // Tekrar geriye 0. kareye sar: gelecekteki noktalar silinmeli
        slider->setValue(0);
        QCOMPARE(engine.currentReplayIndex(), static_cast<std::size_t>(0));
        QCOMPARE(charts->batteryPointCount(), 1);

        // Tekrar ileri sar: grafik geri gelmeli
        slider->setValue(lastIdx);
        QCOMPARE(charts->batteryPointCount(), pointsAtEnd);
#endif
    }

void testFlightModesFormationAndVisualAltitude() {
#ifdef AEROGRID_SOURCE_DIR
        const QString baseDir = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/";
        CoreEngineAdapter engine;
        QString err;
        QVERIFY2(engine.loadScenario(baseDir + "demo.json", err), qPrintable(err));

        // 1. t=0: İHA 1 Idle olmalı, ham Core kaydında sahte irtifa yazılmamalı
        const WorldSnapshot raw0 = engine.getCoreSnapshot();
        const GuiWorldSnapshot gui0 = engine.getSnapshot();
        bool foundRaw1 = false, foundGui1 = false;
        for (const auto& u : raw0.uavs) {
            if (u.id == 1) {
                foundRaw1 = true;
                QCOMPARE(u.flightMode, FlightMode::Idle);
                QCOMPARE(u.altitude, 0.0);
            }
        }
        for (const auto& u : gui0.uavs) {
            if (u.id == 1) {
                foundGui1 = true;
                QCOMPARE(u.mode, GuiFlightMode::Idle);
                QVERIFY(u.altitudeIsEstimated);
            }
        }
        QVERIFY(foundRaw1 && foundGui1);

        // 2. t=41s (820 * 0.05s): Demo İHA 1 Completed olmalı, formasyon aktif olmamalı
        engine.start();
        for (int i = 0; i < 820; ++i) {
            engine.step(0.05);
        }
        const GuiWorldSnapshot gui41 = engine.getSnapshot();
        bool uav1Completed = false;
        for (const auto& u : gui41.uavs) {
            if (u.id == 1) {
                uav1Completed = (u.mode == GuiFlightMode::Completed);
            }
        }
        QVERIFY(uav1Completed);
        QVERIFY(gui41.hasFormationStatus);
        QCOMPARE(gui41.formationStatus.selected, QStringLiteral("Circle"));
        QCOMPARE(gui41.formationStatus.applied, QStringLiteral("None"));
        QVERIFY(gui41.formationStatus.members.isEmpty());

        // 3. circle_patrol_relay.json: Aktif üyeler gerçek Navigation çıktısından gelmeli (tüm 6 İHA gibi gösterilmemeli)
        err.clear();
        QVERIFY2(engine.loadScenario(baseDir + "circle_patrol_relay.json", err), qPrintable(err));
        engine.start();
        int maxActiveMembers = 0;
        for (int i = 0; i < 1200; ++i) { // 60 sn
            engine.step(0.05);
            const auto st = engine.getSnapshot().formationStatus;
            if (st.applied == "Circle") {
                maxActiveMembers = qMax(maxActiveMembers, static_cast<int>(st.members.size()));
            }
        }
        QVERIFY(maxActiveMembers > 0);
        QVERIFY(maxActiveMembers < 6);
#endif
    }
    void testZoneAndObstacleGeometry() {
#ifdef AEROGRID_SOURCE_DIR
        const QString baseDir = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/";

        // 1. demo.json: nfz_2 dikdörtgen (406.96, 304.77, 56.72 x 69.06) ve obs_3 daire (79.64, 471.3, r=33.17)
        CoreEngineAdapter engine;
        QString err;
        QVERIFY2(engine.loadScenario(baseDir + "demo.json", err), qPrintable(err));

        const GuiWorldSnapshot snap = engine.getSnapshot();
        bool foundNfz2 = false;
        for (const auto& z : snap.zones) {
            if (z.sourceId == "nofly:nfz_2") {
                foundNfz2 = true;
                QCOMPARE(z.shape, ZoneShapeType::Rectangle);
                QCOMPARE(z.type, ZoneType::NoFly);
                QVERIFY(qAbs(z.rect.x() - 406.96) < 1e-2);
                QVERIFY(qAbs(z.rect.y() - 304.77) < 1e-2);
                QVERIFY(qAbs(z.rect.width() - 56.72) < 1e-2);
                QVERIFY(qAbs(z.rect.height() - 69.06) < 1e-2);
            }
        }
        QVERIFY(foundNfz2);

        bool foundObs3 = false;
        for (const auto& o : snap.obstacles) {
            if (o.sourceId == "obs:obs_3") {
                foundObs3 = true;
                QCOMPARE(o.shape, ZoneShapeType::Circle);
                QVERIFY(qAbs(o.center.x() - 79.64) < 1e-2);
                QVERIFY(qAbs(o.center.y() - 471.30) < 1e-2);
                QVERIFY(qAbs(o.radius - 33.17) < 1e-2);
            }
        }
        QVERIFY(foundObs3);

        // Sahne öğelerinin gerçek geometri ve konum kontrolü (çift toplama yok)
        TacticalMapScene scene;
        scene.renderWorld(snap);

        bool sceneHasRectNfz2 = false;
        bool sceneHasCircleObs3 = false;
        for (QGraphicsItem* item : scene.items()) {
            if (auto* zItem = dynamic_cast<ThreatZoneItem*>(item)) {
                if (zItem->sourceId() == "nofly:nfz_2") {
                    sceneHasRectNfz2 = true;
                    const QRectF sceneShape = zItem->mapRectToScene(zItem->shape().boundingRect());
                    QVERIFY(qAbs(sceneShape.x() - 406.96) < 1e-2);
                    QVERIFY(qAbs(sceneShape.y() - 304.77) < 1e-2);
                    QVERIFY(qAbs(sceneShape.width() - 56.72) < 1e-2);
                    QVERIFY(qAbs(sceneShape.height() - 69.06) < 1e-2);
                }
            } else if (auto* eItem = dynamic_cast<QGraphicsEllipseItem*>(item)) {
                const QRectF r = eItem->rect();
                if (qAbs(r.center().x() - 79.64) < 1e-2 && qAbs(r.center().y() - 471.30) < 1e-2) {
                    sceneHasCircleObs3 = (qAbs(r.width() - 66.34) < 1e-1);
                }
            }
        }
        QVERIFY(sceneHasRectNfz2);
        QVERIFY(sceneHasCircleObs3);

        // Katman kapalıyken eklenen yeni tehdit de gizli kalmalı
        scene.setShowThreatZones(false);
        GuiWorldSnapshot updated = snap;
        ZoneSnapshot extra;
        extra.id = 999;
        extra.sourceId = "radar:live-hidden";
        extra.type = ZoneType::Radar;
        extra.shape = ZoneShapeType::Circle;
        extra.center = QPointF(200.0, 200.0);
        extra.radius = 40.0;
        updated.zones.push_back(extra);
        scene.renderWorld(updated);

        bool foundHiddenExtra = false;
        for (QGraphicsItem* item : scene.items()) {
            if (auto* zItem = dynamic_cast<ThreatZoneItem*>(item)) {
                if (zItem->sourceId() == "radar:live-hidden") {
                    foundHiddenExtra = true;
                    QVERIFY(!zItem->isVisible());
                }
            }
        }
        QVERIFY(foundHiddenExtra);

        // 2. obstacle_test.json: 3 dairesel engel + 2 dikdörtgen No-Fly ve hayalet öğe temizliği
        err.clear();
        QVERIFY2(engine.loadScenario(baseDir + "obstacle_test.json", err), qPrintable(err));
        const GuiWorldSnapshot obsSnap = engine.getSnapshot();
        scene.setShowThreatZones(true);
        scene.renderWorld(obsSnap);

        int circleObsCount = 0;
        int rectNfzCount = 0;
        for (const auto& o : obsSnap.obstacles) {
            if (o.shape == ZoneShapeType::Circle && o.radius > 0.0) ++circleObsCount;
        }
        for (const auto& z : obsSnap.zones) {
            if (z.type == ZoneType::NoFly && z.shape == ZoneShapeType::Rectangle &&
                z.rect.width() > 0.0 && z.rect.height() > 0.0) {
                ++rectNfzCount;
            }
        }
        QCOMPARE(circleObsCount, 3);
        QCOMPARE(rectNfzCount, 2);

        // Eski senaryodan hayalet öğe kalmamalı
        // Eski senaryodan hayalet öğe kalmamalı ve ortak ID (nfz_2) yeni geometriye güncellenmeli
        for (QGraphicsItem* item : scene.items()) {
            if (auto* zItem = dynamic_cast<ThreatZoneItem*>(item)) {
                QVERIFY(zItem->sourceId() != "radar:live-hidden");
                if (zItem->sourceId() == "nofly:nfz_2") {
                    const QRectF sceneShape = zItem->mapRectToScene(zItem->shape().boundingRect());
                    // demo.json'daki (406.96, 304.77) eski konumunda kalmamalı
                    QVERIFY(qAbs(sceneShape.x() - 406.96) > 1.0 || qAbs(sceneShape.y() - 304.77) > 1.0);
                }
            }
        }
#endif
    }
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