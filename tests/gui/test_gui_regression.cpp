#include <QtTest/QtTest>
#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QFile>
#include <QGraphicsEllipseItem>
#include <QItemSelectionModel>
#include <QLabel>
#include <QSlider>
#include <QTableView>
#include <QTemporaryFile>
#include <QTimer>
#include <type_traits>

#include "gui/ControlPanelDock.h"
#include "gui/CoreEngineAdapter.h"
#include "gui/MainWindow.h"
#include "gui/TacticalMapScene.h"
#include "gui/ThreatZoneItem.h"
#include "gui/UAVGraphicsItem.h"

namespace {

template <typename T, typename = void>
struct TestHasSelectedFormation : std::false_type {};
template <typename T>
struct TestHasSelectedFormation<
    T, std::void_t<decltype(std::declval<const T&>().selectedFormation)>> : std::true_type {};

template <typename T, typename = void>
struct TestHasLandedAtBase : std::false_type {};
template <typename T>
struct TestHasLandedAtBase<
    T, std::void_t<decltype(std::declval<const T&>().landedAtBase)>> : std::true_type {};

void stopWindowTimers(MainWindow& window) {
    for (auto* t : window.findChildren<QTimer*>()) {
        t->stop();
    }
}

QString readSelectedUavInfoText(ControlPanelDock* panel) {
    if (!panel) return {};
    for (auto* lbl : panel->findChildren<QLabel*>()) {
        const QString txt = lbl->text();
        if (txt.contains("ID: U") || txt.contains("İHA seçilmedi.")) {
            return txt;
        }
    }
    return {};
}

QString readActiveModeText(ControlPanelDock* panel) {
    if (!panel) return {};
    for (auto* lbl : panel->findChildren<QLabel*>()) {
        const QString txt = lbl->text();
        if (txt.startsWith("Aktif Mod:")) {
            return txt;
        }
    }
    return {};
}

int findSelectedMapUavId(TacticalMapScene* scene) {
    if (!scene) return -1;
    for (QGraphicsItem* item : scene->items()) {
        if (auto* uavItem = dynamic_cast<UAVGraphicsItem*>(item)) {
            if (uavItem->isSelected()) {
                const QString tip = uavItem->toolTip();
                const int hashPos = tip.indexOf('#');
                if (hashPos >= 0) {
                    const int nlPos = tip.indexOf('\n', hashPos);
                    const QString numStr = (nlPos > hashPos)
                        ? tip.mid(hashPos + 1, nlPos - hashPos - 1).trimmed()
                        : tip.mid(hashPos + 1).trimmed();
                    bool ok = false;
                    const int id = numStr.toInt(&ok);
                    if (ok) return id;
                }
            }
        }
    }
    return -1;
}

QString selectedTableUavText(QTableView* table) {
    if (!table || !table->model() || !table->selectionModel()) return {};
    const auto rows = table->selectionModel()->selectedRows();
    if (rows.isEmpty()) return {};
    return table->model()->index(rows.first().row(), 0).data(Qt::DisplayRole).toString().trimmed();
}

} // namespace

class GuiRegressionTest : public QObject {
    Q_OBJECT

private slots:
    void testLandedAtBaseGuiRendering() {
        GuiUAVSnapshot landed;
        landed.id = 1;
        landed.type = GuiUAVType::Recon;
        landed.position = QPointF(40.0, 300.0);
        landed.altitude = 0.0;
        landed.altitudeIsEstimated = false;
        landed.landedAtBase = true;
        landed.battery = 12.0;
        landed.mode = GuiFlightMode::Completed;
        landed.comm = GuiCommStatus::Connected;

        ControlPanelDock panel;
        panel.updateSelectedUav(&landed);
        const QString info = readSelectedUavInfoText(&panel);
        QVERIFY(info.contains("Landed at base"));
        QVERIFY(info.contains("0 m"));

        UAVGraphicsItem item(1);
        item.updateFromSnapshot(landed);
        QVERIFY(item.toolTip().contains("Landed at base"));
        QVERIFY(item.toolTip().contains("0 m"));
    }

    void testCrossBranchCircle5AndLowBatteryRtl() {
#ifdef AEROGRID_SOURCE_DIR
        const QString baseDir = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/";

        // 1. demo_circle_5uav_turn.json (34 s = 680 adım)
        const QString circle5Path = baseDir + "demo_circle_5uav_turn.json";
        if (QFile::exists(circle5Path)) {
            CoreEngineAdapter engine;
            QString err;
            QVERIFY2(engine.loadScenario(circle5Path, err), qPrintable(err));
            engine.start();
            for (int i = 0; i < 680; ++i) {
                engine.step(0.05);
            }
            engine.pause();

            const GuiWorldSnapshot live34 = engine.getSnapshot();
            QCOMPARE(live34.formationStatus.applied, QStringLiteral("Circle"));
            QCOMPARE(live34.formationStatus.members.size(), 5);

            if constexpr (TestHasSelectedFormation<RecordedFrame>::value) {
                QVERIFY(engine.enterReplayMode());
                const auto rep34 = engine.currentReplaySnapshot();
                QVERIFY(rep34.has_value());
                QVERIFY(rep34->hasFormationStatus);
                QCOMPARE(rep34->formationStatus.applied, live34.formationStatus.applied);
                QCOMPARE(rep34->formationStatus.members, live34.formationStatus.members);
            }
        }

        // 2. low_battery_rtl.json (125 s = 2500 adım)
        const QString rtlPath = baseDir + "low_battery_rtl.json";
        if (QFile::exists(rtlPath)) {
            CoreEngineAdapter engine;
            QString err;
            QVERIFY2(engine.loadScenario(rtlPath, err), qPrintable(err));
            engine.start();
            for (int i = 0; i < 2500; ++i) {
                engine.step(0.05);
            }
            engine.pause();

            if constexpr (TestHasLandedAtBase<UAVSnapshot>::value) {
                const GuiWorldSnapshot live125 = engine.getSnapshot();
                QVERIFY(engine.enterReplayMode());
                const auto rep125 = engine.currentReplaySnapshot();
                QVERIFY(rep125.has_value());

                auto checkLanded = [](const GuiWorldSnapshot& s, int id) {
                    bool found = false;
                    for (const auto& u : s.uavs) {
                        if (u.id == id) {
                            found = true;
                            QVERIFY(u.landedAtBase);
                            QCOMPARE(u.altitude, 0.0);
                            QVERIFY(!u.altitudeIsEstimated);
                        }
                    }
                    QVERIFY(found);
                };
                checkLanded(live125, 1);
                checkLanded(live125, 2);
                checkLanded(*rep125, 1);
                checkLanded(*rep125, 2);
            }
        }
#endif
    }

    void testAcceptanceReplaySelectionAndResetFlow() {
#ifdef AEROGRID_SOURCE_DIR
        const QString baseDir = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/";
        CoreEngineAdapter engine;
        QString err;
        QVERIFY2(engine.loadScenario(baseDir + "demo.json", err), qPrintable(err));

        // 1. Başlangıç kontrolü: 6 İHA, 3 radar, 2 No-Fly, 4 engel, t=0, Circle
        const GuiWorldSnapshot s0 = engine.getSnapshot();
        QCOMPARE(s0.uavs.size(), 6);
        int radarCount0 = 0, nfzCount0 = 0;
        for (const auto& z : s0.zones) {
            if (z.type == ZoneType::Radar) ++radarCount0;
            else if (z.type == ZoneType::NoFly) ++nfzCount0;
        }
        QCOMPARE(radarCount0, 3);
        QCOMPARE(nfzCount0, 2);
        QCOMPARE(s0.obstacles.size(), 4);

        const auto frame0 = engine.replayFrameAt(0);
        QVERIFY(frame0.has_value());
        QCOMPARE(frame0->timestampSec, 0.0);
        QCOMPARE(s0.formationStatus.selected, QStringLiteral("Circle"));

        MainWindow window;
        stopWindowTimers(window);
        window.bindEngine(&engine);

        auto* scene = window.findChild<TacticalMapScene*>();
        auto* slider = window.findChild<QSlider*>();
        auto* table = window.findChild<QTableView*>();
        auto* panel = window.findChild<ControlPanelDock*>();
        auto* formCombo = panel ? panel->findChild<QComboBox*>() : nullptr;
        QVERIFY(scene != nullptr);
        QVERIFY(slider != nullptr);
        QVERIFY(table != nullptr);
        QVERIFY(panel != nullptr);
        QVERIFY(formCombo != nullptr);

        // 2. 820 adım -> Pause + 1 adım -> 41 s kalmalı -> V seç + alan ekle + 40 adım -> 43 s
        engine.start();
        for (int i = 0; i < 820; ++i) {
            engine.step(0.05);
            if ((i + 1) % 5 == 0) {
                window.refreshSnapshot();
            }
        }
        engine.pause();
        engine.step(0.05);
        QVERIFY(qAbs(engine.getSnapshot().simTime - 41.0) < 1e-6);

        engine.start();
        engine.setFormation("V-Formation");

        ZoneSnapshot extraNfz;
        extraNfz.type = ZoneType::NoFly;
        extraNfz.shape = ZoneShapeType::Circle;
        extraNfz.center = QPointF(760.0, 650.0);
        extraNfz.radius = 50.0;
        engine.addNoFlyZone(extraNfz);

        ZoneSnapshot extraRadar;
        extraRadar.type = ZoneType::Radar;
        extraRadar.shape = ZoneShapeType::Circle;
        extraRadar.center = QPointF(710.0, 660.0);
        extraRadar.radius = 50.0;
        extraRadar.cost = 50.0;
        engine.addThreat(extraRadar);

        for (int i = 0; i < 40; ++i) {
            engine.step(0.05);
            window.refreshSnapshot();
        }
        engine.pause();
        window.refreshSnapshot();

        QVERIFY(qAbs(engine.getSnapshot().simTime - 43.0) < 1e-6);

        const std::size_t frameCount = engine.replayFrameCount();
        auto findNearestFrame = [&](double targetSec) -> int {
            int bestIdx = 0;
            double bestDiff = 1e9;
            for (std::size_t i = 0; i < frameCount; ++i) {
                const auto f = engine.replayFrameAt(i);
                if (!f.has_value()) continue;
                const double diff = qAbs(f->timestampSec - targetSec);
                if (diff < bestDiff) {
                    bestDiff = diff;
                    bestIdx = static_cast<int>(i);
                }
            }
            return bestIdx;
        };

        int idxEnd = static_cast<int>(frameCount - 1);
        int idxMid = findNearestFrame(21.5);
        int idx143 = findNearestFrame(14.3);

        if constexpr (TestHasSelectedFormation<RecordedFrame>::value) {
            QCOMPARE(frameCount, static_cast<std::size_t>(431));
            idxEnd = 430;
            idxMid = 215;
            idx143 = 143;
        } else {
            // feature/data birleşmeden önce eski TelemetryRecorder 1-ULP kaymasıyla <431 kare üretebilir
            QVERIFY(frameCount >= static_cast<std::size_t>(300));
        }

#ifdef AEROGRID_HAS_TELEMETRY_QT
        auto* charts = window.findChild<ChartDashboard*>();
        QVERIFY(charts != nullptr);
        const int livePointsBeforeReplay = charts->batteryPointCount();
        QVERIFY(livePointsBeforeReplay > 10);
#endif

        // 3. Replay başlangıç, son, orta, başlangıç: zaman, alan sayıları (5, 7, 5, 5), 4 engel ve GUI combo
        struct CheckPt { int idx; double expectedTime; int zones; QString formation; };
        const CheckPt checks[4] = {
            {0,      0.0,  5, QStringLiteral("Circle")},
            {idxEnd, 43.0, 7, QStringLiteral("V-Formation")},
            {idxMid, 21.5, 5, QStringLiteral("Circle")},
            {0,      0.0,  5, QStringLiteral("Circle")}
        };
        int pointsAtEnd = 0;
        for (const auto& c : checks) {
            slider->setValue(c.idx);
            QVERIFY(engine.isInReplayMode());
            const auto rs = engine.currentReplaySnapshot();
            QVERIFY(rs.has_value());
            if constexpr (TestHasSelectedFormation<RecordedFrame>::value) {
                QVERIFY(qAbs(rs->simTime - c.expectedTime) < 1e-6);
                QCOMPARE(rs->formationStatus.selected, c.formation);
                QCOMPARE(formCombo->currentText(), c.formation);
            } else {
                QVERIFY(qAbs(rs->simTime - c.expectedTime) <= 0.15);
            }
            QCOMPARE(rs->zones.size(), c.zones);
            QCOMPARE(rs->obstacles.size(), 4);
#ifdef AEROGRID_HAS_TELEMETRY_QT
            if (c.idx == 0) {
                QCOMPARE(charts->batteryPointCount(), 1);
            } else if (c.idx == idxEnd) {
                pointsAtEnd = charts->batteryPointCount();
                QVERIFY(pointsAtEnd > 1);
            } else if (c.idx == idxMid) {
                QVERIFY(charts->batteryPointCount() > 1);
                QVERIFY(charts->batteryPointCount() <= pointsAtEnd);
            }
#endif
        }

        // Replay sırasında canlı dünyayı değiştiren etkileşimler kilitli olmalı
        const int liveZonesBeforeLock = engine.getSnapshot().zones.size();
        const QString liveFormationBeforeLock = engine.currentFormation();
        emit scene->addRadarRequested(QPointF(300.0, 300.0), 50.0);
        emit scene->addNoFlyRequested(QPointF(350.0, 350.0), 50.0);
        emit panel->formationChanged(QStringLiteral("None"));
        QCOMPARE(engine.getSnapshot().zones.size(), liveZonesBeforeLock);
        QCOMPARE(engine.currentFormation(), liveFormationBeforeLock);

        // 4. ~14.3 s karesi: Haritadan U2, tablodan U3, grafikten U4 seç; tüm ekranlar eşit ve zaman sabit
        slider->setValue(idx143);
        const auto snap143 = engine.currentReplaySnapshot();
        QVERIFY(snap143.has_value());
        const double lockedTime = snap143->simTime;
        if constexpr (TestHasSelectedFormation<RecordedFrame>::value) {
            QVERIFY(qAbs(lockedTime - 14.3) < 1e-6);
        } else {
            QVERIFY(qAbs(lockedTime - 14.3) <= 0.15);
        }

        auto verifyUnifiedSelection = [&](int expectedId) {
            QCOMPARE(engine.currentReplayIndex(), static_cast<std::size_t>(idx143));
            const auto cur = engine.currentReplaySnapshot();
            QVERIFY(cur.has_value());
            QCOMPARE(cur->simTime, lockedTime);
            QCOMPARE(findSelectedMapUavId(scene), expectedId);
            const QString tblId = selectedTableUavText(table);
            QVERIFY2(tblId == QString("U%1").arg(expectedId) || tblId == QString::number(expectedId),
                     qPrintable("Beklenen tablo ID'si uyuşmadı: " + tblId));
            QVERIFY(readSelectedUavInfoText(panel).contains(QString("ID: U%1").arg(expectedId)));
#ifdef AEROGRID_HAS_TELEMETRY_QT
            QCOMPARE(charts->selectedUavId(), expectedId);
#endif
        };

        // Haritadan U2
        emit scene->uavSelected(2);
        verifyUnifiedSelection(2);

        // Tablodan U3
        int rowU3 = -1;
        for (int r = 0; r < table->model()->rowCount(); ++r) {
            const QString idTxt = table->model()->index(r, 0).data(Qt::DisplayRole).toString().trimmed();
            if (idTxt == "U3" || idTxt == "3") {
                rowU3 = r;
                break;
            }
        }
        QVERIFY(rowU3 >= 0);
        table->selectionModel()->setCurrentIndex(
            table->model()->index(rowU3, 0),
            QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
        verifyUnifiedSelection(3);

#ifdef AEROGRID_HAS_TELEMETRY_QT
        // Grafikten U4 (ChartDashboard içindeki combo üzerinden)
        if (auto* chartCombo = charts->findChild<QComboBox*>()) {
            int idxU4 = -1;
            for (int i = 0; i < chartCombo->count(); ++i) {
                const QString txt = chartCombo->itemText(i);
                if (txt.contains("U4") || txt.contains("#4") || txt.trimmed() == "4") {
                    idxU4 = i;
                    break;
                }
            }
            if (idxU4 >= 0) {
                chartCombo->setCurrentIndex(idxU4);
                QCOMPARE(charts->selectedUavId(), 4);
            }
        }
#endif

        // Canlıya dön + tek adım -> 43.05 s ve önceki canlı grafik örnekleri korunmalı
        engine.exitReplayMode();
        engine.start();
        engine.step(0.05);
        window.refreshSnapshot();
        QVERIFY(qAbs(engine.getSnapshot().simTime - 43.05) < 1e-6);
#ifdef AEROGRID_HAS_TELEMETRY_QT
        QVERIFY(charts->batteryPointCount() >= pointsAtEnd);
#endif

        // 5a. Gerçek bozuk JSON reddedilmeli ve canlı dünya + Replay geçmişi korunmalı
        const int uavCountBeforeBad = engine.getSnapshot().uavs.size();
        const double timeBeforeBad = engine.getSnapshot().simTime;
        const std::size_t framesBeforeBad = engine.replayFrameCount();

        QTemporaryFile brokenJson(QDir::tempPath() + "/aerogrid_broken_XXXXXX.json");
        QVERIFY(brokenJson.open());
        brokenJson.write("{ \"map\": [ bozuk json ");
        brokenJson.flush();
        const QString brokenPath = brokenJson.fileName();
        brokenJson.close();

        err.clear();
        QVERIFY(!engine.loadScenario(brokenPath, err));
        QVERIFY(!err.isEmpty());
        QCOMPARE(engine.getSnapshot().uavs.size(), uavCountBeforeBad);
        QCOMPARE(engine.getSnapshot().simTime, timeBeforeBad);
        QCOMPARE(engine.replayFrameCount(), framesBeforeBad);

        // 5b. Gerçek Reset aksiyonu: Replay durumunu ve seçimi temizlemeli
        QVERIFY(engine.seekReplay(0));
        window.refreshSnapshot();
        QVERIFY(engine.isInReplayMode());

        QAction* resetAct = nullptr;
        for (auto* a : window.findChildren<QAction*>()) {
            if (a->text().contains("Reset", Qt::CaseInsensitive) ||
                a->text().contains("Sıfırla", Qt::CaseInsensitive)) {
                resetAct = a;
                break;
            }
        }
        QVERIFY(resetAct != nullptr);
        resetAct->trigger();
        QVERIFY(!engine.isInReplayMode());
        QCOMPARE(engine.getSnapshot().simTime, 0.0);
        QCOMPARE(findSelectedMapUavId(scene), -1);
        QVERIFY(table->selectionModel()->selectedRows().isEmpty());
        QVERIFY(readSelectedUavInfoText(panel).contains("İHA seçilmedi."));

        // 5c. U4 seçiliyken basic.json yükle: 3 araçlı dünyada eski U4 seçimi kalmamalı
        emit scene->uavSelected(4);
        QCOMPARE(findSelectedMapUavId(scene), 4);

        const QString basicPath = baseDir + "basic.json";
        if (QFile::exists(basicPath)) {
            err.clear();
            QVERIFY2(engine.loadScenario(basicPath, err), qPrintable(err));
            window.bindEngine(&engine);
            QCOMPARE(engine.getSnapshot().uavs.size(), 3);
            QCOMPARE(findSelectedMapUavId(scene), -1);
            QVERIFY(table->selectionModel()->selectedRows().isEmpty());
            QVERIFY(readSelectedUavInfoText(panel).contains("İHA seçilmedi."));
        }
#endif
    }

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
        const auto f0First = engine.replayFrameAt(0);
        QVERIFY(f0First.has_value());
        QCOMPARE(f0First->timestampSec, 0.0);

        // 2. Replay girişi son karede başlamalı, çıkış + devamda kayıtlar korunmalı
        QVERIFY(engine.enterReplayMode());
        QCOMPARE(engine.currentReplayIndex(), countAfterSecondRun - 1);
        QVERIFY(engine.seekReplay(0));
        const auto repZero = engine.currentReplaySnapshot();
        QVERIFY(repZero.has_value());
        QCOMPARE(repZero->simTime, 0.0);

        engine.exitReplayMode();
        QCOMPARE(engine.replayFrameCount(), countAfterSecondRun);

        engine.start();
        for (int i = 0; i < 6; ++i) {
            engine.step(0.05);
        }
        engine.pause();
        QVERIFY(engine.replayFrameCount() > countAfterSecondRun);
        const auto f0Second = engine.replayFrameAt(0);
        QVERIFY(f0Second.has_value());
        QCOMPARE(f0Second->timestampSec, 0.0);

        // 3. MainWindow tek çizim akışı + geri sarma grafik tutarlılığı
        MainWindow window;
        stopWindowTimers(window);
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
        stopWindowTimers(window);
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
        stopWindowTimers(window);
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
        QCOMPARE(findSelectedMapUavId(scene), 1);
        QVERIFY(readSelectedUavInfoText(panel).contains("ID: U1"));

        // Harita katman checkbox'larını kapat/aç
        const auto checkboxes = panel->findChildren<QCheckBox*>();
        QVERIFY(!checkboxes.isEmpty());
        for (auto* cb : checkboxes) {
            const bool initial = cb->isChecked();
            cb->setChecked(!initial);
            QCOMPARE(cb->isChecked(), !initial);
            cb->setChecked(initial);
            QCOMPARE(cb->isChecked(), initial);
        }

        // Aktif mod değişimi
        panel->setActiveMode(InteractionMode::Pan);
        QVERIFY(readActiveModeText(panel).contains("Pan"));
        panel->setActiveMode(InteractionMode::SetWaypoint);
        QVERIFY(readActiveModeText(panel).contains("Waypoint"));
        panel->setActiveMode(InteractionMode::Select);
        QVERIFY(readActiveModeText(panel).contains("Select"));
    }
};

QTEST_MAIN(GuiRegressionTest)
#include "test_gui_regression.moc"