#include <QtTest/QtTest>
#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QGraphicsEllipseItem>
#include <QGraphicsSceneMouseEvent>
#include <QItemSelectionModel>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QKeyEvent>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QTableView>
#include <QTemporaryFile>
#include <QTimer>
#include <QWheelEvent>

#include <cmath>
#include <map>
#include <type_traits>
#include <vector>

#ifdef AEROGRID_HAS_TELEMETRY_QT
#include <QtCharts/QChart>
#include <QtCharts/QChartView>
#include <QtCharts/QLineSeries>
#endif

#include "gui/AddUavDialog.h"
#include "gui/ControlPanelDock.h"
#include "gui/CoreEngineAdapter.h"
#include "gui/MainWindow.h"
#include "gui/TacticalMapScene.h"
#include "gui/TacticalMapView.h"
#include "gui/ThreatZoneItem.h"
#include "gui/UAVGraphicsItem.h"

namespace {

template <typename T, typename = void>
struct TestHasSelectedFormation : std::false_type {};
template <typename T>
struct TestHasSelectedFormation<
    T, std::void_t<decltype(std::declval<const T&>().selectedFormation)>> : std::true_type {};

template <typename T, typename = void>
struct TestHasFrameObstacles : std::false_type {};
template <typename T>
struct TestHasFrameObstacles<
    T, std::void_t<decltype(std::declval<const T&>().obstacles)>> : std::true_type {};

template <typename T, typename = void>
struct TestHasLandedAtBase : std::false_type {};
template <typename T>
struct TestHasLandedAtBase<
    T, std::void_t<decltype(std::declval<const T&>().landedAtBase)>> : std::true_type {};

template <typename T, typename = void>
struct TestHasExitReplayView : std::false_type {};
template <typename T>
struct TestHasExitReplayView<
    T, std::void_t<decltype(std::declval<T*>()->exitReplayView())>> : std::true_type {};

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

#ifdef AEROGRID_HAS_TELEMETRY_QT
struct ChartSeriesSnapshot {
    QList<QPointF> battery;
    QList<QPointF> speed;
};

ChartSeriesSnapshot readChartSeries(ChartDashboard* charts) {
    ChartSeriesSnapshot out;
    if (!charts) return out;
    for (auto* view : charts->findChildren<QChartView*>()) {
        if (!view || !view->chart()) continue;
        for (auto* abstractSeries : view->chart()->series()) {
            if (auto* s = qobject_cast<QLineSeries*>(abstractSeries)) {
                if (s->name().contains("Battery", Qt::CaseInsensitive)) {
                    out.battery = s->points();
                } else if (s->name().contains("Speed", Qt::CaseInsensitive)) {
                    out.speed = s->points();
                }
            }
        }
    }
    return out;
}
#endif

} // namespace

class GuiRegressionTest : public QObject {
    Q_OBJECT

private slots:
<<<<<<< HEAD
    void testLandedAtBaseAndRelayLabels() {
        GuiUAVSnapshot landed;
        landed.id = 1;
        landed.type = GuiUAVType::Recon;
        landed.position = QPointF(40.0, 300.0);
        landed.altitude = 0.0;
        landed.altitudeIsEstimated = false;
        landed.landedAtBase = true;
        landed.battery = 12.0;
        landed.mode = GuiFlightMode::Completed;
        landed.comm = GuiCommStatus::Disconnected;

        ControlPanelDock panel;
        panel.updateSelectedUav(&landed);
        const QString info = readSelectedUavInfoText(&panel);
        QVERIFY(info.contains("Landed at base"));
        QVERIFY(info.contains("0 m"));
        QVERIFY(info.contains("Düşük Batarya"));
        QVERIFY(info.contains("Bağlantı Yok"));

        UAVGraphicsItem item(1);
        item.updateFromSnapshot(landed);
        QVERIFY(item.toolTip().contains("Landed at base"));
        QVERIFY(item.toolTip().contains("0 m"));

        // G4: relayAssignedUavId yalnız "Atanan İHA" göstermeli; "Röle Hizmeti: Aktif" yalnız providingService ile
        GuiUAVSnapshot relayUav;
        relayUav.id = 5;
        relayUav.type = GuiUAVType::Relay;
        relayUav.hasRelayAssignment = true;
        relayUav.relayAssignedUavId = 3;

        GuiWorldSnapshot world;
        world.hasRelayReport = true;
        GuiRelayRole role;
        role.relayUavId = 5;
        role.hasAssignedUav = true;
        role.assignedUavId = 3;
        role.roleArrived = true;
        role.providingService = false;
        world.relayReport.relays.push_back(role);

        panel.updateSelectedUav(&relayUav, &world);
        const QString assignedOnly = readSelectedUavInfoText(&panel);
        QVERIFY(assignedOnly.contains("Atanan İHA: U3"));
        QVERIFY(!assignedOnly.contains("Röle Hizmeti: Aktif"));

        world.relayReport.relays[0].providingService = true;
        panel.updateSelectedUav(&relayUav, &world);
        const QString activeService = readSelectedUavInfoText(&panel);
        QVERIFY(activeService.contains("Atanan İHA: U3"));
        QVERIFY(activeService.contains("Röle Hizmeti: Aktif (U3)"));
    }

    void testInvalidScenariosPreserveStateAndUniqueZoneIds() {
#ifdef AEROGRID_SOURCE_DIR
        const QString demoPath = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/demo.json";
        QVERIFY2(QFile::exists(demoPath), "demo.json bulunamadı!");
        QFile demoFile(demoPath);
        QVERIFY(demoFile.open(QIODevice::ReadOnly));
        const QJsonDocument baseDoc = QJsonDocument::fromJson(demoFile.readAll());
        QVERIFY(baseDoc.isObject());

        CoreEngineAdapter engine;
        QString err;
        QVERIFY2(engine.loadScenario(demoPath, err), qPrintable(err));
        engine.start();
        engine.step(0.05);
        engine.pause();

        const double savedTime = engine.getSnapshot().simTime;
        const std::size_t savedFrames = engine.replayFrameCount();
        const int savedUavCount = engine.getSnapshot().uavs.size();
        const int savedMapRev = engine.getCoreSnapshot().mapRevision;
        QVERIFY(qAbs(savedTime - 0.05) < 1e-6);

        auto findUavIndexByType = [](const QJsonArray& uavs, const QString& typeName, int fallback) {
            for (int i = 0; i < uavs.size(); ++i) {
                if (uavs[i].toObject().value("type").toString().compare(typeName, Qt::CaseInsensitive) == 0) {
                    return i;
                }
            }
            return fallback;
        };

        auto testBadVariant = [&](const QString& tag, auto mutator) {
            QJsonObject root = baseDoc.object();
            mutator(root);
            QTemporaryFile tmp(QDir::tempPath() + QString("/aerogrid_geçersiz_ğüş_%1_XXXXXX.json").arg(tag));
            QVERIFY(tmp.open());
            tmp.write(QJsonDocument(root).toJson());
            tmp.flush();
            const QString p = tmp.fileName();
            tmp.close();

            QString loadErr;
            const bool loaded = engine.loadScenario(p, loadErr);
            QVERIFY2(!loaded, qPrintable("Geçersiz senaryo reddedilmedi: " + tag));
            QVERIFY(!loadErr.isEmpty());
            QVERIFY(qAbs(engine.getSnapshot().simTime - savedTime) < 1e-6);
            QCOMPARE(engine.replayFrameCount(), savedFrames);
            QCOMPARE(engine.getSnapshot().uavs.size(), savedUavCount);
            QCOMPARE(engine.getCoreSnapshot().mapRevision, savedMapRev);
            QVERIFY(!engine.isRunning());
        };

        // G1: 7 geçersiz senaryo varyantı
        testBadVariant("neg_accel", [](QJsonObject& r) {
            auto uavs = r["uavs"].toArray();
            auto u0 = uavs[0].toObject();
            u0["max_acceleration"] = -1.0;
            uavs[0] = u0;
            r["uavs"] = uavs;
        });
        testBadVariant("zero_turn", [](QJsonObject& r) {
            auto uavs = r["uavs"].toArray();
            auto u0 = uavs[0].toObject();
            u0["max_turn_rate_rad_per_sec"] = 0.0;
            uavs[0] = u0;
            r["uavs"] = uavs;
        });
        testBadVariant("bad_duty", [&](QJsonObject& r) {
            auto uavs = r["uavs"].toArray();
            const int idx = findUavIndexByType(uavs, "Recon", 0);
            auto u = uavs[idx].toObject();
            u["sensor_duty"] = 1.5;
            uavs[idx] = u;
            r["uavs"] = uavs;
        });
        testBadVariant("oob_patrol", [&](QJsonObject& r) {
            auto uavs = r["uavs"].toArray();
            const int idx = findUavIndexByType(uavs, "Recon", 0);
            auto u = uavs[idx].toObject();
            QJsonArray pts;
            QJsonObject badPt;
            badPt["x"] = r["map"].toObject()["width"].toDouble() + 50.0;
            badPt["y"] = 100.0;
            pts.append(badPt);
            u["patrol_waypoints"] = pts;
            uavs[idx] = u;
            r["uavs"] = uavs;
        });
        testBadVariant("pos_on_edge", [](QJsonObject& r) {
            const double w = r["map"].toObject()["width"].toDouble();
            auto uavs = r["uavs"].toArray();
            auto u0 = uavs[0].toObject();
            auto pos = u0["position"].toObject();
            pos["x"] = w;
            u0["position"] = pos;
            uavs[0] = u0;
            r["uavs"] = uavs;
        });
        testBadVariant("neg_cargo", [&](QJsonObject& r) {
            auto uavs = r["uavs"].toArray();
            const int idx = findUavIndexByType(uavs, "Cargo", 1);
            auto u = uavs[idx].toObject();
            if (u.contains("payload_kg")) {
                u["payload_kg"] = -1.0;
            } else {
                u["payload_weight_kg"] = -1.0;
            }
            uavs[idx] = u;
            r["uavs"] = uavs;
        });
        testBadVariant("dup_radar_obs_id", [](QJsonObject& r) {
            auto obs = r["obstacles"].toArray();
            auto radars = r["radar_zones"].toArray();
            if (!obs.isEmpty() && !radars.isEmpty()) {
                auto r0 = radars[0].toObject();
                r0["id"] = obs[0].toObject()["id"].toString();
                radars[0] = r0;
                r["radar_zones"] = radars;
            }
        });

        // Boş dosya da güvenli reddedilmeli
        {
            QTemporaryFile emptyFile(QDir::tempPath() + "/aerogrid_boş_dosya_XXXXXX.json");
            QVERIFY(emptyFile.open());
            const QString p = emptyFile.fileName();
            emptyFile.close();
            QString emptyErr;
            QVERIFY(!engine.loadScenario(p, emptyErr));
            QVERIFY(!emptyErr.isEmpty());
            QVERIFY(qAbs(engine.getSnapshot().simTime - savedTime) < 1e-6);
        }

        // Hatalı yüklemelerden sonra önceki dünyaya Reset ve yeniden başlatma hatasız çalışmalı
        engine.reset();
        QVERIFY(engine.lastCommandSucceeded());
        QVERIFY(engine.lastError().isEmpty());
        QCOMPARE(engine.getSnapshot().simTime, 0.0);
        engine.start();
        engine.step(0.05);
        engine.pause();
        QVERIFY(qAbs(engine.getSnapshot().simTime - 0.05) < 1e-6);

        // G1-4: İlk radar id'si "gui-radar-1" iken yeni radar eklemesi 3 -> 4 ve revizyon +1 olmalı
        QJsonObject dupRoot = baseDoc.object();
        auto radars = dupRoot["radar_zones"].toArray();
        QVERIFY(radars.size() == 3);
        auto r0 = radars[0].toObject();
        r0["id"] = "gui-radar-1";
        radars[0] = r0;
        dupRoot["radar_zones"] = radars;

        QTemporaryFile dupFile(QDir::tempPath() + "/aerogrid_dup_radar_XXXXXX.json");
        QVERIFY(dupFile.open());
        dupFile.write(QJsonDocument(dupRoot).toJson());
        dupFile.flush();
        const QString dupPath = dupFile.fileName();
        dupFile.close();

        err.clear();
        QVERIFY2(engine.loadScenario(dupPath, err), qPrintable(err));
        const int radarsBefore = static_cast<int>(engine.getCoreSnapshot().threats.size());
        const int revBefore = engine.getCoreSnapshot().mapRevision;
        QCOMPARE(radarsBefore, 3);

        ZoneSnapshot newRadar;
        newRadar.type = ZoneType::Radar;
        newRadar.shape = ZoneShapeType::Circle;
        newRadar.center = QPointF(710.0, 660.0);
        newRadar.radius = 50.0;
        newRadar.cost = 50.0;
        engine.addThreat(newRadar);
        QVERIFY2(engine.lastCommandSucceeded(), qPrintable(engine.lastError()));
        QCOMPARE(static_cast<int>(engine.getCoreSnapshot().threats.size()), 4);
        QCOMPARE(engine.getCoreSnapshot().mapRevision, revBefore + 1);

        // Başarısız komut sayı ve revizyonu değiştirmemeli
        ZoneSnapshot badRadar = newRadar;
        badRadar.radius = -10.0;
        engine.addThreat(badRadar);
        QVERIFY(!engine.lastCommandSucceeded());
        QCOMPARE(static_cast<int>(engine.getCoreSnapshot().threats.size()), 4);
        QCOMPARE(engine.getCoreSnapshot().mapRevision, revBefore + 1);
#endif
    }

    void testLowBattery390sReplayLockAndPlayback() {
#ifdef AEROGRID_SOURCE_DIR
        const QString rtlPath = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/low_battery_rtl.json";
        QVERIFY2(QFile::exists(rtlPath), "low_battery_rtl.json bulunamadı!");

        CoreEngineAdapter engine;
        QString err;
        QVERIFY2(engine.loadScenario(rtlPath, err), qPrintable(err));
        engine.start();
        for (int i = 0; i < 7800; ++i) { // 390 s
            engine.step(0.05);
        }
        engine.pause();

        const std::size_t frameCount = engine.replayFrameCount();
        const auto firstFrame = engine.replayFrameAt(0);
        const auto lastFrame = engine.replayFrameAt(frameCount - 1);
        QVERIFY(firstFrame.has_value());
        QVERIFY(lastFrame.has_value());

        if constexpr (TestHasSelectedFormation<RecordedFrame>::value) {
            QCOMPARE(frameCount, static_cast<std::size_t>(3600));
            QVERIFY2(qAbs(firstFrame->timestampSec - 30.1) < 1e-6,
                     qPrintable(QString("İlk kayıt zamanı: %1").arg(firstFrame->timestampSec)));
            QVERIFY2(qAbs(lastFrame->timestampSec - 390.0) < 1e-6,
                     qPrintable(QString("Son kayıt zamanı: %1").arg(lastFrame->timestampSec)));
        } else {
            QVERIFY(frameCount >= static_cast<std::size_t>(2000));
            QVERIFY(qAbs(lastFrame->timestampSec - 390.0) <= 0.25);
        }

        const int liveRevBefore = engine.getCoreSnapshot().mapRevision;
        const int liveRadarsBefore = static_cast<int>(engine.getCoreSnapshot().threats.size());
        const int liveObsBefore = static_cast<int>(engine.getCoreSnapshot().obstacles.size());
        const QString liveFormBefore = engine.currentFormation();
        const double liveTimeBefore = engine.getCoreSnapshot().simTimeSec;

        // G2: 0. indekse git ve adaptörü doğrudan çağırarak yazma kilidini sına
        QVERIFY(engine.enterReplayMode());
        QVERIFY(engine.seekReplay(0));
        QCOMPARE(engine.currentReplayIndex(), static_cast<std::size_t>(0));

        ZoneSnapshot extraRadar;
        extraRadar.type = ZoneType::Radar;
        extraRadar.shape = ZoneShapeType::Circle;
        extraRadar.center = QPointF(300.0, 300.0);
        extraRadar.radius = 45.0;
        extraRadar.cost = 50.0;
        engine.addThreat(extraRadar);
        QVERIFY(!engine.lastCommandSucceeded());

        engine.setFormation("Circle");
        QVERIFY(!engine.lastCommandSucceeded());

        ObstacleSnapshot extraObs;
        extraObs.shape = ZoneShapeType::Circle;
        extraObs.center = QPointF(320.0, 220.0);
        extraObs.radius = 25.0;
        engine.addObstacle(extraObs);
        QVERIFY(!engine.lastCommandSucceeded());

        engine.setTarget(1, QPointF(400.0, 400.0));
        QVERIFY(!engine.lastCommandSucceeded());

        engine.step(0.05);

        QCOMPARE(engine.getCoreSnapshot().mapRevision, liveRevBefore);
        QCOMPARE(static_cast<int>(engine.getCoreSnapshot().threats.size()), liveRadarsBefore);
        QCOMPARE(static_cast<int>(engine.getCoreSnapshot().obstacles.size()), liveObsBefore);
        QCOMPARE(engine.currentFormation(), liveFormBefore);
        QCOMPARE(engine.replayFrameCount(), frameCount);
        QCOMPARE(engine.getCoreSnapshot().simTimeSec, liveTimeBefore);

        // G2: Gerçek Replay oynatma kontrolleri (canlı runtime ilerlemeden)
        QVERIFY(engine.stepReplayForward());
        QCOMPARE(engine.currentReplayIndex(), static_cast<std::size_t>(1));
        QVERIFY(engine.stepReplayBackward());
        QCOMPARE(engine.currentReplayIndex(), static_cast<std::size_t>(0));

        engine.setReplaySpeed(2.0);
        engine.playReplay();
        QVERIFY(engine.isReplayPlaying());
        // 0.05 s gerçek süre * 2.0x = 0.1 s -> 1 kayıt karesi ilerlemeli
        QVERIFY(engine.advanceReplayByElapsed(0.05));
        QVERIFY(engine.currentReplayIndex() >= static_cast<std::size_t>(1));
        QCOMPARE(engine.getCoreSnapshot().simTimeSec, liveTimeBefore);
        QCOMPARE(engine.replayFrameCount(), frameCount);

        // Son karede oynatma durmalı
        QVERIFY(engine.seekReplay(frameCount - 2));
        engine.setReplaySpeed(1.0);
        engine.playReplay();
        engine.advanceReplayByElapsed(0.2);
        QCOMPARE(engine.currentReplayIndex(), frameCount - 1);
        QVERIFY(!engine.isReplayPlaying());

        // Canlıya dönüşte dünya ve geçmiş korunmalı
        engine.exitReplayMode();
        QVERIFY(!engine.isInReplayMode());
        QCOMPARE(engine.getCoreSnapshot().simTimeSec, liveTimeBefore);
        QCOMPARE(engine.replayFrameCount(), frameCount);
#endif
    }

    void testCrossBranchCircle5AndLowBatteryRtl() {
#ifdef AEROGRID_SOURCE_DIR
        const QString baseDir = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/";

        // 1. demo_circle_5uav_turn.json (tam entegrasyonda dosya zorunlu)
        const QString circle5Path = baseDir + "demo_circle_5uav_turn.json";
        if constexpr (TestHasSelectedFormation<RecordedFrame>::value) {
            QVERIFY2(QFile::exists(circle5Path), "Tam entegrasyonda demo_circle_5uav_turn.json zorunludur!");
        }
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
        QVERIFY2(QFile::exists(rtlPath), "low_battery_rtl.json bulunamadı!");
        {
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
        const QString demoPath = baseDir + "demo.json";
        const QString basicPath = baseDir + "basic.json";
        QVERIFY2(QFile::exists(demoPath), "demo.json bulunamadı!");
        QVERIFY2(QFile::exists(basicPath), "basic.json bulunamadı!");

        CoreEngineAdapter engine;
        QString err;
        QVERIFY2(engine.loadScenario(demoPath, err), qPrintable(err));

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

        // 2. 820 adım -> Pause + 1 adım -> 41 s -> V seç + alan ekle + 40 adım -> 43 s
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
            QVERIFY(frameCount >= static_cast<std::size_t>(300));
        }

#ifdef AEROGRID_HAS_TELEMETRY_QT
        // G3: Replay öncesi 6 İHA'nın canlı grafik örneklerini (zaman, batarya, hız) sakla
        auto* charts = window.findChild<ChartDashboard*>();
        QVERIFY(charts != nullptr);
        std::map<int, ChartSeriesSnapshot> liveSeriesBeforeReplay;
        {
            QSignalBlocker blocker(charts);
            const int prevChartUav = charts->selectedUavId();
            for (int uid = 1; uid <= 6; ++uid) {
                charts->selectUav(uid);
                ChartSeriesSnapshot snapSeries = readChartSeries(charts);
                QCOMPARE(snapSeries.battery.size(), 205);
                QCOMPARE(snapSeries.speed.size(), 205);
                QVERIFY(qAbs(snapSeries.battery.first().x() - 0.0) < 1e-6);
                QVERIFY(qAbs(snapSeries.battery.last().x() - 43.0) < 1e-6);
                liveSeriesBeforeReplay[uid] = std::move(snapSeries);
            }
            if (prevChartUav >= 0) {
                charts->selectUav(prevChartUav);
            }
        }
#endif

        // 3. Replay başlangıç, son, orta, başlangıç: zaman, alan sayıları (5, 7, 5, 5), 4 engel, formasyon ve grafik zaman sınırı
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
            const ChartSeriesSnapshot curSeries = readChartSeries(charts);
            QVERIFY(!curSeries.battery.isEmpty());
            QCOMPARE(curSeries.battery.size(), curSeries.speed.size());
            for (const QPointF& p : curSeries.battery) {
                QVERIFY2(p.x() <= rs->simTime + 1e-6,
                         qPrintable(QString("Gelecek tarihli grafik noktası: %1 > %2").arg(p.x()).arg(rs->simTime)));
            }
            if (c.idx == 0) {
                QCOMPARE(curSeries.battery.size(), 1);
                QVERIFY(qAbs(curSeries.battery.first().x() - rs->simTime) < 1e-6);
            } else if (c.idx == idxEnd) {
                pointsAtEnd = curSeries.battery.size();
                QVERIFY(pointsAtEnd > 1);
                QVERIFY(qAbs(curSeries.battery.last().x() - rs->simTime) <= 0.15);
            } else if (c.idx == idxMid) {
                QVERIFY(curSeries.battery.size() > 1);
                QVERIFY(curSeries.battery.size() <= pointsAtEnd);
                QVERIFY(qAbs(curSeries.battery.last().x() - rs->simTime) <= 0.25);
            }
#endif
        }

        // Replay sırasında dünya değiştiren etkileşimler reddedilmeli ve combo eski değerine dönmeli
        const int liveZonesBeforeLock = engine.getSnapshot().zones.size();
        const QString liveFormationBeforeLock = engine.currentFormation();
        const QString replayFormationAtZero = formCombo->currentText();
        emit scene->addRadarRequested(QPointF(300.0, 300.0), 50.0);
        emit scene->addNoFlyRequested(QPointF(350.0, 350.0), 50.0);
        emit panel->formationChanged(QStringLiteral("None"));
        QCOMPARE(engine.getSnapshot().zones.size(), liveZonesBeforeLock);
        QCOMPARE(engine.currentFormation(), liveFormationBeforeLock);
        QCOMPARE(formCombo->currentText(), replayFormationAtZero);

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

        emit scene->uavSelected(2);
        verifyUnifiedSelection(2);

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
        if (auto* chartCombo = charts->findChild<QComboBox*>()) {
            int idxU4 = chartCombo->findData(4);
            if (idxU4 < 0) {
                for (int i = 0; i < chartCombo->count(); ++i) {
                    const QString txt = chartCombo->itemText(i);
                    if (txt.contains("UAV 4") || txt.contains("U4") || txt.contains("#4") || txt.trimmed() == "4") {
                        idxU4 = i;
                        break;
                    }
                }
            }
            QVERIFY(idxU4 >= 0);
            chartCombo->setCurrentIndex(idxU4);
            verifyUnifiedSelection(4);
        }
#endif

        // G3: Canlıya dön + tek adım -> 43.05 s ve önceki 205 canlı örneğin değerleri + 1 yeni örnek (206) doğrulanmalı
        engine.exitReplayMode();
        engine.start();
        engine.step(0.05);
        window.refreshSnapshot();
        QVERIFY(qAbs(engine.getSnapshot().simTime - 43.05) < 1e-6);

#ifdef AEROGRID_HAS_TELEMETRY_QT
        {
            QSignalBlocker blocker(charts);
            if constexpr (TestHasExitReplayView<ChartDashboard>::value) {
                for (int uid = 1; uid <= 6; ++uid) {
                    charts->selectUav(uid);
                    const ChartSeriesSnapshot after = readChartSeries(charts);
                    const ChartSeriesSnapshot& before = liveSeriesBeforeReplay[uid];
                    QCOMPARE(after.battery.size(), before.battery.size() + 1);
                    QCOMPARE(after.speed.size(), before.speed.size() + 1);
                    for (int k = 0; k < before.battery.size(); ++k) {
                        QVERIFY(qAbs(after.battery[k].x() - before.battery[k].x()) < 1e-6);
                        QVERIFY(qAbs(after.battery[k].y() - before.battery[k].y()) < 1e-6);
                        QVERIFY(qAbs(after.speed[k].x() - before.speed[k].x()) < 1e-6);
                        QVERIFY(qAbs(after.speed[k].y() - before.speed[k].y()) < 1e-6);
                    }
                    QVERIFY(qAbs(after.battery.last().x() - 43.05) < 1e-6);
                    QVERIFY(qAbs(after.speed.last().x() - 43.05) < 1e-6);
                }
            } else {
                const ChartSeriesSnapshot after = readChartSeries(charts);
                QVERIFY(after.battery.size() >= pointsAtEnd);
                QVERIFY(qAbs(after.battery.last().x() - 43.05) < 1e-6);
                QVERIFY(qAbs(after.speed.last().x() - 43.05) < 1e-6);
            }
        }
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

        // 5b. Gerçek Reset aksiyonu: Replay durumunu, etkileşim modunu ve seçimi temizlemeli
        emit panel->modeChanged(InteractionMode::Pan);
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
        QCOMPARE(scene->interactionMode(), InteractionMode::Select);
        QVERIFY(readActiveModeText(panel).contains("Select"));

        // 5c. U4 seçiliyken basic.json yükle: 3 araçlı dünyada eski U4 seçimi kalmamalı
        emit scene->uavSelected(4);
        QCOMPARE(findSelectedMapUavId(scene), 4);

        err.clear();
        QVERIFY2(engine.loadScenario(basicPath, err), qPrintable(err));
        window.bindEngine(&engine);
        QCOMPARE(engine.getSnapshot().uavs.size(), 3);
        QCOMPARE(findSelectedMapUavId(scene), -1);
        QVERIFY(table->selectionModel()->selectedRows().isEmpty());
        QVERIFY(readSelectedUavInfoText(panel).contains("İHA seçilmedi."));
#endif
    }

    void testReplayDataPreservationAndSingleRenderFlow() {
        CoreEngineAdapter engine;
        QCOMPARE(engine.replayFrameCount(), static_cast<std::size_t>(1));

        // Tek kareli Replay güvenli işlemeli (G2)
        QVERIFY(engine.enterReplayMode());
        engine.playReplay();
        QVERIFY(!engine.isReplayPlaying());
        QVERIFY(!engine.stepReplayForward());
        QVERIFY(!engine.stepReplayBackward());
        engine.exitReplayMode();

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

        MainWindow window;
        stopWindowTimers(window);
        window.bindEngine(&engine);
        auto* slider = window.findChild<QSlider*>();
        QVERIFY(slider != nullptr);
        QVERIFY(slider->isEnabled());

        const int lastIdx = static_cast<int>(engine.replayFrameCount() - 1);
        QVERIFY(lastIdx >= 1);

        slider->setValue(0);
        QVERIFY(engine.isInReplayMode());
        QCOMPARE(engine.currentReplayIndex(), static_cast<std::size_t>(0));

#ifdef AEROGRID_HAS_TELEMETRY_QT
        auto* charts = window.findChild<ChartDashboard*>();
        QVERIFY(charts != nullptr);
        QCOMPARE(charts->batteryPointCount(), 1);

        slider->setValue(lastIdx);
        const int pointsAtEnd = charts->batteryPointCount();
        QVERIFY(pointsAtEnd > 1);

        slider->setValue(0);
        QCOMPARE(engine.currentReplayIndex(), static_cast<std::size_t>(0));
        QCOMPARE(charts->batteryPointCount(), 1);

        slider->setValue(lastIdx);
        QCOMPARE(charts->batteryPointCount(), pointsAtEnd);
#endif
    }

    void testFlightModesFormationAndVisualAltitude() {
#ifdef AEROGRID_SOURCE_DIR
        const QString baseDir = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/";
        const QString demoPath = baseDir + "demo.json";
        const QString patrolPath = baseDir + "circle_patrol_relay.json";
        QVERIFY2(QFile::exists(demoPath), "demo.json bulunamadı!");
        QVERIFY2(QFile::exists(patrolPath), "circle_patrol_relay.json bulunamadı!");

        CoreEngineAdapter engine;
        QString err;
        QVERIFY2(engine.loadScenario(demoPath, err), qPrintable(err));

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

        // G3: 2a. t=41s (820 * 0.05s) — Aynı karede Core ile GUI modu ve konumu birebir eşleşmeli
        auto toGuiMode = [](FlightMode m) {
            switch (m) {
                case FlightMode::Idle:           return GuiFlightMode::Idle;
                case FlightMode::FollowingRoute: return GuiFlightMode::FollowingRoute;
                case FlightMode::Evading:        return GuiFlightMode::Evading;
                case FlightMode::ReturningHome:  return GuiFlightMode::ReturningHome;
                case FlightMode::Completed:      return GuiFlightMode::Completed;
                case FlightMode::Emergency:      return GuiFlightMode::Emergency;
            }
            return GuiFlightMode::Idle;
        };

        engine.start();
        for (int i = 0; i < 820; ++i) {
            engine.step(0.05);
        }
        const WorldSnapshot raw41 = engine.getCoreSnapshot();
        const GuiWorldSnapshot gui41 = engine.getSnapshot();

        bool matched41 = false;
        FlightMode rawMode41 = FlightMode::Idle;
        for (const auto& cu : raw41.uavs) {
            if (cu.id != 1) continue;
            rawMode41 = cu.flightMode;
            for (const auto& gu : gui41.uavs) {
                if (gu.id != 1) continue;
                matched41 = true;
                QCOMPARE(gu.mode, toGuiMode(cu.flightMode));
                QVERIFY(qAbs(gu.position.x() - cu.position.x) < 1e-6);
                QVERIFY(qAbs(gu.position.y() - cu.position.y) < 1e-6);
            }
        }
        QVERIFY(matched41);
        QVERIFY(gui41.hasFormationStatus);
        QCOMPARE(gui41.formationStatus.selected, QStringLiteral("Circle"));
        QCOMPARE(gui41.formationStatus.applied, QStringLiteral("None"));
        QVERIFY(gui41.formationStatus.members.isEmpty());

        // G3: 2b. En fazla 180 s içinde gerçek tamamlanma, hedefte sıfır hız ve Completed görünümü
        bool uav1Completed = (rawMode41 == FlightMode::Completed);
        for (int i = 820; !uav1Completed && i < 3600; ++i) {
            engine.step(0.05);
            const WorldSnapshot rawNow = engine.getCoreSnapshot();
            for (const auto& u : rawNow.uavs) {
                if (u.id == 1 && u.flightMode == FlightMode::Completed) {
                    uav1Completed = true;
                    break;
                }
            }
        }
        QVERIFY2(uav1Completed, "U1 180 s içinde Completed durumuna ulaşmadı.");
        const GuiWorldSnapshot guiDone = engine.getSnapshot();
        bool verifiedDone = false;
        for (const auto& u : guiDone.uavs) {
            if (u.id == 1) {
                verifiedDone = true;
                QCOMPARE(u.mode, GuiFlightMode::Completed);
                QVERIFY(qAbs(u.speed) < 1e-3);
                QVERIFY(QLineF(u.position, u.target).length() <= 15.0);
            }
        }
        QVERIFY(verifiedDone);

        // 3. circle_patrol_relay.json: Aktif üyeler gerçek Navigation çıktısından gelmeli
        err.clear();
        QVERIFY2(engine.loadScenario(patrolPath, err), qPrintable(err));
        engine.start();
        int maxActiveMembers = 0;
        for (int i = 0; i < 1200; ++i) {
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

    void testPhysicalObstacleAndRouteReplan() {
        // G5: Küçük 800x420 haritada (405,205) çevresine yeterli fren mesafesi varken fiziksel engel ekleme
        Scenario s;
        s.map = {800.0, 420.0, 10.0};
        s.base.position = {65.0, 205.0};
        s.base.commRange = 1500.0;
        s.formation = FormationType::None;

        UAVSpec u1;
        u1.id = 1;
        u1.type = UAVType::Recon;
        u1.position = {65.0, 205.0};
        u1.target = {735.0, 205.0};
        u1.maxSpeed = 32.0;
        u1.commRange = 1500.0;
        u1.batteryPct = 100.0;
        s.uavs.push_back(u1);

        CoreEngineAdapter engine(s);
        engine.start();
        for (int i = 0; i < 20; ++i) { // t = 1.0 s
            engine.step(0.05);
        }

        const std::size_t preObsFrameIdx = engine.replayFrameCount() - 1;
        const int revBefore = engine.getCoreSnapshot().mapRevision;
        QCOMPARE(engine.getSnapshot().obstacles.size(), 0);
        QCOMPARE(engine.getSnapshot().zones.size(), 0);

        // Geçersiz boyutlu engel reddedilmeli
        ObstacleSnapshot badObs;
        badObs.shape = ZoneShapeType::Circle;
        badObs.center = QPointF(405.0, 205.0);
        badObs.radius = -15.0;
        engine.addObstacle(badObs);
        QVERIFY(!engine.lastCommandSucceeded());
        QCOMPARE(engine.getSnapshot().obstacles.size(), 0);
        QCOMPARE(engine.getCoreSnapshot().mapRevision, revBefore);

        // Geçerli fiziksel engel ekle (No-Fly veya radar kullanmadan)
        ObstacleSnapshot obs;
        obs.shape = ZoneShapeType::Circle;
        obs.center = QPointF(405.0, 205.0);
        obs.radius = 60.0;
        engine.addObstacle(obs);
        QVERIFY2(engine.lastCommandSucceeded(), qPrintable(engine.lastError()));
        QCOMPARE(engine.getSnapshot().obstacles.size(), 1);
        QCOMPARE(engine.getSnapshot().zones.size(), 0);
        QCOMPARE(engine.getCoreSnapshot().mapRevision, revBefore + 1);

        for (int i = 0; i < 10; ++i) { // t = 1.5 s: yeniden planlama ve kayıt
            engine.step(0.05);
        }
        engine.pause();

        const GuiWorldSnapshot after = engine.getSnapshot();
        QCOMPARE(after.obstacles.size(), 1);
        QCOMPARE(after.obstacles[0].shape, ZoneShapeType::Circle);
        QVERIFY(qAbs(after.obstacles[0].center.x() - 405.0) < 1e-6);
        QVERIFY(qAbs(after.obstacles[0].center.y() - 205.0) < 1e-6);
        QVERIFY(qAbs(after.obstacles[0].radius - 60.0) < 1e-6);

        // Etkilenen rota düz y=205 hattından sapmış olmalı
        QVERIFY(!after.uavs.isEmpty());
        bool pathDetoured = false;
        for (const QPointF& wp : after.uavs[0].plannedPath) {
            if (qAbs(wp.y() - 205.0) > 10.0) {
                pathDetoured = true;
                break;
            }
        }
        QVERIFY2(pathDetoured, "Fiziksel engel eklenmesine rağmen U1 rotası sapmadı.");

        // Kayıt öncesi ve sonrası Replay kareleri
        auto frameObstacleCount = [](const auto& frame) -> std::optional<std::size_t> {
            using FrameT = std::decay_t<decltype(frame)>;
            if constexpr (TestHasFrameObstacles<FrameT>::value) {
                return frame.obstacles.size();
            } else {
                (void)frame;
                return std::nullopt;
            }
        };
        const auto preFrame = engine.replayFrameAt(preObsFrameIdx);
        const auto postFrame = engine.replayFrameAt(engine.replayFrameCount() - 1);
        QVERIFY(preFrame.has_value() && postFrame.has_value());
        if (const auto preCount = frameObstacleCount(*preFrame); preCount.has_value()) {
            QCOMPARE(*preCount, static_cast<std::size_t>(0));
        }
        if (const auto postCount = frameObstacleCount(*postFrame); postCount.has_value()) {
            QCOMPARE(*postCount, static_cast<std::size_t>(1));
        }
    }

    void testPreFlightUavValidatorAndApply() {
        CoreEngineAdapter engine;
        const Scenario base = engine.activeScenario();
        const int baseCount = static_cast<int>(base.uavs.size());

        UAVSpec validCargo;
        validCargo.id = 99;
        validCargo.type = UAVType::Cargo;
        validCargo.position = {120.0, 200.0};
        validCargo.target = {600.0, 400.0};
        validCargo.maxSpeed = 35.0;
        validCargo.batteryPct = 100.0;
        validCargo.commRange = 300.0;
        validCargo.payloadWeightKg = 8.5;

        QString err;
        QVERIFY2(AddUavDialog::validateSpec(base, validCargo, err), qPrintable(err));

        // Çakışan ID reddedilmeli
        UAVSpec dupId = validCargo;
        dupId.id = base.uavs.front().id;
        QVERIFY(!AddUavDialog::validateSpec(base, dupId, err));
        QVERIFY(!err.isEmpty());

        // Sağ/alt sınır (x == width) reddedilmeli
        UAVSpec edgePos = validCargo;
        edgePos.position.x = base.map.width;
        QVERIFY(!AddUavDialog::validateSpec(base, edgePos, err));

        // Negatif kargo yükü reddedilmeli
        UAVSpec negCargo = validCargo;
        negCargo.payloadWeightKg = -1.0;
        QVERIFY(!AddUavDialog::validateSpec(base, negCargo, err));

        // Geçersiz Recon sensorDuty / harita dışı devriye reddedilmeli
        UAVSpec badRecon = validCargo;
        badRecon.type = UAVType::Recon;
        badRecon.sensorDuty = 1.5;
        QVERIFY(!AddUavDialog::validateSpec(base, badRecon, err));

        badRecon.sensorDuty = 0.5;
        badRecon.patrolWaypoints = {{base.map.width + 10.0, 50.0}};
        QVERIFY(!AddUavDialog::validateSpec(base, badRecon, err));

        // Geçerli araç senaryoya eklenince motor yeniden kurulmalı
        Scenario updated = base;
        updated.uavs.push_back(validCargo);
        err.clear();
        QVERIFY2(engine.applyScenario(updated, err), qPrintable(err));
        QCOMPARE(engine.getSnapshot().uavs.size(), baseCount + 1);
    }

    void testMapViewZoomPanBoundsAndObstaclePreviewCancel() {
        TacticalMapScene scene;
        GuiWorldSnapshot world;
        world.width = 800.0;
        world.height = 600.0;
        GuiUAVSnapshot u;
        u.id = 1;
        u.position = QPointF(100.0, 100.0);
        world.uavs.push_back(u);
        scene.renderWorld(world);

        TacticalMapView view(&scene);
        view.resize(900, 700);
        view.show();
        QCoreApplication::processEvents();

        // Zoom sınırları: 0.35 <= zoomFactor <= 4.0
        for (int i = 0; i < 30; ++i) {
            QWheelEvent ev(QPointF(400, 300), QPointF(400, 300), QPoint(0, 0), QPoint(0, 120),
                           Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
            QCoreApplication::sendEvent(view.viewport(), &ev);
        }
        QVERIFY(view.zoomFactor() <= 4.0 + 1e-6);
        QVERIFY(view.zoomFactor() > 1.0);

        // Yakınlaştırma sonrası gerçek Qt tıklamasıyla hedef atama
        QSignalSpy wpSpy(&scene, &TacticalMapScene::waypointRequested);
        scene.setSelectedUavId(1);
        scene.setInteractionMode(InteractionMode::SetWaypoint);
        view.setInteractionMode(InteractionMode::SetWaypoint);
        const QPoint viewClickPos = view.mapFromScene(QPointF(300.0, 250.0));
        QTest::mouseClick(view.viewport(), Qt::LeftButton, Qt::NoModifier, viewClickPos);
        QCOMPARE(wpSpy.count(), 1);
        const QPointF emittedPt = wpSpy.takeFirst().at(1).toPointF();
        QVERIFY(QLineF(emittedPt, QPointF(300.0, 250.0)).length() < 5.0);

        for (int i = 0; i < 60; ++i) {
            QWheelEvent ev(QPointF(400, 300), QPointF(400, 300), QPoint(0, 0), QPoint(0, -120),
                           Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
            QCoreApplication::sendEvent(view.viewport(), &ev);
        }
        QVERIFY(view.zoomFactor() >= 0.35 - 1e-6);

        // Pan modu sürükleme modunu açmalı, Select kapatmalı
        view.setInteractionMode(InteractionMode::Pan);
        QCOMPARE(view.dragMode(), QGraphicsView::ScrollHandDrag);
        view.setInteractionMode(InteractionMode::Select);
        QCOMPARE(view.dragMode(), QGraphicsView::NoDrag);

        // Sıkı harita sınırı: x == width veya y == height reddedilmeli
        QSignalSpy radarSpy(&scene, &TacticalMapScene::addRadarRequested);
        QSignalSpy statusSpy(&scene, &TacticalMapScene::statusMessage);
        scene.setInteractionMode(InteractionMode::AddRadar);

        auto sendScenePress = [&](const QPointF& pt, Qt::MouseButton btn = Qt::LeftButton) {
            QGraphicsSceneMouseEvent ev(QEvent::GraphicsSceneMousePress);
            ev.setScenePos(pt);
            ev.setButton(btn);
            ev.setButtons(btn);
            QCoreApplication::sendEvent(&scene, &ev);
        };

        sendScenePress(QPointF(800.0, 100.0));
        sendScenePress(QPointF(100.0, 600.0));
        QCOMPARE(radarSpy.count(), 0);
        QCOMPARE(statusSpy.count(), 2);

        sendScenePress(QPointF(799.5, 599.5));
        QCOMPARE(radarSpy.count(), 1);

        // Engel önizleme ve Esc iptali
        QSignalSpy obsSpy(&scene, &TacticalMapScene::addObstacleRequested);
        scene.setInteractionMode(InteractionMode::AddObstacleRect);
        sendScenePress(QPointF(200.0, 200.0));
        QKeyEvent escEv(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
        QCoreApplication::sendEvent(&scene, &escEv);
        QGraphicsSceneMouseEvent relEv(QEvent::GraphicsSceneMouseRelease);
        relEv.setScenePos(QPointF(300.0, 300.0));
        relEv.setButton(Qt::LeftButton);
        QCoreApplication::sendEvent(&scene, &relEv);
        QCOMPARE(obsSpy.count(), 0);
    }

    void testZoneAndObstacleGeometry() {
#ifdef AEROGRID_SOURCE_DIR
        const QString baseDir = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/";
        const QString demoPath = baseDir + "demo.json";
        const QString obsPath = baseDir + "obstacle_test.json";
        QVERIFY2(QFile::exists(demoPath), "demo.json bulunamadı!");
        QVERIFY2(QFile::exists(obsPath), "obstacle_test.json bulunamadı!");

        CoreEngineAdapter engine;
        QString err;
        QVERIFY2(engine.loadScenario(demoPath, err), qPrintable(err));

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

        err.clear();
        QVERIFY2(engine.loadScenario(obsPath, err), qPrintable(err));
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

        for (QGraphicsItem* item : scene.items()) {
            if (auto* zItem = dynamic_cast<ThreatZoneItem*>(item)) {
                QVERIFY(zItem->sourceId() != "radar:live-hidden");
                if (zItem->sourceId() == "nofly:nfz_2") {
                    const QRectF sceneShape = zItem->mapRectToScene(zItem->shape().boundingRect());
                    QVERIFY(qAbs(sceneShape.x() - 406.96) > 1.0 || qAbs(sceneShape.y() - 304.77) > 1.0);
                }
            }
        }
#endif
    }

    void testRepeatedReloadsAndNoSceneLeak() {
#ifdef AEROGRID_SOURCE_DIR
        // G6: Art arda JSON yükleme, Replay ileri-geri ve katman değişiminde öğe sızıntısı olmamalı
        const QString baseDir = QStringLiteral(AEROGRID_SOURCE_DIR) + "/data/scenarios/";
        const QString demoPath = baseDir + "demo.json";
        const QString basicPath = baseDir + "basic.json";
        QVERIFY(QFile::exists(demoPath) && QFile::exists(basicPath));

        CoreEngineAdapter engine;
        MainWindow window;
        stopWindowTimers(window);
        window.bindEngine(&engine);

        auto* scene = window.findChild<TacticalMapScene*>();
        auto* panel = window.findChild<ControlPanelDock*>();
        QVERIFY(scene != nullptr && panel != nullptr);

        QString err;
        QVERIFY2(engine.loadScenario(demoPath, err), qPrintable(err));
        window.bindEngine(&engine);
        const int baselineDemoItems = scene->items().size();

        for (int cycle = 0; cycle < 4; ++cycle) {
            QVERIFY2(engine.loadScenario(basicPath, err), qPrintable(err));
            window.bindEngine(&engine);
            engine.start();
            for (int i = 0; i < 6; ++i) engine.step(0.05);
            engine.pause();
            window.refreshSnapshot();
            QVERIFY(engine.seekReplay(0));
            window.refreshSnapshot();
            engine.exitReplayMode();
            window.refreshSnapshot();

            for (auto* cb : panel->findChildren<QCheckBox*>()) {
                cb->setChecked(!cb->isChecked());
                cb->setChecked(!cb->isChecked());
            }

            QVERIFY2(engine.loadScenario(demoPath, err), qPrintable(err));
            window.bindEngine(&engine);
            QCOMPARE(scene->items().size(), baselineDemoItems);
        }
#endif
    }

=======
>>>>>>> origin/main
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
        QVERIFY(!jsonFiles.isEmpty());
        err.clear();
        const QString validPath = scenarioDir.filePath(jsonFiles.first());
        QVERIFY2(engine.loadScenario(validPath, err), qPrintable(err));
        QVERIFY(!engine.getSnapshot().uavs.isEmpty());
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

        scene->setSelectedUavId(1);
        emit scene->uavSelected(1);
        QCOMPARE(findSelectedMapUavId(scene), 1);
        QVERIFY(readSelectedUavInfoText(panel).contains("ID: U1"));

        const auto checkboxes = panel->findChildren<QCheckBox*>();
        QVERIFY(!checkboxes.isEmpty());
        for (auto* cb : checkboxes) {
            const bool initial = cb->isChecked();
            cb->setChecked(!initial);
            QCOMPARE(cb->isChecked(), !initial);
            cb->setChecked(initial);
            QCOMPARE(cb->isChecked(), initial);
        }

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