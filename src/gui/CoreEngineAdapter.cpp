#include "gui/CoreEngineAdapter.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QDebug>
#include <algorithm>
#include <exception>

CoreEngineAdapter::CoreEngineAdapter()
    : CoreEngineAdapter(makeDefaultScenario()) {}

CoreEngineAdapter::CoreEngineAdapter(const Scenario& scenario)
    : scenario_(scenario) {
    rebuildEngine();
}

Scenario CoreEngineAdapter::makeDefaultScenario() {
    Scenario s;
    s.map = {800.0, 600.0, 20.0};
    s.base.position = {40.0, 300.0};
    s.base.commRange = 280.0;

    ZoneSpec obs;
    obs.id = "obs-1";
    obs.shape = ZoneShape::Rectangle;
    obs.position = {320.0, 220.0};
    obs.width = 80.0;
    obs.height = 50.0;
    s.obstacles.push_back(obs);

    ThreatZone radar;
    radar.id = "radar-1";
    radar.center = {550.0, 200.0};
    radar.radius = 90.0;
    radar.cost = 50.0;
    s.radarZones.push_back(radar);

    ZoneSpec nfz;
    nfz.id = "nofly-1";
    nfz.shape = ZoneShape::Circle;
    nfz.position = {220.0, 420.0};
    nfz.radius = 70.0;
    s.noFlyZones.push_back(nfz);

    const UAVType types[6] = {
        UAVType::Recon, UAVType::Recon,
        UAVType::Cargo, UAVType::Cargo,
        UAVType::Relay, UAVType::Relay
    };

    for (int i = 0; i < 6; ++i) {
        UAVSpec u;
        u.id = i + 1;
        u.type = types[i];
        u.position = {80.0 + i * 35.0, 90.0 + i * 75.0};
        u.target = {680.0, 80.0 + i * 80.0};
        u.maxSpeed = 40.0 + i * 3.0;
        u.commRange = 220.0;
        u.batteryPct = 100.0;
        s.uavs.push_back(u);
    }
    return s;
}

void CoreEngineAdapter::syncNavigationMap(const WorldSnapshot& world) {
    if (world.mapRevision > knownRevision_) {
        navigation_.onMapChanged({
            world.mapRevision,
            world.threats,
            world.obstacles,
            world.noFlyZones
        });
        knownRevision_ = world.mapRevision;
    }
}

void CoreEngineAdapter::rebuildEngine() {
    knownRevision_ = 0;
    nextZoneId_ = 1;
    navigation_.configureFromScenario(scenario_);

    engine_ = std::make_unique<SimulationEngine>(
        scenario_,
        [this](const WorldSnapshot& world, const UAVSnapshot& uav) {
            syncNavigationMap(world);
            return navigation_.planPath(uav.position, uav.target);
        }
    );

    auto snap = engine_->getSnapshot();
    auto conns = navigation_.analyzeConnections(snap);
    engine_->applyCommStatusUpdates(conns);
}

void CoreEngineAdapter::start() { engine_->start(); }
void CoreEngineAdapter::pause() { engine_->pause(); }
bool CoreEngineAdapter::isRunning() const { return engine_->isRunning(); }

void CoreEngineAdapter::reset() {
    rebuildEngine();
}

void CoreEngineAdapter::step(double dt) {
    if (!engine_->isRunning()) return;

    try {
        const auto before = engine_->getSnapshot();
        syncNavigationMap(before);

        const auto conns = navigation_.analyzeConnections(before);
        engine_->applyCommStatusUpdates(conns);

        const auto relays = navigation_.assignRelayTargets(engine_->getSnapshot());
        engine_->applyRelayAssignments(relays);

        const auto steering = navigation_.computeSteering(engine_->getSnapshot());
        engine_->step(dt, steering);
    } catch (const std::exception& ex) {
        qWarning() << "CoreEngineAdapter::step error:" << ex.what();
    }
}

GuiWorldSnapshot CoreEngineAdapter::getSnapshot() const {
    const WorldSnapshot cw = engine_->getSnapshot();

    GuiWorldSnapshot gw;
    gw.width = cw.map.width;
    gw.height = cw.map.height;
    gw.simTime = cw.simTimeSec;

    for (const auto& cu : cw.uavs) {
        GuiUAVSnapshot gu;
        gu.id = cu.id;
        switch (cu.type) {
            case UAVType::Recon: gu.type = GuiUAVType::Recon; break;
            case UAVType::Cargo: gu.type = GuiUAVType::Cargo; break;
            case UAVType::Relay: gu.type = GuiUAVType::Relay; break;
        }
        gu.position = QPointF(cu.position.x, cu.position.y);
        gu.headingRad = cu.headingRad;
        gu.speed = cu.speed;
        gu.altitude = cu.altitude;
        gu.battery = cu.batteryPct;

        switch (cu.flightMode) {
            case FlightMode::Evading:       gu.mode = GuiFlightMode::Evading; break;
            case FlightMode::ReturningHome: gu.mode = GuiFlightMode::ReturningHome; break;
            case FlightMode::Emergency:     gu.mode = GuiFlightMode::Emergency; break;
            default:                        gu.mode = GuiFlightMode::Moving; break;
        }

        switch (cu.commStatus) {
            case CommStatus::Connected:    gu.comm = GuiCommStatus::Connected; break;
            case CommStatus::Relayed:      gu.comm = GuiCommStatus::Relayed; break;
            case CommStatus::Disconnected: gu.comm = GuiCommStatus::Disconnected; break;
        }

        if (!cu.plannedPath.empty()) {
            gu.plannedPath.push_back(gu.position);
            for (const auto& wp : cu.plannedPath) {
                gu.plannedPath.push_back(QPointF(wp.x, wp.y));
            }
        }
        gw.uavs.push_back(gu);
    }

    int zoneId = 1;
    for (const auto& t : cw.threats) {
        ZoneSnapshot z;
        z.id = zoneId++;
        z.type = ZoneType::Radar;
        z.center = QPointF(t.center.x, t.center.y);
        z.radius = t.radius;
        gw.zones.push_back(z);
    }

    for (const auto& nfz : cw.noFlyZones) {
        ZoneSnapshot z;
        z.id = zoneId++;
        z.type = ZoneType::NoFly;
        if (nfz.shape == ZoneShape::Circle) {
            z.center = QPointF(nfz.position.x, nfz.position.y);
            z.radius = nfz.radius;
        } else {
            z.center = QPointF(nfz.position.x + nfz.width * 0.5,
                               nfz.position.y + nfz.height * 0.5);
            z.radius = std::max(nfz.width, nfz.height) * 0.5;
        }
        gw.zones.push_back(z);
    }

    int obsId = 1;
    for (const auto& o : cw.obstacles) {
        ObstacleSnapshot ob;
        ob.id = obsId++;
        ob.rect = QRectF(o.position.x, o.position.y, o.width, o.height);
        gw.obstacles.push_back(ob);
    }

    return gw;
}

void CoreEngineAdapter::setTarget(int uavId, const QPointF& point) {
    try {
        engine_->setTarget(uavId, {point.x(), point.y()});
    } catch (const std::exception& ex) {
        qWarning() << "setTarget error:" << ex.what();
    }
}

void CoreEngineAdapter::addThreat(const ZoneSnapshot& zone) {
    try {
        ThreatZone t;
        t.id = "gui-radar-" + std::to_string(nextZoneId_++);
        t.center = {zone.center.x(), zone.center.y()};
        t.radius = zone.radius;
        t.cost = 50.0;
        engine_->addThreat(t);
    } catch (const std::exception& ex) {
        qWarning() << "addThreat error:" << ex.what();
    }
}

void CoreEngineAdapter::addNoFlyZone(const ZoneSnapshot& zone) {
    try {
        ZoneSpec z;
        z.id = "gui-nofly-" + std::to_string(nextZoneId_++);
        z.shape = ZoneShape::Circle;
        z.position = {zone.center.x(), zone.center.y()};
        z.radius = zone.radius;
        engine_->addNoFlyZone(z);
    } catch (const std::exception& ex) {
        qWarning() << "addNoFlyZone error:" << ex.what();
    }
}

void CoreEngineAdapter::setFormation(const QString& formation) {
    FormationType f = FormationType::None;
    if (formation.contains("V", Qt::CaseInsensitive)) {
        f = FormationType::V;
    } else if (formation.contains("Circle", Qt::CaseInsensitive) ||
               formation.contains("Daire", Qt::CaseInsensitive)) {
        f = FormationType::Circle;
    }
    engine_->changeFormation(f);
}

bool CoreEngineAdapter::loadScenario(const QString& filePath, QString& errorOut) {
    if (filePath.isEmpty()) {
        errorOut = "Dosya yolu bos.";
        return false;
    }

    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        errorOut = "Dosya acilamadi: " + file.errorString();
        return false;
    }

    QJsonParseError parseErr;
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &parseErr);
    if (parseErr.error != QJsonParseError::NoError || !doc.isObject()) {
        errorOut = "Gecersiz JSON: " + parseErr.errorString();
        return false;
    }

    const QJsonObject root = doc.object();
    Scenario loaded;

    // 1. Harita boyutlari (hem "map": {...} hem kokteki width/height desteklenir)
    if (root.contains("map") && root["map"].isObject()) {
        const QJsonObject m = root["map"].toObject();
        loaded.map.width = m.value("width").toDouble(800.0);
        loaded.map.height = m.value("height").toDouble(600.0);
        loaded.map.cellSize = m.value("cellSize").toDouble(20.0);
    } else {
        loaded.map.width = root.value("width").toDouble(800.0);
        loaded.map.height = root.value("height").toDouble(600.0);
        loaded.map.cellSize = root.value("cellSize").toDouble(20.0);
    }

    // 2. Us (Base)
    if (root.contains("base") && root["base"].isObject()) {
        const QJsonObject b = root["base"].toObject();
        if (b.contains("position") && b["position"].isObject()) {
            loaded.base.position = {
                b["position"].toObject().value("x").toDouble(40.0),
                b["position"].toObject().value("y").toDouble(300.0)
            };
        } else {
            loaded.base.position = { b.value("x").toDouble(40.0), b.value("y").toDouble(300.0) };
        }
        loaded.base.commRange = b.value("commRange").toDouble(280.0);
    } else {
        loaded.base.position = {40.0, 300.0};
        loaded.base.commRange = 280.0;
    }

    // 3. Engeller (Obstacles)
    int obsIdx = 1;
    for (const auto& val : root.value("obstacles").toArray()) {
        const QJsonObject o = val.toObject();
        ZoneSpec obs;
        obs.id = o.value("id").toString(QString("obs-%1").arg(obsIdx++)).toStdString();
        obs.shape = ZoneShape::Rectangle;
        if (o.contains("position") && o["position"].isObject()) {
            obs.position = { o["position"].toObject().value("x").toDouble(),
                             o["position"].toObject().value("y").toDouble() };
        } else {
            obs.position = { o.value("x").toDouble(), o.value("y").toDouble() };
        }
        obs.width = o.value("width").toDouble(o.value("w").toDouble(60.0));
        obs.height = o.value("height").toDouble(o.value("h").toDouble(40.0));
        loaded.obstacles.push_back(obs);
    }

    // 4. Radar / Tehdit Bolgeleri ("radarZones" veya "threats")
    int radarIdx = 1;
    const QJsonArray radarArr = root.contains("radarZones")
        ? root.value("radarZones").toArray()
        : root.value("threats").toArray();
    for (const auto& val : radarArr) {
        const QJsonObject r = val.toObject();
        ThreatZone t;
        t.id = r.value("id").toString(QString("radar-%1").arg(radarIdx++)).toStdString();
        if (r.contains("center") && r["center"].isObject()) {
            t.center = { r["center"].toObject().value("x").toDouble(),
                         r["center"].toObject().value("y").toDouble() };
        } else {
            t.center = { r.value("x").toDouble(), r.value("y").toDouble() };
        }
        t.radius = r.value("radius").toDouble(70.0);
        t.cost = r.value("cost").toDouble(50.0);
        loaded.radarZones.push_back(t);
    }

    // 5. Ucusa Yasak Bolgeler (No-Fly Zones)
    int nfzIdx = 1;
    for (const auto& val : root.value("noFlyZones").toArray()) {
        const QJsonObject n = val.toObject();
        ZoneSpec z;
        z.id = n.value("id").toString(QString("nofly-%1").arg(nfzIdx++)).toStdString();
        const QString shapeStr = n.value("shape").toString("Circle");
        z.shape = (shapeStr.compare("Rectangle", Qt::CaseInsensitive) == 0)
            ? ZoneShape::Rectangle : ZoneShape::Circle;
        if (n.contains("position") && n["position"].isObject()) {
            z.position = { n["position"].toObject().value("x").toDouble(),
                           n["position"].toObject().value("y").toDouble() };
        } else if (n.contains("center") && n["center"].isObject()) {
            z.position = { n["center"].toObject().value("x").toDouble(),
                           n["center"].toObject().value("y").toDouble() };
        } else {
            z.position = { n.value("x").toDouble(), n.value("y").toDouble() };
        }
        z.width = n.value("width").toDouble(0.0);
        z.height = n.value("height").toDouble(0.0);
        z.radius = n.value("radius").toDouble(60.0);
        loaded.noFlyZones.push_back(z);
    }

    // 6. Tek "zones" dizisi kullanan eski mock_scenario.json destegi
    for (const auto& val : root.value("zones").toArray()) {
        const QJsonObject z = val.toObject();
        const QString typeStr = z.value("type").toString("Radar");
        const double cx = z.contains("center") ? z["center"].toObject().value("x").toDouble() : z.value("x").toDouble();
        const double cy = z.contains("center") ? z["center"].toObject().value("y").toDouble() : z.value("y").toDouble();
        const double rad = z.value("radius").toDouble(60.0);

        if (typeStr.compare("NoFly", Qt::CaseInsensitive) == 0) {
            ZoneSpec nfz;
            nfz.id = z.value("id").toString(QString("nofly-%1").arg(nfzIdx++)).toStdString();
            nfz.shape = ZoneShape::Circle;
            nfz.position = {cx, cy};
            nfz.radius = rad;
            loaded.noFlyZones.push_back(nfz);
        } else {
            ThreatZone t;
            t.id = z.value("id").toString(QString("radar-%1").arg(radarIdx++)).toStdString();
            t.center = {cx, cy};
            t.radius = rad;
            t.cost = z.value("cost").toDouble(50.0);
            loaded.radarZones.push_back(t);
        }
    }

    // 7. IHA'lar (UAVs)
    int uavIdx = 1;
    for (const auto& val : root.value("uavs").toArray()) {
        const QJsonObject u = val.toObject();
        UAVSpec spec;
        spec.id = u.value("id").toInt(uavIdx++);

        const QString typeStr = u.value("type").toString("Recon");
        if (typeStr.compare("Cargo", Qt::CaseInsensitive) == 0) spec.type = UAVType::Cargo;
        else if (typeStr.compare("Relay", Qt::CaseInsensitive) == 0) spec.type = UAVType::Relay;
        else spec.type = UAVType::Recon;

        if (u.contains("position") && u["position"].isObject()) {
            spec.position = { u["position"].toObject().value("x").toDouble(),
                              u["position"].toObject().value("y").toDouble() };
        } else {
            spec.position = { u.value("x").toDouble(80.0), u.value("y").toDouble(80.0) };
        }

        if (u.contains("target") && u["target"].isObject()) {
            spec.target = { u["target"].toObject().value("x").toDouble(),
                            u["target"].toObject().value("y").toDouble() };
        } else {
            spec.target = { u.value("targetX").toDouble(spec.position.x),
                            u.value("targetY").toDouble(spec.position.y) };
        }

        spec.maxSpeed = u.value("maxSpeed").toDouble(u.value("speed").toDouble(45.0));
        spec.batteryPct = u.value("batteryPct").toDouble(u.value("battery").toDouble(100.0));
        spec.commRange = u.value("commRange").toDouble(220.0);
        loaded.uavs.push_back(spec);
    }

    if (loaded.uavs.empty()) {
        errorOut = "JSON icinde hic IHA (uavs) bulunamadi.";
        return false;
    }

    scenario_ = std::move(loaded);
    rebuildEngine();
    return true;
}