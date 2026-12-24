#include "gui/CoreEngineAdapter.h"

#include <QDebug>
#include <QStringList>
#include <algorithm>
#include <exception>
#include <cmath>

namespace {
    void applyDefaultAltitudes(std::vector<UAVSnapshot>& uavs, const Vec2& basePosition) {
    for (auto& u : uavs) {
        if (u.altitude > 0.0) continue; // Core gerçek irtifa verirse dokunma

        if (u.flightMode == FlightMode::Emergency) {
            u.altitude = 0.0;
            continue;
        }

        double cruiseAlt = 100.0;
        switch (u.type) {
            case UAVType::Recon: cruiseAlt = 120.0; break;
            case UAVType::Cargo: cruiseAlt = 80.0;  break;
            case UAVType::Relay: cruiseAlt = 180.0; break;
        }
        cruiseAlt += (u.id % 3) * 5.0;

        const double speed = u.velocity.length();
        const double speedRatio = (u.maxSpeed > 1e-6)
            ? std::clamp(speed / u.maxSpeed, 0.0, 1.0)
            : 0.0;

        // Seyir hâlinde tam irtifa, yavaşlayınca/dönüşlerde hafif alçalma
        double alt = cruiseAlt - (1.0 - speedRatio) * 12.0;

        // Eve dönerken üsse yaklaştıkça kademeli alçalma
        if (u.flightMode == FlightMode::ReturningHome) {
            const double distToBase = u.position.distanceTo(basePosition);
            const double approachFactor = std::clamp(distToBase / 150.0, 0.15, 1.0);
            alt *= approachFactor;
        } else if (u.flightMode == FlightMode::Completed) {
            alt = std::max(15.0, cruiseAlt * 0.45);
        }

        // Uçuş sırasında hafif barometrik/rüzgâr salınımı (±2.5 m)
        const double phase = (100.0 - u.batteryPct) * 6.0
                           + (u.position.x + u.position.y) * 0.02
                           + u.id * 1.7;
        alt += std::sin(phase) * 2.5;

        u.altitude = std::max(0.0, alt);
    }
}

void applyDefaultAltitudes(WorldSnapshot& world) {
    applyDefaultAltitudes(world.uavs, world.base.position);
}

GuiUAVSnapshot convertUav(const UAVSnapshot& cu) {
    GuiUAVSnapshot gu;
    gu.id = cu.id;
    gu.commRange = cu.commRange;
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
    return gu;
}

void appendZones(GuiWorldSnapshot& gw,
                 const std::vector<ThreatZone>& threats,
                 const std::vector<ZoneSpec>& noFlyZones) {
    int zoneId = 1;
    for (const auto& t : threats) {
        ZoneSnapshot z;
        z.id = zoneId++;
        z.type = ZoneType::Radar;
        z.center = QPointF(t.center.x, t.center.y);
        z.radius = t.radius;
        gw.zones.push_back(z);
    }

    for (const auto& nfz : noFlyZones) {
        ZoneSnapshot z;
        z.id = zoneId++;
        z.type = ZoneType::NoFly;
        if (nfz.shape == ZoneShape::Rectangle) {
            z.shape = ZoneShapeType::Rectangle;
            z.rect = QRectF(nfz.position.x, nfz.position.y, nfz.width, nfz.height);
            z.center = z.rect.center();
            z.radius = 0.0;
        } else {
            z.shape = ZoneShapeType::Circle;
            z.center = QPointF(nfz.position.x, nfz.position.y);
            z.radius = nfz.radius;
        }
        gw.zones.push_back(z);
    }
}

void appendObstacles(GuiWorldSnapshot& gw, const std::vector<ZoneSpec>& obstacles) {
    int obsId = 1;
    for (const auto& o : obstacles) {
        ObstacleSnapshot ob;
        ob.id = obsId++;
        ob.rect = QRectF(o.position.x, o.position.y, o.width, o.height);
        gw.obstacles.push_back(ob);
    }
}

} // namespace

CoreEngineAdapter::CoreEngineAdapter()
    : CoreEngineAdapter(makeDefaultScenario()) {}

CoreEngineAdapter::CoreEngineAdapter(const Scenario& scenario)
    : scenario_(scenario),
      recorder_(0.1, 3600),
      replayController_(recorder_) {
    rebuildEngine();
}

Scenario CoreEngineAdapter::makeDefaultScenario() {
    Scenario s;
    s.map = {800.0, 600.0, 20.0};
    s.base.position = {40.0, 300.0};
    s.base.commRange = 340.0;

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
    nfz.position = {220.0, 470.0};
    nfz.radius = 65.0;
    s.noFlyZones.push_back(nfz);

    struct InitUav {
        UAVType type;
        Vec2 pos;
        Vec2 target;
        double speed;
        double commRange;
    };

    const InitUav presets[6] = {
        {UAVType::Recon, {90.0,  100.0}, {650.0, 100.0}, 45.0, 340.0},
        {UAVType::Recon, {110.0, 170.0}, {650.0, 170.0}, 48.0, 340.0},
        {UAVType::Cargo, {110.0, 250.0}, {650.0, 340.0}, 42.0, 340.0},
        {UAVType::Cargo, {90.0,  320.0}, {650.0, 430.0}, 44.0, 340.0},
        {UAVType::Relay, {150.0, 210.0}, {310.0, 180.0}, 50.0, 360.0},
        {UAVType::Relay, {150.0, 320.0}, {310.0, 360.0}, 50.0, 360.0}
    };

    for (int i = 0; i < 6; ++i) {
        UAVSpec u;
        u.id = i + 1;
        u.type = presets[i].type;
        u.position = presets[i].pos;
        u.target = presets[i].target;
        u.maxSpeed = presets[i].speed;
        u.commRange = presets[i].commRange;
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

    const auto snap = engine_->getSnapshot();
    const auto conns = navigation_.analyzeConnections(snap);
    engine_->applyCommStatusUpdates(conns);

    replayController_.exitReplay();
    recorder_.clear();
    recorder_.startRecording();
    recorder_.recordIfDue(getCoreSnapshot());
}

void CoreEngineAdapter::start() {
    if (replayController_.isInReplayMode()) {
        replayController_.exitReplay();
    }
    recorder_.startRecording();
    engine_->start();
}

void CoreEngineAdapter::pause() {
    engine_->pause();
}

bool CoreEngineAdapter::isRunning() const {
    return engine_->isRunning();
}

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

        const auto steering = navigation_.computeSteering(engine_->getSnapshot(), dt);
        engine_->step(dt, steering);

        const auto after = engine_->getSnapshot();
        engine_->applyCommStatusUpdates(navigation_.analyzeConnections(after));
        recorder_.recordIfDue(getCoreSnapshot());
    } catch (const std::exception& ex) {
        qWarning() << "CoreEngineAdapter::step error:" << ex.what();
    }
}

GuiWorldSnapshot CoreEngineAdapter::convertToGuiSnapshot(const WorldSnapshot& cw) const {
    GuiWorldSnapshot gw;
    gw.width = cw.map.width;
    gw.height = cw.map.height;
    gw.simTime = cw.simTimeSec;
    gw.basePosition = QPointF(cw.base.position.x, cw.base.position.y);
    gw.baseCommRange = cw.base.commRange;

    for (const auto& cu : cw.uavs) {
        gw.uavs.push_back(convertUav(cu));
    }
    appendZones(gw, cw.threats, cw.noFlyZones);
    appendObstacles(gw, cw.obstacles);
    return gw;
}

GuiWorldSnapshot CoreEngineAdapter::convertFrameToGuiSnapshot(const RecordedFrame& frame) const {
    GuiWorldSnapshot gw;
    gw.width = scenario_.map.width;
    gw.height = scenario_.map.height;
    gw.simTime = frame.timestampSec;
    gw.basePosition = QPointF(scenario_.base.position.x, scenario_.base.position.y);
    gw.baseCommRange = scenario_.base.commRange;

    for (const auto& cu : frame.uavs) {
        GuiUAVSnapshot gu = convertUav(cu);
        if (gu.commRange <= 0.0) {
            for (const auto& spec : scenario_.uavs) {
                if (spec.id == gu.id) {
                    gu.commRange = spec.commRange;
                    break;
                }
            }
        }
        gw.uavs.push_back(std::move(gu));
    }
    appendZones(gw, frame.threats, frame.noFlyZones);
    appendObstacles(gw, scenario_.obstacles);
    return gw;
}

WorldSnapshot CoreEngineAdapter::getCoreSnapshot() const {
    WorldSnapshot snap = engine_->getSnapshot();
    applyDefaultAltitudes(snap);
    return snap;
}

GuiWorldSnapshot CoreEngineAdapter::getSnapshot() const {
    return convertToGuiSnapshot(getCoreSnapshot());
}

std::optional<RecordedFrame> CoreEngineAdapter::currentReplayFrame() const {
    auto frame = replayController_.currentFrame();
    if (frame.has_value()) {
        applyDefaultAltitudes(frame->uavs, scenario_.base.position);
    }
    return frame;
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
        errorOut = "Dosya yolu boş.";
        return false;
    }

    if (!scenarioManager_.loadScenario(filePath.toStdString()) ||
        !scenarioManager_.activeScenario().has_value()) {
        QStringList errs;
        for (const auto& e : scenarioManager_.lastErrors()) {
            errs.append(QString::fromStdString(e));
        }
        errorOut = errs.isEmpty() ? "Senaryo yüklenemedi." : errs.join("\n");
        return false;
    }

    scenario_ = *scenarioManager_.activeScenario();
    rebuildEngine();
    return true;
}

std::size_t CoreEngineAdapter::replayFrameCount() const {
    return recorder_.frameCount();
}

bool CoreEngineAdapter::enterReplayMode() {
    engine_->pause();
    recorder_.stopRecording();
    return replayController_.enterReplay();
}

void CoreEngineAdapter::exitReplayMode() {
    replayController_.exitReplay();
    recorder_.startRecording();
}

bool CoreEngineAdapter::isInReplayMode() const {
    return replayController_.isInReplayMode();
}

bool CoreEngineAdapter::seekReplay(std::size_t frameIndex) {
    if (!replayController_.isInReplayMode() && !enterReplayMode()) {
        return false;
    }
    return replayController_.seek(frameIndex);
}

QString CoreEngineAdapter::currentFormation() const {
    if (!engine_) return QStringLiteral("None");
    switch (engine_->getSnapshot().formation) {
        case FormationType::V:      return QStringLiteral("V-Formation");
        case FormationType::Circle: return QStringLiteral("Circle");
        case FormationType::None:
        default:                    return QStringLiteral("None");
    }
}

std::optional<GuiWorldSnapshot> CoreEngineAdapter::currentReplaySnapshot() const {
    const auto frame = currentReplayFrame();
    if (!frame.has_value()) {
        return std::nullopt;
    }
    return convertFrameToGuiSnapshot(*frame);
}