#include "gui/CoreEngineAdapter.h"

#include <QDebug>
#include <QStringList>
#include <algorithm>
#include <exception>
#include <cmath>

namespace {
    QString formationTypeToQString(FormationType f) {
    switch (f) {
        case FormationType::V:      return QStringLiteral("V-Formation");
        case FormationType::Circle: return QStringLiteral("Circle");
        case FormationType::None:   return QStringLiteral("None");
    }
    return QStringLiteral("None");
}

double computeVisualAltitude(const UAVSnapshot& u, const Vec2& basePosition) {
    if (u.flightMode == FlightMode::Emergency) {
        return 0.0;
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

    double alt = cruiseAlt - (1.0 - speedRatio) * 12.0;

    if (u.flightMode == FlightMode::ReturningHome) {
        const double distToBase = u.position.distanceTo(basePosition);
        const double approachFactor = std::clamp(distToBase / 150.0, 0.15, 1.0);
        alt *= approachFactor;
    } else if (u.flightMode == FlightMode::Completed) {
        alt = std::max(15.0, cruiseAlt * 0.45);
    }

    const double phase = (100.0 - u.batteryPct) * 6.0
                       + (u.position.x + u.position.y) * 0.02
                       + u.id * 1.7;
    alt += std::sin(phase) * 2.5;
    return std::max(0.0, alt);
}

GuiUAVSnapshot convertUav(const UAVSnapshot& cu, const Vec2& basePosition) {
    GuiUAVSnapshot gu;
    gu.id = cu.id;
    gu.commRange = cu.commRange;
    switch (cu.type) {
        case UAVType::Recon: gu.type = GuiUAVType::Recon; break;
        case UAVType::Cargo: gu.type = GuiUAVType::Cargo; break;
        case UAVType::Relay: gu.type = GuiUAVType::Relay; break;
    }
    gu.position = QPointF(cu.position.x, cu.position.y);
    gu.target = QPointF(cu.target.x, cu.target.y);
    gu.headingRad = cu.headingRad;
    gu.speed = cu.speed;

    if (cu.altitude > 0.0) {
        gu.altitude = cu.altitude;
        gu.altitudeIsEstimated = false;
    } else {
        gu.altitude = computeVisualAltitude(cu, basePosition);
        gu.altitudeIsEstimated = true;
    }

    gu.battery = cu.batteryPct;

    switch (cu.flightMode) {
        case FlightMode::Idle:           gu.mode = GuiFlightMode::Idle; break;
        case FlightMode::FollowingRoute: gu.mode = GuiFlightMode::FollowingRoute; break;
        case FlightMode::Evading:        gu.mode = GuiFlightMode::Evading; break;
        case FlightMode::ReturningHome:  gu.mode = GuiFlightMode::ReturningHome; break;
        case FlightMode::Completed:      gu.mode = GuiFlightMode::Completed; break;
        case FlightMode::Emergency:      gu.mode = GuiFlightMode::Emergency; break;
    }

    switch (cu.commStatus) {
        case CommStatus::Connected:    gu.comm = GuiCommStatus::Connected; break;
        case CommStatus::Relayed:      gu.comm = GuiCommStatus::Relayed; break;
        case CommStatus::Disconnected: gu.comm = GuiCommStatus::Disconnected; break;
    }

    if (cu.relayAssignedUavId.has_value()) {
        gu.hasRelayAssignment = true;
        gu.relayAssignedUavId = *cu.relayAssignedUavId;
    }
    if (cu.cargo.has_value()) {
        gu.hasCargoInfo = true;
        gu.cargoDelivered = cu.cargo->delivered;
    }
    if (cu.recon.has_value() && cu.recon->patrolWaypointIndex.has_value()) {
        gu.hasPatrolIndex = true;
        gu.patrolWaypointIndex = static_cast<int>(*cu.recon->patrolWaypointIndex);
    }
    if (cu.routeIssue.has_value()) {
        gu.routeIssue = QString::fromStdString(*cu.routeIssue);
    }
    if (cu.emergencyReason.has_value()) {
        gu.emergencyReason = QString::fromStdString(*cu.emergencyReason);
    }

    if (!cu.plannedPath.empty()) {
        gu.plannedPath.push_back(gu.position);
        for (const auto& wp : cu.plannedPath) {
            gu.plannedPath.push_back(QPointF(wp.x, wp.y));
        }
    }
    return gu;
}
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
        case FlightMode::Idle:           gu.mode = GuiFlightMode::Idle; break;
        case FlightMode::FollowingRoute: gu.mode = GuiFlightMode::FollowingRoute; break;
        case FlightMode::Evading:        gu.mode = GuiFlightMode::Evading; break;
        case FlightMode::ReturningHome:  gu.mode = GuiFlightMode::ReturningHome; break;
        case FlightMode::Completed:      gu.mode = GuiFlightMode::Completed; break;
        case FlightMode::Emergency:      gu.mode = GuiFlightMode::Emergency; break;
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
        z.sourceId = t.id.empty()
            ? QStringLiteral("radar#%1").arg(z.id)
            : QStringLiteral("radar:%1").arg(QString::fromStdString(t.id));
        z.type = ZoneType::Radar;
        z.shape = ZoneShapeType::Circle;
        z.center = QPointF(t.center.x, t.center.y);
        z.radius = t.radius;
        z.cost = t.cost;
        gw.zones.push_back(z);
    }

    for (const auto& nfz : noFlyZones) {
        ZoneSnapshot z;
        z.id = zoneId++;
        z.sourceId = nfz.id.empty()
            ? QStringLiteral("nofly#%1").arg(z.id)
            : QStringLiteral("nofly:%1").arg(QString::fromStdString(nfz.id));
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
            z.rect = QRectF(nfz.position.x - nfz.radius, nfz.position.y - nfz.radius,
                            2.0 * nfz.radius, 2.0 * nfz.radius);
        }
        gw.zones.push_back(z);
    }
}

void appendObstacles(GuiWorldSnapshot& gw, const std::vector<ZoneSpec>& obstacles) {
    int obsId = 1;
    for (const auto& o : obstacles) {
        ObstacleSnapshot ob;
        ob.id = obsId++;
        ob.sourceId = o.id.empty()
            ? QStringLiteral("obs#%1").arg(ob.id)
            : QStringLiteral("obs:%1").arg(QString::fromStdString(o.id));
        if (o.shape == ZoneShape::Circle) {
            ob.shape = ZoneShapeType::Circle;
            ob.center = QPointF(o.position.x, o.position.y);
            ob.radius = o.radius;
            ob.rect = QRectF(o.position.x - o.radius, o.position.y - o.radius,
                             2.0 * o.radius, 2.0 * o.radius);
        } else {
            ob.shape = ZoneShapeType::Rectangle;
            ob.rect = QRectF(o.position.x, o.position.y, o.width, o.height);
            ob.center = ob.rect.center();
            ob.radius = 0.0;
        }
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

void CoreEngineAdapter::rebuildEngine() {
    nextZoneId_ = 1;
    runtime_ = std::make_unique<NavigationRuntime>(scenario_);

    replayController_.exitReplay();
    recorder_.clear();
    recorder_.startRecording();
    recorder_.recordIfDue(runtime_->getSnapshot());
}

void CoreEngineAdapter::start() {
    if (replayController_.isInReplayMode()) {
        replayController_.exitReplay();
    }
    runtime_->start();
}

void CoreEngineAdapter::pause() {
    runtime_->pause();
}

bool CoreEngineAdapter::isRunning() const {
    return runtime_ && runtime_->isRunning();
}

void CoreEngineAdapter::reset() {
    rebuildEngine();
}

void CoreEngineAdapter::step(double dt) {
    if (!runtime_ || !runtime_->isRunning()) return;
    try {
        runtime_->step(dt);
        recorder_.recordIfDue(runtime_->getSnapshot());
    } catch (const std::exception& ex) {
        qWarning() << "CoreEngineAdapter::step error:" << ex.what();
    }
}

GuiWorldSnapshot CoreEngineAdapter::convertToGuiSnapshot(
    const WorldSnapshot& cw,
    const FormationStatus* formationStatus) const {
    GuiWorldSnapshot gw;
    gw.width = cw.map.width;
    gw.height = cw.map.height;
    gw.simTime = cw.simTimeSec;
    gw.basePosition = QPointF(cw.base.position.x, cw.base.position.y);
    gw.baseCommRange = cw.base.commRange;

    for (const auto& cu : cw.uavs) {
        gw.uavs.push_back(convertUav(cu, cw.base.position));
    }
    appendZones(gw, cw.threats, cw.noFlyZones);
    appendObstacles(gw, cw.obstacles);

    if (formationStatus) {
        gw.hasFormationStatus = true;
        gw.formationStatus.selected = formationTypeToQString(formationStatus->selected);
        gw.formationStatus.applied = formationTypeToQString(formationStatus->applied);
        for (int id : formationStatus->members) {
            gw.formationStatus.members.push_back(id);
        }
        gw.formationStatus.reason = QString::fromStdString(formationStatus->reason);
    } else {
        gw.hasFormationStatus = false;
        gw.formationStatus.selected = formationTypeToQString(cw.formation);
        gw.formationStatus.applied = QStringLiteral("None");
    }
    return gw;
}

WorldSnapshot CoreEngineAdapter::getCoreSnapshot() const {
    return runtime_->getSnapshot();
}

GuiWorldSnapshot CoreEngineAdapter::getSnapshot() const {
    const WorldSnapshot cw = runtime_->getSnapshot();
    const FormationStatus fs = runtime_->formationStatus();
    return convertToGuiSnapshot(cw, &fs);
}

std::optional<RecordedFrame> CoreEngineAdapter::currentReplayFrame() const {
    return replayController_.currentFrame();
}

QString CoreEngineAdapter::currentFormation() const {
    if (!runtime_) return QStringLiteral("None");
    return formationTypeToQString(runtime_->getSnapshot().formation);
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
GuiWorldSnapshot CoreEngineAdapter::convertFrameToGuiSnapshot(const RecordedFrame& frame) const {
    GuiWorldSnapshot gw;
    gw.width = scenario_.map.width;
    gw.height = scenario_.map.height;
    gw.simTime = frame.timestampSec;
    gw.basePosition = QPointF(scenario_.base.position.x, scenario_.base.position.y);
    gw.baseCommRange = scenario_.base.commRange;

    for (const auto& cu : frame.uavs) {
        GuiUAVSnapshot gu = convertUav(cu, scenario_.base.position);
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
    gw.hasFormationStatus = false;
    gw.formationStatus.selected = currentFormation();
    gw.formationStatus.applied = QStringLiteral("None");
    return gw;
}

void CoreEngineAdapter::setTarget(int uavId, const QPointF& point) {
    try {
        runtime_->setTarget(uavId, {point.x(), point.y()});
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
        t.cost = (zone.cost > 0.0) ? zone.cost : 50.0;
        runtime_->addThreat(t);
    } catch (const std::exception& ex) {
        qWarning() << "addThreat error:" << ex.what();
    }
}

void CoreEngineAdapter::addNoFlyZone(const ZoneSnapshot& zone) {
    try {
        ZoneSpec z;
        z.id = "gui-nofly-" + std::to_string(nextZoneId_++);
        if (zone.shape == ZoneShapeType::Rectangle) {
            z.shape = ZoneShape::Rectangle;
            z.position = {zone.rect.x(), zone.rect.y()};
            z.width = zone.rect.width();
            z.height = zone.rect.height();
        } else {
            z.shape = ZoneShape::Circle;
            z.position = {zone.center.x(), zone.center.y()};
            z.radius = zone.radius;
        }
        runtime_->addNoFlyZone(z);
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
    runtime_->changeFormation(f);
}

bool CoreEngineAdapter::enterReplayMode() {
    runtime_->pause();
    if (replayController_.isInReplayMode()) {
        return true;
    }
    if (!replayController_.enterReplay()) {
        return false;
    }
    const std::size_t count = recorder_.frameCount();
    if (count > 0) {
        replayController_.seek(count - 1);
    }
    return true;
}

void CoreEngineAdapter::exitReplayMode() {
    replayController_.exitReplay();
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

std::size_t CoreEngineAdapter::currentReplayIndex() const {
    return replayController_.currentIndex();
}

std::optional<RecordedFrame> CoreEngineAdapter::replayFrameAt(std::size_t index) const {
    return recorder_.frameAt(index);
}


std::optional<GuiWorldSnapshot> CoreEngineAdapter::currentReplaySnapshot() const {
    const auto frame = currentReplayFrame();
    if (!frame.has_value()) {
        return std::nullopt;
    }
    return convertFrameToGuiSnapshot(*frame);
}