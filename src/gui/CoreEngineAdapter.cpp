#include "gui/CoreEngineAdapter.h"

#include <QDebug>
#include <QFile>
#include <QStringList>
#include <algorithm>
#include <cmath>
#include <exception>
#include <optional>
#include <type_traits>
#include <unordered_set>

namespace {
<<<<<<< HEAD

QString formationTypeToQString(FormationType f) {
    switch (f) {
        case FormationType::V:      return QStringLiteral("V-Formation");
        case FormationType::Circle: return QStringLiteral("Circle");
        case FormationType::None:   return QStringLiteral("None");
    }
    return QStringLiteral("None");
}

template <typename T, typename = void>
struct HasLandedAtBase : std::false_type {};
template <typename T>
struct HasLandedAtBase<T, std::void_t<decltype(std::declval<const T&>().landedAtBase)>> : std::true_type {};

template <typename T>
bool readLandedAtBase(const T& u) {
    if constexpr (HasLandedAtBase<T>::value) {
        return u.landedAtBase;
    }
    return false;
}

template <typename T, typename = void>
struct HasFrameObstacles : std::false_type {};
template <typename T>
struct HasFrameObstacles<T, std::void_t<decltype(std::declval<const T&>().obstacles)>> : std::true_type {};

template <typename T, typename = void>
struct HasSelectedFormation : std::false_type {};
template <typename T>
struct HasSelectedFormation<T, std::void_t<decltype(std::declval<const T&>().selectedFormation)>> : std::true_type {};

template <typename T, typename = void>
struct HasFormationField : std::false_type {};
template <typename T>
struct HasFormationField<T, std::void_t<decltype(std::declval<const T&>().formation)>> : std::true_type {};

template <typename T, typename = void>
struct HasContextFlag : std::false_type {};
template <typename T>
struct HasContextFlag<T, std::void_t<decltype(std::declval<const T&>().hasContext)>> : std::true_type {};

template <typename RecT, typename SnapT, typename = void>
struct HasTwoArgRecordIfDue : std::false_type {};
template <typename RecT, typename SnapT>
struct HasTwoArgRecordIfDue<
    RecT, SnapT,
    std::void_t<decltype(std::declval<RecT&>().recordIfDue(
        std::declval<const SnapT&>(), std::nullopt))>> : std::true_type {};

template <typename RecT, typename SnapT, typename CtxT, typename = void>
struct HasRecordIfDueWithOptionalCtx : std::false_type {};
template <typename RecT, typename SnapT, typename CtxT>
struct HasRecordIfDueWithOptionalCtx<
    RecT, SnapT, CtxT,
    std::void_t<decltype(std::declval<RecT&>().recordIfDue(
        std::declval<const SnapT&>(),
        std::declval<const std::optional<CtxT>&>()))>> : std::true_type {};

template <typename T, typename = void>
struct HasAppliedFormationField : std::false_type {};
template <typename T>
struct HasAppliedFormationField<T, std::void_t<decltype(std::declval<T&>().appliedFormation)>> : std::true_type {};

template <typename T, typename = void>
struct HasActiveMemberIdsField : std::false_type {};
template <typename T>
struct HasActiveMemberIdsField<T, std::void_t<decltype(std::declval<T&>().activeMemberIds)>> : std::true_type {};

template <typename T, typename = void>
struct HasReasonField : std::false_type {};
template <typename T>
struct HasReasonField<T, std::void_t<decltype(std::declval<T&>().reason)>> : std::true_type {};

template <typename T, typename = void>
struct HasRelayReportMethod : std::false_type {};
template <typename T>
struct HasRelayReportMethod<T, std::void_t<decltype(std::declval<const T&>().relayReport())>> : std::true_type {};

template <typename T, typename = void>
struct HasWaitingUavIdsMethod : std::false_type {};
template <typename T>
struct HasWaitingUavIdsMethod<T, std::void_t<decltype(std::declval<const T&>().waitingUavIds())>> : std::true_type {};

template <typename RuntimeT>
void populateLiveRelayAndWaiting(GuiWorldSnapshot& gw, const RuntimeT& runtime) {
    gw.hasRelayReport = false;
    gw.relayReport = GuiRelayReport{};
    gw.waitingUavIds.clear();

    if constexpr (HasRelayReportMethod<RuntimeT>::value) {
        const auto rep = runtime.relayReport();
        gw.hasRelayReport = true;
        for (const auto& r : rep.relays) {
            GuiRelayRole gr;
            gr.relayUavId = r.relayUavId;
            if (r.assignedUavId.has_value()) {
                gr.hasAssignedUav = true;
                gr.assignedUavId = *r.assignedUavId;
            }
            gr.roleArrived = r.roleArrived;
            gr.providingService = r.providingService;
            gr.missionCompleted = r.missionCompleted;
            gw.relayReport.relays.push_back(gr);
        }
        for (const auto& u : rep.unserved) {
            GuiUnservedUav gu;
            gu.uavId = u.uavId;
            gu.reason = QString::fromStdString(u.reason);
            gw.relayReport.unserved.push_back(gu);
        }
    }

    if constexpr (HasWaitingUavIdsMethod<RuntimeT>::value) {
        for (int id : runtime.waitingUavIds()) {
            gw.waitingUavIds.push_back(id);
        }
    }
}

template <typename RecT, typename SnapT>
void recordSnapshotWithoutContext(RecT& recorder, const SnapT& snap) {
    if constexpr (HasTwoArgRecordIfDue<RecT, SnapT>::value) {
        recorder.recordIfDue(snap, std::nullopt);
    } else {
        recorder.recordIfDue(snap);
    }
}

template <typename FrameT, typename RecT, typename SnapT, typename StatusT>
void recordStepSnapshot(RecT& recorder, const SnapT& snap, const StatusT& fs) {
    if constexpr (HasFormationField<FrameT>::value) {
        using CtxT = std::decay_t<decltype(std::declval<const FrameT&>().formation)>;
        if constexpr (HasRecordIfDueWithOptionalCtx<RecT, SnapT, CtxT>::value) {
            CtxT ctx{};
            if constexpr (HasSelectedFormation<CtxT>::value) {
                ctx.selectedFormation = snap.formation;
            }
            if constexpr (HasAppliedFormationField<CtxT>::value) {
                ctx.appliedFormation = fs.applied;
            }
            if constexpr (HasActiveMemberIdsField<CtxT>::value) {
                ctx.activeMemberIds = fs.members;
            }
            if constexpr (HasReasonField<CtxT>::value) {
                ctx.reason = fs.reason;
            }
            recorder.recordIfDue(snap, std::optional<CtxT>(ctx));
            return;
        }
    }
    recordSnapshotWithoutContext(recorder, snap);
}

std::string makeUniqueZoneId(const std::string& prefix,
                             int startCounter,
                             int& nextCounterOut,
                             const Scenario& scenario,
                             const WorldSnapshot& snap) {
    std::unordered_set<std::string> used;
    for (const auto& t : scenario.radarZones) {
        if (!t.id.empty()) used.insert(t.id);
    }
    for (const auto& z : scenario.noFlyZones) {
        if (!z.id.empty()) used.insert(z.id);
    }
    for (const auto& o : scenario.obstacles) {
        if (!o.id.empty()) used.insert(o.id);
    }
    for (const auto& t : snap.threats) {
        if (!t.id.empty()) used.insert(t.id);
    }
    for (const auto& z : snap.noFlyZones) {
        if (!z.id.empty()) used.insert(z.id);
    }
    for (const auto& o : snap.obstacles) {
        if (!o.id.empty()) used.insert(o.id);
    }

    int counter = (startCounter < 1) ? 1 : startCounter;
    std::string candidate;
    do {
        candidate = prefix + std::to_string(counter++);
    } while (used.count(candidate) > 0);
    nextCounterOut = counter;
    return candidate;
}

double computeVisualAltitude(const UAVSnapshot& u, const Vec2& basePosition) {
    if (u.flightMode == FlightMode::Emergency || readLandedAtBase(u)) {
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
=======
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
>>>>>>> origin/main
    GuiUAVSnapshot gu;
    gu.id = cu.id;
    gu.commRange = cu.commRange;
    switch (cu.type) {
        case UAVType::Recon: gu.type = GuiUAVType::Recon; break;
        case UAVType::Cargo: gu.type = GuiUAVType::Cargo; break;
        case UAVType::Relay: gu.type = GuiUAVType::Relay; break;
    }
    gu.position = QPointF(cu.position.x, cu.position.y);
<<<<<<< HEAD
    gu.target = QPointF(cu.target.x, cu.target.y);
    gu.headingRad = cu.headingRad;
    gu.speed = cu.speed;

    const bool landed = readLandedAtBase(cu);
    gu.landedAtBase = landed;
    if (landed) {
        gu.altitude = 0.0;
        gu.altitudeIsEstimated = false;
    } else if (cu.altitude > 0.0) {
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
=======
    gu.headingRad = cu.headingRad;
    gu.speed = cu.speed;
    gu.altitude = cu.altitude;
    gu.battery = cu.batteryPct;

    switch (cu.flightMode) {
        case FlightMode::Evading:       gu.mode = GuiFlightMode::Evading; break;
        case FlightMode::ReturningHome: gu.mode = GuiFlightMode::ReturningHome; break;
        case FlightMode::Emergency:     gu.mode = GuiFlightMode::Emergency; break;
        default:                        gu.mode = GuiFlightMode::Moving; break;
>>>>>>> origin/main
    }

    switch (cu.commStatus) {
        case CommStatus::Connected:    gu.comm = GuiCommStatus::Connected; break;
        case CommStatus::Relayed:      gu.comm = GuiCommStatus::Relayed; break;
        case CommStatus::Disconnected: gu.comm = GuiCommStatus::Disconnected; break;
    }

<<<<<<< HEAD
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

=======
>>>>>>> origin/main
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

template <typename FrameT>
void appendFrameObstacles(GuiWorldSnapshot& gw,
                          const FrameT& frame,
                          const std::vector<ZoneSpec>& fallbackObstacles) {
    if constexpr (HasFrameObstacles<FrameT>::value) {
        appendObstacles(gw, frame.obstacles);
    } else {
        appendObstacles(gw, fallbackObstacles);
    }
}

template <typename FrameT>
void applyFrameFormation(GuiWorldSnapshot& gw,
                         const FrameT& frame,
                         FormationType fallbackSelected) {
    if constexpr (HasSelectedFormation<FrameT>::value) {
        gw.formationStatus.selected = formationTypeToQString(frame.selectedFormation);
    } else {
        gw.formationStatus.selected = formationTypeToQString(fallbackSelected);
    }

    gw.hasFormationStatus = false;
    gw.formationStatus.applied = QStringLiteral("Durum kaydı yok");
    gw.formationStatus.members.clear();
    gw.formationStatus.reason.clear();

    if constexpr (HasFormationField<FrameT>::value) {
        using FmtT = std::decay_t<decltype(frame.formation)>;
        if constexpr (HasContextFlag<FmtT>::value) {
            if (frame.formation.hasContext) {
                gw.hasFormationStatus = true;
                gw.formationStatus.applied = formationTypeToQString(frame.formation.appliedFormation);
                for (int id : frame.formation.activeMemberIds) {
                    gw.formationStatus.members.push_back(id);
                }
                gw.formationStatus.reason = QString::fromStdString(frame.formation.reason);
            }
        }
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

<<<<<<< HEAD
bool CoreEngineAdapter::applyScenario(const Scenario& scenario, QString& errorOut) {
    return tryRebuildEngine(scenario, &errorOut);
}

QString CoreEngineAdapter::lastError() const {
    return lastError_;
}

bool CoreEngineAdapter::lastCommandSucceeded() const {
    return lastCommandSucceeded_;
}

void CoreEngineAdapter::clearLastError() {
    lastError_.clear();
}

bool CoreEngineAdapter::tryRebuildEngine(const Scenario& targetScenario, QString* errorOut) {
    if (errorOut) errorOut->clear();
    try {
        auto candidateRuntime = std::make_unique<NavigationRuntime>(targetScenario);
        const WorldSnapshot initialSnap = candidateRuntime->getSnapshot();

        scenario_ = targetScenario;
        runtime_ = std::move(candidateRuntime);
        nextZoneId_ = 1;
        replayTimeAccumulator_ = 0.0;

        replayController_.exitReplay();
        recorder_.clear();
        recorder_.startRecording();
        recordSnapshotWithoutContext(recorder_, initialSnap);

        lastError_.clear();
        lastCommandSucceeded_ = true;
        return true;
    } catch (const std::exception& ex) {
        const QString msg = QString::fromStdString(ex.what());
        lastError_ = msg;
        lastCommandSucceeded_ = false;
        if (errorOut) *errorOut = msg;
        return false;
    }
}

void CoreEngineAdapter::rebuildEngine() {
    QString err;
    if (!tryRebuildEngine(scenario_, &err)) {
        qWarning() << "CoreEngineAdapter::rebuildEngine failed:" << err;
    }
=======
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
>>>>>>> origin/main
}

void CoreEngineAdapter::start() {
    if (!runtime_) return;
    if (replayController_.isInReplayMode()) {
        replayController_.exitReplay();
    }
<<<<<<< HEAD
    replayTimeAccumulator_ = 0.0;
    lastError_.clear();
    lastCommandSucceeded_ = true;
    runtime_->start();
}

void CoreEngineAdapter::pause() {
    if (runtime_) {
        runtime_->pause();
    }
=======
    recorder_.startRecording();
    engine_->start();
}

void CoreEngineAdapter::pause() {
    engine_->pause();
>>>>>>> origin/main
}

bool CoreEngineAdapter::isRunning() const {
    return engine_->isRunning();
}

void CoreEngineAdapter::reset() {
    QString err;
    if (!tryRebuildEngine(scenario_, &err)) {
        qWarning() << "CoreEngineAdapter::reset failed:" << err;
    }
}

void CoreEngineAdapter::step(double dt) {
<<<<<<< HEAD
    if (!runtime_ || !runtime_->isRunning() || replayController_.isInReplayMode()) return;
    try {
        runtime_->step(dt);
        const WorldSnapshot snap = runtime_->getSnapshot();
        const FormationStatus fs = runtime_->formationStatus();
        recordStepSnapshot<RecordedFrame>(recorder_, snap, fs);
        lastError_.clear();
        lastCommandSucceeded_ = true;
=======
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
>>>>>>> origin/main
    } catch (const std::exception& ex) {
        runtime_->pause();
        lastError_ = QStringLiteral("Simülasyon adımı hata verdi ve duraklatıldı: %1")
                         .arg(QString::fromStdString(ex.what()));
        lastCommandSucceeded_ = false;
        qWarning() << "CoreEngineAdapter::step error:" << lastError_;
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

<<<<<<< HEAD
    gw.formationStatus.selected = formationTypeToQString(cw.formation);
    if (formationStatus) {
        gw.hasFormationStatus = true;
        gw.formationStatus.applied = formationTypeToQString(formationStatus->applied);
        for (int id : formationStatus->members) {
            gw.formationStatus.members.push_back(id);
        }
        gw.formationStatus.reason = QString::fromStdString(formationStatus->reason);
    } else {
        gw.hasFormationStatus = false;
        gw.formationStatus.applied = QStringLiteral("None");
=======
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
>>>>>>> origin/main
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
<<<<<<< HEAD
    const WorldSnapshot cw = runtime_->getSnapshot();
    const FormationStatus fs = runtime_->formationStatus();
    GuiWorldSnapshot gw = convertToGuiSnapshot(cw, &fs);
    populateLiveRelayAndWaiting(gw, *runtime_);
    return gw;
=======
    return convertToGuiSnapshot(getCoreSnapshot());
>>>>>>> origin/main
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
    errorOut.clear();
    if (filePath.trimmed().isEmpty()) {
        errorOut = QStringLiteral("Dosya yolu boş.");
        lastError_ = errorOut;
        lastCommandSucceeded_ = false;
        return false;
    }

    decltype(scenarioManager_) tempManager;
    bool loaded = tempManager.loadScenario(filePath.toStdString());
#ifdef _WIN32
    if (!loaded && QFile::exists(filePath)) {
        const std::string localPath = filePath.toLocal8Bit().toStdString();
        if (localPath != filePath.toStdString()) {
            loaded = tempManager.loadScenario(localPath);
        }
    }
#endif

    if (!loaded || !tempManager.activeScenario().has_value()) {
        QStringList errs;
        for (const auto& e : tempManager.lastErrors()) {
            errs.append(QString::fromStdString(e));
        }
        const QString reason = errs.isEmpty()
            ? QStringLiteral("Senaryo dosyası açılamadı veya geçersiz.")
            : errs.join("\n");
        errorOut = QStringLiteral("Dosya: %1\nNeden: %2").arg(filePath, reason);
        lastError_ = errorOut;
        lastCommandSucceeded_ = false;
        return false;
    }

    QString runtimeErr;
    if (!tryRebuildEngine(*tempManager.activeScenario(), &runtimeErr)) {
        errorOut = QStringLiteral("Dosya: %1\nMotor doğrulama hatası: %2").arg(filePath, runtimeErr);
        lastError_ = errorOut;
        lastCommandSucceeded_ = false;
        return false;
    }

    errorOut.clear();
    lastError_.clear();
    lastCommandSucceeded_ = true;
    return true;
}

std::size_t CoreEngineAdapter::replayFrameCount() const {
    return recorder_.frameCount();
}
<<<<<<< HEAD

GuiWorldSnapshot CoreEngineAdapter::convertFrameToGuiSnapshot(const RecordedFrame& frame) const {
    GuiWorldSnapshot gw;
    gw.width = scenario_.map.width;
    gw.height = scenario_.map.height;
    gw.simTime = frame.timestampSec;
    gw.basePosition = QPointF(scenario_.base.position.x, scenario_.base.position.y);
    gw.baseCommRange = scenario_.base.commRange;
    gw.hasRelayReport = false;
    gw.waitingUavIds.clear();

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
    appendFrameObstacles(gw, frame, scenario_.obstacles);
    applyFrameFormation(gw, frame, scenario_.formation);
    return gw;
}

void CoreEngineAdapter::setTarget(int uavId, const QPointF& point) {
    if (replayController_.isInReplayMode()) {
        lastError_ = QStringLiteral("Replay modunda hedef atanamaz.");
        lastCommandSucceeded_ = false;
        return;
    }
    if (!runtime_) {
        lastError_ = QStringLiteral("Simülasyon motoru hazır değil.");
        lastCommandSucceeded_ = false;
        return;
    }
    try {
        runtime_->setTarget(uavId, {point.x(), point.y()});
        lastError_.clear();
        lastCommandSucceeded_ = true;
    } catch (const std::exception& ex) {
        lastError_ = QStringLiteral("Hedef atama başarısız (U%1): %2")
                         .arg(uavId)
                         .arg(QString::fromStdString(ex.what()));
        lastCommandSucceeded_ = false;
        qWarning() << "setTarget error:" << lastError_;
    }
}

void CoreEngineAdapter::addThreat(const ZoneSnapshot& zone) {
    if (replayController_.isInReplayMode()) {
        lastError_ = QStringLiteral("Replay modunda radar eklenemez.");
        lastCommandSucceeded_ = false;
        return;
    }
    if (!runtime_) {
        lastError_ = QStringLiteral("Simülasyon motoru hazır değil.");
        lastCommandSucceeded_ = false;
        return;
    }
    try {
        const WorldSnapshot currentSnap = runtime_->getSnapshot();
        int nextCounter = nextZoneId_;
        ThreatZone t;
        t.id = makeUniqueZoneId("gui-radar-", nextZoneId_, nextCounter, scenario_, currentSnap);
        t.center = {zone.center.x(), zone.center.y()};
        t.radius = zone.radius;
        t.cost = (zone.cost > 0.0) ? zone.cost : 50.0;
        runtime_->addThreat(t);
        nextZoneId_ = nextCounter;
        lastError_.clear();
        lastCommandSucceeded_ = true;
    } catch (const std::exception& ex) {
        lastError_ = QStringLiteral("Radar eklenemedi: %1").arg(QString::fromStdString(ex.what()));
        lastCommandSucceeded_ = false;
        qWarning() << "addThreat error:" << lastError_;
    }
}

void CoreEngineAdapter::addNoFlyZone(const ZoneSnapshot& zone) {
    if (replayController_.isInReplayMode()) {
        lastError_ = QStringLiteral("Replay modunda No-Fly bölgesi eklenemez.");
        lastCommandSucceeded_ = false;
        return;
    }
    if (!runtime_) {
        lastError_ = QStringLiteral("Simülasyon motoru hazır değil.");
        lastCommandSucceeded_ = false;
        return;
    }
    try {
        const WorldSnapshot currentSnap = runtime_->getSnapshot();
        int nextCounter = nextZoneId_;
        ZoneSpec z;
        z.id = makeUniqueZoneId("gui-nofly-", nextZoneId_, nextCounter, scenario_, currentSnap);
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
        nextZoneId_ = nextCounter;
        lastError_.clear();
        lastCommandSucceeded_ = true;
    } catch (const std::exception& ex) {
        lastError_ = QStringLiteral("No-Fly bölgesi eklenemedi: %1").arg(QString::fromStdString(ex.what()));
        lastCommandSucceeded_ = false;
        qWarning() << "addNoFlyZone error:" << lastError_;
    }
}

void CoreEngineAdapter::addObstacle(const ObstacleSnapshot& obs) {
    if (replayController_.isInReplayMode()) {
        lastError_ = QStringLiteral("Replay modunda fiziksel engel eklenemez.");
        lastCommandSucceeded_ = false;
        return;
    }
    if (!runtime_) {
        lastError_ = QStringLiteral("Simülasyon motoru hazır değil.");
        lastCommandSucceeded_ = false;
        return;
    }
    try {
        const WorldSnapshot currentSnap = runtime_->getSnapshot();
        const double mapW = currentSnap.map.width;
        const double mapH = currentSnap.map.height;

        ZoneSpec z;
        int nextCounter = nextZoneId_;
        z.id = makeUniqueZoneId("gui-obs-", nextZoneId_, nextCounter, scenario_, currentSnap);

        if (obs.shape == ZoneShapeType::Rectangle) {
            const QRectF r = obs.rect.normalized();
            if (!std::isfinite(r.x()) || !std::isfinite(r.y()) ||
                !std::isfinite(r.width()) || !std::isfinite(r.height()) ||
                r.width() <= 0.0 || r.height() <= 0.0) {
                lastError_ = QStringLiteral("Geçersiz engel boyutu (genişlik ve yükseklik > 0 olmalı).");
                lastCommandSucceeded_ = false;
                return;
            }
            if (r.left() < 0.0 || r.top() < 0.0 || r.left() >= mapW || r.top() >= mapH ||
                r.right() > mapW || r.bottom() > mapH) {
                lastError_ = QStringLiteral("Dikdörtgen engel harita sınırları dışına taşıyor.");
                lastCommandSucceeded_ = false;
                return;
            }
            z.shape = ZoneShape::Rectangle;
            z.position = {r.x(), r.y()};
            z.width = r.width();
            z.height = r.height();
        } else {
            if (!std::isfinite(obs.center.x()) || !std::isfinite(obs.center.y()) ||
                !std::isfinite(obs.radius) || obs.radius <= 0.0) {
                lastError_ = QStringLiteral("Geçersiz dairesel engel yarıçapı (> 0 olmalı).");
                lastCommandSucceeded_ = false;
                return;
            }
            if (obs.center.x() < 0.0 || obs.center.y() < 0.0 ||
                obs.center.x() >= mapW || obs.center.y() >= mapH) {
                lastError_ = QStringLiteral("Engel merkezi harita sınırları dışında.");
                lastCommandSucceeded_ = false;
                return;
            }
            z.shape = ZoneShape::Circle;
            z.position = {obs.center.x(), obs.center.y()};
            z.radius = obs.radius;
        }

        runtime_->addObstacle(z);
        nextZoneId_ = nextCounter;
        lastError_.clear();
        lastCommandSucceeded_ = true;
    } catch (const std::exception& ex) {
        lastError_ = QStringLiteral("Fiziksel engel eklenemedi: %1").arg(QString::fromStdString(ex.what()));
        lastCommandSucceeded_ = false;
        qWarning() << "addObstacle error:" << lastError_;
    }
}

void CoreEngineAdapter::setFormation(const QString& formation) {
    if (replayController_.isInReplayMode()) {
        lastError_ = QStringLiteral("Replay modunda formasyon değiştirilemez.");
        lastCommandSucceeded_ = false;
        return;
    }
    if (!runtime_) {
        lastError_ = QStringLiteral("Simülasyon motoru hazır değil.");
        lastCommandSucceeded_ = false;
        return;
    }
    try {
        FormationType f = FormationType::None;
        if (formation.contains("V", Qt::CaseInsensitive)) {
            f = FormationType::V;
        } else if (formation.contains("Circle", Qt::CaseInsensitive) ||
                   formation.contains("Daire", Qt::CaseInsensitive)) {
            f = FormationType::Circle;
        }
        runtime_->changeFormation(f);
        lastError_.clear();
        lastCommandSucceeded_ = true;
    } catch (const std::exception& ex) {
        lastError_ = QStringLiteral("Formasyon değiştirilemedi: %1").arg(QString::fromStdString(ex.what()));
        lastCommandSucceeded_ = false;
        qWarning() << "setFormation error:" << lastError_;
    }
}

bool CoreEngineAdapter::enterReplayMode() {
    if (runtime_) {
        runtime_->pause();
    }
    replayTimeAccumulator_ = 0.0;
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
=======

bool CoreEngineAdapter::enterReplayMode() {
    engine_->pause();
    recorder_.stopRecording();
    return replayController_.enterReplay();
>>>>>>> origin/main
}

void CoreEngineAdapter::exitReplayMode() {
    replayTimeAccumulator_ = 0.0;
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
    replayTimeAccumulator_ = 0.0;
    return replayController_.seek(frameIndex);
}

<<<<<<< HEAD
void CoreEngineAdapter::playReplay() {
    if (!replayController_.isInReplayMode() && !enterReplayMode()) {
        return;
    }
    const std::size_t count = recorder_.frameCount();
    if (count <= 1) {
        replayController_.pause();
        return;
    }
    // Son karedeyken Play'e basılırsa baştan oynat
    if (replayController_.currentIndex() + 1 >= count) {
        replayController_.seek(0);
    }
    replayTimeAccumulator_ = 0.0;
    replayController_.play();
}

void CoreEngineAdapter::pauseReplay() {
    replayTimeAccumulator_ = 0.0;
    replayController_.pause();
}

bool CoreEngineAdapter::isReplayPlaying() const {
    return replayController_.isInReplayMode() && replayController_.isPlaying();
}

bool CoreEngineAdapter::stepReplayForward() {
    if (!replayController_.isInReplayMode() && !enterReplayMode()) {
        return false;
    }
    replayController_.pause();
    replayTimeAccumulator_ = 0.0;
    return replayController_.stepForward();
}

bool CoreEngineAdapter::stepReplayBackward() {
    if (!replayController_.isInReplayMode() && !enterReplayMode()) {
        return false;
    }
    replayController_.pause();
    replayTimeAccumulator_ = 0.0;
    return replayController_.stepBackward();
}

bool CoreEngineAdapter::advanceReplayByElapsed(double elapsedRealSec) {
    if (!replayController_.isInReplayMode() || !replayController_.isPlaying()) {
        return false;
    }
    const std::size_t count = recorder_.frameCount();
    if (count <= 1) {
        replayController_.pause();
        replayTimeAccumulator_ = 0.0;
        return false;
    }

    std::size_t curIdx = replayController_.currentIndex();
    if (curIdx + 1 >= count) {
        replayController_.pause();
        replayTimeAccumulator_ = 0.0;
        return false;
    }

    const double speed = std::max(0.1, replayController_.playbackSpeed());
    replayTimeAccumulator_ += std::max(0.0, elapsedRealSec) * speed;

    bool advanced = false;
    while (curIdx + 1 < count) {
        const auto curFrame = recorder_.frameAt(curIdx);
        const auto nextFrame = recorder_.frameAt(curIdx + 1);
        double frameDt = 0.1;
        if (curFrame.has_value() && nextFrame.has_value()) {
            const double diff = nextFrame->timestampSec - curFrame->timestampSec;
            if (diff > 1e-6) {
                frameDt = diff;
            }
        }

        if (replayTimeAccumulator_ + 1e-9 >= frameDt) {
            replayTimeAccumulator_ -= frameDt;
            if (!replayController_.stepForward()) {
                replayController_.pause();
                replayTimeAccumulator_ = 0.0;
                break;
            }
            advanced = true;
            curIdx = replayController_.currentIndex();
            if (curIdx + 1 >= count) {
                replayController_.pause();
                replayTimeAccumulator_ = 0.0;
                break;
            }
        } else {
            break;
        }
    }
    return advanced;
}

void CoreEngineAdapter::setReplaySpeed(double speed) {
    replayController_.setPlaybackSpeed(speed);
}

double CoreEngineAdapter::replaySpeed() const {
    return replayController_.playbackSpeed();
}

std::optional<double> CoreEngineAdapter::replayFrameTimeSec(std::size_t index) const {
    const auto f = recorder_.frameAt(index);
    if (!f.has_value()) return std::nullopt;
    return f->timestampSec;
}

std::size_t CoreEngineAdapter::currentReplayIndex() const {
    return replayController_.currentIndex();
}

std::optional<RecordedFrame> CoreEngineAdapter::replayFrameAt(std::size_t index) const {
    return recorder_.frameAt(index);
}

=======
QString CoreEngineAdapter::currentFormation() const {
    if (!engine_) return QStringLiteral("None");
    switch (engine_->getSnapshot().formation) {
        case FormationType::V:      return QStringLiteral("V-Formation");
        case FormationType::Circle: return QStringLiteral("Circle");
        case FormationType::None:
        default:                    return QStringLiteral("None");
    }
}

>>>>>>> origin/main
std::optional<GuiWorldSnapshot> CoreEngineAdapter::currentReplaySnapshot() const {
    const auto frame = currentReplayFrame();
    if (!frame.has_value()) {
        return std::nullopt;
    }
    return convertFrameToGuiSnapshot(*frame);
}