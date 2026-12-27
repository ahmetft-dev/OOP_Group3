#pragma once

#include <QPointF>
#include <QRectF>
#include <QString>
#include <QVector>
#include <cmath>
#include <cstddef>
#include <optional>

enum class ZoneShapeType { Circle, Rectangle };
enum class GuiUAVType { Recon, Cargo, Relay };
enum class GuiFlightMode {
    Idle,
    FollowingRoute,
    Evading,
    ReturningHome,
    Completed,
    Emergency
};
enum class GuiCommStatus { Connected, Relayed, Disconnected };
enum class ZoneType { Radar, NoFly };
enum class InteractionMode {
    Select,
    SetWaypoint,
    AddRadar,
    AddNoFly,
    AddObstacleCircle,
    AddObstacleRect,
    Pan
};

struct ZoneSnapshot {
    int id = 0;
    ZoneType type = ZoneType::Radar;
    ZoneShapeType shape = ZoneShapeType::Circle;
    QPointF center;
    double radius = 50.0;
    QRectF rect;
    QString sourceId;
    double cost = 0.0;
};

struct GuiFormationStatus {
    QString selected = QStringLiteral("None");
    QString applied = QStringLiteral("None");
    QVector<int> members;
    QString reason;
};

struct GuiRelayRole {
    int relayUavId = 0;
    bool hasAssignedUav = false;
    int assignedUavId = -1;
    bool roleArrived = false;
    bool providingService = false;
    bool missionCompleted = false;
};

struct GuiUnservedUav {
    int uavId = 0;
    QString reason;
};

struct GuiRelayReport {
    QVector<GuiRelayRole> relays;
    QVector<GuiUnservedUav> unserved;
};

struct GuiUAVSnapshot {
    int id = 0;
    GuiUAVType type = GuiUAVType::Recon;
    QPointF position;
    double headingRad = 0.0;
    double speed = 0.0;
    double altitude = 0.0;
    bool altitudeIsEstimated = false;
    double battery = 100.0;
    GuiFlightMode mode = GuiFlightMode::Idle;
    GuiCommStatus comm = GuiCommStatus::Disconnected;
    double commRange = 0.0;
    QVector<QPointF> plannedPath;
    QPointF target;
    bool hasRelayAssignment = false;
    int relayAssignedUavId = -1;
    bool hasCargoInfo = false;
    bool cargoDelivered = false;
    bool hasPatrolIndex = false;
    int patrolWaypointIndex = -1;
    QString routeIssue;
    QString emergencyReason;
    bool landedAtBase = false;
};

struct ObstacleSnapshot {
    int id = 0;
    QRectF rect;
    ZoneShapeType shape = ZoneShapeType::Rectangle;
    QPointF center;
    double radius = 0.0;
    QString sourceId;
};

struct GuiWorldSnapshot {
    GuiFormationStatus formationStatus;
    bool hasFormationStatus = false;
    GuiRelayReport relayReport;
    bool hasRelayReport = false;
    QVector<int> waitingUavIds;
    double width = 800.0;
    double height = 600.0;
    double simTime = 0.0;
    QVector<GuiUAVSnapshot> uavs;
    QVector<ZoneSnapshot> zones;
    QVector<ObstacleSnapshot> obstacles;
    QPointF basePosition{0.0, 0.0};
    double baseCommRange = 0.0;
};

class ISimulationEngine {
public:
    virtual ~ISimulationEngine() = default;
    virtual void start() = 0;
    virtual void pause() = 0;
    virtual void reset() = 0;
    virtual bool isRunning() const = 0;
    virtual void step(double dt) = 0;
    virtual GuiWorldSnapshot getSnapshot() const = 0;

    virtual void setTarget(int uavId, const QPointF& point) = 0;
    virtual void addThreat(const ZoneSnapshot& zone) = 0;
    virtual void addNoFlyZone(const ZoneSnapshot& zone) = 0;
    virtual void addObstacle(const ObstacleSnapshot& obs) { (void)obs; }
    virtual void setFormation(const QString& formation) = 0;
    virtual bool loadScenario(const QString& filePath, QString& errorOut) = 0;

    virtual QString lastError() const { return {}; }
    virtual bool lastCommandSucceeded() const { return true; }
    virtual void clearLastError() {}

    virtual std::size_t currentReplayIndex() const { return 0; }
    virtual std::size_t replayFrameCount() const { return 0; }
    virtual bool enterReplayMode() { return false; }
    virtual void exitReplayMode() {}
    virtual bool isInReplayMode() const { return false; }
    virtual bool seekReplay(std::size_t frameIndex) { (void)frameIndex; return false; }
    virtual void playReplay() {}
    virtual void pauseReplay() {}
    virtual bool isReplayPlaying() const { return false; }
    virtual bool stepReplayForward() { return false; }
    virtual bool stepReplayBackward() { return false; }
    virtual bool advanceReplayByElapsed(double elapsedRealSec) { (void)elapsedRealSec; return false; }
    virtual void setReplaySpeed(double speed) { (void)speed; }
    virtual double replaySpeed() const { return 1.0; }
    virtual std::optional<double> replayFrameTimeSec(std::size_t index) const { (void)index; return std::nullopt; }
    virtual std::optional<GuiWorldSnapshot> currentReplaySnapshot() const { return std::nullopt; }
};

class MockSimulationEngine : public ISimulationEngine {
public:
    MockSimulationEngine() { reset(); }

    void start() override { running_ = true; }
    void pause() override { running_ = false; }
    bool isRunning() const override { return running_; }

    void reset() override {
        running_ = false;
        nextZoneId_ = 100;
        world_ = GuiWorldSnapshot{};
        world_.width = 800.0;
        world_.height = 600.0;
        world_.simTime = 0.0;

        world_.obstacles.push_back({1, QRectF(320, 220, 80, 50)});
        world_.zones.push_back(ZoneSnapshot{1, ZoneType::Radar, ZoneShapeType::Circle, QPointF(550, 200), 90.0, QRectF()});
        world_.zones.push_back(ZoneSnapshot{2, ZoneType::NoFly, ZoneShapeType::Circle, QPointF(220, 420), 70.0, QRectF()});

        const GuiUAVType types[6] = {
            GuiUAVType::Recon, GuiUAVType::Recon,
            GuiUAVType::Cargo, GuiUAVType::Cargo,
            GuiUAVType::Relay, GuiUAVType::Relay
        };

        for (int i = 0; i < 6; ++i) {
            GuiUAVSnapshot u;
            u.id = i + 1;
            u.type = types[i];
            u.position = QPointF(80.0 + i * 35.0, 90.0 + i * 75.0);
            u.headingRad = 0.0;
            u.speed = 35.0 + i * 4.0;
            u.altitude = 120.0 + i * 20.0;
            u.battery = (i == 3) ? 18.0 : (95.0 - i * 8.0);
            u.mode = (i == 3) ? GuiFlightMode::ReturningHome : GuiFlightMode::FollowingRoute;
            u.comm = (i == 5) ? GuiCommStatus::Disconnected : (i == 4 ? GuiCommStatus::Relayed : GuiCommStatus::Connected);
            u.commRange = (types[i] == GuiUAVType::Relay) ? 260.0 : 200.0;
            u.plannedPath = { u.position, QPointF(680.0, 80.0 + i * 80.0) };
            world_.uavs.push_back(u);
        }
    }

    void step(double dt) override {
        if (!running_) return;
        world_.simTime += dt;

        for (auto& u : world_.uavs) {
            if (u.plannedPath.size() >= 2) {
                QPointF target = u.plannedPath.last();
                QPointF diff = target - u.position;
                double dist = std::hypot(diff.x(), diff.y());
                if (dist > 3.0) {
                    u.headingRad = std::atan2(diff.y(), diff.x());
                    double move = std::min(dist, u.speed * dt);
                    u.position += QPointF(std::cos(u.headingRad) * move, std::sin(u.headingRad) * move);
                    u.plannedPath[0] = u.position;
                }
            }
            u.battery = std::max(0.0, u.battery - 0.15 * dt);
            if (u.battery < 20.0) u.mode = GuiFlightMode::Emergency;
        }
    }

    GuiWorldSnapshot getSnapshot() const override { return world_; }

    void setTarget(int uavId, const QPointF& point) override {
        for (auto& u : world_.uavs) {
            if (u.id == uavId) {
                u.plannedPath = { u.position, point };
                break;
            }
        }
    }

    void addThreat(const ZoneSnapshot& zone) override {
        ZoneSnapshot z = zone;
        z.id = nextZoneId_++;
        z.type = ZoneType::Radar;
        world_.zones.push_back(z);
    }

    void addNoFlyZone(const ZoneSnapshot& zone) override {
        ZoneSnapshot z = zone;
        z.id = nextZoneId_++;
        z.type = ZoneType::NoFly;
        world_.zones.push_back(z);
    }

    void addObstacle(const ObstacleSnapshot& obs) override {
        ObstacleSnapshot o = obs;
        o.id = nextZoneId_++;
        world_.obstacles.push_back(o);
    }

    void setFormation(const QString&) override {}

    bool loadScenario(const QString& filePath, QString& errorOut) override {
        if (filePath.isEmpty()) {
            errorOut = "Dosya yolu boş.";
            return false;
        }
        reset();
        return true;
    }

private:
    bool running_ = false;
    int nextZoneId_ = 100;
    GuiWorldSnapshot world_;
};