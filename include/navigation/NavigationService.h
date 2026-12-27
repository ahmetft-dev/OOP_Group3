#ifndef NAVIGATION_SERVICE_H
#define NAVIGATION_SERVICE_H

#include "navigation/BoidsCalculator.h"
#include "navigation/CollisionAvoidance.h"
#include "navigation/CommNetworkGraph.h"
#include "navigation/DynamicReplanner.h"
#include "navigation/FormationController.h"
#include "navigation/RelayCoordinator.h"

#include <memory>
#include <optional>
#include <vector>
#include <string>

// The selected mode can differ from the actual flight control mode.
// GUI can display this read-only status without parsing steering commands.
// Why a UAV is waiting: the finished UAV hovering on its target.
struct WaitingReason {
    int uavId = 0;
    int occupiedByUavId = 0;
};

struct FormationStatus {
    FormationType selected = FormationType::None;
    FormationType applied = FormationType::None;
    std::vector<int> members;
    std::string reason;
    // Axis the slots are built on; differs from the leader heading in turns.
    std::optional<double> axisHeadingRad;
};

class NavigationService {
public:
    void configureFromScenario(const Scenario& scenario);

    // `hovering`: aircraft holding position that the route should go around.
    PathResult planPath(Vec2 start, Vec2 goal, const std::vector<Vec2>& hovering = {});
    void onMapChanged(const MapChange& change);

    std::vector<SteeringCommand> computeSteering(const WorldSnapshot& world, double dt = 0.05);
    std::vector<CommStatusUpdate> analyzeConnections(const WorldSnapshot& world);
    std::vector<RelayAssignment> assignRelayTargets(const WorldSnapshot& world);
    RelayReport relayReport(const WorldSnapshot& world) const { return relay_.report(world); }
    const FormationStatus& lastFormationStatus() const noexcept { return lastFormationStatus_; }
    // UAVs hovering because another finished mission occupies their target:
    // next to it, or unable to get any closer for a while.
    const std::vector<int>& waitingUavIds() const noexcept { return waitingUavIds_; }
    // Same entries and order as waitingUavIds(), with the occupying UAV.
    const std::vector<WaitingReason>& waitingReasons() const noexcept { return waitingReasons_; }

private:
    std::unique_ptr<DynamicReplanner> replanner_;

    BoidsCalculator boids_;
    CollisionAvoidance collision_;
    WorldSnapshot routingWorld_;
    FormationController formation_{60.0};
    FormationController circleFormation_{70.0};

    // Persist only the formation axis, independently of an avoiding UAV heading.
    std::optional<double> formationHeading_;
    int formationLeaderId_ = -1;
    FormationType previousFormation_ = FormationType::None;
    struct FormationGoal {
        int id;
        Vec2 target;
    };
    std::vector<FormationGoal> previousActiveFormationGoals_;
    std::vector<FormationGoal> releasedIndividualGoals_;
    FormationStatus lastFormationStatus_;
    std::vector<int> waitingUavIds_;
    std::vector<WaitingReason> waitingReasons_;
    // Best approach so far of each UAV heading for an occupied target.
    struct Approach {
        int id;
        Vec2 target;
        double best;
        double stalledSeconds;
    };
    std::vector<Approach> approaches_;
    void updateWaiting(const WorldSnapshot& world, double dt);
    double formationTurnRate_ = 0.0;  // current turn rate of the formation axis
    CommNetworkGraph communications_;
    RelayCoordinator relay_;
};

#endif
