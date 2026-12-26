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
struct FormationStatus {
    FormationType selected = FormationType::None;
    FormationType applied = FormationType::None;
    std::vector<int> members;
    std::string reason;
};

class NavigationService {
public:
    void configureFromScenario(const Scenario& scenario);

    PathResult planPath(Vec2 start, Vec2 goal);
    void onMapChanged(const MapChange& change);

    std::vector<SteeringCommand> computeSteering(const WorldSnapshot& world, double dt = 0.05);
    std::vector<CommStatusUpdate> analyzeConnections(const WorldSnapshot& world);
    std::vector<RelayAssignment> assignRelayTargets(const WorldSnapshot& world);
    const FormationStatus& lastFormationStatus() const noexcept { return lastFormationStatus_; }
    // UAVs hovering because another finished mission occupies their target.
    const std::vector<int>& waitingUavIds() const noexcept { return waitingUavIds_; }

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
    double formationTurnRate_ = 0.0;  // current turn rate of the formation axis
    CommNetworkGraph communications_;
    RelayCoordinator relay_;
};

#endif
