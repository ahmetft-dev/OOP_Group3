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

class NavigationService {
public:
    void configureFromScenario(const Scenario& scenario);

    PathResult planPath(Vec2 start, Vec2 goal);
    void onMapChanged(const MapChange& change);

    std::vector<SteeringCommand> computeSteering(const WorldSnapshot& world, double dt = 0.05);
    std::vector<CommStatusUpdate> analyzeConnections(const WorldSnapshot& world);
    std::vector<RelayAssignment> assignRelayTargets(const WorldSnapshot& world);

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
    CommNetworkGraph communications_;
    RelayCoordinator relay_;
};

#endif
