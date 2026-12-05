
#include "navigation/CommNetworkGraph.h"

#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

UAVSnapshot makeUav(int id, UAVType type, double x, double range) {
    UAVSnapshot uav;
    uav.id = id;
    uav.type = type;
    uav.position = {x, 0.0};
    uav.commRange = range;
    return uav;
}

CommStatus statusOf(const std::vector<CommStatusUpdate>& updates, int id) {
    for (const auto& update : updates) {
        if (update.uavId == id) {
            return update.status;
        }
    }

    throw std::runtime_error("UAV status not found");
}

int main() {
    try {
        CommNetworkGraph network;
        WorldSnapshot world;

        world.base.position = {0.0, 0.0};
        world.base.commRange = 60.0;

        check(network.analyzeConnections(world).empty(), "Empty network");

        world.uavs = {
            makeUav(1, UAVType::Recon, 30.0, 50.0),
            makeUav(2, UAVType::Relay, 55.0, 55.0),
            makeUav(3, UAVType::Relay, 105.0, 55.0),
            makeUav(4, UAVType::Cargo, 155.0, 55.0),
            makeUav(5, UAVType::Recon, 240.0, 55.0),
            makeUav(6, UAVType::Recon, 190.0, 60.0)
        };

        const auto result = network.analyzeConnections(world);

        check(result.size() == 6, "All UAVs included");
        check(result[0].uavId == 1 && result[1].uavId == 2, "Preserve input order");
        check(statusOf(result, 1) == CommStatus::Connected, "Direct recon link");
        check(statusOf(result, 2) == CommStatus::Connected, "Direct relay link");
        check(statusOf(result, 3) == CommStatus::Relayed, "Second relay hop");
        check(statusOf(result, 4) == CommStatus::Relayed, "UAV through two relays");
        check(statusOf(result, 5) == CommStatus::Disconnected, "Out of range UAV");
        check(statusOf(result, 6) == CommStatus::Disconnected, "Non-relay cannot forward");
        check(world.uavs[0].commStatus == CommStatus::Disconnected, "World is read only");

        world.uavs[1].position = {500.0, 0.0};

        const auto broken = network.analyzeConnections(world);

        check(statusOf(broken, 3) == CommStatus::Disconnected, "Relay chain breaks");
        check(statusOf(broken, 4) == CommStatus::Disconnected, "Dependent UAV disconnects");

        WorldSnapshot boundary;

        boundary.base.position = {0.0, 0.0};
        boundary.base.commRange = 60.0;
        boundary.uavs = {makeUav(10, UAVType::Recon, 60.0, 60.0)};

        check(statusOf(network.analyzeConnections(boundary), 10) == CommStatus::Connected, "Range boundary included");

        boundary.uavs[0].commRange = 25.0;

        check(statusOf(network.analyzeConnections(boundary), 10) == CommStatus::Disconnected, "Both radio ranges required");

        boundary.uavs[0].commRange = 0.0;
        boundary.uavs[0].position = {0.0, 0.0};

        check(statusOf(network.analyzeConnections(boundary), 10) == CommStatus::Disconnected, "Disabled radio cannot connect");

        boundary.uavs.push_back(boundary.uavs.front());

        bool rejected = false;

        try {
            network.analyzeConnections(boundary);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Duplicate IDs rejected");

        boundary.uavs.pop_back();
        boundary.uavs[0].commRange = -1.0;
        rejected = false;

        try {
            network.analyzeConnections(boundary);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Negative communication range rejected");

        boundary.uavs[0].commRange = 20.0;
        boundary.base.position.x = std::numeric_limits<double>::quiet_NaN();
        rejected = false;

        try {
            network.analyzeConnections(boundary);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }

        check(rejected, "Invalid base position rejected");

        std::cout << "CommNetworkGraph tests passed\n";
        return 0;

    } catch (const std::exception& ex) {
        std::cerr << "CommNetworkGraph test failed: " << ex.what() << '\n';
        return 1;
    }
}
