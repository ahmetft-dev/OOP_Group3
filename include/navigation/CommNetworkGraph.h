#ifndef COMM_NETWORK_GRAPH_H
#define COMM_NETWORK_GRAPH_H

#include "navigation/NavigationTypes.h"

class CommNetworkGraph {
public:
    std::vector<CommStatusUpdate> analyzeConnections(const WorldSnapshot& world) const;

private:
    static bool canLink(Vec2 a, double rangeA, Vec2 b, double rangeB);
};

#endif 