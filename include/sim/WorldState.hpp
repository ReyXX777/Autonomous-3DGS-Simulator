#pragma once
#include "Types.hpp"
#include "DynamicObstacle.hpp"
namespace sim {
class WorldState {
public:
    Pose3D egoPose;
    float egoSpeed = 0;
    std::vector<Waypoint> laneWaypoints;
    std::vector<DynamicObstacle> activeObstacles;

    void updateObstaclePositions(float dt);
    std::vector<BoundingBox3D> getGroundTruthObstacles() const;
    void applyEgoState(const Pose3D& pose, float speed){ egoPose=pose; egoSpeed=speed; }
};
} // namespace sim
