#pragma once
#include "Types.hpp"
namespace sim {
class DynamicObstacle {
public:
    std::string id;
    ObstacleType type = ObstacleType::Jaywalker;
    Pose3D pose;
    Vec3 velocity{0,0,0};
    MeshAsset mesh;

    DynamicObstacle(){}
    DynamicObstacle(std::string id_, ObstacleType t, Pose3D p, Vec3 v);
    void advance(float dt); // pose += velocity * dt
    BoundingBox3D boundingBox() const;
};
} // namespace sim
