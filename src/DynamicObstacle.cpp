#include "sim/DynamicObstacle.hpp"
namespace sim {
DynamicObstacle::DynamicObstacle(std::string id_, ObstacleType t, Pose3D p, Vec3 v)
    : id(std::move(id_)), type(t), pose(p), velocity(v) {
    if(t==ObstacleType::Animal){ mesh.name="animal"; mesh.color={120,85,50}; mesh.size={0.7f,0.9f,0.5f}; }
    else { mesh.name="jaywalker"; mesh.color={220,70,60}; mesh.size={0.4f,1.7f,0.4f}; }
}
void DynamicObstacle::advance(float dt){ pose.position += velocity * dt; }
BoundingBox3D DynamicObstacle::boundingBox() const {
    BoundingBox3D b; b.id=id; b.center=pose.position; b.extents=mesh.size; b.yaw=pose.yaw; return b;
}
} // namespace sim
