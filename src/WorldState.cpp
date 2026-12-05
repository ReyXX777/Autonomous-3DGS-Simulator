#include "sim/WorldState.hpp"
#include <algorithm>
namespace sim {
void WorldState::updateObstaclePositions(float dt){
    for(auto& o : activeObstacles) o.advance(dt);
    // Drop obstacles far behind / far away to keep the list bounded.
    activeObstacles.erase(
        std::remove_if(activeObstacles.begin(), activeObstacles.end(),
            [&](const DynamicObstacle& o){
                Vec3 d = o.pose.position - egoPose.position;
                return d.norm() > 120.0f;
            }),
        activeObstacles.end());
}
std::vector<BoundingBox3D> WorldState::getGroundTruthObstacles() const {
    std::vector<BoundingBox3D> out;
    for(auto& o : activeObstacles) out.push_back(o.boundingBox());
    return out;
}
} // namespace sim
