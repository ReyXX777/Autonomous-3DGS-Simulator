#pragma once
#include "WorldState.hpp"
namespace sim {
class ScenarioDirector {
public:
    std::vector<EventTrigger> triggers;
    int spawnCounter = 0;

    bool loadScenarioConfig(const std::string& jsonPath);
    bool loadWaypoints(const std::string& jsonPath, std::vector<Waypoint>& out) const;
    void evaluateTriggers(WorldState& state, float simTime);
    void spawnJaywalker(WorldState& state, Vec3 startPos, Vec3 velocity);
    void spawnAnimalObstacle(WorldState& state, Vec3 startPos, Vec3 velocity);
};
} // namespace sim
