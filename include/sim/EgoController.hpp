#pragma once
#include "WorldState.hpp"
namespace sim {
class EgoController {
public:
    float safeStoppingDistance = 6.0f;
    float targetCruiseSpeed = 8.0f;
    float wheelbase = 2.7f;
    int emergencyBrakeCount = 0;

    ControlCommand computeControl(const FrameBuffer& frame, const WorldState& state);
    // Min forward distance to an obstacle in the ego corridor. 1e9 = none.
    float detectHazard(const FrameBuffer& frame, const WorldState& state);
private:
    // Ego-frame transform: forward = X, lateral = Z
    static void toEgoFrame(Vec3 world, Pose3D ego, float& forward, float& lateral);
};
} // namespace sim
