#pragma once
#include "Types.hpp"
namespace sim {
class VehicleKinematics {
public:
    float wheelbase = 2.7f;
    float maxAccel = 3.0f;  // m/s^2
    float maxDecel = 8.0f;  // m/s^2
    float maxSteering = 0.6f; // rad

    KinematicState stepBicycleModel(Pose3D currentPose, float currentSpeed,
                                    ControlCommand cmd, float dt);
};
} // namespace sim
