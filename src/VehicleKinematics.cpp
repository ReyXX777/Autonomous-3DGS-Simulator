#include "sim/VehicleKinematics.hpp"
namespace sim {
KinematicState VehicleKinematics::stepBicycleModel(Pose3D currentPose, float currentSpeed, ControlCommand cmd, float dt){
    float steering = clampf(cmd.steeringAngle, -maxSteering, maxSteering);
    float accel = cmd.throttle*maxAccel - cmd.brake*maxDecel;
    float newSpeed = std::max(0.0f, currentSpeed + accel*dt);
    // Bicycle model: yawRate = v / L * tan(delta)
    float yawRate = (wheelbase>1e-3f) ? (newSpeed / wheelbase) * std::tan(steering) : 0;
    Pose3D np = currentPose;
    np.yaw += yawRate * dt;
    np.position.x += newSpeed * std::cos(np.yaw) * dt;
    np.position.z += newSpeed * std::sin(np.yaw) * dt;
    return {np, newSpeed};
}
} // namespace sim
