#include "sim/EgoController.hpp"
#include <iostream>
namespace sim {
void EgoController::toEgoFrame(Vec3 world, Pose3D ego, float& forward, float& lateral){
    Vec3 d = world - ego.position;
    float c=std::cos(ego.yaw), s=std::sin(ego.yaw);
    forward =  c*d.x + s*d.z;
    lateral = -s*d.x + c*d.z;
}
float EgoController::detectHazard(const FrameBuffer&, const WorldState& state){
    float best = 1e9f;
    for(auto& o : state.activeObstacles){
        float fwd, lat; toEgoFrame(o.pose.position, state.egoPose, fwd, lat);
        if(fwd>0 && fwd<40 && std::abs(lat)<2.2f) best = std::min(best, fwd);
    }
    return best;
}
ControlCommand EgoController::computeControl(const FrameBuffer& frame, const WorldState& state){
    ControlCommand cmd;
    float hazard = detectHazard(frame, state);
    // Stopping distance grows with speed: v^2/(2*a) + margin
    float stopping = (state.egoSpeed*state.egoSpeed)/(2*8.0f) + 2.0f;
    safeStoppingDistance = stopping;

    // --- Lane-keep (pure pursuit) ---
    float lookahead = 5.0f + state.egoSpeed*0.6f;
    // Target = waypoint closest to lookahead ahead of ego
    const Waypoint* target=nullptr; float bestErr=1e9f;
    for(auto& w : state.laneWaypoints){
        float fwd, lat; toEgoFrame(w.position, state.egoPose, fwd, lat);
        if(fwd<0) continue;
        float err = std::abs(fwd - lookahead) + std::abs(lat)*0.3f;
        if(err<bestErr){ bestErr=err; target=&w; }
    }
    float steering=0;
    if(target){
        float fwd, lat; toEgoFrame(target->position, state.egoPose, fwd, lat);
        float alpha = std::atan2(lat, std::max(1.0f, fwd));
        steering = clampf(std::atan2(2*wheelbase*std::sin(alpha), std::max(1.0f, lookahead)), -0.6f, 0.6f);
    }
    // --- Speed control ---
    float targetSpeed = target ? target->targetSpeed : targetCruiseSpeed;
    float speedErr = targetSpeed - state.egoSpeed;

    if(hazard < stopping){
        // Flowchart: Obstacle in Braking Zone -> Emergency Brake + Evasive Steer
        cmd.brake = 1.0f; cmd.throttle = 0; emergencyBrakeCount++;
        // Steer away from obstacle lateral side
        float fwd, lat; toEgoFrame(state.activeObstacles[0].pose.position, state.egoPose, fwd, lat);
        // Find closest obstacle for steer direction
        float minF=1e9f; float minLat=0;
        for(auto& o: state.activeObstacles){ float f,l; toEgoFrame(o.pose.position, state.egoPose, f,l); if(f<minF){minF=f; minLat=l;} }
        cmd.steeringAngle = clampf( (minLat>0 ? -0.35f : 0.35f), -0.6f, 0.6f);
    } else {
        // Lane-Keep + Target Cruise
        cmd.brake = 0;
        cmd.throttle = clampf(speedErr*0.25f, 0, 1);
        if(speedErr<0) cmd.brake = clampf(-speedErr*0.15f, 0, 0.6f);
        cmd.steeringAngle = steering;
    }
    return cmd;
}
} // namespace sim
