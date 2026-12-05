#include "sim/Logger.hpp"
#include <iostream>
namespace sim {
bool Logger::open(const std::string& csvPath){
    out_.open(csvPath);
    if(!out_) return false;
    out_ << "simTime,egoX,egoY,egoZ,egoYaw,egoSpeed,throttle,brake,steering,hazardDist,obstacleCount\n";
    return true;
}
void Logger::log(float simTime, const Pose3D& egoPose, float egoSpeed, const ControlCommand& cmd, float hazardDist, size_t obstacleCount){
    if(!out_) return;
    out_ << simTime << "," << egoPose.position.x << "," << egoPose.position.y << "," << egoPose.position.z << ","
         << egoPose.yaw << "," << egoSpeed << "," << cmd.throttle << "," << cmd.brake << "," << cmd.steeringAngle << ","
         << (hazardDist>1e8f ? -1 : hazardDist) << "," << obstacleCount << "\n";
}
void Logger::close(){ if(out_) out_.close(); }
} // namespace sim
