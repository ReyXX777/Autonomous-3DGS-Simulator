#pragma once
#include "Types.hpp"
#include <string>
#include <fstream>
namespace sim {
class Logger {
public:
    bool open(const std::string& csvPath);
    void log(float simTime, const Pose3D& egoPose, float egoSpeed,
             const ControlCommand& cmd, float hazardDist, size_t obstacleCount);
    void close();
private:
    std::ofstream out_;
};
} // namespace sim
