#pragma once
#include "ScenarioDirector.hpp"
#include "SceneRenderer.hpp"
#include "EgoController.hpp"
#include "VehicleKinematics.hpp"
#include "Logger.hpp"
namespace sim {
class SimulationEngine {
public:
    float simTime = 0;
    float dt = 0.05f; // 20 Hz
    bool isRunning = false;

    ScenarioDirector director;
    SceneRenderer renderer;
    EgoController controller;
    VehicleKinematics kinematics;
    WorldState world;
    Logger logger;

    std::string outputDir = "output";
    int frameIndex = 0;
    bool saveFrames = true;
    int saveEveryN = 2; // every 2nd step -> 10 fps files

    bool init(const std::string& scenarioPath, const std::string& plyPath,
              const std::string& waypointsPath, const std::string& outDir);
    void run(float duration);
    void step(); // one 20 Hz tick, in sequence-diagram order
};
} // namespace sim
