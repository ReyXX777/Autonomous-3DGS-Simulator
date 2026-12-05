#include "sim/SimulationEngine.hpp"
#include <iostream>
#include <filesystem>
#include <iomanip>
#include <cstdio>
namespace fs = std::filesystem;
namespace sim {
bool SimulationEngine::init(const std::string& scenarioPath, const std::string& plyPath,
                            const std::string& waypointsPath, const std::string& outDir){
    outputDir = outDir;
    fs::create_directories(outputDir + "/frames");
    director.loadScenarioConfig(scenarioPath);
    if(!director.loadWaypoints(waypointsPath, world.laneWaypoints)){
        std::cerr<<"[Engine] No waypoints — generating straight lane.\n";
        for(int i=0;i<40;i++) world.laneWaypoints.push_back({{i*3.0f,0,0}, 8.0f});
    }
    renderer.loadPlyScene(plyPath);
    world.egoPose = { {0,0,0}, 0, 0, 0 };
    world.egoSpeed = 0;
    logger.open(outputDir + "/log.csv");
    simTime=0; isRunning=true;
    std::cout<<"[Engine] Init OK — waypoints="<<world.laneWaypoints.size()<<" triggers="<<director.triggers.size()<<"\n";
    return true;
}
void SimulationEngine::run(float duration){
    std::cout<<"[Engine] Running "<<duration<<"s at dt="<<dt<<" ("<<1.0f/dt<<" Hz)\n";
    while(isRunning && simTime < duration){ step(); }
    isRunning=false; logger.close();
    std::cout<<"[Engine] Done. simTime="<<simTime<<" frames="<<frameIndex
             <<" emergencyBrakes="<<controller.emergencyBrakeCount
             <<" finalPose=("<<world.egoPose.position.x<<","<<world.egoPose.position.z<<") speed="<<world.egoSpeed<<"\n";
    std::cout<<"[Engine] Log: "<<outputDir<<"/log.csv  Frames: "<<outputDir<<"/frames/\n";
}
void SimulationEngine::step(){
    // Sequence diagram order, every dt:
    // 1. evaluateTriggers
    director.evaluateTriggers(world, simTime);
    // 3. updateObstaclePositions
    world.updateObstaclePositions(dt);
    // 4-7. renderFrame -> rasterize3DGS -> compositeDynamicMeshes -> frameBuffer
    RenderOutput frame = renderer.renderFrame(world);
    // 8-9. computeControl -> controlCmd
    ControlCommand cmd = controller.computeControl(frame, world);
    // 10-11. stepBicycleModel -> nextKinematicState
    KinematicState next = kinematics.stepBicycleModel(world.egoPose, world.egoSpeed, cmd, dt);
    // 12. applyEgoState
    world.applyEgoState(next.pose, next.speed);

    float hazard = controller.detectHazard(frame, world);
    logger.log(simTime, world.egoPose, world.egoSpeed, cmd, hazard, world.activeObstacles.size());

    if(saveFrames && (frameIndex % saveEveryN)==0){
        char buf[64]; std::snprintf(buf, sizeof(buf), "/frames/frame_%04d.ppm", frameIndex);
        renderer.saveFramePPM(frame, outputDir + buf);
    }
    frameIndex++;
    // Flowchart: simTime += dt, loop while simTime < maxDuration
    simTime += dt;
}
} // namespace sim
