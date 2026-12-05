#include "sim/SimulationEngine.hpp"
#include <iostream>
#include <string>
int main(int argc, char** argv){
    std::string scenario="../assets/scenario.json";
    std::string ply="../assets/scene.ply";
    std::string waypoints="../assets/lane_waypoints.json";
    std::string out="output";
    float duration=12.0f;
    for(int i=1;i<argc;i++){
        std::string a=argv[i];
        auto val=[&](){ return i+1<argc ? std::string(argv[++i]) : std::string(""); };
        if(a=="--scenario") scenario=val();
        else if(a=="--ply") ply=val();
        else if(a=="--waypoints") waypoints=val();
        else if(a=="--out") out=val();
        else if(a=="--duration") duration=std::stof(val());
        else if(a=="--help"){ std::cout<<"Usage: ./sim [--duration 12] [--scenario assets/scenario.json] [--ply assets/scene.ply] [--waypoints assets/lane_waypoints.json] [--out output]\n"; return 0; }
    }
    sim::SimulationEngine engine;
    engine.init(scenario, ply, waypoints, out);
    engine.run(duration);
    return 0;
}
