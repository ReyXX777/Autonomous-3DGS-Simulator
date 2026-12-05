#include "sim/ScenarioDirector.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <cmath>
#include <cctype>
#include <algorithm>
namespace sim {
// Minimal JSON helpers — no external dependency. Parses the flat format in assets/*.json.
static bool extractFloatAfter(const std::string& s, const std::string& key, size_t from, float& out){
    size_t p = s.find(key, from); if(p==std::string::npos) return false;
    size_t colon = s.find(':', p+key.size()); if(colon==std::string::npos) return false;
    size_t i=colon+1; while(i<s.size() && (s[i]==' '||s[i]=='\n'||s[i]=='\t')) i++;
    size_t j=i; if(j<s.size() && (s[j]=='-'||s[j]=='+')) j++;
    while(j<s.size() && (isdigit((unsigned char)s[j])||s[j]=='.')) j++;
    try{ out=std::stof(s.substr(i, j-i)); }catch(...){ return false; } return true;
}
static bool extractVec3(const std::string& s, const std::string& key, size_t from, Vec3& out){
    size_t p=s.find(key, from); if(p==std::string::npos) return false;
    size_t b=s.find('[', p); size_t e=s.find(']', b); if(b==std::string::npos||e==std::string::npos) return false;
    std::string inner=s.substr(b+1, e-b-1); std::stringstream ss(inner); std::string tok; std::vector<float> v;
    while(std::getline(ss, tok, ',')){ try{ v.push_back(std::stof(tok)); }catch(...){} }
    if(v.size()<3) return false; out={v[0],v[1],v[2]}; return true;
}
static std::string extractStringAfter(const std::string& s, const std::string& key, size_t from){
    size_t p=s.find(key, from); if(p==std::string::npos) return "";
    size_t q1=s.find('"', s.find(':', p)+1); if(q1==std::string::npos) return "";
    size_t q2=s.find('"', q1+1); if(q2==std::string::npos) return "";
    return s.substr(q1+1, q2-q1-1);
}

bool ScenarioDirector::loadScenarioConfig(const std::string& jsonPath){
    std::ifstream in(jsonPath); if(!in){ std::cerr<<"[Director] No scenario file "<<jsonPath<<" — using default trigger at t=4s.\n"; triggers={{4.0f,"jaywalker",{28,0,6},{0,0,-1.4f},false}}; return false; }
    std::stringstream ss; ss<<in.rdbuf(); std::string txt=ss.str();
    triggers.clear();
    size_t pos=0;
    while(true){
        size_t p=txt.find("\"triggerTime\"", pos); if(p==std::string::npos) break;
        EventTrigger t; extractFloatAfter(txt, "\"triggerTime\"", p, t.triggerTime);
        t.type = extractStringAfter(txt, "\"type\"", p);
        extractVec3(txt, "\"startPos\"", p, t.startPos);
        extractVec3(txt, "\"velocity\"", p, t.velocity);
        t.fired=false; triggers.push_back(t); pos=p+1;
    }
    std::cout<<"[Director] Loaded "<<triggers.size()<<" triggers from "<<jsonPath<<"\n";
    return true;
}
bool ScenarioDirector::loadWaypoints(const std::string& jsonPath, std::vector<Waypoint>& out) const {
    std::ifstream in(jsonPath); if(!in) return false;
    std::stringstream ss; ss<<in.rdbuf(); std::string txt=ss.str();
    out.clear(); size_t pos=0;
    while(true){
        size_t p=txt.find("\"position\"", pos); if(p==std::string::npos) break;
        Waypoint w; if(!extractVec3(txt, "\"position\"", p, w.position)) break;
        extractFloatAfter(txt, "\"targetSpeed\"", p, w.targetSpeed);
        out.push_back(w); pos=p+1;
    }
    return !out.empty();
}
void ScenarioDirector::evaluateTriggers(WorldState& state, float simTime){
    for(auto& t : triggers){
        if(!t.fired && simTime >= t.triggerTime - 1e-4f){
            t.fired=true;
            if(t.type=="animal") spawnAnimalObstacle(state, t.startPos, t.velocity);
            else spawnJaywalker(state, t.startPos, t.velocity);
        }
    }
}
void ScenarioDirector::spawnJaywalker(WorldState& state, Vec3 startPos, Vec3 velocity){
    Pose3D p; p.position=startPos; p.yaw = std::atan2(velocity.z, velocity.x);
    state.activeObstacles.emplace_back("jaywalker_"+std::to_string(++spawnCounter), ObstacleType::Jaywalker, p, velocity);
    std::cout<<"[Director] Spawned jaywalker at ("<<startPos.x<<","<<startPos.z<<")\n";
}
void ScenarioDirector::spawnAnimalObstacle(WorldState& state, Vec3 startPos, Vec3 velocity){
    Pose3D p; p.position=startPos; p.yaw = std::atan2(velocity.z, velocity.x);
    state.activeObstacles.emplace_back("animal_"+std::to_string(++spawnCounter), ObstacleType::Animal, p, velocity);
    std::cout<<"[Director] Spawned animal at ("<<startPos.x<<","<<startPos.z<<")\n";
}
} // namespace sim
