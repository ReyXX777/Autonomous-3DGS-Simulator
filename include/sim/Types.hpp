#pragma once
#include "Math.hpp"
#include <string>
#include <vector>
#include <cstdint>

namespace sim {

struct Waypoint { Vec3 position{0,0,0}; float targetSpeed=8.0f; };

struct BoundingBox3D {
    std::string id;
    Vec3 center{0,0,0};
    Vec3 extents{1,1,1}; // half-sizes (x,y,z)
    float yaw=0;
};

struct FrameBuffer {
    int width=640, height=480;
    std::vector<uint8_t> rgb;   // width*height*3
    std::vector<float> depth;   // width*height, forward distance, large = far
    FrameBuffer(){}
    FrameBuffer(int w, int h): width(w), height(h), rgb((size_t)w*h*3, 0), depth((size_t)w*h, 1e9f) {}
    void clear(uint8_t r=135, uint8_t g=180, uint8_t b=235){
        for(size_t i=0;i<rgb.size();i+=3){ rgb[i]=r; rgb[i+1]=g; rgb[i+2]=b; }
        std::fill(depth.begin(), depth.end(), 1e9f);
    }
    void setPixel(int u, int v, uint8_t r, uint8_t g, uint8_t b, float d){
        if(u<0||v<0||u>=width||v>=height) return;
        size_t idx=(size_t)v*width+u;
        if(d < depth[idx]){ depth[idx]=d; rgb[idx*3]=r; rgb[idx*3+1]=g; rgb[idx*3+2]=b; }
    }
};
using RenderOutput = FrameBuffer;

struct ControlCommand {
    float throttle=0;       // 0..1
    float brake=0;          // 0..1
    float steeringAngle=0;   // radians, + = left
};

struct KinematicState {
    Pose3D pose;
    float speed=0;
};

enum class ObstacleType { Jaywalker, Animal, Vehicle, Pedestrian };

inline std::string toString(ObstacleType t){
    switch(t){ case ObstacleType::Jaywalker: return "jaywalker"; case ObstacleType::Animal: return "animal"; case ObstacleType::Vehicle: return "vehicle"; default: return "pedestrian"; }
}
inline ObstacleType obstacleTypeFromString(const std::string& s){
    if(s=="animal") return ObstacleType::Animal;
    if(s=="vehicle") return ObstacleType::Vehicle;
    if(s=="pedestrian") return ObstacleType::Pedestrian;
    return ObstacleType::Jaywalker;
}

struct MeshAsset {
    std::string name="box";
    Vec3 color{200,80,80}; // RGB 0..255
    Vec3 size{0.6f, 1.7f, 0.6f}; // (forward, up, lateral) half-extent-ish
};

struct Gaussian {
    Vec3 mean{0,0,0};
    Vec3 color{128,128,128};
    float opacity=0.9f;
    float scale=1.0f;
};

struct EventTrigger {
    float triggerTime=0;
    std::string type="jaywalker"; // jaywalker | animal
    Vec3 startPos{0,0,0};
    Vec3 velocity{0,0,0};
    bool fired=false;
};

} // namespace sim
