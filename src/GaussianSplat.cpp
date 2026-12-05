#include "sim/GaussianSplat.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <cctype>
namespace sim {
bool GaussianSplatAsset::loadFromPly(const std::string& path){
    std::ifstream in(path);
    if(!in){ std::cerr << "[3DGS] Cannot open " << path << ", using procedural scene.\n"; generateProcedural(); return false; }
    std::string line; bool inHeader=true; int vertexCount=0;
    std::vector<std::string> props;
    while(std::getline(in, line)){
        if(inHeader){
            std::istringstream ss(line); std::string a,b; ss>>a>>b;
            if(a=="element" && b=="vertex") ss>>vertexCount;
            if(a=="property") { std::string name; ss>>name; props.push_back(name); } // a=property, b=type, name=3rd token
            if(line=="end_header"){ inHeader=false; }
            continue;
        }
        break; // first data line already read into `line` — handled below via loop trick
    }
    // We consumed one data line above; re-process: simplest is to reopen and skip header.
    in.close(); in.open(path);
    while(std::getline(in, line)){ if(line=="end_header") break; }
    gaussians.clear();
    std::string l;
    auto idxOf = [&](const std::string& n){ for(size_t i=0;i<props.size();i++) if(props[i]==n) return (int)i; return -1; };
    int ix=idxOf("x"), iy=idxOf("y"), iz=idxOf("z");
    int ir=idxOf("red"), ig=idxOf("green"), ib=idxOf("blue");
    int isc=idxOf("scale"), iop=idxOf("opacity");
    while(std::getline(in, l)){
        if(l.empty()) continue;
        std::istringstream ss(l); std::vector<float> vals; float v; while(ss>>v) vals.push_back(v);
        if(ix<0||(int)vals.size()<=std::max({ix,iy,iz})) continue;
        Gaussian g; g.mean={vals[ix], vals[iy], vals[iz]};
        if(ir>=0 && ib < (int)vals.size()) g.color={vals[ir], vals[ig], vals[ib]};
        if(isc>=0) g.scale=vals[isc];
        if(iop>=0) g.opacity=vals[iop];
        gaussians.push_back(g);
    }
    std::cout << "[3DGS] Loaded " << gaussians.size() << " Gaussians from " << path << "\n";
    return !gaussians.empty();
}
void GaussianSplatAsset::generateProcedural(){
    gaussians.clear();
    for(int ix=-5; ix<36; ix++) for(int iz=-8; iz<=8; iz++){
        float x=ix*3.0f, z=iz*1.5f;
        Vec3 c = (std::abs(z)<2.5f) ? Vec3{55,55,60} : (std::abs(z)<3.5f ? Vec3{120,120,125} : Vec3{70,110,60});
        gaussians.push_back({{x,0,z}, c, 0.9f, 1.8f});
    }
}
void GaussianSplatAsset::rasterize(FrameBuffer& out, Pose3D egoPose, const PinholeCamera& cam) const {
    // Software 3DGS rasterizer: project each Gaussian centre, splat a disc,
    // depth-test against forward distance. Radius ~ scale / depth.
    for(auto& g : gaussians){
        float u,v,fwd; if(!cam.project(g.mean, egoPose, u, v, fwd)) continue;
        if(fwd>100) continue;
        float r = std::max(1.0f, (g.scale * cam.intrinsics.m[0][0]) / (fwd * 6.0f));
        int rad = (int)std::ceil(r);
        int cu=(int)std::round(u), cv=(int)std::round(v);
        for(int dy=-rad; dy<=rad; dy++) for(int dx=-rad; dx<=rad; dx++){
            if(dx*dx+dy*dy > rad*rad) continue;
            // Simple alpha blend with background already in buffer via depth test
            out.setPixel(cu+dx, cv+dy, (uint8_t)g.color.x, (uint8_t)g.color.y, (uint8_t)g.color.z, fwd);
        }
    }
}
} // namespace sim
