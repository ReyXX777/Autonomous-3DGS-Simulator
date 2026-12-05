#pragma once
#include "Types.hpp"
#include "PinholeCamera.hpp"
namespace sim {
class GaussianSplatAsset {
public:
    std::vector<Gaussian> gaussians;
    bool loadFromPly(const std::string& path);
    void generateProcedural(); // fallback if no .ply found
    void rasterize(FrameBuffer& out, Pose3D egoPose, const PinholeCamera& cam) const;
};
} // namespace sim
