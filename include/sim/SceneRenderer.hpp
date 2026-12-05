#pragma once
#include "GaussianSplat.hpp"
#include "WorldState.hpp"
namespace sim {
class SceneRenderer {
public:
    GaussianSplatAsset backgroundSplat;
    PinholeCamera camera;

    void loadPlyScene(const std::string& plyPath);
    RenderOutput renderFrame(const WorldState& state);
    // Depth-tested compositing of dynamic meshes over the 3DGS background.
    FrameBuffer compositeDynamicMeshes(RenderOutput bgFrame, const std::vector<DynamicObstacle>& obstacles, Pose3D egoPose);
    bool saveFramePPM(const FrameBuffer& fb, const std::string& path) const;
};
} // namespace sim
