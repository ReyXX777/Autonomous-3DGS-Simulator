#include "sim/SceneRenderer.hpp"
#include <fstream>
#include <iostream>
namespace sim {
void SceneRenderer::loadPlyScene(const std::string& plyPath){
    camera = PinholeCamera();
    backgroundSplat.loadFromPly(plyPath);
}
RenderOutput SceneRenderer::renderFrame(const WorldState& state){
    RenderOutput bg(camera.width, camera.height);
    bg.clear(135,180,235); // sky
    // 5. rasterize3DGS(egoPose, pinholeIntrinsics)
    backgroundSplat.rasterize(bg, state.egoPose, camera);
    // 6. compositeDynamicMeshes(depthBuffer, activeObstacles)
    return compositeDynamicMeshes(bg, state.activeObstacles, state.egoPose);
}
FrameBuffer SceneRenderer::compositeDynamicMeshes(RenderOutput bgFrame, const std::vector<DynamicObstacle>& obstacles, Pose3D egoPose){
    for(auto& o : obstacles){
        float u,v,fwd; if(!camera.project(o.pose.position, egoPose, u, v, fwd)) continue;
        // Billboard size from mesh + depth: taller when closer.
        float hPx = 170.0f * (o.mesh.size.y / std::max(1.0f, fwd)) * 10.0f;
        float wPx = hPx * 0.45f;
        hPx = clampf(hPx, 4, 220); wPx = clampf(wPx, 3, 110);
        int cu=(int)u, cv=(int)v;
        // Draw from feet (v) up to head (v-hPx), centred on u.
        for(int y=cv-(int)hPx; y<=cv; y++){
            for(int x=cu-(int)(wPx/2); x<=cu+(int)(wPx/2); x++){
                bgFrame.setPixel(x, y, (uint8_t)o.mesh.color.x, (uint8_t)o.mesh.color.y, (uint8_t)o.mesh.color.z, fwd);
            }
        }
        // Small shadow ellipse at feet
        for(int dx=-6; dx<=6; dx++) bgFrame.setPixel(cu+dx, cv, 40,40,40, fwd+0.01f);
    }
    return bgFrame;
}
bool SceneRenderer::saveFramePPM(const FrameBuffer& fb, const std::string& path) const {
    std::ofstream out(path, std::ios::binary);
    if(!out) return false;
    out << "P6\n" << fb.width << " " << fb.height << "\n255\n";
    out.write(reinterpret_cast<const char*>(fb.rgb.data()), fb.rgb.size());
    return true;
}
} // namespace sim
