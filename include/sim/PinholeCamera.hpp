#pragma once
#include "Math.hpp"
namespace sim {
class PinholeCamera {
public:
    Mat3 intrinsics = Mat3::intrinsics(600, 600, 320, 240);
    Pose3D extrinsicsOffset; // camera relative to ego (e.g. 1.5m up, 0.2m forward)
    int width = 640;
    int height = 480;

    PinholeCamera();
    // View matrix: world -> camera. Camera at egoPose * extrinsicsOffset.
    Mat4 computeViewMatrix(Pose3D egoPose) const;
    Vec3 cameraWorldPosition(Pose3D egoPose) const;
    // Project world point -> (u, v, forwardDepth). Returns false if behind camera.
    bool project(Vec3 world, Pose3D egoPose, float& u, float& v, float& forward) const;
};
} // namespace sim
