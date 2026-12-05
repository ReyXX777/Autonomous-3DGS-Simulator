#include "sim/PinholeCamera.hpp"
namespace sim {
PinholeCamera::PinholeCamera(){
    extrinsicsOffset.position = {0.3f, 1.5f, 0.0f};
    extrinsicsOffset.yaw = 0;
}
Vec3 PinholeCamera::cameraWorldPosition(Pose3D egoPose) const {
    // Rotate offset by ego yaw (XZ plane)
    float c=std::cos(egoPose.yaw), s=std::sin(egoPose.yaw);
    Vec3 o = extrinsicsOffset.position;
    Vec3 rot{ c*o.x - s*o.z, o.y, s*o.x + c*o.z };
    return egoPose.position + rot;
}
Mat4 PinholeCamera::computeViewMatrix(Pose3D egoPose) const {
    Pose3D camPose; camPose.position = cameraWorldPosition(egoPose); camPose.yaw = egoPose.yaw + extrinsicsOffset.yaw;
    return camPose.toMatrix().inverseRigid();
}
bool PinholeCamera::project(Vec3 world, Pose3D egoPose, float& u, float& v, float& forward) const {
    Mat4 view = computeViewMatrix(egoPose);
    Vec3 cam = view.transformPoint(world);
    // Camera space in our convention: X=forward, Y=up, Z=lateral.
    // View matrix from yaw rotation gives cam.x = forward, cam.y = up, cam.z = lateral.
    forward = cam.x;
    if(forward < 0.1f) return false;
    float fx=intrinsics.m[0][0], fy=intrinsics.m[1][1];
    float cx=intrinsics.m[0][2], cy=intrinsics.m[1][2];
    // u from lateral (cam.z), v from up (cam.y) — image y down.
    u = fx * (cam.z / forward) + cx;
    v = cy - fy * (cam.y / forward);
    return true;
}
} // namespace sim
