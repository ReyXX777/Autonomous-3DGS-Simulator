#pragma once
#include <cmath>
#include <algorithm>

namespace sim {

// X = forward, Z = lateral (left +), Y = up. Yaw rotates in XZ plane.
struct Vec3 {
    float x=0, y=0, z=0;
    Vec3(){}
    Vec3(float x_, float y_, float z_): x(x_), y(y_), z(z_) {}
    Vec3 operator+(const Vec3&o) const { return {x+o.x, y+o.y, z+o.z}; }
    Vec3 operator-(const Vec3&o) const { return {x-o.x, y-o.y, z-o.z}; }
    Vec3 operator*(float s) const { return {x*s, y*s, z*s}; }
    Vec3 operator/(float s) const { return {x/s, y/s, z/s}; }
    Vec3& operator+=(const Vec3&o){ x+=o.x; y+=o.y; z+=o.z; return *this; }
    float dot(const Vec3&o) const { return x*o.x + y*o.y + z*o.z; }
    Vec3 cross(const Vec3&o) const { return {y*o.z - z*o.y, z*o.x - x*o.z, x*o.y - y*o.x}; }
    float norm() const { return std::sqrt(x*x+y*y+z*z); }
    Vec3 normalized() const { float n=norm(); return n>1e-6f ? (*this)/n : Vec3{0,0,0}; }
};

struct Mat3 {
    float m[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
    static Mat3 intrinsics(float fx, float fy, float cx, float cy){
        Mat3 k; k.m[0][0]=fx; k.m[0][2]=cx; k.m[1][1]=fy; k.m[1][2]=cy; k.m[2][2]=1; return k;
    }
};

struct Mat4 {
    float m[4][4] = {{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}};
    static Mat4 identity(){ return Mat4{}; }
    static Mat4 translation(Vec3 t){
        Mat4 r; r.m[0][3]=t.x; r.m[1][3]=t.y; r.m[2][3]=t.z; return r;
    }
    // Yaw-only rotation (around Y/up axis), XZ plane.
    static Mat4 rotationYaw(float yaw){
        Mat4 r; float c=std::cos(yaw), s=std::sin(yaw);
        // Maps local +X (forward) -> (cos yaw, 0, sin yaw) to match kinematics.
        r.m[0][0]=c; r.m[0][2]=-s;
        r.m[2][0]=s; r.m[2][2]=c;
        return r;
    }
    Mat4 operator*(const Mat4&o) const {
        Mat4 r; for(int i=0;i<4;i++) for(int j=0;j<4;j++){ r.m[i][j]=0; for(int k=0;k<4;k++) r.m[i][j]+=m[i][k]*o.m[k][j]; } return r;
    }
    Vec3 transformPoint(Vec3 p) const {
        return {
            m[0][0]*p.x + m[0][1]*p.y + m[0][2]*p.z + m[0][3],
            m[1][0]*p.x + m[1][1]*p.y + m[1][2]*p.z + m[1][3],
            m[2][0]*p.x + m[2][1]*p.y + m[2][2]*p.z + m[2][3]
        };
    }
    // Inverse for rigid transform (R|t): R^T | -R^T t
    Mat4 inverseRigid() const {
        Mat4 r;
        for(int i=0;i<3;i++) for(int j=0;j<3;j++) r.m[i][j]=m[j][i];
        Vec3 t{m[0][3], m[1][3], m[2][3]};
        Vec3 nt = {- (r.m[0][0]*t.x + r.m[0][1]*t.y + r.m[0][2]*t.z),
                    - (r.m[1][0]*t.x + r.m[1][1]*t.y + r.m[1][2]*t.z),
                    - (r.m[2][0]*t.x + r.m[2][1]*t.y + r.m[2][2]*t.z)};
        r.m[0][3]=nt.x; r.m[1][3]=nt.y; r.m[2][3]=nt.z; return r;
    }
};

struct Pose3D {
    Vec3 position{0,0,0};
    float yaw=0;   // heading in XZ plane
    float pitch=0;
    float roll=0;
    Mat4 toMatrix() const {
        return Mat4::translation(position) * Mat4::rotationYaw(yaw);
    }
};

inline float clampf(float v, float lo, float hi){ return std::max(lo, std::min(hi, v)); }
inline float lerp(float a, float b, float t){ return a + (b-a)*t; }

} // namespace sim
