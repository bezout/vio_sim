#pragma once
#include "math.hpp"
#include "config.hpp"
#include <vector>
namespace vio {
struct Float3 {
    float x=0,y=0,z=0;
    Float3()=default;
    explicit Float3(Vec3 v):x(float(v.x)),y(float(v.y)),z(float(v.z)) {}
    operator Vec3() const { return {x,y,z}; }
};
struct RaySample { Float3 d,dx,dy; };
// Copying a calibration never copies pixel-sized buffers.
struct CameraModel {
    int width,height;
    double fx,fy,cx,cy,eu,ev,xi,alpha,beta;
    bool seucm,kbcm=false;
    std::array<double,4> distortion{};
    double kb_theta_max=0,kb_radius_max=0;

    CameraModel(const Config&,const CameraExtrinsic& calibration={});
    Vec3 unproject(double u,double v) const;
    std::array<double,2> project(Vec3 p) const;
private:
    double kb_radius(double theta) const;
    double kb_radius_derivative(double theta) const;
};
struct Camera : CameraModel {
    int samples;
    std::vector<uint8_t> valid;
    std::vector<RaySample> rays;
    explicit Camera(const Config&,bool precompute=true);
    Camera(const Config&,const CameraExtrinsic&,bool precompute=true);
    void prepare_rays();
};
struct Pose { Vec3 p; Mat3 R; };
// Maps configured IMU axes into the original Z-up trajectory body frame.
inline Mat3 imu_basis_rotation(const Config& c) {
    return c.imu_frame=="camera" ? Mat3{{1,0,0,0,0,1,0,-1,0}} : Mat3{};
}
// Metadata only, shared by the offline writer and the live device.
CameraModel reported_camera(const Config&,CameraModel physical);
Pose reported_extrinsic(const Config&,size_t index,Pose physical);
struct Rig {
    std::vector<Pose> BC;
    explicit Rig(const Config&);
    size_t size() const { return BC.size(); }
    Pose camera_pose(Vec3 p,const Mat3& R,size_t camera) const { return {p+R*BC.at(camera).p,R*BC.at(camera).R}; }
};
} // namespace vio
