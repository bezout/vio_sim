#include "viosim/camera.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void require(bool condition,const char* message) {
    if(!condition) throw std::runtime_error(message);
}
void check_camera(const std::array<double,4>& distortion) {
    vio::Config config;config.camera_model="kbcm";config.width=640;config.height=480;
    vio::CameraExtrinsic calibration;
    calibration.intrinsics_set=true;
    calibration.intrinsics={237.,238.,319.,235.,distortion[0],distortion[1],distortion[2],distortion[3]};
    const vio::Camera camera(config,calibration,false);
    size_t valid=0,invalid=0;
    if(distortion==std::array<double,4>{}) {
        const auto ray=camera.unproject(camera.cx+camera.fx*.5,camera.cy);
        require(std::abs(ray.x-std::sin(.5))<1e-12 && std::abs(ray.z-std::cos(.5))<1e-12,
                "Zero-distortion KBCM disagrees with the analytic equidistant model");
    }
    const auto center=camera.unproject(camera.cx,camera.cy);
    require(center.x==0 && center.y==0 && center.z==1,"KBCM optical axis changed");
    for(int y=0;y<config.height;y+=7) for(int x=0;x<config.width;x+=7) {
        const auto ray=camera.unproject(x,y);
        if(!std::isfinite(ray.z)) {
            ++invalid;require(!camera.valid[size_t(y)*config.width+x],"Invalid ray marked valid");
            continue;
        }
        ++valid;
        require(std::abs(vio::norm(ray)-1)<1e-12,"KBCM ray is not normalized");
        const auto uv=camera.project(ray);
        require(std::hypot(uv[0]-x,uv[1]-y)<1e-7,"KBCM project/unproject roundtrip failed");
    }
    require(valid>0 && invalid>0,"KBCM domain boundary was not exercised");
    require(!std::isfinite(camera.unproject(camera.cx+camera.fx*(camera.kb_radius_max+1),camera.cy).z),
            "KBCM inverse accepted a radius outside its domain");
    require(!std::isfinite(camera.project({0,0,-1})[0]),"KBCM accepted a backward ray");
}
}
int main() {
    try {
        check_camera({0,0,0,0});
        check_camera({.02553023212,.01536697801,-.02817884088,.007283934392});
        check_camera({.04348769784,-.02846151777,.01432532538,-.007276516408});
        std::cout<<"PASS native KBCM optical axis, normalized rays, roundtrips, and domain boundaries\n";
        return 0;
    } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
