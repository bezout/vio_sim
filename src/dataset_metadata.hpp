#pragma once
#include "viosim/simulation.hpp"
#include <fstream>
namespace vio::dataset {
namespace fs=std::filesystem;
std::ofstream text(const fs::path&);
std::string json_string(const std::string&);
void vec(std::ostream&,Vec3);
void quat(std::ostream&,const Mat3&);
double horizontal_fov(const CameraModel&);
void calibration(const Simulation&,const fs::path&,bool reported);
void scene_metadata(const Scene&,const fs::path&);
int64_t imu_files(Simulation&,const fs::path&);
void camera_files(const Config&,const Rig&,int64_t,const fs::path&);
std::string dataset_readme();
std::string asset_fingerprint(const Config&,const Scene&);
}
