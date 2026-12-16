#pragma once
#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>
namespace vio {
struct CameraExtrinsic {
    std::array<double,9> rotation{{1,0,0,0,1,0,0,0,1}};
    std::array<double,3> translation{{0,0,0}};
    bool rotation_set=false,translation_set=false;
    // SEUCM: fx,fy,u0,v0,eu,ev,alpha,beta; KBCM: fx,fy,u0,v0,k1,k2,k3,k4.
    std::array<double,8> intrinsics{};
    bool intrinsics_set=false;
    int reference_width=0,reference_height=0; // pixel coordinates of the current intrinsics
};
#define VIOSIM_GROUP(name) struct name {
#define VIOSIM_FIELD(type, name, value) type name=value;
#define VIOSIM_END_GROUP };
#include "config_fields.inc"
#undef VIOSIM_GROUP
#undef VIOSIM_FIELD
#undef VIOSIM_END_GROUP

struct Config : SceneConfig, TrajectoryConfig, CameraConfig, SensorConfig,
                ImuConfig, RenderConfig, ExportConfig {
    // CLI actions and structured fields have their own parsing rules.
    bool dry_run=false;
    int camera_count=0;
    std::vector<CameraExtrinsic> camera_extrinsics;
    std::array<double,6> camera_gain{{1,1,1,1,1,1}};
    std::array<double,3> initial_gyro_bias{},initial_accel_bias{};
    bool initial_gyro_bias_set=false,initial_accel_bias_set=false;

    int temporal_samples() const { return exposure_ms>0?exposure_samples:1; }
    bool moving_shutter() const { return exposure_ms>0 || readout_ms>0; }
    bool uses_mipmaps() const { return texture_filter=="mipmap"; }
    int filter_mode() const { return texture_filter=="nearest"?0:uses_mipmaps()?2:1; }
};
const std::vector<std::string>& scene_names();
const std::vector<std::string>& trajectory_names();
// Empty for paths defined relative to a scene anchor rather than fixed coordinates.
std::string_view trajectory_scene(std::string_view trajectory);
const std::vector<std::string>& preset_names();
Config preset_config(const std::string& name);
struct BenchmarkPreset {
    std::string name,category,description;
    Config config;
};
const std::vector<BenchmarkPreset>& benchmark_presets();
void set_option(Config&,const std::string& key,const std::string& value);
void load_config(Config&,const std::filesystem::path&);
// Imports calibration fields only. Call validate_config after all files and
// command-line overrides have been applied.
void load_calibration(Config&,const std::filesystem::path&);
void validate_config(Config&);
std::string dump_config(const Config&);
int64_t sample_count(double duration,double rate);
int64_t timestamp(int64_t start,int64_t index,double rate);
std::filesystem::path locate_assets(const Config&,const std::filesystem::path& executable);
} // namespace vio
