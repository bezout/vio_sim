#include "flat_yaml.hpp"
#include <optional>
#include <type_traits>
#include "viosim/config.hpp"
#include "viosim/math.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace vio {
const std::vector<std::string>& scene_names() {
    static const std::vector<std::string> scenes={
        "three_tag_rooms","office","office_tag","office_tag_near","xvisio_office",
        "xvisio_office_mesh","corridor","warehouse","lab_room","multilevel","multilevel_tables","flat_tables"
    };
    return scenes;
}

const std::vector<std::string>& trajectory_names() {
    static const std::vector<std::string> trajectories={
        "office_walk","office_loop_walk","three_tag_visits","three_tag_mapping","three_room_scan",
        "figure8","figure8_forward","ellipse","back_and_forth","slow_forward","straight",
        "pure_rotation","static","random_long","multilevel_walk","tables_walk"
    };
    return trajectories;
}

std::string_view trajectory_scene(std::string_view trajectory) {
    if(trajectory=="office_walk" || trajectory=="office_loop_walk") return "xvisio_office_mesh";
    if(trajectory=="three_tag_visits" || trajectory=="three_tag_mapping" || trajectory=="three_room_scan")
        return "three_tag_rooms";
    if(trajectory=="multilevel_walk") return "multilevel";
    if(trajectory=="tables_walk") return "flat_tables";
    return {};
}

const std::vector<std::string>& preset_names() {
    static const auto names=[] {
        std::vector<std::string> result={"office-controller","office-bias-validation","office-tof","rooms-tof","corridor-10m","warehouse-scanner","lab-room-scanner"};
        for(const auto& preset:benchmark_presets()) result.push_back(preset.name);
        return result;
    }();
    return names;
}
static Config generator_preset(const std::string& scene,const std::string& motion_mode,const std::string& difficulty) {
    Config config;
    config.scene=scene;
    config.trajectory="random_long";
    config.motion_mode=motion_mode;
    config.difficulty=difficulty;
    config.duration=120;
    config.samples=1;
    config.threads=4;
    config.preview_count=0;
    config.depth_every=0;
    return config;
}
Config preset_config(const std::string& name) {
    if(name=="office-controller") return generator_preset("office","controller","easy");
    if(name=="office-tof") {
        Config config;
        config.duration=12;
        config.camera_hz=25;
        config.baseline=.10;
        config.fov_deg=100;
        config.alpha=0;
        config.samples=1;
        config.threads=8;
        config.depth_every=2;
        config.start_ns=10000000000LL;
        return config;
    }
    if(name=="rooms-tof") {
        Config config;
        config.scene="three_tag_rooms";
        config.trajectory="three_room_scan";
        config.difficulty="ideal";
        config.period=151;
        config.warmup=2;
        config.duration=config.warmup+config.period+1;
        config.camera_hz=25;
        config.baseline=.12;
        config.samples=1;
        config.threads=8;
        config.depth_every=3;
        return config;
    }
    if(name=="office-bias-validation") {
        Config config=generator_preset("office","controller","ideal");
        config.duration=30;
        config.warmup=2;
        config.gyro_noise_density=0;
        config.accel_noise_density=0;
        config.gyro_bias_rw=0;
        config.accel_bias_rw=0;
        return config;
    }
    if(name=="corridor-10m") {
        Config config=generator_preset("corridor","rectilinear","easy");
        config.duration=9.00001;
        config.warmup=2;
        config.motion_fixed_distance=10;
        config.motion_final_hold=2;
        config.motion_move_duration=5;
        config.gyro_noise_density=0;
        config.accel_noise_density=0;
        config.gyro_bias_rw=0;
        config.accel_bias_rw=0;
        return config;
    }
    if(name=="warehouse-scanner") return generator_preset("warehouse","scanner","medium");
    if(name=="lab-room-scanner") return generator_preset("lab_room","scanner","easy");
    for(const auto& preset:benchmark_presets()) if(preset.name==name) return preset.config;
    throw std::invalid_argument("Unknown VioSim preset: "+name);
}
using namespace flat_yaml;

template<class T>
static T scalar_value(const std::string& value,const std::string& key) {
    if constexpr(std::is_same_v<T,std::string>) return value;
    else if constexpr(std::is_same_v<T,bool>) return boolean(value,key);
    else if constexpr(std::is_same_v<T,double>) return number(value);
    else if constexpr(std::is_same_v<T,int>) return integer(value);
    else {
        static_assert(std::is_same_v<T,uint64_t> || std::is_same_v<T,int64_t>);
        size_t n=0;
        if(value.empty() || value[0]=='-') throw std::invalid_argument("Expected nonnegative integer: "+value);
        const auto x=std::stoull(value,&n);
        if(n!=value.size() || x>uint64_t(std::numeric_limits<T>::max()))
            throw std::invalid_argument("Integer out of range: "+value);
        return T(x);
    }
}

template<class ConfigType,class Visitor>
static void visit_scalars(ConfigType& config,Visitor visit) {
#define VIOSIM_GROUP(name)
#define VIOSIM_FIELD(type, name, value) visit(#name,config.name);
#define VIOSIM_END_GROUP
#include "viosim/config_fields.inc"
#undef VIOSIM_GROUP
#undef VIOSIM_FIELD
#undef VIOSIM_END_GROUP
}

void set_option(Config& c,const std::string& key,const std::string& v) {
    std::string k=key; std::replace(k.begin(),k.end(),'-','_');
    if(k=="calibration") { load_calibration(c,v); return; }
    if(k=="dry_run") { c.dry_run=boolean(v,k); return; }
    bool found=false;
    visit_scalars(c,[&](const char* name,auto& field) {
        if(k!=name) return;
        field=scalar_value<std::decay_t<decltype(field)>>(v,k);
        found=true;
    });
    if(found) return;
    if(k=="initial_gyro_bias" || k=="initial_accel_bias") {
        const auto bias=array_value<3>(v,k);
        if(k=="initial_gyro_bias") { c.initial_gyro_bias=bias; c.initial_gyro_bias_set=true; }
        else { c.initial_accel_bias=bias; c.initial_accel_bias_set=true; }
        return;
    }
    if(k=="camera_count") {
        c.camera_count=integer(v);
        if(c.camera_count<0 || c.camera_count>16) throw std::invalid_argument("camera_count is out of range");
        if(c.camera_extrinsics.size()>size_t(c.camera_count)) throw std::invalid_argument("camera_count is smaller than a configured camera index");
        c.camera_extrinsics.resize(size_t(c.camera_count));
        return;
    }
    if(k.rfind("cam",0)==0) {
        const auto separator=k.find('_',3);
        if(separator==std::string::npos) throw std::invalid_argument("Invalid camera option: "+key);
        const int index=integer(k.substr(3,separator-3));
        if(index<0 || index>=16) throw std::invalid_argument("Camera index is out of range: "+key);
        if(c.camera_count>0 && index>=c.camera_count) throw std::invalid_argument("Camera index exceeds camera_count: "+key);
        if(k.substr(separator+1)=="gain" && size_t(index)<c.camera_gain.size()) {
            c.camera_gain[size_t(index)]=number(v);
            return;
        }
        if(c.camera_extrinsics.size()<=size_t(index)) c.camera_extrinsics.resize(size_t(index)+1);
        auto& camera=c.camera_extrinsics[size_t(index)]; const auto field=k.substr(separator+1);
        if(field=="rotation_bc") { camera.rotation=array_value<9>(v,key); camera.rotation_set=true; return; }
        if(field=="translation_bc") { camera.translation=array_value<3>(v,key); camera.translation_set=true; return; }
        if(field=="intrinsics") { camera.intrinsics=array_value<8>(v,key); camera.intrinsics_set=true; camera.reference_width=camera.reference_height=0; return; }
        throw std::invalid_argument("Unknown camera field: "+key);
    }
    throw std::invalid_argument("Unknown option: "+key);
}
void load_calibration(Config& c,const std::filesystem::path& path) {
    std::ifstream input(path);
    if(!input) throw std::invalid_argument("Cannot open camera calibration: "+path.string());
    Config imported=c;
    int count=0;
    if(!(input>>count) || (count!=2 && count!=4 && count!=6))
        throw std::invalid_argument("Calibration must contain two, four or six cameras");
    imported.camera_count=count;
    imported.camera_model.clear();
    imported.camera_extrinsics.assign(size_t(count),CameraExtrinsic{});
    const auto expect=[&](const char* label) {
        std::string actual;
        if(!(input>>actual) || actual!=label)
            throw std::invalid_argument("Expected "+std::string(label)+" in "+path.string());
    };
    for(int index=0;index<count;++index) {
        auto& camera=imported.camera_extrinsics[size_t(index)];
        expect("R=");
        for(double& x:camera.rotation) if(!(input>>x)) throw std::invalid_argument("Invalid calibration rotation");
        expect("T=");
        for(double& x:camera.translation) if(!(input>>x)) throw std::invalid_argument("Invalid calibration translation");
        std::string model;
        if(!(input>>model) || (model!="SEUCM" && model!="KBCM"))
            throw std::invalid_argument("Expected SEUCM or KBCM camera model");
        const std::string name=model=="KBCM"?"kbcm":"seucm";
        if(index==0) imported.camera_model=name;
        else if(imported.camera_model!=name) throw std::invalid_argument("Mixed camera models are unsupported");
        int width=0,height=0;
        if(!(input>>width>>height)) throw std::invalid_argument("Invalid calibration resolution");
        if(width<=0 || height<=0) throw std::invalid_argument("Invalid calibration dimensions");
        camera.reference_width=width; camera.reference_height=height;
        if(index==0) { imported.width=width;imported.height=height; }
        else if(width!=imported.width || height!=imported.height)
            throw std::invalid_argument("All cameras must have the same resolution");
        for(double& x:camera.intrinsics) if(!(input>>x)) throw std::invalid_argument("Invalid camera intrinsics");
        camera.rotation_set=camera.translation_set=camera.intrinsics_set=true;
    }
    std::string suffix;
    if(input>>suffix) {
        double shift=0;
        if(suffix!="IMU-Fisheye-shift-us" || !(input>>shift) || shift!=0 || (input>>suffix))
            throw std::invalid_argument("Calibration requires a zero IMU-Fisheye-shift-us and no extra fields");
    }
    // Validate the complete configuration after all files and CLI overrides
    // have been applied; unrelated options may still be incomplete here.
    c=std::move(imported);
}
void load_config(Config& c,const std::filesystem::path& path) {
    // Explicit file dimensions override imported defaults in either order.
    std::optional<int> width,height;
    bool has_motion_config=false;
    flat_yaml::read(path,[&](std::string key,std::string value) {
        std::replace(key.begin(),key.end(),'-','_');
        if(key=="calibration" && std::filesystem::path(value).is_relative())
            value=(path.parent_path()/value).lexically_normal().string();
        set_option(c,key,value);
        if(key=="width") width=c.width;
        if(key=="height") height=c.height;
        if(key=="motion_config") has_motion_config=true;
    });
    if(width) c.width=*width;
    if(height) c.height=*height;
    // Inline intrinsics refer to this file's resolution, independent of key order.
    for(auto& camera:c.camera_extrinsics) if(camera.intrinsics_set && !camera.reference_width) {
        camera.reference_width=c.width;
        camera.reference_height=c.height;
    }
    if(has_motion_config && !c.motion_config.empty()) {
        std::filesystem::path motion_path=c.motion_config;
        if(motion_path.is_relative()) c.motion_config=(path.parent_path()/motion_path).lexically_normal().string();
    }
}
int64_t sample_count(double duration,double rate) { return int64_t(std::ceil(duration*rate-1e-9)); }
int64_t timestamp(int64_t start,int64_t i,double rate) { return start+std::llround(double(i)*1e9/rate); }
void validate_config(Config& c) {
    auto require=[](bool b,const std::string& msg) { if(!b) throw std::invalid_argument(msg); };
    require(std::find(scene_names().begin(),scene_names().end(),c.scene)!=scene_names().end(),"Unknown scene");
    require(std::find(trajectory_names().begin(),trajectory_names().end(),c.trajectory)!=trajectory_names().end(),"Unknown trajectory");
    const auto required_scene=trajectory_scene(c.trajectory);
    const bool compatible_scene=required_scene.empty() || required_scene==c.scene ||
        (c.trajectory=="multilevel_walk" && c.scene=="multilevel_tables") ||
        c.trajectory=="three_tag_mapping";
    if(!compatible_scene)
        throw std::invalid_argument("Trajectory "+c.trajectory+" requires scene "+std::string(required_scene));
    require(c.scene!="xvisio_office_mesh" || c.trajectory!="random_long","The office mesh requires a sampled trajectory");
    require(c.imu_frame=="camera" || c.imu_frame=="legacy_z_up","imu_frame must be camera or legacy_z_up");
    if(c.trajectory=="figure8_forward")
        require(c.motion_reference_camera>=0 && c.motion_reference_camera<(c.camera_count>0?c.camera_count:2),
                "figure8_forward requires a valid motion_reference_camera index");
    if(c.trajectory=="random_long") {
        const std::vector<std::string> motion_modes={"rectilinear","circular","scanner","xr_headset","controller","mower"};
        require(std::find(motion_modes.begin(),motion_modes.end(),c.motion_mode)!=motion_modes.end(),"Unknown motion mode");
        require(c.motion_reference_camera>=-1 && c.motion_reference_camera<16,"motion_reference_camera must be -1 (virtual center) or a camera index");
        require(c.motion_fixed_distance>=0 && c.motion_final_hold>=0 && c.motion_move_duration>=0,
                "Fixed rectilinear motion values must be nonnegative");
        if(c.motion_fixed_distance>0) {
            require(c.motion_mode=="rectilinear","motion_fixed_distance requires motion_mode rectilinear");
            require(c.motion_move_duration>0,"motion_fixed_distance requires motion_move_duration");
        }
    }
    const std::vector<std::string> names={"ideal","easy","medium","hard"};
    auto d=std::find(names.begin(),names.end(),c.difficulty); require(d!=names.end(),"Unknown difficulty");
    const size_t p=size_t(d-names.begin());
    const double defaults[4][8]={{0,0,1,1,0,0,0,0},{.7,.25,1,1,.002,.02,8e-6,8e-5},{1.4,.55,.97,.96,.003,.03,1e-5,1e-4},{2.8,.95,.90,.90,.0042,.042,1.4e-5,1.4e-4}};
    double* values[]={&c.image_noise,&c.extra_blur,&c.brightness,&c.contrast,&c.gyro_noise_density,&c.accel_noise_density,&c.gyro_bias_rw,&c.accel_bias_rw};
    for(size_t i=0;i<8;++i) {
        require(std::isfinite(*values[i]) && (*values[i]>=0 || *values[i]==-1),"Noise / optics values must be nonnegative (or -1 for profile default)");
        if(*values[i]==-1) *values[i]=defaults[p][i];
    }
    require(c.blackout_start>=0 && c.blackout_duration>=0 && c.blackout_start+c.blackout_duration<=86400,"Invalid camera blackout interval");
    require(std::isfinite(c.gravity) && c.gravity>0 && c.gravity<20,"Invalid gravity");
    require(std::isfinite(c.motion_time_offset) && c.motion_time_offset>=0 && c.motion_time_offset<=3600 &&
            std::isfinite(c.motion_time_scale) && c.motion_time_scale>0 && c.motion_time_scale<=10,"Invalid motion time transform");
    require(c.trajectory=="random_long" || (c.motion_time_offset==0 && c.motion_time_scale==1),
            "motion_time_offset/scale require random_long");
    require(std::abs(c.reported_right_yaw_deg)<=180 && std::abs(c.reported_time_offset_ms)<=1000,"Invalid reported yaw or timing offset");
    require(!c.export_targets || c.scene=="xvisio_office_mesh","export_targets requires xvisio_office_mesh");
    require(c.reported_focal_scale>0.5 && c.reported_focal_scale<2 &&
            c.reported_baseline_scale>0.5 && c.reported_baseline_scale<2,"Invalid reported calibration scale");
    require(std::isfinite(c.reported_u0_offset) && std::isfinite(c.reported_v0_offset),"Reported principal point offsets must be finite");
    for(double v:c.initial_gyro_bias) require(std::isfinite(v),"Invalid gyro bias");
    for(double v:c.initial_accel_bias) require(std::isfinite(v),"Invalid accel bias");
    require(c.duration>0 && c.duration<=86400,"duration must be in (0, 86400] seconds");
    require(c.period>0 && c.period<=86400 && c.size>=0 && c.size<=1000 && c.speed_scale>0 && c.speed_scale<=100,"Invalid period, size, or speed scale");
    require(std::isfinite(c.figure8_height) && c.figure8_height>=0 && c.figure8_height<=1,"figure8_height must be in [0,1] metres at size=1");
    require(c.figure8_shape=="gerono" || c.figure8_shape=="bernoulli","figure8_shape must be gerono or bernoulli");
    require(c.figure8_shape=="gerono" || c.trajectory=="figure8_forward","Bernoulli shape requires figure8_forward");
    require(c.warmup>=0 && c.ramp>0 && c.cooldown>=0 && c.warmup<=86400 && c.ramp<=86400 && c.cooldown<=86400,"warmup and cooldown must be nonnegative; ramp must be positive");
    require(std::isfinite(c.yaw_turn_start) && c.yaw_turn_start>=0 &&
            std::isfinite(c.yaw_turn_duration) && c.yaw_turn_duration>=0 &&
            std::isfinite(c.yaw_turn_deg) && std::abs(c.yaw_turn_deg)<=360 &&
            (c.yaw_turn_deg==0 || (c.trajectory!="random_long" &&
                                   c.yaw_turn_duration>0 &&
                                   c.yaw_turn_start+c.yaw_turn_duration<=c.duration)),
            "Invalid yaw turn interval or angle");
    if(c.trajectory=="straight")
        require(c.warmup+c.period+c.cooldown<=c.duration,"straight trajectory requires duration >= warmup + period + cooldown");
    require(c.camera_hz>0 && c.camera_hz<=10000 && c.imu_hz>0 && c.imu_hz<=100000,"Invalid sensor rates");
    require(c.exposure_ms>=0 && c.exposure_ms<=1000/c.camera_hz &&
            c.readout_ms>=0 && c.readout_ms<=1000/c.camera_hz,"Exposure and readout must each fit a frame period");
    require(c.exposure_samples>=2 && c.exposure_samples<=16,"exposure_samples must be in [2,16]");
    require(c.response_gamma>0 && c.response_gamma<=10 && c.vignette>=0 && c.vignette<=1 &&
            c.shot_noise>=0 && c.shot_noise<=10,"Invalid photometric settings");
    for(size_t i=0;i<c.camera_gain.size();++i)
        require(c.camera_gain[i]>0 && c.camera_gain[i]<=16 &&
                (c.camera_gain[i]==1 || i<size_t(c.camera_count?c.camera_count:2)),"Invalid camN_gain or camera index");
    const double max_phase_ms=std::numeric_limits<int64_t>::max()/2e6;
    require(std::abs(c.rgb_time_offset_ms)<max_phase_ms && std::abs(c.tof_time_offset_ms)<max_phase_ms,
            "RGB and ToF time offsets must be finite and representable in nanoseconds");
    require(sample_count(c.duration,c.imu_hz)<=100000000 && sample_count(c.duration,c.camera_hz)<=10000000,"Sequence exceeds protective sample limit");
    require(c.width>=16 && c.height>=16 && c.width<=8192 && c.height<=8192,"Image dimensions must be in [16,8192]");
    require(c.samples>=1 && c.samples<=4,"samples is the supersampling factor per axis: 1, 2, 3, or 4");
    require(int64_t(c.width)*c.height*c.samples*c.samples<=16000000,"Supersampled image exceeds 16 million rays");
    require(c.threads>=1 && c.threads<=256,"threads must be in [1,256]");
    require(c.camera_model=="kbcm" || c.camera_model=="ucm" || c.camera_model=="seucm","camera_model must be ucm, seucm or kbcm");
    require(std::isfinite(c.alpha) && c.alpha>=0 && c.alpha<1 && std::isfinite(c.beta) && c.beta>0,"Invalid SEUCM alpha/beta");
    require(c.baseline>=0 && c.baseline<2 && c.xi>=0 && c.xi<=1 && c.fov_deg>=10 && c.fov_deg<180,"Invalid camera model (xi must be in [0,1], FOV in [10,180))");
    require(c.clearance>=0 && c.clearance<=10,"Invalid collision clearance");
    require(c.extra_blur<=20 && c.sensor_blur>=0 && c.sensor_blur<=20,"Blur sigma must be in [0,20]");
    require(std::isfinite(c.lab_vignette) && c.lab_vignette>=0 && c.lab_vignette<=.95,"lab_vignette must be in [0,0.95]");
    require(c.brightness<=10 && c.contrast<=10,"Brightness/contrast must be in [0,10]");
    require(c.png_compression>=0 && c.png_compression<=9 && c.preview_count>=0 && c.preview_count<=50 && c.depth_every>=0,"Invalid output options");
    require(c.format=="png" || c.format=="pgm","format must be png or pgm");
    require(c.texture_filter=="nearest" || c.texture_filter=="bilinear" || c.texture_filter=="mipmap","Invalid texture filter");
    require(c.gpu_anisotropy>=1 && c.gpu_anisotropy<=16,"gpu_anisotropy must be in [1,16]");
    require(c.renderer=="cpu" || c.renderer=="gpu" || c.renderer=="auto","renderer must be cpu, gpu, or auto");
    if(c.camera_count==0) {
        require(c.camera_model!="kbcm","KBCM requires an explicit calibrated rig");
        require(c.camera_extrinsics.empty(),"camera_count is required when explicit camera extrinsics are configured");
    } else {
        require(c.camera_count==2 || c.camera_count==4 || c.camera_count==6,"camera_count must be 2, 4 or 6");
        require(c.camera_extrinsics.size()==size_t(c.camera_count),"Incomplete camera rig");
        for(size_t index=0;index<c.camera_extrinsics.size();++index) {
            auto& camera=c.camera_extrinsics[index];
            require(camera.rotation_set && camera.translation_set,"Every explicit camera needs rotation_BC and translation_BC");
            require(c.camera_model!="kbcm" || camera.intrinsics_set,"KBCM requires per-camera intrinsics");
            if(camera.intrinsics_set) {
                auto& k=camera.intrinsics;
                if(camera.reference_width) {
                    require(camera.reference_width>0 && camera.reference_height>0 &&
                            int64_t(c.width)*camera.reference_height==int64_t(c.height)*camera.reference_width,
                            "Changing calibrated aspect ratio requires explicit crop and new intrinsics");
                    if(c.width!=camera.reference_width) {
                        const double scale=double(c.width)/camera.reference_width;
                        k[0]*=scale; k[1]*=scale;
                        // Both SEUCM centers are in pixels. KB polynomial terms are dimensionless.
                        for(int j=2;j<(c.camera_model=="seucm"?6:4);++j) k[j]=(k[j]+.5)*scale-.5;
                    }
                }
                camera.reference_width=c.width; camera.reference_height=c.height;
                require(c.camera_model=="seucm" || c.camera_model=="kbcm","Unsupported explicit camera intrinsics");
                require(std::all_of(k.begin(),k.end(),[](double x){return std::isfinite(x);}) &&
                        k[0]>0 && k[1]>0 && (c.camera_model=="kbcm" || (k[6]>=0 && k[6]<1 && k[7]>0)),
                        "Invalid per-camera intrinsics");
            }
            Mat3 R; R.a=camera.rotation; const Mat3 I=R.transpose()*R;
            double error=0; for(int row=0;row<3;++row) for(int col=0;col<3;++col) error=std::max(error,std::abs(I(row,col)-(row==col?1.0:0.0)));
            const double det=R(0,0)*(R(1,1)*R(2,2)-R(1,2)*R(2,1))-R(0,1)*(R(1,0)*R(2,2)-R(1,2)*R(2,0))+R(0,2)*(R(1,0)*R(2,1)-R(1,1)*R(2,0));
            require(error<1e-5 && std::abs(det-1.0)<1e-5,"Camera "+std::to_string(index)+" rotation_BC is not a rotation matrix");
        }
    }
    require(!c.output.empty(),"Empty output path");
    const long double end=static_cast<long double>(c.start_ns)+static_cast<long double>(c.duration+1)*1e9L;
    require(end<std::numeric_limits<int64_t>::max(),"Timestamp overflow");
}
std::string dump_config(const Config& c) {
    std::ostringstream s; s<<std::boolalpha<<std::setprecision(17)<<"# viosim_cpp 1.0.0; flat scalar configuration\n";
    visit_scalars(c,[&](const char* name,const auto& value) {
        s<<name<<": ";
        if constexpr(std::is_same_v<std::decay_t<decltype(value)>,std::string>) s<<"'"<<value<<"'";
        else s<<value;
        s<<'\n';
    });
    for(size_t i=0;i<c.camera_gain.size();++i)
        if(c.camera_gain[i]!=1) s<<"cam"<<i<<"_gain: "<<c.camera_gain[i]<<'\n';
    if(c.camera_count>0) {
        s<<"camera_count: "<<c.camera_count<<'\n';
        for(size_t i=0;i<c.camera_extrinsics.size();++i) {
            s<<"cam"<<i<<"_rotation_bc: [";
            for(size_t j=0;j<9;++j) s<<(j?", ":"")<<c.camera_extrinsics[i].rotation[j];
            s<<"]\ncam"<<i<<"_translation_bc: [";
            for(size_t j=0;j<3;++j) s<<(j?", ":"")<<c.camera_extrinsics[i].translation[j];
            s<<"]\n";
            if(c.camera_extrinsics[i].intrinsics_set) {
                s<<"cam"<<i<<"_intrinsics: [";
                for(size_t j=0;j<8;++j) s<<(j?", ":"")<<c.camera_extrinsics[i].intrinsics[j];
                s<<"]\n";
            }
        }
    }
    if(c.initial_gyro_bias_set) s<<"initial_gyro_bias: ["<<c.initial_gyro_bias[0]<<", "<<c.initial_gyro_bias[1]<<", "<<c.initial_gyro_bias[2]<<"]\n";
    if(c.initial_accel_bias_set) s<<"initial_accel_bias: ["<<c.initial_accel_bias[0]<<", "<<c.initial_accel_bias[1]<<", "<<c.initial_accel_bias[2]<<"]\n";
    return s.str();
}
std::filesystem::path locate_assets(const Config& c,const std::filesystem::path& exe) {
    namespace fs=std::filesystem;
    std::vector<fs::path> candidates;
    if(!c.assets.empty()) candidates.push_back(c.assets);
    else {
        fs::path resolved=fs::absolute(exe);
        // argv[0] may contain only "viosim" when launched through PATH.
        if(!fs::is_regular_file(resolved)) {
            if(const char* path_env=std::getenv("PATH")) {
                std::istringstream paths(path_env); std::string directory;
#ifdef _WIN32
                const char separator=';';
#else
                const char separator=':';
#endif
                while(std::getline(paths,directory,separator)) {
                    const auto p=fs::path(directory)/exe;
                    if(fs::is_regular_file(p)) { resolved=fs::absolute(p); break; }
                }
            }
        }
        std::error_code ec;
        const auto canonical=fs::canonical(resolved,ec);
        const auto parent=(ec?resolved:canonical).parent_path();
        candidates={parent/"assets/textures",parent/"../share/viosim/assets/textures",fs::current_path()/"assets/textures",VIOSIM_SOURCE_ASSETS};
    }
    for(const auto& p:candidates) {
        const auto asset=c.scene=="xvisio_office_mesh" ? p/"xvisio_office_mesh"/"office.mesh" : p/"floor_tiles.png";
        if(!fs::is_regular_file(asset)) continue;
        if(c.scene=="xvisio_office" && !fs::is_regular_file(p/"xvisio_office"/"wall.png")) continue;
        return fs::weakly_canonical(p);
    }
    throw std::runtime_error("Textures not found. Use --assets /path/to/assets/textures");
}
} // namespace vio
