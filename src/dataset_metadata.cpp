#include "dataset_metadata.hpp"
#include <iomanip>
#include <sstream>

namespace vio::dataset {
std::ofstream text(const fs::path& path) {
    std::ofstream f(path); f.exceptions(std::ios::failbit|std::ios::badbit); f<<std::setprecision(17); return f;
}
std::string json_string(const std::string& s) {
    std::ostringstream out; out<<'"';
    for(unsigned char c:s) {
        if(c=='"' || c=='\\') out<<'\\'<<char(c);
        else if(c<32) out<<"\\u"<<std::hex<<std::setw(4)<<std::setfill('0')<<unsigned(c)<<std::dec;
        else out<<char(c);
    }
    out<<'"'; return out.str();
}
void vec(std::ostream& out,Vec3 v) { out<<v.x<<','<<v.y<<','<<v.z; }
void quat(std::ostream& out,const Mat3& R) { const auto q=quaternion(R); out<<q[0]<<','<<q[1]<<','<<q[2]<<','<<q[3]; }
double horizontal_fov(const CameraModel& camera) {
    // A KBCM field of view can end inside the image. Clamp each side to
    // the monotone inversion branch so the manifest always contains valid JSON.
    if(camera.kbcm) {
        const auto angle=[&](double u) {
            const auto v=camera.unproject(u,camera.cy);
            return std::isfinite(v.z)?std::atan2(v.x,v.z):std::copysign(camera.kb_theta_max,u-camera.cx);
        };
        return (angle(camera.width-1)-angle(0))*180/pi;
    }
    const double cosine=dot(camera.unproject(0,camera.cy),camera.unproject(camera.width-1,camera.cy));
    return std::acos(std::clamp(cosine,-1.0,1.0))*180/3.14159265358979323846;
}
void calibration(const Simulation& simulation,const fs::path& root,bool reported) {
    const auto& c=simulation.config();const auto& rig=simulation.rig();const auto& camera=simulation.camera();
    auto f=text(root/(reported?"calibration.yaml":"calibration_groundtruth.yaml"));
    f<<"# All lengths in meters. T_BC maps camera points into the IMU/body frame.\n"
      <<"camera_model: "<<(camera.kbcm?"kbcm":(camera.seucm?"seucm":"unified"))<<"\nresolution: ["<<c.width<<", "<<c.height<<"]\ncamera_rate_hz: "<<c.camera_hz<<"\nimu_rate_hz: "<<c.imu_hz;
    if(c.camera_count==0) f<<"\nstereo_baseline_m: "<<c.baseline*(reported?c.reported_baseline_scale:1);
    else f<<"\ncamera_count: "<<rig.size();
    f<<"\ntime_offset_camera_imu_s: "<<(reported?c.reported_time_offset_ms*.001:0)<<"\nshutter: "
     <<(c.readout_ms>0?"rolling":c.exposure_ms>0?"global":"global_instantaneous")
     <<"\nreadout_ms: "<<c.readout_ms<<"\nexposure_ms: "<<c.exposure_ms<<"\ntimestamp_reference: mid_frame\n";
    for(size_t k=0;k<rig.size();++k) {
        const CameraModel& physical=simulation.camera(k);
        const CameraModel camera=reported?reported_camera(c,physical):physical;
        const auto p=reported?reported_extrinsic(c,k,rig.BC[k]):rig.BC[k];
        f<<"cam"<<k<<":\n  intrinsics: ["<<camera.fx<<", "<<camera.fy<<", "<<camera.cx<<", "<<camera.cy;
        if(camera.kbcm) for(double coefficient:camera.distortion) f<<", "<<coefficient;
        if(camera.seucm) f<<", "<<camera.eu<<", "<<camera.ev<<", "<<camera.alpha<<", "<<camera.beta;
        f<<"]\n";
        f<<"  horizontal_fov_deg: "<<horizontal_fov(camera)<<"\n";
        if(!camera.seucm && !camera.kbcm) f<<"  xi: "<<c.xi<<"\n";
        f<<"  distortion_model: "<<(camera.kbcm?"kannala_brandt4":"none")<<"\n  T_BC:\n    R: [";
        for(int i=0;i<3;++i) { if(i) f<<", "; f<<'['<<p.R(i,0)<<", "<<p.R(i,1)<<", "<<p.R(i,2)<<']'; }
        f<<"]\n    t: ["; vec(f,p.p); f<<"]\n";
    }
    f<<"imu:\n  gravity_world_mps2: [0, 0, -"<<c.gravity<<"]\n"
      <<"  gyro_noise_density_rad_s_sqrtHz: "<<c.gyro_noise_density<<"\n  accel_noise_density_m_s2_sqrtHz: "<<c.accel_noise_density
      <<"\n  gyro_bias_random_walk: "<<c.gyro_bias_rw<<"\n  accel_bias_random_walk: "<<c.accel_bias_rw
      <<"\n  white_noise_discrete_std_rule: 'density / sqrt(dt)'\n  bias_increment_std_rule: 'random_walk_density * sqrt(dt)'\n"
      <<"  quaternion_order: wxyz\n  rotation_direction: body_to_world\n";
    f.close();
}
void scene_metadata(const Scene& s,const fs::path& root) {
    auto f=text(root/"scene.json");
    f<<"{\n  \"name\": "<<json_string(s.name)<<",\n  \"room_min\": ["; vec(f,s.room.lo); f<<"],\n  \"room_max\": ["; vec(f,s.room.hi);
    f<<"],\n  \"trajectory_anchor\": ["; vec(f,s.anchor); f<<"],\n  \"surface_id_rule\": \"1 + 6*object + face; object=0 is the room; faces=xmin,xmax,ymin,ymax,zmin,zmax\",\n  \"boxes\": [\n";
    for(size_t i=0;i<s.boxes.size();++i) {
        const auto& b=s.boxes[i];
        if(i) f<<",\n";
        f<<"    {\"object\":"<<i+1<<",\"min\":["; vec(f,b.bounds.lo);
        f<<"],\"max\":["; vec(f,b.bounds.hi); f<<"],\"texture_id\":"<<b.texture;
        if(b.shape==BoxShape::Ellipsoid) f<<",\"shape\":\"ellipsoid\"";
        if(b.shape==BoxShape::EllipticCylinder) f<<",\"shape\":\"elliptic_cylinder\"";
        if(b.shape==BoxShape::Capsule) {
            f<<",\"shape\":\"capsule\",\"start\":["; vec(f,b.capsule_start);
            f<<"],\"end\":["; vec(f,b.capsule_end);
            f<<"],\"radius\":"<<b.capsule_radius;
        }
        f<<'}';
    }
    f<<"\n  ]";
    if(s.mesh) f<<",\n  \"mesh_surface_ids\": \"1 + 6*primitive_object; primitive_object starts at 1\"";
    if(s.name=="office_tag" || s.name=="office_tag_near")
        f<<",\n  \"static_tags\": [{\"family\":\"36h11\",\"id\":0,\"size_m\":0.8,"
          "\"center_world_m\":[-1.7,7,2],\"normal_world\":[0,-1,0]}]";
    if(s.name=="three_tag_rooms") {
        f<<",\n  \"static_tags\": [";
        for(int i=0;i<3;++i) {
            if(i) f<<",";
            f<<"{\"family\":\"36h11\",\"id\":"<<i+1<<",\"size_m\":0.8,"
                "\"center_world_m\":["<<-4.5+4.5*i<<",7,1.5],\"normal_world\":[0,-1,0]}";
        }
        f<<",{\"family\":\"36h11\",\"id\":4,\"size_m\":0.8,"
            "\"center_world_m\":[1.2,7,1.5],\"normal_world\":[0,-1,0]}]";
    }
    f<<"\n}\n";
    f.close();
}
int64_t imu_files(Simulation& simulation,const fs::path& root) {
    const auto& c=simulation.config();
    // Include one final sample to bracket all camera times, including non-integer rate ratios.
    const int64_t n=sample_count(c.duration,c.imu_hz)+1;
    auto clean=text(root/"imu_clean.csv"),noisy=text(root/"imu.csv"),gt=text(root/"groundtruth.csv");
    clean<<"timestamp_ns,wx,wy,wz,ax,ay,az\n";
    noisy<<"timestamp_ns,wx,wy,wz,ax,ay,az,bgx,bgy,bgz,bax,bay,baz\n";
    gt<<"timestamp_ns,px,py,pz,qw,qx,qy,qz,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz\n";
    for(int64_t i=0;i<n;++i) {
        const auto sample=simulation.next_imu(); const auto ns=sample.timestamp_ns;
        const State& s=sample.ideal_state; const Vec3 force=specific_force(s,c.gravity);
        clean<<ns<<','; vec(clean,s.omega); clean<<','; vec(clean,force); clean<<'\n';
        noisy<<ns<<','; vec(noisy,sample.gyro); noisy<<','; vec(noisy,sample.accel); noisy<<','; vec(noisy,sample.gyro_bias); noisy<<','; vec(noisy,sample.accel_bias); noisy<<'\n';
        gt<<ns<<','; vec(gt,s.p); gt<<','; quat(gt,s.R); gt<<','; vec(gt,s.v); gt<<','; vec(gt,sample.gyro_bias); gt<<','; vec(gt,sample.accel_bias); gt<<'\n';
    }
    clean.close(); noisy.close(); gt.close();
    return n;
}
void camera_files(const Config& c,const Rig& rig,int64_t n,const fs::path& root) {
    std::vector<std::ofstream> streams;
    for(size_t camera=0;camera<rig.size();++camera) { streams.push_back(text(root/("cam"+std::to_string(camera))/"data.csv")); streams.back()<<"timestamp_ns,filename\n"; }
    for(int64_t i=0;i<n;++i) {
        const auto ns=timestamp(c.start_ns,i,c.camera_hz); const std::string row=std::to_string(ns)+","+std::to_string(ns)+"."+c.format+"\n";
        for(auto& stream:streams) stream<<row;
    }
    for(auto& stream:streams) stream.close();
}
std::string dataset_readme() {
    return R"(# Synthetic multi-camera inertial sequence

Generated by viosim_cpp 1.0.0. See config_used.yaml for the resolved settings.

- cam*/data: synchronized grayscale images (two, four or six cameras).
- cam*/data.csv: signed integer nanosecond timestamps and relative filenames.
- imu.csv: angular velocity in rad/s and specific force in m/s^2, then true biases.
- imu_clean.csv: exact analytic instantaneous measurements before bias/noise.
- groundtruth.csv: IMU-origin position, Hamilton quaternion (qw,qx,qy,qz), velocity, biases.
- camera_poses.csv: camera-to-world poses, one row per camera per timestamp.
- calibration.yaml: reported intrinsics, T_BC extrinsics and camera/IMU shift.
- calibration_groundtruth.yaml: true calibration used for rendering.
- Optional groundtruth/targets.json and aprilgrid_corners.csv: physical corners and ideal image projections.
- scene.json: room/box bounds and surface-ID definitions.
- motion_resolved.yaml: resolved random_long motion settings, when selected.
- motion_primitives.csv: exact accepted random_long primitive tape.
- debug/preview.png: camera strips; debug/preview_rows.csv gives row timestamps.
- Optional debug/cam*_range/*.pfm: metric range along unit rays at pixel centers.
- Optional debug/cam*_surface_id/*.png: exact hit surface IDs at pixel centers.
  PNGs use 8-bit grayscale for scenes with up to 41 objects, otherwise 16-bit grayscale.

World/body axes: X right, Y forward, Z up at the reference orientation.
Camera axes: x right, y down, z forward. Rotations map local vectors to world.
World gravity is specified in calibration.yaml (default magnitude 9.81 m/s2).
The IMU is at the body origin; its acceleration is not the camera-center acceleration.
Read timestamp_ns as int64. Subtract the first timestamp before converting to seconds.

Camera samples cover [0,duration). IMU/GT include an additional endpoint sample.
range is not optical-axis Z depth. PFM stores bottom-to-top little-endian float32.
Surface IDs are per pixel center, not an averaged supersampled semantic label.
The optional depth is ground truth for center rays, whereas image antialiasing blends
subpixel rays; do not expect a unique depth for every mixed edge pixel.

White-noise sample sigma = density/sqrt(dt); bias-walk increment sigma = RW*sqrt(dt).
The stored true biases are for evaluation, not extra estimator input measurements.
The ideal profile removes image read noise and IMU noise/bias, but retains configured optics.

This is a procedural geometric renderer, not a photorealistic physics simulation.
Optional rolling readout and exposure use constant camera velocity and angular rate.
Reference poses, corner projections and range/IDs always describe the frame midpoint.
There is no automatic exposure or moving geometry.
A .incomplete marker means generation failed or was interrupted: do not use that sequence.
)";
}

std::string asset_fingerprint(const Config& c,const Scene& scene) {
    // Include relative names so layer permutations also change the digest.
    fs::path root=c.assets;
    if(c.scene=="xvisio_office_mesh" || c.scene=="xvisio_office") root/=c.scene;
    std::vector<fs::path> paths;
    if(scene.mesh) {
        paths.push_back(root/"office.mesh");
        for(int i=0;i<scene.mesh->texture_count();++i)
            paths.push_back(root/("image_"+std::to_string(i)+".png"));
        if(c.export_targets) paths.push_back(root/"aprilgrid.yaml");
    } else {
        for(const auto& item:fs::directory_iterator(root))
            if(item.is_regular_file() && item.path().extension()==".png") paths.push_back(item.path());
    }
    std::sort(paths.begin(),paths.end());
    uint64_t hash=14695981039346656037ULL;
    const auto mix=[&](unsigned char value){ hash=(hash^value)*1099511628211ULL; };
    for(const auto& path:paths) {
        for(auto c:path.filename().string()) mix(c);
        mix(0);
        std::ifstream in(path,std::ios::binary);
        in.exceptions(std::ios::badbit);
        if(!in) throw std::runtime_error("Cannot fingerprint "+path.string());
        char bytes[65536];
        while(in) {
            in.read(bytes,sizeof(bytes));
            for(std::streamsize i=0;i<in.gcount();++i) mix(bytes[i]);
        }
    }
    std::ostringstream s; s<<std::hex<<std::setw(16)<<std::setfill('0')<<hash;
    return s.str();
}
} // namespace vio::dataset
