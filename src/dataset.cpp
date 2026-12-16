#include "viosim/dataset.hpp"
#include "dataset_metadata.hpp"
#include "target_export.hpp"
#include <atomic>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#ifdef _OPENMP
#include <omp.h>
#endif
namespace vio {
namespace fs=std::filesystem;
using Clock=std::chrono::steady_clock;
static double elapsed(Clock::time_point start) { return std::chrono::duration<double>(Clock::now()-start).count(); }
using namespace dataset;
void generate(Config c,const fs::path& executable) {
    const auto start=Clock::now();
#ifndef _OPENMP
    if(c.threads!=1) { std::cerr<<"OpenMP not enabled in this build; using one thread.\n"; c.threads=1; }
#endif
    if(c.dry_run) {
        validate_config(c);
        const int64_t n=sample_count(c.duration,c.camera_hz);
        if(c.scene=="xvisio_office_mesh") c.assets=locate_assets(c,executable).string();
        const Scene scene=make_scene(c.scene,c.assets); const Rig rig(c);
        for(size_t k=0;k<rig.size();++k) {
            CameraModel physical(c,c.camera_extrinsics.empty()?CameraExtrinsic{}:c.camera_extrinsics.at(k));
            (void)physical;
        }
        const auto stats=preflight(c,scene,rig);
        std::cout<<std::fixed<<std::setprecision(3)<<"Preflight: "<<n<<" camera groups ("<<rig.size()<<" cameras), "<<stats.distance<<" m traveled, peak "<<stats.max_speed<<" m/s, "<<stats.max_angular_speed<<" rad/s.\n";
        std::cout<<"Clearance passed at "<<stats.checks<<" sampled poses";
        if(stats.certified_segments) std::cout<<" plus "<<stats.certified_segments<<" continuously certified primitives";
        const double pixels=double(c.width)*c.height*rig.size();
        const int64_t depth_groups=c.depth_every?1+(n-1)/c.depth_every:0;
        const double bytes=pixels*(n+(depth_groups?double(depth_groups)*(4+surface_id_png_depth(scene)/8):0));
        std::cout<<". No files written.\nRaw payload: "<<bytes/1073741824.<<" GiB ("<<n*rig.size()
                 <<" grayscale images, "<<depth_groups*rig.size()<<" range/ID pairs, before compression, excluding metadata and previews).\n";
        if(c.export_targets) AprilGridExport::validate(c,scene);
        return;
    }
    Simulation simulation(std::move(c),executable); c=simulation.config();
    const int64_t n=sample_count(c.duration,c.camera_hz);
    std::cout<<"Renderer: "<<simulation.renderer_backend();
    if(!simulation.renderer_note().empty()) std::cout<<" ("<<simulation.renderer_note()<<')';
    std::cout<<'\n';
    c.renderer=simulation.renderer_backend();
    const auto& camera=simulation.camera(); const auto& scene=simulation.scene(); const auto& rig=simulation.rig();
    if(c.depth_every>0) surface_id_png_depth(scene);
    const auto& stats=simulation.trajectory_stats();
    std::cout<<std::fixed<<std::setprecision(3)<<"Preflight: "<<n<<" camera groups ("<<rig.size()<<" cameras), "<<stats.distance<<" m traveled, peak "<<stats.max_speed<<" m/s, "<<stats.max_angular_speed<<" rad/s.\n";
    const fs::path root=fs::absolute(c.output).lexically_normal();
    if(fs::exists(root) && (!fs::is_directory(root) || !fs::is_empty(root))) throw std::runtime_error("Output exists and is not empty: "+root.string()+". Choose a new directory; nothing will be deleted.");
    fs::create_directories(root); { auto f=text(root/".incomplete"); f<<"Generation is not complete.\n"; }
    for(size_t k=0;k<rig.size();++k) fs::create_directories(root/("cam"+std::to_string(k))/"data");
    fs::create_directories(root/"debug");
    if(c.depth_every>0) {
        for(size_t k=0;k<rig.size();++k) {
            fs::create_directories(root/"debug"/("cam"+std::to_string(k)+"_range"));
            fs::create_directories(root/"debug"/("cam"+std::to_string(k)+"_surface_id"));
        }
    }
    { auto f=text(root/"config_used.yaml"); f<<dump_config(c);f.close(); }
    size_t motion_primitive_count=0;
    MotionDiagnostics motion_diagnostics;
    if(!simulation.resolved_motion_config().empty()) {
        { auto f=text(root/"motion_resolved.yaml"); f<<simulation.resolved_motion_config();f.close(); }
        auto f=text(root/"motion_primitives.csv");
        TrajectoryCursor tape(c,scene,rig);
        motion_primitive_count=tape.write_primitive_tape(f,c.duration);
        motion_diagnostics=tape.diagnostics();
        f.close();
    }
    { auto f=text(root/"README.md"); f<<dataset_readme();f.close(); }
    calibration(simulation,root,true); calibration(simulation,root,false); scene_metadata(scene,root);
    const int64_t ni=imu_files(simulation,root); camera_files(c,rig,n,root);
    const int count=std::min<int64_t>(c.preview_count,n);
    std::vector<int64_t> indices;
    for(int j=0;j<count;++j) indices.push_back(count==1?0:int64_t(std::llround(double(j)*(n-1)/(count-1))));
    std::vector<Image8> previews(size_t(count)*rig.size());
    std::atomic<int64_t> completed{0}; std::atomic<bool> failed{false}; std::mutex mutex; std::string error;
    const auto render_start=Clock::now();
    auto poses=text(root/"camera_poses.csv"); poses<<"timestamp_ns,camera,px,py,pz,qw,qx,qy,qz\n";
    AprilGridExport grid(simulation,root);
    constexpr int64_t camera_chunk_size=256;
    for(int64_t chunk_begin=0;chunk_begin<n && !failed.load();chunk_begin+=camera_chunk_size) {
        const int64_t chunk_end=std::min(n,chunk_begin+camera_chunk_size);
        std::vector<CameraGroup> groups;
        groups.reserve(size_t(chunk_end-chunk_begin));
        for(int64_t i=chunk_begin;i<chunk_end;++i) {
            groups.push_back(simulation.prepare_camera_group(i));
            const auto& group=groups.back();
            for(size_t k=0;k<group.poses.size();++k) {
                grid.write(simulation,group,k);
                poses<<group.timestamp_ns<<",cam"<<k<<','; vec(poses,group.poses[k].p); poses<<','; quat(poses,group.poses[k].R); poses<<'\n';
            }
        }
#ifdef _OPENMP
        omp_set_dynamic(0);
#pragma omp parallel for schedule(dynamic,1) num_threads(c.threads)
#endif
        for(int64_t local=0;local<chunk_end-chunk_begin;++local) {
            if(failed.load()) continue;
            try {
                const int64_t i=chunk_begin+local;
                const auto ns=std::to_string(timestamp(c.start_ns,i,c.camera_hz));
                const bool depth=c.depth_every>0 && i%c.depth_every==0;
                auto group=simulation.render_camera_group(std::move(groups[size_t(local)]),depth);
                for(size_t k=0;k<rig.size();++k) {
                    const auto& image=group.images[k];
                    const fs::path target=root/("cam"+std::to_string(k))/"data"/(ns+"."+c.format),temp=target.string()+".tmp";
                    if(c.format=="png") write_png(temp,image,c.png_compression); else write_pgm(temp,image);
                    fs::rename(temp,target);
                    for(size_t j=0;j<indices.size();++j) if(i==indices[j]) previews[rig.size()*j+k]=image;
                    if(depth) {
                        const auto& g=group.geometry[k];
                        write_pfm(root/"debug"/("cam"+std::to_string(k)+"_range")/(ns+".pfm"),c.width,c.height,g.range);
                        write_png(root/"debug"/("cam"+std::to_string(k)+"_surface_id")/(ns+".png"),g.surface_id,c.png_compression);
                    }
                }
                const auto done=completed.fetch_add(1)+1;
                if(done%50==0 || done==n) { std::lock_guard<std::mutex> guard(mutex); std::cout<<"Rendered "<<done<<'/'<<n<<" camera groups ("<<elapsed(render_start)<<" s)\n"<<std::flush; }
            } catch(const std::exception& e) {
                std::lock_guard<std::mutex> guard(mutex); if(!failed.exchange(true)) error=e.what();
            }
        }
    }
    grid.close();
    poses.close();
    if(failed.load()) throw std::runtime_error("Generation failed; partial output retained with .incomplete marker: "+error);
    const double render_seconds=elapsed(render_start);
    if(count>0) {
        Image8 montage{c.width*int(rig.size()),c.height*count,std::vector<uint8_t>(size_t(c.width)*rig.size()*c.height*count)};
        auto rows=text(root/"debug/preview_rows.csv"); rows<<"row,frame_index,timestamp_ns,time_s\n";
        for(int j=0;j<count;++j) {
            rows<<j<<','<<indices[size_t(j)]<<','<<timestamp(c.start_ns,indices[size_t(j)],c.camera_hz)<<','<<double(indices[size_t(j)])/c.camera_hz<<'\n';
            for(size_t k=0;k<rig.size();++k) for(int y=0;y<c.height;++y) {
                const auto& src=previews[rig.size()*size_t(j)+k];
                std::copy_n(src.data.data()+size_t(y)*c.width,c.width,montage.data.data()+size_t(j*c.height+y)*montage.width+k*c.width);
            }
        }
        rows.close();
        write_png(root/"debug/preview.png",montage,c.png_compression);
    }
    const auto asset_hash=asset_fingerprint(c,scene);
    const double seconds=elapsed(start);
    const auto profile=simulation.render_profile();
    if(!profile.empty()) std::cout<<profile<<'\n';
    { auto f=text(root/"manifest.json");
      f<<"{\n  \"generator\": \"viosim_cpp\",\n  \"version\": \"1.0.0\",\n  \"complete\": true,\n  \"scene\": "<<json_string(c.scene)<<",\n  \"trajectory\": "<<json_string(c.trajectory)<<",\n  \"difficulty\": "<<json_string(c.difficulty)
       <<",\n  \"duration_s\": "<<c.duration<<",\n  \"camera_groups\": "<<n;
      if(rig.size()==2) f<<",\n  \"stereo_pairs\": "<<n;
      f<<",\n  \"imu_samples\": "<<ni<<",\n  \"resolution\": ["<<c.width<<','<<c.height<<"],\n  \"camera_hz\": "<<c.camera_hz<<",\n  \"imu_hz\": "<<c.imu_hz
       <<",\n  \"camera_count\": "<<rig.size()
       <<",\n  \"renderer\": "<<json_string(c.renderer)
       <<",\n  \"renderer_note\": "<<json_string(simulation.renderer_note())
       <<",\n  \"geometry_backend\": "<<json_string(c.depth_every?(simulation.gpu_geometry()?"gpu":"cpu"):"off")
       <<",\n  \"revision_at_configure\": "<<json_string(VIOSIM_REVISION)
       <<",\n  \"assets_fnv1a64\": "<<json_string(asset_hash)
       <<",\n  \"export_targets\": "<<(c.export_targets?"true":"false");
      if(c.camera_count==0) f<<",\n  \"baseline_m\": "<<c.baseline;
      f<<",\n  \"camera_model\": "<<json_string(c.camera_model);
      const bool separate=std::any_of(c.camera_extrinsics.begin(),c.camera_extrinsics.end(),
                                    [](const CameraExtrinsic& k){return k.intrinsics_set;});
      if(separate) {
          f<<",\n  \"per_camera_intrinsics\": true,\n  \"horizontal_fov_deg_per_camera\": [";
          for(size_t i=0;i<rig.size();++i) f<<(i?", ":"")<<horizontal_fov(simulation.camera(i));
          f<<"]";
      } else {
          if(camera.seucm) f<<",\n  \"alpha\": "<<camera.alpha<<",\n  \"beta\": "<<camera.beta;
          else f<<",\n  \"xi\": "<<c.xi;
          f<<",\n  \"horizontal_fov_deg\": "<<horizontal_fov(camera);
      }
      f<<",\n  \"seed\": "<<c.seed
       <<",\n  \"motion_seed\": "<<json_string(std::to_string(c.motion_seed))
       <<",\n  \"trajectory_algorithm\": "<<json_string(simulation.trajectory_algorithm())
       <<",\n  \"trajectory_signature\": "<<json_string(simulation.trajectory_signature())
       <<",\n  \"supersampling_per_axis\": "<<c.samples<<",\n  \"texture_filter\": "<<json_string(c.texture_filter)<<",\n  \"threads_requested\": "<<c.threads
       <<",\n  \"trajectory_distance_m\": "<<stats.distance<<",\n  \"peak_speed_mps\": "<<stats.max_speed<<",\n  \"peak_angular_speed_rad_s\": "<<stats.max_angular_speed
       <<",\n  \"clearance_check_samples\": "<<stats.checks
       <<",\n  \"continuously_certified_primitives\": "<<stats.certified_segments
       <<",\n  \"exported_motion_primitives\": "<<motion_primitive_count
       <<",\n  \"motion_events\": "<<motion_diagnostics.events
       <<",\n  \"motion_candidates\": "<<motion_diagnostics.candidates
       <<",\n  \"motion_rejected_candidates\": "<<motion_diagnostics.rejected
       <<",\n  \"motion_blocked_holds\": "<<motion_diagnostics.blocked_holds
       <<",\n  \"motion_safe_retreats\": "<<motion_diagnostics.safe_retreats
       <<",\n  \"render_and_image_io_seconds\": "<<render_seconds<<",\n  \"generation_seconds\": "<<seconds<<",\n  \"camera_groups_per_second_total\": "<<double(n)/seconds<<"\n}\n";
      f.close();
    }
    fs::remove(root/".incomplete");
    std::cout<<"Generated "<<root.string()<<"\nTotal: "<<seconds<<" s, "<<double(n)/seconds<<" camera groups/s including export.\n";
}
} // namespace vio
