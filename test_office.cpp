#include "viosim/simulation.hpp"
#include "viosim/dataset.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace vio;
namespace fs=std::filesystem;
static void check(bool ok,const char* why) {
    if(!ok) throw std::runtime_error(why);
}

static void check_export(Config c,const char* executable) {
    c.duration=.06;c.threads=2;c.depth_every=1;c.export_targets=true;
    c.camera_gain[1]=1.05;
    c.reported_focal_scale=1.02;c.reported_time_offset_ms=1.5;
    c.reported_right_yaw_deg=1;c.reported_baseline_scale=1.1;
    const auto root=fs::temp_directory_path()/("viosim-office-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    check(fs::create_directory(root),"Cannot reserve a fresh test directory");
    c.output=root.string();
    generate(c,executable);
    check(!fs::exists(root/".incomplete"),"Incomplete export");
    const auto read=[&](const char* path) {
        std::ifstream in(root/path);
        check(bool(in),"Missing output file");
        return std::string(std::istreambuf_iterator<char>(in),{});
    };
    Config restored;
    load_config(restored,root/"config_used.yaml");
    validate_config(restored);
    check(dump_config(restored)==read("config_used.yaml"),"Exported configuration does not round trip");
    const auto reported=read("calibration.yaml"),physical=read("calibration_groundtruth.yaml");
    check(reported!=physical && reported.find("time_offset_camera_imu_s: 0.0015")!=std::string::npos,"Wrong advertised timing");
    const auto target=read("groundtruth/targets.json");
    check(target.find("\"family\":\"tagStandard41h12\",\"rows\":7,\"cols\":10")!=std::string::npos &&
          target.find("\"tag_size_m\":0.06,\"gap_m\":0.06,\"surface_id\":61")!=std::string::npos,
          "Unexpected physical AprilGrid configuration");
    const auto csv=read("groundtruth/aprilgrid_corners.csv");
    check(std::count(csv.begin(),csv.end(),'\n')==1+2*2*280,"Wrong target coverage");
    check(csv.find(",cam0,2045,0,240,")!=std::string::npos && csv.find(",cam1,2114,3,38,")!=std::string::npos,
          "libn indexing mismatch");
    check(csv.find(",1,visible")!=std::string::npos,"No visible calibration points");
    check(read("manifest.json").find("assets_fnv1a64")!=std::string::npos,"Empty asset identity");
    for(int k=0;k<2;++k) {
        const auto dir=root/("cam"+std::to_string(k))/"data";
        const auto img=read_png(dir/(std::to_string(c.start_ns)+".png"));
        check(img.width==c.width && img.height==c.height,"Incorrect exported resolution");
    }
    fs::remove_all(root);
}

// Exercise a real RGB conversion at the live resolution. Alternating poses
// exposes stale tiles that a read of the same view twice would hide.
static void check_rgbd_readback(Config c,const char* executable) {
    c.width=640;c.height=400;c.samples=1;c.texture_filter="bilinear";
    c.exposure_ms=0;c.readout_ms=0;c.profile_render=false;
    Simulation sim(c,executable);
    const auto directory=fs::path(c.assets)/c.scene;
    check(sim.prepare_gpu_rgbd(0,directory),"Missing GPU RGBD");
    const auto a=sim.camera_pose_at(6007000000LL,0);
    const auto b=sim.camera_pose_at(12007000000LL,0);
    sim.render_gpu_rgbd(b,true,true);
    const auto reference=sim.render_gpu_rgbd(b,true,true);
    for(int repeat=0;repeat<3;++repeat) {
        const auto other=sim.render_gpu_rgbd(a,true,true);
        check(other.rgb.data!=reference.rgb.data,"Identical RGB at distinct poses");
        const auto image=sim.render_gpu_rgbd(b,true,true);
        check(image.rgb.data==reference.rgb.data && image.depth==reference.depth,
              "RGB-D readback depends on the preceding frame");
    }
}

static void compare(const CameraGroup& a,const CameraGroup& b) {
    for(size_t k=0;k<a.images.size();++k) {
        const auto& g=a.geometry.at(k);
        const auto& ref=b.geometry.at(k);
        const auto count=g.range.size();
        double error=0;
        size_t ids=0,ranges=0;
        for(size_t i=0;i<count;++i) {
            error+=std::abs(int(a.images[k].data[i])-int(b.images.at(k).data[i]));
            ids+=g.surface_id.data[i]!=ref.surface_id.data.at(i);
            ranges+=std::abs(g.range[i]-ref.range.at(i))>.0001;
        }
        std::cout<<"cam"<<k<<" MAE="<<error/count<<" different IDs="<<ids<<" range errors >0.1mm="<<ranges<<"/"<<count<<"\n";
        // Float and double may hit different triangles at occlusion boundaries.
        check(error/count<.6 && ids*1000<count && ranges*1000<count,"Renderer mismatch");
    }
}

int main(int argc,char** argv) try {
    check(argc==3 || argc==4,"Expected office YAML, texture directory and optional gpu");
    Config c;load_config(c,argv[1]);c.assets=argv[2];
    c.renderer=argc==4?"gpu":"cpu";c.width=192;c.height=120;c.preview_count=0;
    check_export(c,argv[0]);
    c.texture_filter="mipmap";
    for(int samples:{1,2}) {
        c.samples=samples;
        if(samples==2) {
            c.exposure_ms=6;c.readout_ms=9;c.exposure_samples=3;
            c.camera_gain[1]=1.06;c.shot_noise=.15;c.vignette=.4;c.response_gamma=1.2;
        }
        Simulation sim(c,argv[0]);
        const auto input=sim.prepare_camera_group(180);
        auto a=sim.render_camera_group(input,true);
        const auto repeat=sim.render_camera_group(a);
        check(repeat.images.size()==2 && repeat.geometry.empty(),"Previous outputs were retained");
        if(argc==3)
            check(&sim.geometry_renderer(0)==&sim.geometry_renderer(1),"Shared optics duplicated center rays");
        check(a.images.size()==2 && a.geometry.size()==2,"Missing stereo output");
        for(size_t k=0;k<2;++k) {
            check(a.images[k].data==repeat.images[k].data,"Geometry toggle changed pixels");
            check(a.geometry[k].surface_id.png_bit_depth==16,"Mesh IDs truncated");
            check(norm(sim.camera(k).unproject(sim.camera(k).cx,sim.camera(k).cy)-Vec3{0,0,1})<1e-8,"Optical center mismatch");
        }
        check(std::abs(norm(a.poses[0].p-a.poses[1].p)-.08)<1e-9,"Wrong physical baseline");
        auto front=sim.prepare_camera_group(181,{0});
        front.poses[0]={{-2.72,3.43,1.25},Mat3{{0,0,-1,1,0,0,0,-1,0}}};
        const auto image=sim.render_camera_group(front,true);
        const size_t middle=(c.height/2)*c.width+c.width/2;
        const auto& geom=image.geometry.front();
        check(geom.surface_id.data[middle]==61 && std::abs(geom.range[middle]-.8)<.001,"AprilGrid plane or ID changed");
        if(samples==1) {
            Config linear=c;
            linear.texture_filter="bilinear";
            Simulation other(linear,argv[0]);
            check(other.render_camera_group(input).images[0].data!=a.images[0].data,"Mesh mipmaps were ignored");
        }
        if(argc==4) {
            Config reference=c;reference.renderer="cpu";
            Simulation cpu(reference,argv[0]);
            compare(a,cpu.render_camera_group(input,true));
            check(sim.prepare_gpu_rgbd(0,fs::path(c.assets)/c.scene),"Missing GPU RGBD");
            const auto rgbd=sim.render_gpu_rgbd(front.poses[0],true,true);
            check(std::abs(rgbd.depth[middle]-.8)<.00001,"Wrong optical-axis depth");
            if(samples==1) {
                GeometryRenderer geometry(cpu.camera());
                const auto colors=cpu.scene().mesh->load_colors(fs::path(c.assets)/c.scene);
                const auto rgb_cpu=geometry.render_rgbd(cpu.scene(),front.poses[0],reference,colors,true);
                double error=0;
                for(size_t i=0;i<rgb_cpu.rgb.data.size();++i) for(int channel=0;channel<3;++channel)
                    error+=std::abs(int(rgb_cpu.rgb.data[i][channel])-int(rgbd.rgb.data.at(i)[channel]));
                error/=3*rgb_cpu.rgb.data.size();
                std::cout<<"RGB MAE="<<error<<'\n';
                check(error<2,"RGB texture filtering mismatch");
            }
            const auto again=sim.render_camera_group(input,true);
            check(again.images[0].data==a.images[0].data && again.geometry[1].range==a.geometry[1].range,
                  "RGBD changed stereo bindings");
        }
    }
    if(argc==4) {
        check_rgbd_readback(c,argv[0]);
        c.camera_model="kbcm";c.camera_count=2;c.samples=1;
        c.exposure_ms=0;c.readout_ms=0;
        c.camera_extrinsics.resize(2);
        for(int i=0;i<2;++i) {
            auto& e=c.camera_extrinsics[i];
            e.translation[0]=i?.04:-.04;
            e.rotation_set=e.translation_set=e.intrinsics_set=true;
            e.intrinsics={62.+i,62.,95.5,59.5,.005,-.001,.0001,0};
        }
        Simulation gpu(c,argv[0]);
        c.renderer="cpu";
        Simulation cpu(c,argv[0]);
        auto input=gpu.prepare_camera_group(180,{1,0});
        const auto kb=gpu.render_camera_group(input,true);
        compare(kb,cpu.render_camera_group(input,true));
        check(kb.images[0].data[0]==0 && kb.geometry[0].range[0]==0 &&
              kb.geometry[0].surface_id.data[0]==0,"Invalid KBCM ray leaked data");
    }
    return 0;
} catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
