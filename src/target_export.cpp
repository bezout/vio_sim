#include "flat_yaml.hpp"
#include "target_export.hpp"

namespace vio::dataset {
AprilGridExport::AprilGridExport(const Config& c,const Scene& scene) {
    if(!c.export_targets) return;
    const auto path=fs::path(c.assets)/c.scene/"aprilgrid.yaml";
    Vec3 origin{},right{},down{};
    bool has_origin=false;
    flat_yaml::read(path,[&](const std::string& key,const std::string& value) {
        if(key=="family") family=value;
        else if(key=="rows") rows=flat_yaml::integer(value);
        else if(key=="cols") cols=flat_yaml::integer(value);
        else if(key=="first_id") first_id=flat_yaml::integer(value);
        else if(key=="tag_size_m") side=flat_yaml::number(value);
        else if(key=="gap_m") gap=flat_yaml::number(value);
        else if(key=="origin" || key=="right" || key=="down") {
            if(key=="origin") has_origin=true;
            const auto v=flat_yaml::array_value<3>(value,key);
            (key=="origin"?origin:key=="right"?right:down)=Vec3{v[0],v[1],v[2]};
        } else throw std::invalid_argument("Unknown target field: "+key);
    });
    if(!scene.mesh || !has_origin || family.empty() || rows<=0 || cols<=0 || first_id<0 ||
       int64_t(rows)*cols>std::numeric_limits<int>::max()/4 ||
       int64_t(first_id)+int64_t(rows)*cols-1>std::numeric_limits<int>::max() ||
       side<=0 || gap<0 || std::abs(norm(right)-1)>1e-8 ||
       std::abs(norm(down)-1)>1e-8 || std::abs(dot(right,down))>1e-8)
        throw std::runtime_error("Invalid AprilGrid description: "+path.string());
    normal=cross(down,right);
    for(int r=0;r<rows;++r) for(int col=0;col<cols;++col) {
        // libn indexes the corner lattice from bottom left. Tags start at top left.
        const int base=2*col+(rows-1-r)*4*cols;
        const int indices[]={base,base+1,base+1+2*cols,base+2*cols};
        for(int j=0;j<4;++j) {
            const double x=col*(side+gap)+(j==1 || j==2?side:0);
            const double y=r*(side+gap)+(j<2?side:0);
            const Vec3 point=origin+right*x+down*y;
            const auto hit=scene.mesh->trace(point+normal*.01,-normal);
            if(corners.empty()) surface=1+6*hit.object;
            if(hit.object<1 || 1+6*hit.object!=surface || std::abs(hit.distance-.01)>1e-5)
                throw std::runtime_error("AprilGrid corner does not lie on a common mesh surface");
            corners.push_back({first_id+r*cols+col,j,indices[j],point});
        }
    }
}

AprilGridExport::AprilGridExport(const Simulation& simulation,const fs::path& root)
    :AprilGridExport(simulation.config(),simulation.scene()) {
    if(corners.empty()) return;
    const auto directory=root/"groundtruth";
    fs::create_directories(directory);
    auto json=text(directory/"targets.json");
    const auto precision=json.precision(15);
    json<<"{\"family\":"<<json_string(family)<<",\"rows\":"<<rows<<",\"cols\":"<<cols
        <<",\"tag_size_m\":"<<side<<",\"gap_m\":"<<gap<<",\"surface_id\":"
        <<surface<<",\n\"corners\":[";
    json.precision(precision);
    bool first=true;
    for(const auto& p:corners) {
        json<<(first?"":",")<<"\n{\"tag_id\":"<<p.tag<<",\"corner\":"<<p.corner<<",\"libn_index\":"<<p.index
            <<",\"world_m\":[";
        vec(json,p.world);
        json<<"]}";
        first=false;
    }
    json<<"\n]}\n";
    json.close();
    csv=text(directory/"aprilgrid_corners.csv");
    csv<<"timestamp_ns,camera,tag_id,corner,libn_index,u_px,v_px,range_m,visible,status\n";
}

void AprilGridExport::write(const Simulation& simulation,const CameraGroup& group,size_t k) {
    if(corners.empty()) return;
    const auto& camera=simulation.camera(k);
    const auto& pose=group.poses[k];
    for(const auto& p:corners) {
        const auto delta=p.world-pose.p;
        const auto range=norm(delta);
        const auto uv=camera.project(pose.R.transpose()*delta);
        const char* status=nullptr;
        if(dot(normal,delta)>=0) status="backface";
        else if(!std::isfinite(uv[0]) || !std::isfinite(uv[1])) status="invalid_projection";
        else if(uv[0]<-.5 || uv[0]>=camera.width-.5 || uv[1]<-.5 || uv[1]>=camera.height-.5) status="outside";
        else {
            const auto hit=simulation.scene().mesh->trace(pose.p,delta/range);
            if(1+6*hit.object!=surface || std::abs(hit.distance-range)>1e-4) status="occluded";
        }
        csv<<group.timestamp_ns<<",cam"<<k<<','<<p.tag<<','<<p.corner<<','<<p.index<<','
           <<uv[0]<<','<<uv[1]<<','<<range<<','<<(status?0:1)<<','<<(status?status:"visible")<<'\n';
    }
}
} // namespace vio::dataset
