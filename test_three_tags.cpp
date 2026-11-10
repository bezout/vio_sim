#include <viosim/simulation.hpp>
#include <iostream>
#include <set>
#include <stdexcept>

int main(int argc,char** argv) {
    try {
        if(argc!=2) throw std::runtime_error("Expected scenario YAML");
        vio::Config c;vio::load_config(c,argv[1]);vio::validate_config(c);
        const auto scene=vio::make_scene(c.scene);const vio::Rig rig(c);const vio::Camera camera(c,false);
        const auto stats=vio::preflight(c,scene,rig);
        std::vector<int> visits;int last=0;size_t stereo_frames=0,lateral_frames=0;size_t paired_visits[2]={0,0};
        for(double t=0;t<=c.duration;t+=.05) {
            const auto s=vio::state_at(t,c,scene.anchor);std::set<int> visible;
            for(int id=1;id<=4;++id) {
                int cameras=0;
                for(size_t j=0;j<rig.size();++j) {
                    const auto pose=rig.camera_pose(s.p,s.R,j);bool seen=false;
                    for(double dx:{-.4,0.,.4}) for(double dz:{-.4,0.,.4}) {
                        const vio::Vec3 p{(id==4?1.2:-4.5+4.5*(id-1))+dx,7,1.5+dz};
                        const auto ray=p-pose.p;const auto local=pose.R.transpose()*ray;
                        if(local.z<=0) continue;
                        const auto uv=camera.project(local);
                        if(uv[0]<0||uv[0]>=c.width||uv[1]<0||uv[1]>=c.height) continue;
                        const auto hit=scene.trace(pose.p,vio::normalized(ray));
                        if(hit.object==0&&hit.face==3&&std::abs(hit.distance-vio::norm(ray))<1e-6) seen=true;
                    }
                    if(seen) ++cameras;
                }
                if(cameras) visible.insert(id);
                if(cameras>=2) ++stereo_frames;
            }
            if(visible.size()>1 && visible!=std::set<int>{2,4}) throw std::runtime_error("Tags from different rooms visible at t="+std::to_string(t));
            if(visible==std::set<int>{2,4}) ++paired_visits[t<100?0:1];
            const int room=visible.empty()?0:(*visible.begin()==4?2:*visible.begin());
            if(room&&room!=last) { last=room;visits.push_back(last);std::cout<<"visit "<<last<<" at "<<t<<" s\n"; }
            const double dt=1e-5;const auto a=vio::state_at(t-dt,c,scene.anchor),b=vio::state_at(t+dt,c,scene.anchor);
            if(vio::norm((b.p-a.p)/(2*dt)-s.v)>1e-6 || vio::norm((b.v-a.v)/(2*dt)-s.a)>1e-5)
                throw std::runtime_error("Translation derivatives inconsistent");
            const auto d=a.R.transpose()*b.R;
            const vio::Vec3 w{d(2,1)-d(1,2),d(0,2)-d(2,0),d(1,0)-d(0,1)};
            if(vio::norm(w/(4*dt)-s.omega)>1e-5) throw std::runtime_error("IMU angular velocity inconsistent");
            if(c.trajectory=="three_tag_mapping" && s.p.y>5 && std::abs(s.v.x)>1e-6) {
                ++lateral_frames;
                if(vio::dot(s.R*rig.BC[0].R*vio::Vec3{0,0,1},vio::Vec3{0,1,0})<.999)
                    throw std::runtime_error("Lateral scan does not face the tag wall");
            }
            if(c.trajectory!="three_tag_mapping" && vio::norm(s.v)>1e-6 && vio::dot(vio::normalized(s.v),s.R*rig.BC[0].R*vio::Vec3{0,0,1})<.999)
                throw std::runtime_error("Camera does not face travel direction");
        }
        if(visits!=std::vector<int>{1,2,3,1,2,3}||stereo_frames==0||paired_visits[0]==0||paired_visits[1]==0) throw std::runtime_error("Wrong visit sequence");
        if(c.trajectory=="three_tag_mapping" && lateral_frames==0) throw std::runtime_error("Missing lateral tag scans");
        std::cout<<"Collision preflight, cross-room occlusion, simultaneous IDs 2+4 on both tours, stereo visits and IMU derivatives passed; distance="<<stats.distance<<" m, lateral_frames="<<lateral_frames<<"\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
