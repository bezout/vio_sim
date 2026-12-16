#include "viosim/camera.hpp"
#include <stdexcept>
namespace vio {
Camera::Camera(const Config& c,bool precompute):Camera(c,CameraExtrinsic{},precompute) {}
CameraModel::CameraModel(const Config& c,const CameraExtrinsic& calibration)
    :width(c.width),height(c.height),cx((width-1)*.5),cy((height-1)*.5),eu(cx),ev(cy),xi(c.xi),alpha(c.alpha),beta(c.beta),seucm(c.camera_model=="seucm") {
    const double theta=radians(c.fov_deg*.5);
    const double st=std::sin(theta),ct=std::cos(theta);
    fx=fy=cx*(seucm ? alpha*std::sqrt(beta*st*st+ct*ct)+(1-alpha)*ct : ct+xi)/st;
    if(calibration.intrinsics_set) {
        const auto& k=calibration.intrinsics;
        fx=k[0];fy=k[1];cx=k[2];cy=k[3];eu=k[4];ev=k[5];alpha=k[6];beta=k[7];
    }
    kbcm=c.camera_model=="kbcm";
    if(kbcm) {
        for(int i=0;i<4;++i) distortion[i]=calibration.intrinsics[4+i];
        // Invert only the first monotone, forward-facing branch of the KB polynomial.
        kb_theta_max=1.5707963267948966;
        for(int i=1;i<=512;++i) if(kb_radius_derivative(kb_theta_max*i/512)<=0) {
            double lo=kb_theta_max*(i-1)/512,hi=kb_theta_max*i/512;
            for(int n=0;n<48;++n) {double t=(lo+hi)*.5;if(kb_radius_derivative(t)>0) lo=t;else hi=t;}
            kb_theta_max=(lo+hi)*.5;break;
        }
        kb_radius_max=kb_radius(kb_theta_max);
    }
    // Reject configurations whose image corners lie outside the inverse domain.
    if(!kbcm) for(double u:{-.5,double(width)-.5}) for(double v:{-.5,double(height)-.5}) {
        const auto ray=unproject(u,v);
        if(!std::isfinite(ray.z)) throw std::invalid_argument("Camera image exceeds projection domain; reduce FOV or alpha/beta");
    }
}
Camera::Camera(const Config& c,const CameraExtrinsic& calibration,bool precompute)
    :CameraModel(c,calibration),samples(c.samples) {
    if(kbcm) {
        valid.resize(size_t(width)*height);
        for(int y=0;y<height;++y) for(int x=0;x<width;++x) valid[size_t(y)*width+x]=std::hypot((x-cx)/fx,(y-cy)/fy)<=kb_radius_max;
    }
    if(precompute) prepare_rays();
}
double CameraModel::kb_radius(double theta) const {
    const double z=theta*theta;
    return theta*(1+z*(distortion[0]+z*(distortion[1]+z*(distortion[2]+z*distortion[3]))));
}
double CameraModel::kb_radius_derivative(double theta) const {
    const double z=theta*theta;
    return 1+z*(3*distortion[0]+z*(5*distortion[1]+z*(7*distortion[2]+z*9*distortion[3])));
}
void Camera::prepare_rays() {
    if(!rays.empty()) return;
    const int sw=width*samples,sh=height*samples; rays.resize(size_t(sw)*sh);
    const double step=1.0/samples;
    for(int y=0;y<sh;++y) for(int x=0;x<sw;++x) {
        const double u=(x+.5)*step-.5,v=(y+.5)*step-.5;
        const Vec3 d=unproject(u,v);
        Vec3 dx=(unproject(u+.5*step,v)-unproject(u-.5*step,v));
        Vec3 dy=(unproject(u,v+.5*step)-unproject(u,v-.5*step));
        if(kbcm && !std::isfinite(dx.z)) dx={};
        if(kbcm && !std::isfinite(dy.z)) dy={};
        rays[size_t(y)*sw+x]={Float3(d),Float3(dx),Float3(dy)};
    }
}
Vec3 CameraModel::unproject(double u,double v) const {
    if(kbcm) {
        const double x=(u-cx)/fx,y=(v-cy)/fy,r=std::hypot(x,y);
        if(r>kb_radius_max) return {NAN,NAN,NAN};
        if(r<1e-14) return {0,0,1};
        double lo=0,hi=kb_theta_max;
        for(int i=0;i<48;++i) {double t=(lo+hi)*.5;
            const double rd=kb_radius(t);
            if(rd<r) lo=t;else hi=t;
        }
        double t=(lo+hi)*.5,a=std::sin(t)/r;return {x*a,y*a,std::cos(t)};
    }
    const double x=(u-(seucm?eu:cx))/fx,y=(v-(seucm?ev:cy))/fy,r2=x*x+y*y;
    if(seucm) {
        const double z=(1-beta*alpha*alpha*r2)/(alpha*std::sqrt(1-(2*alpha-1)*beta*r2)+1-alpha);
        return normalized({x+(eu-cx)/fx*z,y+(ev-cy)/fy*z,z});
    }
    const double l=(xi+std::sqrt(1+(1-xi*xi)*r2))/(1+r2);
    return normalized({l*x,l*y,l-xi});
}
std::array<double,2> CameraModel::project(Vec3 p) const {
    if(kbcm) {
        if(p.z<=0) return {NAN,NAN};
        const double r=std::hypot(p.x,p.y),t=std::atan2(r,p.z);
        if(t>kb_theta_max) return {NAN,NAN};
        if(r<1e-14) return {cx,cy};
        const double rd=kb_radius(t);
        return {fx*rd*p.x/r+cx,fy*rd*p.y/r+cy};
    }
    if(seucm) {
        p.x-=(eu-cx)/fx*p.z;
        p.y-=(ev-cy)/fy*p.z;
        const double d=std::sqrt(beta*(p.x*p.x+p.y*p.y)+p.z*p.z);
        const double w=alpha>.5 ? (1-alpha)/alpha : alpha/(1-alpha);
        if(p.z<=-w*d) return {NAN,NAN};
    }
    const double denominator=seucm ? (1-alpha)*p.z+alpha*std::sqrt(beta*(p.x*p.x+p.y*p.y)+p.z*p.z) : p.z+xi*norm(p);
    if(denominator<=0) return {NAN,NAN};
    return {fx*p.x/denominator+(seucm?eu:cx),fy*p.y/denominator+(seucm?ev:cy)};
}
CameraModel reported_camera(const Config& c,CameraModel camera) {
    camera.fx*=c.reported_focal_scale;
    camera.fy*=c.reported_focal_scale;
    camera.cx+=c.reported_u0_offset;
    camera.cy+=c.reported_v0_offset;
    return camera;
}
Pose reported_extrinsic(const Config& c,size_t index,Pose pose) {
    pose.p=pose.p*c.reported_baseline_scale;
    if(index==1) pose.R=pose.R*ry(radians(c.reported_right_yaw_deg));
    return pose;
}
Rig::Rig(const Config& c) {
    if(c.camera_count>0) {
        BC.reserve(size_t(c.camera_count));
        for(const auto& camera:c.camera_extrinsics) {
            Mat3 R; R.a=camera.rotation;
            BC.push_back({{camera.translation[0],camera.translation[1],camera.translation[2]},R});
        }
        return;
    }
    const Mat3 R=imu_basis_rotation(c).transpose()*Mat3{{1,0,0,0,0,1,0,-1,0}};
    BC={{{-c.baseline*.5,0,0},R},{{c.baseline*.5,0,0},R*ry(radians(c.right_yaw_deg))*rz(radians(c.right_roll_deg))}};
}
} // namespace vio
