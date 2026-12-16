#include "viosim/gpu_renderer.hpp"
#include "viosim/xvisio_office.hpp"
#include "postprocess_shader.hpp"
#include "mesh_shader.hpp"
#include "viosim/mesh_scene.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <stdexcept>
#include <utility>
#include <chrono>
#include <sstream>
#include <iomanip>

#ifdef VIOSIM_HAVE_EGL_OPENGL
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/glcorearb.h>
#endif

namespace vio {

#ifdef VIOSIM_HAVE_EGL_OPENGL
namespace {

const char* compute_preamble=R"GLSL(#version 430
layout(local_size_x=8,local_size_y=8,local_size_z=1) in;
layout(r32f,binding=0) uniform writeonly image2DArray output_image;
layout(binding=0) uniform sampler2DArray textures_image;
#ifndef TRIANGLE_MESH
layout(std430,binding=6) readonly buffer BoxBuffer { vec4 boxes[]; };
layout(std430,binding=7) readonly buffer MaterialBuffer { vec4 materials[]; };
#endif
// Separate buffers keep each camera below GL_MAX_SHADER_STORAGE_BLOCK_SIZE.
// Six ray buffers plus scene data use the eight guaranteed compute SSBO slots.
layout(std430,binding=0) buffer RayBuffer0 { vec4 cached_rays0[]; };
layout(std430,binding=1) buffer RayBuffer1 { vec4 cached_rays1[]; };
layout(std430,binding=2) buffer RayBuffer2 { vec4 cached_rays2[]; };
layout(std430,binding=3) buffer RayBuffer3 { vec4 cached_rays3[]; };
layout(std430,binding=4) buffer RayBuffer4 { vec4 cached_rays4[]; };
layout(std430,binding=5) buffer RayBuffer5 { vec4 cached_rays5[]; };
// 0: reference calculation, 1: initialize table, 2: render using table.
uniform int ray_mode;

uniform int camera_seucm[6],camera_indices[6];
uniform float camera_alpha[6],camera_beta[6];
uniform int office_room_light,office_first_window;
uniform int image_width,image_height,sample_count,camera_count,box_count,boxes_per_group,decal_count;
uniform int texture_filter,distance_shading,lab_scene,lab_reflections,upright_box_photos;
uniform float camera_fx[6],camera_fy[6],camera_cx[6],camera_cy[6],camera_eu[6],camera_ev[6],camera_xi[6],lab_vignette;
uniform vec3 room_lo,room_hi;
uniform vec3 pose_p[6],pose_r0[6],pose_r1[6],pose_r2[6];

vec3 rotate_camera(int camera,vec3 v) {
    return vec3(dot(pose_r0[camera],v),dot(pose_r1[camera],v),dot(pose_r2[camera],v));
}

vec3 camera_ray(int k,float u,float v) {
    bool seucm=camera_seucm[k]!=0;
    float x=(u-(seucm?camera_eu[k]:camera_cx[k]))/camera_fx[k];
    float y=(v-(seucm?camera_ev[k]:camera_cy[k]))/camera_fy[k],r2=x*x+y*y;
    if(seucm) {
        float a=camera_alpha[k],b=camera_beta[k];
        float z=(1.0-b*a*a*r2)/(a*sqrt(1.0-(2.0*a-1.0)*b*r2)+1.0-a);
        return normalize(vec3(x+(camera_eu[k]-camera_cx[k])/camera_fx[k]*z,
                              y+(camera_ev[k]-camera_cy[k])/camera_fy[k]*z,z));
    }
    float xi=camera_xi[k],l=(xi+sqrt(1.0+(1.0-xi*xi)*r2))/(1.0+r2);
    return normalize(vec3(l*x,l*y,l-xi));
}
vec3 cached_ray(int k,int index) {
    if(k==0) return cached_rays0[index].xyz;
    if(k==1) return cached_rays1[index].xyz;
    if(k==2) return cached_rays2[index].xyz;
    if(k==3) return cached_rays3[index].xyz;
    if(k==4) return cached_rays4[index].xyz;
    return cached_rays5[index].xyz;
}
void store_ray(int k,int index,vec3 ray) {
    if(k==0) cached_rays0[index]=vec4(ray,0);
    else if(k==1) cached_rays1[index]=vec4(ray,0);
    else if(k==2) cached_rays2[index]=vec4(ray,0);
    else if(k==3) cached_rays3[index]=vec4(ray,0);
    else if(k==4) cached_rays4[index]=vec4(ray,0);
    else cached_rays5[index]=vec4(ray,0);
}

#ifndef TRIANGLE_MESH
bool intersect_box(vec3 lo,vec3 hi,vec3 origin,vec3 ray,
                   out float near_t,out float far_t,out int near_face,out int far_face) {
    near_t=-1e30; far_t=1e30; near_face=-1; far_face=-1;
    for(int axis=0;axis<3;++axis) {
        if(abs(ray[axis])<1e-14) {
            if(origin[axis]<lo[axis] || origin[axis]>hi[axis]) return false;
            continue;
        }
        float t0=(lo[axis]-origin[axis])/ray[axis];
        float t1=(hi[axis]-origin[axis])/ray[axis];
        int f0=2*axis,f1=2*axis+1;
        if(t0>t1) { float t=t0;t0=t1;t1=t; int f=f0;f0=f1;f1=f; }
        if(t0>near_t) { near_t=t0;near_face=f0; }
        if(t1<far_t) { far_t=t1;far_face=f1; }
        if(near_t>far_t) return false;
    }
    return far_t>1e-7;
}

vec2 surface_uv(vec3 point,int face) {
    int axis=face/2;
    if(axis==0) return point.yz;
    if(axis==1) return point.xz;
    return point.xy;
}

// Shape codes are the values of BoxShape in scene.hpp.
const int cuboid=0,ellipsoid=1,elliptic_cylinder=2,capsule=3,box_stride=6;
bool radial_interval(vec3 offset,vec3 direction,float radius2,out vec2 interval) {
    float speed2=dot(direction,direction);
    if(speed2==0.0) return false;
    float middle=-dot(offset,direction)/speed2;
    vec3 closest=offset+direction*middle;
    float chord2=radius2-dot(closest,closest);
    if(chord2 < -1e-6*radius2) return false;
    float half_chord=sqrt(max(0.0,chord2)/speed2);
    interval=vec2(middle-half_chord,middle+half_chord);
    return true;
}

bool intersect_capsule(int base,vec3 origin,vec3 ray,out float near_t,out float far_t) {
    vec3 start=boxes[base+4].xyz,end=boxes[base+5].xyz;
    float radius=boxes[base+4].w;
    float radius2=radius*radius;
    near_t=1e30;far_t=-1e30;
    vec2 interval;
    for(int cap=0;cap<2;++cap) {
        if(radial_interval(origin-(cap==0?start:end),ray,radius2,interval)) {
            near_t=min(near_t,interval.x);
            far_t=max(far_t,interval.y);
        }
    }
    vec3 segment=end-start,offset=origin-start;
    float length2=dot(segment,segment);
    if(length2>0.0) {
        float axial=dot(offset,segment)/length2,rate=dot(ray,segment)/length2;
        if(radial_interval(offset-segment*axial,ray-segment*rate,radius2,interval)) {
            for(int i=0;i<2;++i) {
                float t=interval[i],position=axial+t*rate;
                if(position>=0.0 && position<=1.0) {
                    near_t=min(near_t,t);
                    far_t=max(far_t,t);
                }
            }
        }
    }
    return far_t>1e-7;
}
bool intersect_object(int object,vec3 origin,vec3 ray,out float near_t,out float far_t,out int nf,out int ff) {
    int base=box_stride*object;
    vec3 lo=boxes[base].xyz,hi=boxes[base+1].xyz;
    if(!intersect_box(lo,hi,origin,ray,near_t,far_t,nf,ff)) return false;
    int shape=int(boxes[base].w);
    if(shape==cuboid) return true;
    if(shape==capsule) {
        nf=-1;ff=-1;
        return intersect_capsule(base,origin,ray,near_t,far_t);
    }
    vec3 radius=.5*(hi-lo);
    vec3 p=(origin-.5*(lo+hi))/radius,d=ray/radius;
    if(shape==elliptic_cylinder) { p.z=0.0; d.z=0.0; }
    if(dot(d,d)==0.0) return dot(p,p)<=1.0;
    vec2 interval;
    if(!radial_interval(p,d,1.0,interval)) return false;
    float enter=interval.x,exit_t=interval.y;
    if(shape==ellipsoid || enter>near_t) { near_t=enter; nf=-1; }
    else if(nf<4) nf=-1;
    if(shape==ellipsoid || exit_t<far_t) { far_t=exit_t; ff=-1; }
    else if(ff<4) ff=-1;
    return near_t<=far_t && far_t>1e-7;
}

vec3 surface_normal(int object_index,int face,vec3 point) {
    if(object_index>0) {
        int base=box_stride*(object_index-1);
        int shape=int(boxes[base].w);
        if(shape==capsule) {
            vec3 segment=boxes[base+5].xyz-boxes[base+4].xyz,offset=point-boxes[base+4].xyz;
            float length2=dot(segment,segment);
            float position=length2>0.0 ? clamp(dot(offset,segment)/length2,0.0,1.0) : 0.0;
            return normalize(offset-segment*position);
        }
        if(shape==ellipsoid || (shape==elliptic_cylinder && face<4)) {
            vec3 lo=boxes[base].xyz,hi=boxes[base+1].xyz,radius=.5*(hi-lo);
            vec3 n=(point-.5*(lo+hi))/(radius*radius);
            if(shape==elliptic_cylinder) n.z=0.0;
            return normalize(n);
        }
    }
    vec3 n=vec3(0);
    n[face/2]=face%2!=0 ? 1.0 : -1.0;
    return object_index==0 ? -n : n;
}

#endif

float texture_value(int texture_index,vec2 uv,float lod,bool repeat_texture) {
    ivec2 dimensions=textureSize(textures_image,0).xy;
    if(texture_filter==0) {
        vec2 p=repeat_texture?fract(uv):clamp(uv,0.0,1.0);
        ivec2 pixel=ivec2(clamp(p,0.0,1.0)*vec2(dimensions-1));
        return texelFetch(textures_image,ivec3(pixel,texture_index),0).r;
    }
    vec2 p=repeat_texture?fract(uv):clamp(uv,0.5/vec2(dimensions),1.0-0.5/vec2(dimensions));
    return textureLod(textures_image,vec3(p,float(texture_index)),lod).r;
}

)GLSL";

const char* compute_body=R"GLSL(
#ifndef TRIANGLE_MESH
float office_radiance(int object_index,int face,vec3 point,float albedo,int texture_index) {
    if(object_index==0) {
        if(texture_index==office_first_window || texture_index==office_first_window+1 ||
           (face==5 && texture_index<0 && albedo>245.0)) return albedo;
        vec3 unit=(point-room_lo)/(room_hi-room_lo);
        vec2 face_uv=face<2?unit.yz:(face<4?unit.xz:unit.yx);
        vec2 atlas_uv=(vec2(face%2,face/2)+.01+.98*face_uv)/vec2(2.0,3.0);
        return albedo*textureLod(textures_image,vec3(atlas_uv,float(office_room_light)),0.0).r/220.0;
    }
    vec3 n=surface_normal(object_index,face,point);
    float d0=point.y-room_lo.y,d1=room_hi.y-point.y;
    float front=1.0/(1.0+.10*d0*d0),rear=1.0/(1.0+.10*d1*d1);
    float gain=.91+.145*n.z-.033*n.x+.032*(front+rear)
               +.11*(max(-n.y,0.0)*front+max(n.y,0.0)*rear)-.035/(1.0+6.0*(point.z-room_lo.z));
    return albedo*gain;
}

float lab_radiance(int object_index,int face,vec3 point,vec3 eye,float albedo) {
    if(object_index==0 && face==5) return albedo>240.0?albedo:albedo*.63;
    if(object_index==0 && face==3 && point.x>-1.73 && point.x<-.61 && point.z<2.52) return albedo;
    float gain=.82;
    if(object_index==0 && face==4) gain=.95;
    else if(face==5) gain=1.06;
    else if(face==2) gain=.84;
    else if(face==0 || face==1) gain=.75;
    gain*=.87+.13*clamp(point.y/8.8,0.0,1.0);
    float value=albedo*gain;
    if(lab_reflections!=0 && object_index==0 && face==4 && eye.z>.05) {
        const vec4 lights[5]=vec4[5](vec4(-1.3,2.0,.65,.105),vec4(1.3,2.5,.65,.105),
            vec4(-1.25,4.65,.65,.105),vec4(1.25,5.35,.65,.105),vec4(0.0,7.0,.65,.105));
        float qx=point.x+(point.x-eye.x)*3.15/eye.z;
        float qy=point.y+(point.y-eye.y)*3.15/eye.z;
        for(int i=0;i<5;++i) {
            float dx=max(0.0,abs(qx-lights[i].x)-lights[i].z);
            float dy=max(0.0,abs(qy-lights[i].y)-lights[i].w);
            float exponent=(dx*dx+dy*dy)/(.34*.34);
            if(exponent<18.0) value+=76.0*exp(-.5*exponent);
        }
    }
    return value;
}

#endif

void main() {
    ivec3 output_pixel=ivec3(gl_GlobalInvocationID);
    if(output_pixel.x>=image_width || output_pixel.y>=image_height || output_pixel.z>=camera_count) return;
    int camera=output_pixel.z;
    int calibration=camera_indices[camera];
    float total=0.0;
    for(int sy=0;sy<sample_count;++sy) for(int sx=0;sx<sample_count;++sx) {
        float step_size=1.0/float(sample_count);
        float u=(float(output_pixel.x*sample_count+sx)+0.5)*step_size-0.5;
        float v=(float(output_pixel.y*sample_count+sy)+0.5)*step_size-0.5;
#ifdef TRIANGLE_MESH
        int stride=1;
#else
        int stride=texture_filter==2?3:1;
#endif
        int ray_index=((output_pixel.y*sample_count+sy)*(image_width*sample_count)+output_pixel.x*sample_count+sx)*stride;
        vec3 local_ray,local_dx=vec3(0),local_dy=vec3(0);
        if(ray_mode==2) {
            local_ray=cached_ray(calibration,ray_index);
        } else {
            local_ray=camera_ray(calibration,u,v);
        }
        if(ray_mode==1) {
            store_ray(calibration,ray_index,local_ray);
#ifndef TRIANGLE_MESH
            if(texture_filter==2) {
                store_ray(calibration,ray_index+1,camera_ray(calibration,u+0.5*step_size,v)-camera_ray(calibration,u-0.5*step_size,v));
                store_ray(calibration,ray_index+2,camera_ray(calibration,u,v+0.5*step_size)-camera_ray(calibration,u,v-0.5*step_size));
            }
#endif
            continue;
        }
        vec3 ray=rotate_camera(camera,local_ray),origin=pose_p[camera];
#ifdef TRIANGLE_MESH
        total+=mesh_radiance(origin,ray);
#else
        float best=1e30,near_t,far_t; int object_index=-1,face=-1,near_face,far_face;
        if(intersect_box(room_lo,room_hi,origin,ray,near_t,far_t,near_face,far_face)) {
            best=far_t; object_index=0; face=far_face;
        }
        int group_size=boxes_per_group==0 ? max(box_count,1) : boxes_per_group;
        for(int first=0,group=0;first<box_count;first+=group_size,++group) {
            if(boxes_per_group!=0) {
                int base=box_stride*box_count+2*group;
                if(!intersect_box(boxes[base].xyz,boxes[base+1].xyz,origin,ray,near_t,far_t,near_face,far_face))
                    continue;
            }
            int last=min(first+group_size,box_count);
            for(int object=first;object<last;++object) {
                if(intersect_object(object,origin,ray,near_t,far_t,near_face,far_face)) {
                    bool outside=near_t>1e-7; float hit_t=outside?near_t:far_t;
                    if(hit_t<best) { best=hit_t;object_index=object+1;face=outside?near_face:far_face; }
                }
            }
        }
        if(object_index<0) continue;
        vec3 point=origin+ray*best;
        if(face<0) {
            vec3 n=surface_normal(object_index,face,point);
            int axis=abs(n.y)>abs(n.x)?1:0;
            if(abs(n.z)>abs(n[axis])) axis=2;
            face=2*axis+(n[axis]>0.0?1:0);
        }
        vec2 uv=surface_uv(point,face);
        float value=160.0,us=1.0,vs=1.0,uo=0.0,vo=0.0;
        int texture_index=-1; bool repeat_texture=true;
        if(object_index==0) {
            vec4 p0=materials[3*face],p1=materials[3*face+1];
            value=p0.x;us=p0.y;vs=p0.z;uo=p0.w;vo=p1.x;
            texture_index=int(p1.y);repeat_texture=p1.z>0.5;
            for(int decal_index=0;decal_index<decal_count;++decal_index) {
                int material_index=6+decal_index;
                vec4 d0=materials[3*material_index],d1=materials[3*material_index+1],bounds=materials[3*material_index+2];
                if(int(d1.w)==face && uv.x>=bounds.x && uv.x<=bounds.y && uv.y>=bounds.z && uv.y<=bounds.w) {
                    value=d0.x;us=d0.y;vs=d0.z;uo=d0.w;vo=d1.x;
                    texture_index=int(d1.y);repeat_texture=d1.z>0.5;
                }
            }
        } else {
            int box_index=box_stride*(object_index-1);
            vec3 lo=boxes[box_index].xyz,hi=boxes[box_index+1].xyz;
            int axis=face/2,a=axis==0?1:0,b=axis==2?1:2;
            us=1.0/(hi[a]-lo[a]);vs=1.0/(hi[b]-lo[b]);uo=-lo[a]*us;vo=-lo[b]*vs;
            if(upright_box_photos!=0 && face<4) {
                vs=-vs;vo=1.0-vo;
                if(face==0 || face==3) { us=-us;uo=1.0-uo; }
            }
            float override_texture=boxes[box_index+2+face/4][face%4];
            texture_index=int(override_texture>=0.0?override_texture:boxes[box_index+1].w);repeat_texture=false;
        }
        if(texture_index>=0) {
            float lod=0.0;
            if(texture_filter==2) {
                int normal_axis=face/2;
                if(abs(ray[normal_axis])>1e-10) {
                    if(ray_mode==2) {
                        local_dx=cached_ray(calibration,ray_index+1);
                        local_dy=cached_ray(calibration,ray_index+2);
                    } else {
                        local_dx=camera_ray(calibration,u+0.5*step_size,v)-camera_ray(calibration,u-0.5*step_size,v);
                        local_dy=camera_ray(calibration,u,v+0.5*step_size)-camera_ray(calibration,u,v-0.5*step_size);
                    }
                    vec3 ddx=rotate_camera(camera,local_dx);
                    vec3 ddy=rotate_camera(camera,local_dy);
                    vec3 px=(ddx-ray*(ddx[normal_axis]/ray[normal_axis]))*best;
                    vec3 py=(ddy-ray*(ddy[normal_axis]/ray[normal_axis]))*best;
                    int a=normal_axis==0?1:0,b=normal_axis==2?1:2;
                    vec2 texture_size=vec2(textureSize(textures_image,0).xy)*vec2(us,vs);
                    float rho=max(length(vec2(px[a],px[b])*texture_size),length(vec2(py[a],py[b])*texture_size));
                    lod=log2(max(rho,1.0));
                } else lod=float(textureQueryLevels(textures_image)-1);
            }
            value=texture_value(texture_index,uv*vec2(us,vs)+vec2(uo,vo),lod,repeat_texture);
        }
        if(office_room_light>=0) value=office_radiance(object_index,face,point,value,texture_index);
        if(lab_scene!=0) value=lab_radiance(object_index,face,point,origin,value);
        if(distance_shading!=0) value*=clamp(1.0-0.02*best,0.75,1.0);
        total+=value;
#endif
    }
    if(ray_mode==1) return;
    float vignette=1.0;
#ifndef TRIANGLE_MESH
    if(lab_scene!=0 && lab_vignette>0.0) {
        float cx=camera_cx[calibration],cy=camera_cy[calibration];
        float dx=float(output_pixel.x)-cx,dy=float(output_pixel.y)-cy;
        float r2=(dx*dx+dy*dy)/(cx*cx+cy*cy);
        vignette=clamp(1.0-lab_vignette*r2,.05,1.0);
    }
#endif
    imageStore(output_image,output_pixel,vec4(total/float(sample_count*sample_count)*vignette,0,0,1));
}
)GLSL";

template<class T> T gl_function(const char* name) {
    auto function=reinterpret_cast<T>(eglGetProcAddress(name));
    if(!function) throw std::runtime_error(std::string("Missing OpenGL function ")+name);
    return function;
}

bool software_renderer(std::string name) {
    std::transform(name.begin(),name.end(),name.begin(),[](unsigned char c){ return char(std::tolower(c)); });
    return name.find("llvmpipe")!=std::string::npos || name.find("softpipe")!=std::string::npos
        || name.find("software")!=std::string::npos;
}

void append_material(std::vector<float>& data,const Material& material,int face,
                     double u0=0,double u1=0,double v0=0,double v1=0) {
    const float values[]={float(material.value),float(material.us),float(material.vs),float(material.uo),
                          float(material.vo),float(material.texture),material.repeat?1.f:0.f,float(face),
                          float(u0),float(u1),float(v0),float(v1)};
    data.insert(data.end(),std::begin(values),std::end(values));
}

Image8 finish_image(std::vector<float> values,const Config& config,uint64_t seed) {
    gaussian_blur(values,config.width,config.height,std::hypot(config.sensor_blur,config.extra_blur));
    Noise noise(seed); Image8 image{config.width,config.height,std::vector<uint8_t>(values.size())};
    for(size_t i=0;i<values.size();++i) {
        double value=std::clamp((values[i]-127.5)*config.contrast+127.5,0.0,255.0)*config.brightness;
        if(config.image_noise>0) value+=config.image_noise*noise.normal();
        image.data[i]=uint8_t(std::clamp(std::round(value),0.0,255.0));
    }
    return image;
}

class CurrentGpuContext {
public:
    CurrentGpuContext(EGLDisplay display,EGLSurface surface,EGLContext context):display_(display) {
        if(!eglMakeCurrent(display,surface,surface,context))
            throw std::runtime_error("Cannot activate VioSim GPU context");
    }
    ~CurrentGpuContext() { eglMakeCurrent(display_,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT); }

    CurrentGpuContext(const CurrentGpuContext&)=delete;
    CurrentGpuContext& operator=(const CurrentGpuContext&)=delete;

private:
    EGLDisplay display_;
};

} // namespace

struct GpuRenderer::Impl {
    EGLDisplay display=EGL_NO_DISPLAY; EGLContext context=EGL_NO_CONTEXT; EGLSurface surface=EGL_NO_SURFACE;
    GLuint program=0,texture_array=0,output_texture=0;
    GLuint rgbd_program=0,rgbd_center_rays=0,rgbd_colors=0,rgbd_atlas=0,rgbd_rgb=0,rgbd_depth=0;
    GLuint rgbd_ray_buffer=0;
    GLint rgbd_with_rgb=-1,rgbd_with_depth=-1;
    std::array<GLint,4> rgbd_pose{};
    std::array<int,3> mesh_offsets{};
    // The box shader stores geometry and materials. The mesh shader stores
    // BVH nodes and triangle data in the same two binding slots.
    std::array<GLuint,2> scene_buffers{};
    GLuint post_program=0,blur_texture=0,byte_texture=0,kernel_buffer=0;
    GLint post_pass=-1,post_seeds=-1;
    Config config; std::string name; int boxes_count=0,boxes_per_group=0,decals_count=0,output_layers=2;
    GLint camera_count_location=-1,pose_p_location=-1,pose_r0_location=-1,pose_r1_location=-1,pose_r2_location=-1;
    std::array<GLint,6> camera_indices_location{};
    size_t calibration_count=1;
    mutable std::mutex mutex;
    using Clock=std::chrono::steady_clock;
    mutable std::mutex profile_mutex;
    uint64_t profile_count=0;
    // Measure GPU completion and readback separately when profiling is enabled.
    std::array<double,6> profile_sum{},profile_max{};
    enum GpuStage { FisheyeRender, FisheyePostprocess, RgbRender, TofRender, RgbTofRender, GpuStageCount };
    struct StageTiming {
        uint64_t count=0;
        double sum=0, maximum=0;
    };
    std::array<StageTiming,GpuStageCount> gpu_timings{};
    std::array<GLuint,6> ray_buffers{};
    size_t ray_bytes=0;
    const bool mesh_scene;
    double ray_init_ms=0;
    static double ms(Clock::time_point a,Clock::time_point b) {
        return std::chrono::duration<double,std::milli>(b-a).count();
    }
    std::string profile() const {
        if(!config.profile_render) return {};
        std::lock_guard<std::mutex> lock(profile_mutex);
        std::ostringstream out;out<<std::fixed<<std::setprecision(3);
        out<<" GPU profile groups="<<profile_count<<" ray_cache_MiB="<<double(ray_bytes)/(1024*1024)
           <<" postprocess="<<(config.gpu_postprocess?"gpu":"cpu")
           <<" ray_init_host_ms="<<ray_init_ms<<" ms(avg/max)";
        const char* names[]={"mutex_wait","submit","gpu_wait_host","readback","post_cpu","total_host"};
        for(size_t i=0;i<profile_sum.size();++i) {
            out<<' '<<names[i]<<'='<<(profile_count?profile_sum[i]/profile_count:0)<<'/'<<profile_max[i];
        }
        const char* gpu_names[]={"fisheye_render","fisheye_postprocess","rgb_render","tof_render","rgb_tof_render"};
        for(size_t i=0;i<gpu_timings.size();++i) {
            const auto& timing=gpu_timings[i];
            if(timing.count)
                out<<" gpu_"<<gpu_names[i]<<"_wait_ms="<<timing.sum/timing.count<<'/'<<timing.maximum
                   <<" ("<<timing.count<<')';
        }
        return out.str();
    }

    PFNGLCREATESHADERPROC CreateShader{}; PFNGLSHADERSOURCEPROC ShaderSource{}; PFNGLCOMPILESHADERPROC CompileShader{};
    PFNGLGETSHADERIVPROC GetShaderiv{}; PFNGLGETSHADERINFOLOGPROC GetShaderInfoLog{}; PFNGLDELETESHADERPROC DeleteShader{};
    PFNGLCREATEPROGRAMPROC CreateProgram{}; PFNGLATTACHSHADERPROC AttachShader{}; PFNGLLINKPROGRAMPROC LinkProgram{};
    PFNGLGETPROGRAMIVPROC GetProgramiv{}; PFNGLGETPROGRAMINFOLOGPROC GetProgramInfoLog{}; PFNGLDELETEPROGRAMPROC DeleteProgram{};
    PFNGLUSEPROGRAMPROC UseProgram{}; PFNGLGETUNIFORMLOCATIONPROC GetUniformLocation{}; PFNGLUNIFORM1IPROC Uniform1i{};
    PFNGLUNIFORM1FPROC Uniform1f{}; PFNGLUNIFORM3FVPROC Uniform3fv{}; PFNGLGENTEXTURESPROC GenTextures{};
    PFNGLBINDTEXTUREPROC BindTexture{}; PFNGLTEXSTORAGE3DPROC TexStorage3D{}; PFNGLTEXSUBIMAGE3DPROC TexSubImage3D{};
    PFNGLTEXPARAMETERIPROC TexParameteri{}; PFNGLDELETETEXTURESPROC DeleteTextures{}; PFNGLACTIVETEXTUREPROC ActiveTexture{};
    PFNGLGENBUFFERSPROC GenBuffers{}; PFNGLBINDBUFFERPROC BindBuffer{}; PFNGLBUFFERDATAPROC BufferData{};
    PFNGLBINDBUFFERBASEPROC BindBufferBase{}; PFNGLDELETEBUFFERSPROC DeleteBuffers{}; PFNGLBINDIMAGETEXTUREPROC BindImageTexture{};
    PFNGLDISPATCHCOMPUTEPROC DispatchCompute{}; PFNGLMEMORYBARRIERPROC MemoryBarrier{}; PFNGLGETTEXIMAGEPROC GetTexImage{};
    PFNGLGETSTRINGPROC GetString{}; PFNGLPIXELSTOREIPROC PixelStorei{}; PFNGLGETERRORPROC GetError{};
    PFNGLGETINTEGER64VPROC GetInteger64v{};
    PFNGLFINISHPROC Finish{};
    PFNGLUNIFORM2UIVPROC Uniform2uiv{};
    double profile_gpu_wait(GpuStage stage) {
        const auto start=Clock::now();
        Finish();
        const double milliseconds=ms(start,Clock::now());
        std::lock_guard<std::mutex> lock(profile_mutex);
        auto& timing=gpu_timings[stage];
        ++timing.count;
        timing.sum+=milliseconds;
        timing.maximum=std::max(timing.maximum,milliseconds);
        return milliseconds;
    }

    Impl(const std::vector<Camera>& cameras,const Scene& scene,const TextureBank& textures,const Config& config_):config(config_),calibration_count(cameras.size()),mesh_scene(bool(scene.mesh)) {
        if(cameras.empty() || cameras.size()>6 || config.camera_count>6)
            throw std::invalid_argument("GPU expects one to six camera calibrations and at most six output cameras");
        const auto& camera=cameras.front();
        for(const auto& other:cameras)
            if(other.width!=camera.width || other.height!=camera.height || other.samples!=camera.samples)
                throw std::invalid_argument("GPU cameras must share resolution and supersampling");
        try {
            initialize_egl(); load_functions();
            const char* renderer=reinterpret_cast<const char*>(GetString(GL_RENDERER));
            name=renderer?renderer:"unknown OpenGL renderer";
            if(software_renderer(name) && std::getenv("VIOSIM_ALLOW_SOFTWARE_GPU")==nullptr)
                throw std::runtime_error("OpenGL renderer is software ("+name+")");
            std::string source=compute_preamble;
            if(mesh_scene) {
                source.insert(source.find('\n')+1,"#define TRIANGLE_MESH\n#define MESH_MAX_TREE_DEPTH "+
                    std::to_string(GpuMeshData::max_tree_depth)+"\n");
                source+=mesh_shader;
            }
            source+=compute_body;
            program=build_program(source.c_str());
            UseProgram(program);
            cache_dynamic_uniforms();
            upload_textures(textures); upload_scene(scene); create_output(camera);
            set_static_uniforms(cameras,scene);
            initialize_rays(camera);
            if(config.gpu_postprocess) initialize_postprocess();
            eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
        } catch(...) { cleanup(); throw; }
    }

    ~Impl() { std::lock_guard<std::mutex> lock(mutex); cleanup(); }

    void initialize_egl() {
        auto get_platform=reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
        EGLint major=0,minor=0;
#ifdef EGL_PLATFORM_SURFACELESS_MESA
        if(get_platform) display=get_platform(EGL_PLATFORM_SURFACELESS_MESA,EGL_DEFAULT_DISPLAY,nullptr);
#endif
        bool initialized=display!=EGL_NO_DISPLAY && eglInitialize(display,&major,&minor);
        if(!initialized) {
            if(display!=EGL_NO_DISPLAY) eglTerminate(display);
            display=eglGetDisplay(EGL_DEFAULT_DISPLAY);
            initialized=display!=EGL_NO_DISPLAY && eglInitialize(display,&major,&minor);
        }
        if(!initialized) throw std::runtime_error("Cannot initialize EGL display");
        if(!eglBindAPI(EGL_OPENGL_API)) throw std::runtime_error("Cannot bind EGL OpenGL API");
        const EGLint attributes[]={EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,
                                   EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_NONE};
        EGLConfig egl_config{}; EGLint count=0;
        if(!eglChooseConfig(display,attributes,&egl_config,1,&count) || count==0) throw std::runtime_error("No EGL OpenGL pbuffer configuration");
        const EGLint pbuffer_attributes[]={EGL_WIDTH,1,EGL_HEIGHT,1,EGL_NONE};
        surface=eglCreatePbufferSurface(display,egl_config,pbuffer_attributes);
        if(surface==EGL_NO_SURFACE) throw std::runtime_error("Cannot create EGL pbuffer surface");
        const EGLint context_attributes[]={EGL_CONTEXT_MAJOR_VERSION_KHR,4,EGL_CONTEXT_MINOR_VERSION_KHR,3,
                                           EGL_CONTEXT_OPENGL_PROFILE_MASK_KHR,EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT_KHR,EGL_NONE};
        context=eglCreateContext(display,egl_config,EGL_NO_CONTEXT,context_attributes);
        if(context==EGL_NO_CONTEXT) throw std::runtime_error("Cannot create an OpenGL 4.3 EGL context");
        if(!eglMakeCurrent(display,surface,surface,context)) throw std::runtime_error("Cannot activate EGL OpenGL context");
    }

#define LOAD(name_) name_=gl_function<decltype(name_)>("gl" #name_)
    void load_functions() {
        LOAD(CreateShader);LOAD(ShaderSource);LOAD(CompileShader);LOAD(GetShaderiv);LOAD(GetShaderInfoLog);LOAD(DeleteShader);
        LOAD(CreateProgram);LOAD(AttachShader);LOAD(LinkProgram);LOAD(GetProgramiv);LOAD(GetProgramInfoLog);LOAD(DeleteProgram);
        LOAD(UseProgram);LOAD(GetUniformLocation);LOAD(Uniform1i);LOAD(Uniform1f);LOAD(Uniform3fv);
        LOAD(GenTextures);LOAD(BindTexture);LOAD(TexStorage3D);LOAD(TexSubImage3D);LOAD(TexParameteri);LOAD(DeleteTextures);LOAD(ActiveTexture);
        LOAD(GenBuffers);LOAD(BindBuffer);LOAD(BufferData);LOAD(BindBufferBase);LOAD(DeleteBuffers);
        LOAD(BindImageTexture);LOAD(DispatchCompute);LOAD(MemoryBarrier);LOAD(GetTexImage);LOAD(GetString);LOAD(PixelStorei);
        LOAD(GetInteger64v);LOAD(GetError);LOAD(Finish);LOAD(Uniform2uiv);
    }
#undef LOAD

    GLuint build_program(const GLchar* source) {
        GLuint shader=CreateShader(GL_COMPUTE_SHADER);
        ShaderSource(shader,1,&source,nullptr);CompileShader(shader);
        GLint ok=0;GetShaderiv(shader,GL_COMPILE_STATUS,&ok);
        if(!ok) { GLint length=0;GetShaderiv(shader,GL_INFO_LOG_LENGTH,&length);std::string log(size_t(std::max(1,length)),'\0');GetShaderInfoLog(shader,length,nullptr,log.data());DeleteShader(shader);throw std::runtime_error("VioSim compute shader compilation failed: "+log); }
        GLuint result=CreateProgram();AttachShader(result,shader);LinkProgram(result);DeleteShader(shader);
        GetProgramiv(result,GL_LINK_STATUS,&ok);
        if(!ok) { GLint length=0;GetProgramiv(result,GL_INFO_LOG_LENGTH,&length);std::string log(size_t(std::max(1,length)),'\0');GetProgramInfoLog(result,length,nullptr,log.data());DeleteProgram(result);throw std::runtime_error("VioSim compute shader link failed: "+log); }
        return result;
    }

    void upload_textures(const TextureBank& bank) {
        if(bank.textures.empty()) throw std::runtime_error("VioSim texture bank is empty");
        int width=0,height=0;
        for(const auto& texture:bank.textures) {
            width=std::max(width,texture.levels.front().width);
            height=std::max(height,texture.levels.front().height);
        }
        int levels=1;
        if(!mesh_scene) for(int size=std::max(width,height);size>1;size/=2) ++levels;
        GenTextures(1,&texture_array);BindTexture(GL_TEXTURE_2D_ARRAY,texture_array);
        // All photo layers contain grayscale intensities in [0,255]. R16F retains
        // every input byte exactly and halves the storage for this larger bank.
        const GLenum format=(mesh_scene || config.scene=="xvisio_office")?GL_R16F:GL_R32F;
        TexStorage3D(GL_TEXTURE_2D_ARRAY,levels,format,width,height,GLsizei(bank.textures.size()));
        PixelStorei(GL_UNPACK_ALIGNMENT,1);
        for(size_t layer=0;layer<bank.textures.size();++layer) {
            const auto& original=bank.textures[layer].levels.front();
            if(mesh_scene && original.width==width && original.height==height) {
                TexSubImage3D(GL_TEXTURE_2D_ARRAY,0,0,0,GLint(layer),width,height,1,GL_RED,GL_FLOAT,original.data.data());
                continue;
            }
            std::vector<float> pixels(size_t(width)*height);
            for(int y=0;y<height;++y) for(int x=0;x<width;++x)
                pixels[size_t(y)*width+x]=float(bank.textures[layer].sample((x+.5)/width,(y+.5)/height,0,1,false));
            int previous_width=width,previous_height=height;
            for(int level=0;level<levels;++level) {
                TexSubImage3D(GL_TEXTURE_2D_ARRAY,level,0,0,GLint(layer),previous_width,previous_height,1,GL_RED,GL_FLOAT,pixels.data());
                if(level+1==levels) break;
                const int next_width=std::max(1,previous_width/2),next_height=std::max(1,previous_height/2);
                std::vector<float> next(size_t(next_width)*next_height);
                for(int y=0;y<next_height;++y) for(int x=0;x<next_width;++x) {
                    const int x0=2*x,x1=std::min(x0+1,previous_width-1),y0=2*y,y1=std::min(y0+1,previous_height-1);
                    next[size_t(y)*next_width+x]=.25f*(pixels[size_t(y0)*previous_width+x0]+pixels[size_t(y0)*previous_width+x1]
                        +pixels[size_t(y1)*previous_width+x0]+pixels[size_t(y1)*previous_width+x1]);
                }
                pixels=std::move(next);previous_width=next_width;previous_height=next_height;
            }
        }
        const int nearest=config.texture_filter=="nearest";
        TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MAG_FILTER,nearest?GL_NEAREST:GL_LINEAR);
        TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MIN_FILTER,nearest?GL_NEAREST:(config.texture_filter=="mipmap"?GL_LINEAR_MIPMAP_LINEAR:GL_LINEAR));
        TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_WRAP_S,GL_REPEAT);TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_WRAP_T,GL_REPEAT);
    }

    void bind_scene_buffers() {
        for(size_t i=0;i<scene_buffers.size();++i)
            BindBufferBase(GL_SHADER_STORAGE_BUFFER,GLuint(6+i),scene_buffers[i]);
    }

    template<class Geometry,class Materials>
    void upload_scene_buffers(const Geometry& geometry,const Materials& materials) {
        GLint64 limit=0;
        GetInteger64v(GL_MAX_SHADER_STORAGE_BLOCK_SIZE,&limit);
        const auto upload=[&](GLuint buffer,const auto& values) {
            const size_t bytes=values.size()*sizeof(values.front());
            if(bytes>size_t(limit)) throw std::runtime_error("VioSim scene exceeds the GPU storage buffer limit");
            BindBuffer(GL_SHADER_STORAGE_BUFFER,buffer);
            BufferData(GL_SHADER_STORAGE_BUFFER,GLsizeiptr(bytes),values.data(),GL_STATIC_DRAW);
        };
        GenBuffers(GLsizei(scene_buffers.size()),scene_buffers.data());
        upload(scene_buffers[0],geometry);
        upload(scene_buffers[1],materials);
        bind_scene_buffers();
    }

    void set_mesh_uniforms(GLuint target_program) {
        Uniform1i(location("triangle_offset",target_program),mesh_offsets[0]);
        Uniform1i(location("material_offset",target_program),mesh_offsets[1]);
        Uniform1i(location("uv_offset",target_program),mesh_offsets[2]);
    }

    void upload_scene(const Scene& scene) {
        if(scene.mesh) {
            const auto data=scene.mesh->gpu_data();
            mesh_offsets={data.triangle_offset,data.material_offset,data.uv_offset};
            upload_scene_buffers(data.nodes,data.geometry);
            set_mesh_uniforms(program);
            return;
        }
        const auto groups=group_scene_boxes(scene.boxes);
        boxes_per_group=groups.empty()?0:int(groups.front().end);boxes_count=int(scene.boxes.size());
        std::vector<float> box_data; box_data.reserve(scene.boxes.size()*24+groups.size()*8);
        for(const auto& box:scene.boxes) {
            const float values[]={float(box.bounds.lo.x),float(box.bounds.lo.y),float(box.bounds.lo.z),float(box.shape),
                                  float(box.bounds.hi.x),float(box.bounds.hi.y),float(box.bounds.hi.z),float(box.texture),
                                  float(box.face_textures[0]),float(box.face_textures[1]),float(box.face_textures[2]),float(box.face_textures[3]),
                                  float(box.face_textures[4]),float(box.face_textures[5]),-1,-1,
                                  float(box.capsule_start.x),float(box.capsule_start.y),float(box.capsule_start.z),float(box.capsule_radius),
                                  float(box.capsule_end.x),float(box.capsule_end.y),float(box.capsule_end.z),0};
            box_data.insert(box_data.end(),std::begin(values),std::end(values));
        }
        // Append group bounds to the same SSBO, avoiding another GL binding.
        for(const auto& group:groups) {
            const auto& b=group.bounds;
            box_data.insert(box_data.end(),{float(b.lo.x),float(b.lo.y),float(b.lo.z),0,
                                           float(b.hi.x),float(b.hi.y),float(b.hi.z),0});
        }
        std::vector<float> material_data;
        for(int face=0;face<6;++face) append_material(material_data,scene.walls[size_t(face)].base,-1);
        for(int face=0;face<6;++face) for(const auto& decal:scene.walls[size_t(face)].decals) {
            append_material(material_data,decal.material,face,decal.u0,decal.u1,decal.v0,decal.v1);++decals_count;
        }
        upload_scene_buffers(box_data,material_data);
    }

    void initialize_rays(const Camera& camera) {
        const auto start=Clock::now();
        const size_t bytes=size_t(camera.width)*camera.height*camera.samples*camera.samples
            *4*sizeof(float)*(!mesh_scene && config.texture_filter=="mipmap"?3:1);
        GLint64 limit=0;GetInteger64v(GL_MAX_SHADER_STORAGE_BLOCK_SIZE,&limit);
        // Keep the reference path on devices where the requested table exceeds
        // the per-buffer limit. The profile reports a zero-sized cache.
        const bool cache=config.gpu_precompute_rays && bytes<=size_t(limit);
        GenBuffers(GLsizei(calibration_count),ray_buffers.data());
        ray_bytes=cache?bytes*calibration_count:0;
        for(size_t i=0;i<calibration_count;++i) {
            BindBuffer(GL_SHADER_STORAGE_BUFFER,ray_buffers[i]);
            BufferData(GL_SHADER_STORAGE_BUFFER,GLsizeiptr(cache?bytes:16),nullptr,GL_STATIC_DRAW);
        }
        for(size_t i=0;i<ray_buffers.size();++i) {
            BindBufferBase(GL_SHADER_STORAGE_BUFFER,GLuint(i),ray_buffers[i%calibration_count]);
            Uniform1i(camera_indices_location[i],GLint(i%calibration_count));
        }
        if(cache) {
            BindImageTexture(0,output_texture,0,GL_TRUE,0,GL_WRITE_ONLY,GL_R32F);
            Uniform1i(camera_count_location,GLint(calibration_count));Uniform1i(location("ray_mode"),1);
            DispatchCompute(GLuint((camera.width+7)/8),GLuint((camera.height+7)/8),GLuint(calibration_count));
            MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
            if(config.profile_render) Finish();
        }
        Uniform1i(location("ray_mode"),cache?2:0);
        ray_init_ms=ms(start,Clock::now());
    }

    void initialize_postprocess() {
        post_program=build_program(postprocess_shader);UseProgram(post_program);
        const auto loc=[&](const char* name){return GetUniformLocation(post_program,name);};
        Uniform1i(loc("width"),config.width);Uniform1i(loc("height"),config.height);
        Uniform1f(loc("contrast"),float(config.contrast));Uniform1f(loc("brightness"),float(config.brightness));
        Uniform1f(loc("noise_sigma"),float(config.image_noise));
        post_pass=loc("pass");post_seeds=loc("seeds[0]");
        const double sigma=std::hypot(config.sensor_blur,config.extra_blur);
        const int radius=sigma<=1e-5?0:std::max(1,int(std::ceil(3*sigma)));
        Uniform1i(loc("radius"),radius);
        std::vector<float> kernel(size_t(2*radius+1),1);double total=0;
        for(int i=-radius;i<=radius;++i) {
            const double v=radius?std::exp(-.5*i*i/(sigma*sigma)):1;
            kernel[size_t(i+radius)]=float(v);total+=v;
        }
        for(auto& v:kernel) v=float(v/total);
        GenBuffers(1,&kernel_buffer);BindBuffer(GL_SHADER_STORAGE_BUFFER,kernel_buffer);
        BufferData(GL_SHADER_STORAGE_BUFFER,GLsizeiptr(kernel.size()*sizeof(float)),kernel.data(),GL_STATIC_DRAW);
        BindBufferBase(GL_SHADER_STORAGE_BUFFER,0,kernel_buffer);
        GenTextures(1,&blur_texture);BindTexture(GL_TEXTURE_2D_ARRAY,blur_texture);
        TexStorage3D(GL_TEXTURE_2D_ARRAY,1,GL_R32F,config.width,config.height,output_layers);
        GenTextures(1,&byte_texture);BindTexture(GL_TEXTURE_2D_ARRAY,byte_texture);
        TexStorage3D(GL_TEXTURE_2D_ARRAY,1,GL_R8UI,config.width,config.height,output_layers);
    }

    void postprocess(const std::vector<uint64_t>& seeds) {
        UseProgram(post_program);
        // Postprocessing reuses ray slot zero; rendering restores it each group.
        BindBufferBase(GL_SHADER_STORAGE_BUFFER,0,kernel_buffer);
        GLuint words[12]{};
        for(size_t i=0;i<seeds.size();++i) { words[2*i]=GLuint(seeds[i]);words[2*i+1]=GLuint(seeds[i]>>32); }
        Uniform2uiv(post_seeds,GLsizei(seeds.size()),words);
        BindImageTexture(0,output_texture,0,GL_TRUE,0,GL_READ_ONLY,GL_R32F);
        BindImageTexture(1,blur_texture,0,GL_TRUE,0,GL_WRITE_ONLY,GL_R32F);
        BindImageTexture(2,byte_texture,0,GL_TRUE,0,GL_WRITE_ONLY,GL_R8UI);
        Uniform1i(post_pass,0);
        DispatchCompute(GLuint((config.width+7)/8),GLuint((config.height+7)/8),GLuint(seeds.size()));
        MemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT);
        BindImageTexture(0,blur_texture,0,GL_TRUE,0,GL_READ_ONLY,GL_R32F);
        Uniform1i(post_pass,1);
        DispatchCompute(GLuint((config.width+7)/8),GLuint((config.height+7)/8),GLuint(seeds.size()));
        MemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT|GL_TEXTURE_UPDATE_BARRIER_BIT);
    }

    void create_output(const Camera& camera) {
        output_layers=std::max(config.camera_count>0?config.camera_count:2,int(calibration_count));
        GenTextures(1,&output_texture);BindTexture(GL_TEXTURE_2D_ARRAY,output_texture);
        TexStorage3D(GL_TEXTURE_2D_ARRAY,1,GL_R32F,camera.width,camera.height,output_layers);
        TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MIN_FILTER,GL_NEAREST);TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
    }

    GLint location(const char* uniform,GLuint shader=0) { GLint result=GetUniformLocation(shader?shader:program,uniform);if(result<0) throw std::runtime_error(std::string("Missing VioSim GPU uniform ")+uniform);return result; }
    void cache_dynamic_uniforms() {
        camera_count_location=location("camera_count");pose_p_location=location("pose_p[0]");
        pose_r0_location=location("pose_r0[0]");pose_r1_location=location("pose_r1[0]");pose_r2_location=location("pose_r2[0]");
        for(size_t i=0;i<camera_indices_location.size();++i) camera_indices_location[i]=location(("camera_indices["+std::to_string(i)+"]").c_str());
    }
    void set_static_uniforms(const std::vector<Camera>& cameras,const Scene& scene) {
        const auto& camera=cameras.front();
        UseProgram(program);
        for(size_t i=0;i<cameras.size();++i) {
            const auto& c=cameras[i];
            const auto loc=[&](const char* name){return location((std::string(name)+"["+std::to_string(i)+"]").c_str());};
            Uniform1i(loc("camera_seucm"),c.seucm);
            Uniform1f(loc("camera_alpha"),float(c.alpha));Uniform1f(loc("camera_beta"),float(c.beta));
            Uniform1f(loc("camera_fx"),float(c.fx));Uniform1f(loc("camera_fy"),float(c.fy));
            Uniform1f(loc("camera_cx"),float(c.cx));Uniform1f(loc("camera_cy"),float(c.cy));
            Uniform1f(loc("camera_eu"),float(c.eu));Uniform1f(loc("camera_ev"),float(c.ev));
            Uniform1f(loc("camera_xi"),float(c.xi));
        }
        Uniform1i(location("image_width"),camera.width);Uniform1i(location("image_height"),camera.height);
        Uniform1i(location("sample_count"),camera.samples);
        Uniform1i(location("texture_filter"),config.texture_filter=="nearest"?0:(config.texture_filter=="bilinear"?1:2));
        Uniform1i(location("distance_shading"),config.distance_shading?1:0);
        Uniform1i(location("textures_image"),0);
        if(mesh_scene) return;
        Uniform1i(location("box_count"),boxes_count);Uniform1i(location("decal_count"),decals_count);
        Uniform1i(location("boxes_per_group"),boxes_per_group);
        Uniform1i(location("office_room_light"),scene.name=="xvisio_office"?int(DO_ROOM_LIGHT):-1);
        static_assert(DO_WINDOWS_WORKSHOP==DO_WINDOWS_MEETING+1);
        Uniform1i(location("office_first_window"),DO_WINDOWS_MEETING);
        Uniform1i(location("lab_scene"),scene.name=="lab_room"?1:0);
        Uniform1i(location("upright_box_photos"),scene.upright_box_photos);
        Uniform1i(location("lab_reflections"),config.lab_reflections?1:0);
        Uniform1f(location("lab_vignette"),float(config.lab_vignette));
        const GLfloat lo[]={float(scene.room.lo.x),float(scene.room.lo.y),float(scene.room.lo.z)};
        const GLfloat hi[]={float(scene.room.hi.x),float(scene.room.hi.y),float(scene.room.hi.z)};
        Uniform3fv(location("room_lo"),1,lo);Uniform3fv(location("room_hi"),1,hi);
    }

    void set_pose_uniforms(const std::vector<Pose>& poses) {
        std::array<GLfloat,18> positions{},rotations0{},rotations1{},rotations2{};
        for(size_t camera=0;camera<poses.size();++camera) {
            const Pose& pose=poses[camera];
            const size_t offset=3*camera;
            positions[offset]=float(pose.p.x); positions[offset+1]=float(pose.p.y); positions[offset+2]=float(pose.p.z);
            for(int column=0;column<3;++column) {
                rotations0[offset+column]=float(pose.R(0,column));
                rotations1[offset+column]=float(pose.R(1,column));
                rotations2[offset+column]=float(pose.R(2,column));
            }
        }
        const GLsizei count=GLsizei(poses.size());
        Uniform3fv(pose_p_location,count,positions.data());
        Uniform3fv(pose_r0_location,count,rotations0.data());
        Uniform3fv(pose_r1_location,count,rotations1.data());
        Uniform3fv(pose_r2_location,count,rotations2.data());
    }

    void read_texture(GLuint texture,GLenum format,GLenum type,void* data) {
        BindTexture(GL_TEXTURE_2D_ARRAY,texture);
        GetTexImage(GL_TEXTURE_2D_ARRAY,0,format,type,data);
    }

    std::vector<Image8> render(const std::vector<Pose>& poses,const std::vector<uint64_t>& seeds,const std::vector<size_t>& cameras) {
        if(poses.empty() || poses.size()>size_t(output_layers) || poses.size()!=seeds.size()) throw std::invalid_argument("VioSim GPU expects poses within output capacity and matching seeds");
        if(!cameras.empty() && cameras.size()!=poses.size()) throw std::invalid_argument("GPU camera selection must match poses");
        std::array<size_t,6> indices{};
        for(size_t i=0;i<poses.size();++i) {
            indices[i]=calibration_count==1?0:(cameras.empty()?i:cameras[i]);
            if(indices[i]>=calibration_count) throw std::out_of_range("GPU camera calibration index is out of range");
        }
        const bool profiling=config.profile_render;
        const auto start=profiling?Clock::now():Clock::time_point{};
        std::array<double,6> timings{};
        const size_t pixels=size_t(config.width)*config.height;
        std::vector<float> all_values(config.gpu_postprocess?0:pixels*output_layers);
        std::vector<uint8_t> all_bytes(config.gpu_postprocess?pixels*output_layers:0);
        {
            const auto wait_start=profiling?Clock::now():Clock::time_point{};
            std::lock_guard<std::mutex> lock(mutex);
            const auto acquired=profiling?Clock::now():Clock::time_point{};
            if(profiling) timings[0]=ms(wait_start,acquired);
            const CurrentGpuContext active_context(display,surface,context);
            UseProgram(program);Uniform1i(camera_count_location,GLint(poses.size()));
            for(size_t i=0;i<poses.size();++i) Uniform1i(camera_indices_location[i],GLint(indices[i]));
            set_pose_uniforms(poses);
            ActiveTexture(GL_TEXTURE0);BindTexture(GL_TEXTURE_2D_ARRAY,texture_array);BindImageTexture(0,output_texture,0,GL_TRUE,0,GL_WRITE_ONLY,GL_R32F);
            bind_scene_buffers();
            for(size_t i=0;i<ray_buffers.size();++i)
                BindBufferBase(GL_SHADER_STORAGE_BUFFER,GLuint(i),ray_buffers[i%calibration_count]);
            DispatchCompute(GLuint((config.width+7)/8),GLuint((config.height+7)/8),GLuint(poses.size()));
            MemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT|GL_TEXTURE_UPDATE_BARRIER_BIT);
            if(profiling) {
                timings[1]=ms(acquired,Clock::now());
                timings[2]=profile_gpu_wait(FisheyeRender);
            }
            if(config.gpu_postprocess) {
                const auto post_start=profiling?Clock::now():Clock::time_point{};
                postprocess(seeds);
                if(profiling) {
                    timings[1]+=ms(post_start,Clock::now());
                    timings[2]+=profile_gpu_wait(FisheyePostprocess);
                }
            }
            const auto read_start=profiling?Clock::now():Clock::time_point{};
            PixelStorei(GL_PACK_ALIGNMENT,1);
            if(config.gpu_postprocess) {
                read_texture(byte_texture,GL_RED_INTEGER,GL_UNSIGNED_BYTE,all_bytes.data());
            } else {
                read_texture(output_texture,GL_RED,GL_FLOAT,all_values.data());
            }
            if(profiling) {
                timings[3]=ms(read_start,Clock::now());
            }
        }
        const auto post_start=profiling?Clock::now():Clock::time_point{};
        std::vector<Image8> images;images.reserve(poses.size());
        for(size_t camera=0;camera<poses.size();++camera) {
            if(config.gpu_postprocess)
                images.push_back({config.width,config.height,std::vector<uint8_t>(all_bytes.begin()+camera*pixels,all_bytes.begin()+(camera+1)*pixels)});
            else images.push_back(finish_image(std::vector<float>(all_values.begin()+camera*pixels,all_values.begin()+(camera+1)*pixels),config,seeds[camera]));
        }
        if(profiling) {
            const auto end=Clock::now();timings[4]=ms(post_start,end);timings[5]=ms(start,end);
            std::lock_guard<std::mutex> lock(profile_mutex);++profile_count;
            for(size_t i=0;i<timings.size();++i) { profile_sum[i]+=timings[i];profile_max[i]=std::max(profile_max[i],timings[i]); }
        }
        return images;
    }

    void upload_rgb_atlas(const TriangleMesh::Colors& colors) {
        int width=0,height=0;
        std::vector<std::array<float,4>> metadata;
        for(const auto& m:colors.materials)
            metadata.push_back({m[0]/255.f,m[1]/255.f,m[2]/255.f,0});
        for(const auto& image:colors.textures) {
            width=std::max(width,image.width);
            height=std::max(height,image.height);
            metadata.push_back({float(image.width),float(image.height),0,0});
        }
        GenTextures(1,&rgbd_atlas);
        BindTexture(GL_TEXTURE_2D_ARRAY,rgbd_atlas);
        TexStorage3D(GL_TEXTURE_2D_ARRAY,1,GL_RGB8,width,height,GLsizei(colors.textures.size()));
        PixelStorei(GL_UNPACK_ALIGNMENT,1);
        for(size_t i=0;i<colors.textures.size();++i) {
            const auto& image=colors.textures[i];
            TexSubImage3D(GL_TEXTURE_2D_ARRAY,0,0,0,GLint(i),image.width,image.height,1,
                          GL_RGB,GL_UNSIGNED_BYTE,image.data.data());
        }
        TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
        GenBuffers(1,&rgbd_colors);
        BindBuffer(GL_SHADER_STORAGE_BUFFER,rgbd_colors);
        BufferData(GL_SHADER_STORAGE_BUFFER,GLsizeiptr(metadata.size()*sizeof(metadata.front())),metadata.data(),GL_STATIC_DRAW);
        Uniform1i(location("palette_size",rgbd_program),GLint(colors.materials.size()));
    }

    void prepare_rgbd(const Camera& camera,size_t calibration,const Scene& scene,const std::filesystem::path& colors) {
        std::lock_guard<std::mutex> lock(mutex);
        const CurrentGpuContext active_context(display,surface,context);
        const std::string source="#version 430\n#define RGBD\n#define MESH_MAX_TREE_DEPTH "+
            std::to_string(GpuMeshData::max_tree_depth)+"\n"+mesh_shader+rgbd_shader;
        rgbd_program=build_program(source.c_str());
        UseProgram(rgbd_program);
        const auto loc=[&](const char* name){return location(name,rgbd_program);};
        set_mesh_uniforms(rgbd_program);
        Uniform1i(loc("width"),camera.width);
        Uniform1i(loc("height"),camera.height);
        Uniform1i(loc("nearest"),config.texture_filter=="nearest");
        Uniform1i(loc("distance_shading"),config.distance_shading);
        rgbd_pose={loc("origin"),loc("r0"),loc("r1"),loc("r2")};
        rgbd_with_rgb=loc("with_rgb");
        rgbd_with_depth=loc("with_depth");
        if(camera.samples==1 && ray_bytes) {
            rgbd_ray_buffer=ray_buffers.at(calibration);
        } else {
            // ToF and RGB use one center ray even if the fisheyes supersample.
            std::vector<std::array<float,4>> rays;
            GLint64 limit=0;
            GetInteger64v(GL_MAX_SHADER_STORAGE_BLOCK_SIZE,&limit);
            if(size_t(camera.width)*camera.height*sizeof(rays.front())>size_t(limit))
                throw std::runtime_error("VioSim RGB-D ray cache exceeds the GPU storage buffer limit");
            rays.reserve(size_t(camera.width)*camera.height);
            for(int y=0;y<camera.height;++y) for(int x=0;x<camera.width;++x) {
                const auto ray=camera.unproject(x,y);
                rays.push_back({float(ray.x),float(ray.y),float(ray.z),0});
            }
            GenBuffers(1,&rgbd_center_rays);
            BindBuffer(GL_SHADER_STORAGE_BUFFER,rgbd_center_rays);
            BufferData(GL_SHADER_STORAGE_BUFFER,GLsizeiptr(rays.size()*sizeof(rays.front())),rays.data(),GL_STATIC_DRAW);
            rgbd_ray_buffer=rgbd_center_rays;
        }
        const auto allocate=[&](GLuint& texture,GLenum format) {
            GenTextures(1,&texture);
            BindTexture(GL_TEXTURE_2D_ARRAY,texture);
            TexStorage3D(GL_TEXTURE_2D_ARRAY,1,format,camera.width,camera.height,1);
        };
        if(!colors.empty()) {
            upload_rgb_atlas(scene.mesh->load_colors(colors));
            allocate(rgbd_rgb,GL_RGBA8);
        }
        allocate(rgbd_depth,GL_R32F);
        if(const auto error=GetError();error!=GL_NO_ERROR)
            throw std::runtime_error("Cannot initialize VioSim RGB-D GPU storage, GL error "+std::to_string(error));
    }

    RgbdImage render_rgbd(const Pose& pose,bool rgb,bool depth) {
        const size_t count=size_t(config.width)*config.height;
        RgbdImage result;
        if(rgb) result.rgb={config.width,config.height,std::vector<std::array<uint8_t,3>>(count)};
        if(depth) result.depth.resize(count);
        {
            std::lock_guard<std::mutex> lock(mutex);
            const CurrentGpuContext active_context(display,surface,context);
            UseProgram(rgbd_program);
            const float p[]={float(pose.p.x),float(pose.p.y),float(pose.p.z)};
            Uniform3fv(rgbd_pose[0],1,p);
            for(int i=0;i<3;++i) {
                const float row[]={float(pose.R(i,0)),float(pose.R(i,1)),float(pose.R(i,2))};
                Uniform3fv(rgbd_pose[i+1],1,row);
            }
            Uniform1i(rgbd_with_rgb,rgb);
            Uniform1i(rgbd_with_depth,depth);
            ActiveTexture(GL_TEXTURE0);
            BindTexture(GL_TEXTURE_2D_ARRAY,rgbd_atlas);
            BindBufferBase(GL_SHADER_STORAGE_BUFFER,0,rgbd_ray_buffer);
            BindBufferBase(GL_SHADER_STORAGE_BUFFER,1,rgbd_colors);
            bind_scene_buffers();
            BindImageTexture(0,rgbd_rgb,0,GL_TRUE,0,GL_WRITE_ONLY,GL_RGBA8);
            BindImageTexture(1,rgbd_depth,0,GL_TRUE,0,GL_WRITE_ONLY,GL_R32F);
            DispatchCompute(GLuint((config.width+7)/8),GLuint((config.height+7)/8),1);
            MemoryBarrier(GL_TEXTURE_UPDATE_BARRIER_BIT);
            if(config.profile_render) profile_gpu_wait(rgb?(depth?RgbTofRender:RgbRender):TofRender);
            PixelStorei(GL_PACK_ALIGNMENT,1);
            if(rgb) read_texture(rgbd_rgb,GL_RGB,GL_UNSIGNED_BYTE,result.rgb.data.data());
            if(depth) read_texture(rgbd_depth,GL_RED,GL_FLOAT,result.depth.data());
        }
        return result;
    }

    void cleanup() noexcept {
        if(display==EGL_NO_DISPLAY) return;
        if(context!=EGL_NO_CONTEXT && surface!=EGL_NO_SURFACE) eglMakeCurrent(display,surface,surface,context);
        if(DeleteBuffers) {
            DeleteBuffers(GLsizei(scene_buffers.size()),scene_buffers.data());
            DeleteBuffers(GLsizei(calibration_count),ray_buffers.data());
            const std::array<GLuint,3> buffers={kernel_buffer,rgbd_center_rays,rgbd_colors};
            DeleteBuffers(GLsizei(buffers.size()),buffers.data());
        }
        if(DeleteTextures) {
            const std::array<GLuint,7> textures={texture_array,output_texture,blur_texture,byte_texture,
                                                rgbd_atlas,rgbd_rgb,rgbd_depth};
            DeleteTextures(GLsizei(textures.size()),textures.data());
        }
        if(DeleteProgram) {
            for(GLuint shader:{program,post_program,rgbd_program})
                if(shader) DeleteProgram(shader);
        }
        eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
        if(context!=EGL_NO_CONTEXT) eglDestroyContext(display,context);
        if(surface!=EGL_NO_SURFACE) eglDestroySurface(display,surface);
        eglTerminate(display);
        context=EGL_NO_CONTEXT;surface=EGL_NO_SURFACE;display=EGL_NO_DISPLAY;
    }
};

GpuRenderer::GpuRenderer(const Camera& camera,const Scene& scene,const TextureBank& textures,const Config& config)
    :GpuRenderer(std::vector<Camera>{camera},scene,textures,config) {}
GpuRenderer::GpuRenderer(const std::vector<Camera>& cameras,const Scene& scene,const TextureBank& textures,const Config& config)
    :impl_(std::make_unique<Impl>(cameras,scene,textures,config)) {}
GpuRenderer::~GpuRenderer()=default;
std::vector<Image8> GpuRenderer::render(const std::vector<Pose>& poses,const std::vector<uint64_t>& seeds,const std::vector<size_t>& cameras) const { return impl_->render(poses,seeds,cameras); }
void GpuRenderer::prepare_rgbd(const Camera& camera,size_t calibration,const Scene& scene,const std::filesystem::path& colors) {
    impl_->prepare_rgbd(camera,calibration,scene,colors);
}
RgbdImage GpuRenderer::render_rgbd(const Pose& pose,bool rgb,bool depth) const { return impl_->render_rgbd(pose,rgb,depth); }
const std::string& GpuRenderer::device_name() const { return impl_->name; }
std::string GpuRenderer::profile() const { return impl_->profile(); }

#else

struct GpuRenderer::Impl {};
void GpuRenderer::prepare_rgbd(const Camera&,size_t,const Scene&,const std::filesystem::path&) {
    throw std::runtime_error("VioSim GPU renderer is not available in this build");
}
RgbdImage GpuRenderer::render_rgbd(const Pose&,bool,bool) const {
    throw std::runtime_error("VioSim GPU renderer is not available in this build");
}
std::string GpuRenderer::profile() const { return {}; }
GpuRenderer::GpuRenderer(const Camera&,const Scene&,const TextureBank&,const Config&) { throw std::runtime_error("VioSim GPU renderer is not available in this build"); }
GpuRenderer::GpuRenderer(const std::vector<Camera>&,const Scene&,const TextureBank&,const Config&) { throw std::runtime_error("VioSim GPU renderer is not available in this build"); }
GpuRenderer::~GpuRenderer()=default;
std::vector<Image8> GpuRenderer::render(const std::vector<Pose>&,const std::vector<uint64_t>&,const std::vector<size_t>&) const { throw std::runtime_error("VioSim GPU renderer is not available in this build"); }
const std::string& GpuRenderer::device_name() const { static const std::string empty;return empty; }

#endif

} // namespace vio
