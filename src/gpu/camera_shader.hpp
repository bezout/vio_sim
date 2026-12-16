#pragma once

constexpr const char* compute_preamble=R"GLSL(#version 430
layout(local_size_x=8,local_size_y=8,local_size_z=1) in;
layout(r32f,binding=0) uniform writeonly image2DArray output_image;
#ifndef TRIANGLE_MESH
layout(binding=0) uniform sampler2DArray textures_image;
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
#ifdef KBCM
uniform float kb_theta[6],kb_radius[6];
uniform vec4 kb_coeff[6];
#endif
uniform float camera_alpha[6],camera_beta[6];
uniform int office_room_light,office_first_window;
uniform int image_width,image_height,camera_count,box_count,boxes_per_group,decal_count;
#ifdef MESH_SAMPLES
const int sample_count=MESH_SAMPLES;
#else
uniform int sample_count;
#endif
uniform int texture_filter,distance_shading,lab_scene,lab_reflections,upright_box_photos;
uniform float camera_fx[6],camera_fy[6],camera_cx[6],camera_cy[6],camera_eu[6],camera_ev[6],camera_xi[6],lab_vignette;
uniform vec3 room_lo,room_hi;
#ifdef MOVING_SHUTTER
uniform vec3 velocity[6],omega[6];
uniform int temporal_count;
uniform float readout_s,exposure_s;
#endif
uniform vec3 pose_p[6],pose_r0[6],pose_r1[6],pose_r2[6];

vec3 rotate_camera(int camera,vec3 v) {
    return vec3(dot(pose_r0[camera],v),dot(pose_r1[camera],v),dot(pose_r2[camera],v));
}

vec3 camera_ray(int k,float u,float v) {
    bool seucm=camera_seucm[k]!=0;
    float x=(u-(seucm?camera_eu[k]:camera_cx[k]))/camera_fx[k];
    float y=(v-(seucm?camera_ev[k]:camera_cy[k]))/camera_fy[k],r2=x*x+y*y;
#ifdef KBCM
    float r=sqrt(r2);
    if(r>kb_radius[k]) return vec3(uintBitsToFloat(0x7fc00000u));
    if(r<1e-12) return vec3(0,0,1);
    // Restrict inversion to the same monotone branch as Camera::unproject.
    float lo=0.0,hi=kb_theta[k];
    vec4 d=kb_coeff[k];
    for(int i=0;i<24;++i) {
        float t=.5*(lo+hi),s=t*t;
        float rd=t*(1.0+s*(d.x+s*(d.y+s*(d.z+s*d.w))));
        if(rd<r) lo=t; else hi=t;
    }
    float theta=.5*(lo+hi);
    return vec3(vec2(x,y)*(sin(theta)/r),cos(theta));
#else
    if(seucm) {
        float a=camera_alpha[k],b=camera_beta[k];
        float z=(1.0-b*a*a*r2)/(a*sqrt(1.0-(2.0*a-1.0)*b*r2)+1.0-a);
        return normalize(vec3(x+(camera_eu[k]-camera_cx[k])/camera_fx[k]*z,
                              y+(camera_ev[k]-camera_cy[k])/camera_fy[k]*z,z));
    }
    float xi=camera_xi[k],l=(xi+sqrt(1.0+(1.0-xi*xi)*r2))/(1.0+r2);
    return normalize(vec3(l*x,l*y,l-xi));
#endif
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
#endif

)GLSL";

constexpr const char* compute_body=R"GLSL(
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
    mat3 center_rotation=transpose(mat3(pose_r0[camera],pose_r1[camera],pose_r2[camera]));
#ifdef MOVING_SHUTTER
    const bool moving_shutter=true;
#else
    const int temporal_count=1;
    const bool moving_shutter=false;
#endif
    for(int temporal=0;temporal<temporal_count;++temporal) {
        mat3 frame_rotation=center_rotation;
        vec3 frame_origin=pose_p[camera];
#ifdef MOVING_SHUTTER
        if(ray_mode==1 && temporal>0) break;
        float dt=readout_s*((float(output_pixel.y)+.5)/float(image_height)-.5)
                +exposure_s*((float(temporal)+.5)/float(temporal_count)-.5);
        frame_origin+=velocity[camera]*dt;
        vec3 turn=omega[camera]*dt;
        float angle=length(turn);
        if(angle>0.0) {
            vec3 a=turn/angle;
            mat3 K=mat3(0,a.z,-a.y,-a.z,0,a.x,a.y,-a.x,0);
            frame_rotation=(mat3(1)+sin(angle)*K+(1.0-cos(angle))*K*K)*center_rotation;
        }
#endif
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
            vec3 ray=frame_rotation*local_ray,origin=frame_origin;
#ifdef TRIANGLE_MESH
            MeshHit hit=trace_valid_ray(origin,ray);
            if(with_geometry!=0 && temporal==0 && sx==sample_count/2 && sy==sample_count/2) {
                MeshHit center=hit;
                if(sample_count%2==0 || moving_shutter)
                    center=trace_valid_ray(pose_p[camera],rotate_camera(camera,camera_ray(calibration,float(output_pixel.x),float(output_pixel.y))));
                uint id=center.triangle<0?0u:7u+6u*uint(mesh_data[triangle_offset+center.triangle].w);
                imageStore(range_output,output_pixel,vec4(center.triangle<0?0.0:center.distance));
                imageStore(id_output,output_pixel,uvec4(id));
            }
            if(texture_filter==2) {
                local_dx=camera_ray(calibration,u+.5*step_size,v)-camera_ray(calibration,u-.5*step_size,v);
                local_dy=camera_ray(calibration,u,v+.5*step_size)-camera_ray(calibration,u,v-.5*step_size);
            }
#ifdef KBCM
            if(isnan(local_dx.z)) local_dx=vec3(0);
            if(isnan(local_dy.z)) local_dy=vec3(0);
#endif
            total+=mesh_radiance(hit,ray,frame_rotation*local_dx,frame_rotation*local_dy);
#else
#ifdef KBCM
            if(isnan(local_ray.z)) continue;
#endif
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
    #ifdef KBCM
                    if(isnan(local_dx.z)) local_dx=vec3(0);
                    if(isnan(local_dy.z)) local_dy=vec3(0);
#endif
                    vec3 ddx=frame_rotation*local_dx;
                        vec3 ddy=frame_rotation*local_dy;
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
    imageStore(output_image,output_pixel,vec4(total/float(sample_count*sample_count*temporal_count)*vignette,0,0,1));
}
)GLSL";
