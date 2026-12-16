#pragma once

// Inserted into the compute program after the common texture sampler.
constexpr const char* mesh_shader=R"GLSL(
layout(std430,binding=6) readonly buffer MeshNodes { vec4 mesh_nodes[]; };
layout(std430,binding=7) readonly buffer MeshGeometry { vec4 mesh_data[]; };
uniform int triangle_offset, material_offset, uv_offset;

bool mesh_bounds_hit(vec3 lo,vec3 hi,vec3 origin,vec3 inverse,float best) {
    // The reciprocal uses a finite substitute for parallel axes. A parallel
    // ray outside its slab is rejected by the same interval comparison.
    vec3 a=(lo-origin)*inverse,b=(hi-origin)*inverse;
    vec3 entry=min(a,b),exit_t=max(a,b);
    return max(0.0,max(entry.x,max(entry.y,entry.z)))<=min(best,min(exit_t.x,min(exit_t.y,exit_t.z)));
}

vec2 mesh_uv(int vertex) {
    vec4 pair=mesh_data[uv_offset+vertex/2];
    return vertex%2==0?pair.xy:pair.zw;
}

struct MeshHit { float distance; int triangle; vec2 barycentric; };

MeshHit trace_mesh(vec3 origin,vec3 ray) {
    vec3 ray_sign=mix(vec3(-1.0),vec3(1.0),greaterThanEqual(ray,vec3(0)));
    vec3 inverse=ray_sign/max(abs(ray),vec3(1e-20));
    float best=1e30;
    int closest=-1;
    vec2 barycentric=vec2(0);
    int stack[MESH_MAX_TREE_DEPTH+1];
    int count=0,node=0;
    for(;;) {
        vec4 lo=mesh_nodes[2*node],hi=mesh_nodes[2*node+1];
        if(mesh_bounds_hit(lo.xyz,hi.xyz,origin,inverse,best)) {
            if(hi.w<0.0) {
                int left=node+1,right=int(-hi.w);
                bool forward_ray=ray[int(lo.w)]>=0.0;
                // Continue directly into the first child, storing only the deferred sibling.
                stack[count++]=forward_ray?right:left;
                node=forward_ray?left:right;
                continue;
            }
            for(int i=int(lo.w);i<int(hi.w);++i) {
                vec4 t=mesh_data[triangle_offset+i];
                vec3 a=mesh_data[int(t.x)].xyz,b=mesh_data[int(t.y)].xyz-a,c=mesh_data[int(t.z)].xyz-a;
                vec3 p=cross(ray,c),delta=origin-a;
                float det=dot(b,p);
                if(abs(det)<1e-14) continue;
                float inv_det=1.0/det;
                float u=dot(delta,p)*inv_det;
                if(u<0.0 || u>1.0) continue;
                vec3 q=cross(delta,b);
                float v=dot(ray,q)*inv_det;
                if(v<0.0 || u+v>1.0) continue;
                float d=dot(c,q)*inv_det;
                if(d<=1e-7 || d>=best) continue;
                best=d;closest=i;barycentric=vec2(u,v);
            }
        }
        if(count==0) break;
        node=stack[--count];
    }
    return MeshHit(best,closest,barycentric);
}

MeshHit trace_valid_ray(vec3 origin,vec3 ray) {
#ifdef KBCM
    if(isnan(ray.z)) return MeshHit(0.0,-1,vec2(0));
#endif
    return trace_mesh(origin,ray);
}

vec2 mesh_hit_uv(ivec3 vertex,vec2 barycentric) {
    vec2 a=mesh_uv(vertex.x);
    return a+(mesh_uv(vertex.y)-a)*barycentric.x+(mesh_uv(vertex.z)-a)*barycentric.y;
}

float mesh_light(ivec3 vertex,vec2 barycentric) {
    vec4 a=mesh_data[vertex.x],b=mesh_data[vertex.y],c=mesh_data[vertex.z];
    if(a.w<0.0) {
        vec3 n=normalize(cross(b.xyz-a.xyz,c.xyz-a.xyz));
        return .80+.15*max(0.0,n.z)+.09*abs(n.y);
    }
    return a.w+(b.w-a.w)*barycentric.x+(c.w-a.w)*barycentric.y;
}

// Differentiate the ray/triangle intersection without tracing adjacent rays.
// The two columns map one sensor sample into the triangle's UV plane.
vec3 filtered_texel(int layer,MeshHit hit,ivec3 vertex,vec3 ray,vec3 dx,vec3 dy) {
    vec2 uv=mesh_hit_uv(vertex,hit.barycentric);
    mat2 gradient=mat2(0);
    if(texture_filter==2) {
        vec3 a=mesh_data[vertex.x].xyz,b=mesh_data[vertex.y].xyz-a,c=mesh_data[vertex.z].xyz-a;
        vec3 gu=cross(c,ray),gv=cross(ray,b);
        vec2 st=mesh_uv(vertex.x);
        mat2 basis=mat2(mesh_uv(vertex.y)-st,mesh_uv(vertex.z)-st);
        gradient=basis*mat2(dot(gu,dx),dot(gv,dx),dot(gu,dy),dot(gv,dy))*(hit.distance/dot(b,gu));
    }
    return mesh_sample(layer,uv,gradient);
}

#ifndef RGBD
layout(r32f,binding=1) uniform writeonly image2DArray range_output;
layout(r16ui,binding=2) uniform writeonly uimage2DArray id_output;
uniform int with_geometry;
float mesh_radiance(MeshHit hit,vec3 ray,vec3 dx,vec3 dy) {
    if(hit.triangle<0) return 0.0;
    vec4 t=mesh_data[triangle_offset+hit.triangle];
    ivec3 vertex=ivec3(t.xyz);
    vec3 appearance=mesh_data[material_offset+int(t.w)].xyz;
    float gray=250.0;
    if(appearance.z<=.75) {
        gray=appearance.y;
        if(appearance.x>=0.0)
            gray*=filtered_texel(int(appearance.x),hit,vertex,ray,dx,dy).r/255.0;
        gray=gray*mesh_light(vertex,hit.barycentric)+min(70.0,70.0*appearance.z);
    }
    return distance_shading!=0?gray*clamp(1.0-.02*hit.distance,.75,1.0):gray;
}
#endif
)GLSL";

constexpr const char* rgbd_shader=R"GLSL(
layout(local_size_x=8,local_size_y=8) in;
layout(std430,binding=0) readonly buffer CenterRays { vec4 center_rays[]; };
layout(std430,binding=1) readonly buffer ColorData { vec4 color_data[]; };
layout(rgba8,binding=0) uniform writeonly image2DArray rgb_output;
layout(r32f,binding=1) uniform writeonly image2DArray depth_output;
uniform int width,height,with_rgb,with_depth,distance_shading;
uniform vec3 origin,r0,r1,r2;

vec3 mesh_color(MeshHit hit,vec3 ray,ivec2 pixel) {
    vec4 t=mesh_data[triangle_offset+hit.triangle];
    vec4 appearance=mesh_data[material_offset+int(t.w)];
    int material=int(appearance.w);
    vec3 color=vec3(250.0/255.0);
    if(appearance.z<=.75) {
        color=color_data[material].rgb;
        if(appearance.x>=0.0) {
            vec3 dx=vec3(0),dy=vec3(0);
            if(texture_filter==2) {
                int i=pixel.y*width+pixel.x;
                int sx=pixel.x+1<width?1:-1,sy=pixel.y+1<height?1:-1;
                mat3 R=transpose(mat3(r0,r1,r2));
                dx=(R*center_rays[i+sx].xyz-ray)*float(sx);
                dy=(R*center_rays[i+sy*width].xyz-ray)*float(sy);
                if(isnan(dx.z)) dx=vec3(0);
                if(isnan(dy.z)) dy=vec3(0);
            }
            color*=filtered_texel(int(appearance.x),hit,ivec3(t.xyz),ray,dx,dy);
        }
        color=color*mesh_light(ivec3(t.xyz),hit.barycentric)+min(70.0,70.0*appearance.z)/255.0;
    }
    return distance_shading!=0?color*clamp(1.0-.02*hit.distance,.75,1.0):color;
}

void main() {
    ivec2 pixel=ivec2(gl_GlobalInvocationID.xy);
    if(pixel.x>=width || pixel.y>=height) return;
    vec3 local_ray=center_rays[pixel.y*width+pixel.x].xyz;
    vec3 ray=vec3(dot(r0,local_ray),dot(r1,local_ray),dot(r2,local_ray));
    MeshHit hit=MeshHit(0.0,-1,vec2(0));
    if(!isnan(local_ray.z)) hit=trace_mesh(origin,ray);
    if(with_depth!=0)
        imageStore(depth_output,ivec3(pixel,0),vec4(hit.triangle>=0 && local_ray.z>0.0?hit.distance*local_ray.z:0.0));
    if(with_rgb!=0)
        imageStore(rgb_output,ivec3(pixel,0),vec4(hit.triangle>=0?mesh_color(hit,ray,pixel):vec3(0),1.0));
}
)GLSL";
