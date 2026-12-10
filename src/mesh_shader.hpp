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

float mesh_radiance(vec3 origin,vec3 ray) {
    vec3 ray_sign=mix(vec3(-1.0),vec3(1.0),greaterThanEqual(ray,vec3(0)));
    vec3 inverse=ray_sign/max(abs(ray),vec3(1e-20));
    float best=1e30;
    int closest=-1;
    vec2 barycentric=vec2(0);
    int stack[MESH_MAX_TREE_DEPTH+1];
    int count=1;
    stack[0]=0;
    while(count>0) {
        int node=stack[--count];
        vec4 lo=mesh_nodes[2*node],hi=mesh_nodes[2*node+1];
        if(!mesh_bounds_hit(lo.xyz,hi.xyz,origin,inverse,best)) continue;
        if(hi.w<0.0) {
            int left=node+1,right=int(-hi.w);
            bool forward_ray=ray[int(lo.w)]>=0.0;
            stack[count++]=forward_ray?right:left;
            stack[count++]=forward_ray?left:right;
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
    if(closest<0) return 0.0;
    vec4 t=mesh_data[triangle_offset+closest];
    ivec3 vertex=ivec3(t.xyz);
    vec3 appearance=mesh_data[material_offset+int(t.w)].xyz;
    float gray=250.0;
    if(appearance.z<=.75) {
        gray=appearance.y;
        if(appearance.x>=0.0) {
            vec2 a=mesh_uv(vertex.x);
            vec2 uv=a+(mesh_uv(vertex.y)-a)*barycentric.x+(mesh_uv(vertex.z)-a)*barycentric.y;
            gray*=texture_value(int(appearance.x),uv,0.0,false)/255.0;
        }
        vec4 a=mesh_data[vertex.x],b=mesh_data[vertex.y],c=mesh_data[vertex.z];
        float gain=a.w+(b.w-a.w)*barycentric.x+(c.w-a.w)*barycentric.y;
        if(a.w<0.0) {
            vec3 n=normalize(cross(b.xyz-a.xyz,c.xyz-a.xyz));
            gain=.80+.15*max(0.0,n.z)+.09*abs(n.y);
        }
        gray=gray*gain+min(70.0,70.0*appearance.z);
    }
    return distance_shading!=0?gray*clamp(1.0-.02*best,.75,1.0):gray;
}
)GLSL";
