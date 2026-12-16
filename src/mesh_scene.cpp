#include "mipmaps.hpp"
#include "viosim/mesh_scene.hpp"

#include <fstream>
#include <stdexcept>
#include <string_view>

namespace vio {
namespace {
void expand(AABB& box,Vec3 p) {
    for(int k=0;k<3;++k) {
        box.lo[k]=std::min(box.lo[k],p[k]);
        box.hi[k]=std::max(box.hi[k],p[k]);
    }
}

AABB empty_bounds() {
    const double inf=std::numeric_limits<double>::infinity();
    return {{inf,inf,inf},{-inf,-inf,-inf}};
}

double half_area(const AABB& bounds) {
    const auto d=bounds.hi-bounds.lo;
    return d.x*d.y+d.y*d.z+d.z*d.x;
}

struct SahBin {
    AABB bounds=empty_bounds();
    uint32_t count=0;

    void add(const AABB& box,uint32_t n=1) {
        if(!n) return;
        expand(bounds,box.lo);
        expand(bounds,box.hi);
        count+=n;
    }

    double cost() const { return count?count*half_area(bounds):0.; }
};

bool ray_hits(const AABB& box,Vec3 p,Vec3 ray,Vec3 inverse,double distance) {
    double start=0,end=distance;
    for(int k=0;k<3;++k) {
        if(ray[k]==0) {
            if(p[k]<box.lo[k] || p[k]>box.hi[k]) return false;
            continue;
        }
        const double a=(box.lo[k]-p[k])*inverse[k],b=(box.hi[k]-p[k])*inverse[k];
        start=std::max(start,std::min(a,b));
        end=std::min(end,std::max(a,b));
        if(start>end) return false;
    }
    return true;
}

double segment_distance2(Vec3 p,Vec3 a,Vec3 b) {
    const Vec3 ab=b-a;
    const double squared=dot(ab,ab);
    const Vec3 delta=p-a-ab*(squared>0?std::clamp(dot(p-a,ab)/squared,0.,1.):0.);
    return dot(delta,delta);
}

bool near_triangle(Vec3 p,Vec3 a,Vec3 b,Vec3 c,double margin2) {
    const Vec3 ab=b-a,ac=c-a,n=cross(ab,ac);
    const double squared=dot(n,n);
    if(squared>0) {
        const double height=dot(n,p-a);
        if(height*height>=margin2*squared) return false;
        const Vec3 q=p-n*(height/squared);
        if(dot(cross(ab,q-a),n)>=0 && dot(cross(c-b,q-b),n)>=0 &&
           dot(cross(a-c,q-c),n)>=0) return true;
    }
    return std::min({segment_distance2(p,a,b),segment_distance2(p,b,c),
                     segment_distance2(p,c,a)})<margin2;
}
} // namespace

TriangleMesh::TriangleMesh(const std::filesystem::path& file) {
    static_assert(sizeof(Vertex)==20 && sizeof(Triangle)==16 && sizeof(Appearance)==12);
    const uint16_t endian=1;
    if(*reinterpret_cast<const unsigned char*>(&endian)!=1)
        throw std::runtime_error("VioSim mesh assets require a little-endian host");
    std::ifstream input(file,std::ios::binary);
    char magic[8]{};
    uint32_t counts[5]{};
    input.read(magic,sizeof(magic)).read(reinterpret_cast<char*>(counts),sizeof(counts));
    const bool baked=input && std::string_view(magic,8)=="VIOMESH2";
    if(!input || (!baked && std::string_view(magic,8)!="VIOMESH1") || counts[0]==0 || counts[1]==0 ||
       counts[0]>5000000 || counts[1]>5000000 || counts[2]==0 || counts[2]>10921 ||
       counts[3]==0 || counts[3]>65535 || counts[4]>4096)
        throw std::runtime_error("Invalid VioSim mesh header: "+file.string());
    auto read=[&](auto& list,uint32_t size) {
        list.resize(size);
        input.read(reinterpret_cast<char*>(list.data()),size*sizeof(list.front()));
        if(!input) throw std::runtime_error("Truncated VioSim mesh: "+file.string());
    };
    read(vertices_,counts[0]); read(triangles_,counts[1]);
    read(groups_,counts[2]); read(materials_,counts[3]);
    if(baked) {
        read(vertex_light_,counts[0]);
        for(float light:vertex_light_) if(!std::isfinite(light) || light<0)
            throw std::runtime_error("Invalid baked mesh lighting");
    }
    texture_count_=int(counts[4]);
    for(const auto& v:vertices_) {
        for(float x:v.position) if(!std::isfinite(x)) throw std::runtime_error("Invalid mesh vertex");
        for(float x:v.uv) if(!std::isfinite(x)) throw std::runtime_error("Invalid mesh UV");
    }
    for(const auto& t:triangles_)
        if(t.group>=groups_.size() || *std::max_element(t.vertex,t.vertex+3)>=vertices_.size())
            throw std::runtime_error("Invalid mesh indices");
    for(auto g:groups_) if(g>=materials_.size()) throw std::runtime_error("Invalid mesh material index");
    for(const auto& m:materials_)
        if(m.texture < -1 || m.texture>=texture_count_ || !std::isfinite(m.gray) || !std::isfinite(m.emissive))
            throw std::runtime_error("Invalid mesh material");
    build(0,counts[1],0);
}

Vec3 TriangleMesh::point(uint32_t i) const {
    const auto& p=vertices_[i].position;
    return {p[0],p[1],p[2]};
}

uint32_t TriangleMesh::build(uint32_t begin,uint32_t end,int depth) {
    AABB bounds=empty_bounds(),centers=empty_bounds();
    auto center=[&](const Triangle& triangle) {
        return (point(triangle.vertex[0])+point(triangle.vertex[1])+point(triangle.vertex[2]))/3.;
    };
    for(uint32_t i=begin;i<end;++i) {
        for(auto index:triangles_[i].vertex) expand(bounds,point(index));
        expand(centers,center(triangles_[i]));
    }
    const auto index=uint32_t(nodes_.size());
    nodes_.push_back({bounds,begin,end,0});
    constexpr int leaf_size=6,bins=12;
    if(end-begin<=leaf_size) return index;

    const Vec3 size=centers.hi-centers.lo;
    auto bin_for=[&](Vec3 p,int axis) {
        return size[axis]>0?std::clamp(int(bins*((p[axis]-centers.lo[axis])/size[axis])),0,bins-1):0;
    };
    std::array<std::array<SahBin,bins>,3> histogram;
    for(uint32_t i=begin;i<end;++i) {
        AABB triangle_bounds=empty_bounds();
        for(auto vertex:triangles_[i].vertex) expand(triangle_bounds,point(vertex));
        const auto p=center(triangles_[i]);
        for(int axis=0;axis<3;++axis) histogram[axis][bin_for(p,axis)].add(triangle_bounds);
    }
    int axis=0,split=-1;
    double best=std::numeric_limits<double>::infinity();
    // Bound the tree depth even for heavily unbalanced spatial splits.
    const uint32_t child_capacity=uint32_t(leaf_size)<<(GpuMeshData::max_tree_depth-depth-1);
    for(int k=0;k<3;++k) {
        const auto& row=histogram[k];
        std::array<SahBin,bins> suffix;
        SahBin right;
        for(int i=bins-1;i>=0;--i) {
            right.add(row[i].bounds,row[i].count);
            suffix[i]=right;
        }
        SahBin left;
        for(int i=0;i<bins-1;++i) {
            left.add(row[i].bounds,row[i].count);
            right=suffix[i+1];
            if(!left.count || !right.count ||
               std::max(left.count,right.count)>child_capacity) continue;
            const double cost=left.cost()+right.cost();
            if(cost<best) { best=cost; axis=k; split=i; }
        }
    }
    uint32_t middle;
    if(split>=0) {
        const auto pivot=std::partition(triangles_.begin()+begin,triangles_.begin()+end,
            [&](const Triangle& t) { return bin_for(center(t),axis)<=split; });
        middle=uint32_t(pivot-triangles_.begin());
    } else {
        axis=size.y>size.x?1:0;
        if(size.z>size[axis]) axis=2;
        middle=begin+(end-begin)/2;
        std::nth_element(triangles_.begin()+begin,triangles_.begin()+middle,triangles_.begin()+end,
            [&](const Triangle& a,const Triangle& b) { return center(a)[axis]<center(b)[axis]; });
    }
    build(begin,middle,depth+1);
    const auto right=build(middle,end,depth+1);
    nodes_[index].right=right;
    nodes_[index].axis=axis;
    return index;
}

GpuMeshData TriangleMesh::gpu_data() const {
    GpuMeshData data;
    data.nodes.reserve(2*nodes_.size());
    data.geometry.reserve(vertices_.size()+(vertices_.size()+1)/2+triangles_.size()+groups_.size());
    for(const auto& node:nodes_) {
        const auto& b=node.bounds;
        // Internal nodes store the split axis and a negated right-child index.
        // Leaves store the half-open triangle range. Indices fit exactly in a float.
        data.nodes.push_back({float(b.lo.x),float(b.lo.y),float(b.lo.z),node.right?float(node.axis):float(node.begin)});
        data.nodes.push_back({float(b.hi.x),float(b.hi.y),float(b.hi.z),node.right?-float(node.right):float(node.end)});
    }
    // Order GPU vertices by their first use in the BVH's triangle order to
    // keep the vertices used by neighboring leaves close in memory.
    constexpr auto unassigned=std::numeric_limits<uint32_t>::max();
    std::vector<uint32_t> vertex_indices(vertices_.size(),unassigned);
    std::vector<uint32_t> vertex_order;
    vertex_order.reserve(vertices_.size());
    for(const auto& triangle:triangles_) {
        for(const auto vertex:triangle.vertex) {
            if(vertex_indices[vertex]!=unassigned) continue;
            vertex_indices[vertex]=uint32_t(vertex_order.size());
            vertex_order.push_back(vertex);
        }
    }
    for(const auto i:vertex_order) {
        const auto& p=vertices_[i].position;
        data.geometry.push_back({p[0],p[1],p[2],vertex_light_.empty()?-1.f:vertex_light_[i]});
    }
    data.triangle_offset=int(data.geometry.size());
    for(const auto& t:triangles_)
        data.geometry.push_back({float(vertex_indices[t.vertex[0]]),float(vertex_indices[t.vertex[1]]),
                                 float(vertex_indices[t.vertex[2]]),float(t.group)});
    data.material_offset=int(data.geometry.size());
    // Resolve each surface to an appearance once. Keep its palette index for RGB.
    for(const auto index:groups_) {
        const auto& m=materials_[index];
        data.geometry.push_back({float(m.texture),m.gray,m.emissive,float(index)});
    }
    data.uv_offset=int(data.geometry.size());
    for(size_t i=0;i<vertex_order.size();i+=2) {
        const auto& a=vertices_[vertex_order[i]].uv;
        const auto& b=vertices_[vertex_order[std::min(i+1,vertex_order.size()-1)]].uv;
        data.geometry.push_back({a[0],a[1],b[0],b[1]});
    }
    return data;
}

Hit TriangleMesh::trace(Vec3 origin,Vec3 direction) const {
    const Vec3 inverse{1/direction.x,1/direction.y,1/direction.z};
    Hit hit;
    uint32_t stack[GpuMeshData::max_tree_depth+1]={0};
    int count=1;
    while(count) {
        const auto index=stack[--count];
        const auto& node=nodes_[index];
        if(!ray_hits(node.bounds,origin,direction,inverse,hit.distance)) continue;
        if(node.right) {
            const auto left=index+1,right=node.right;
            const Vec3 a=(nodes_[left].bounds.lo+nodes_[left].bounds.hi)*.5-origin;
            const Vec3 b=(nodes_[right].bounds.lo+nodes_[right].bounds.hi)*.5-origin;
            const bool left_first=dot(a,direction)<dot(b,direction);
            stack[count++]=left_first?right:left;
            stack[count++]=left_first?left:right;
            continue;
        }
        for(uint32_t i=node.begin;i<node.end;++i) {
            const auto& t=triangles_[i];
            const Vec3 a=point(t.vertex[0]),b=point(t.vertex[1])-a,c=point(t.vertex[2])-a;
            const Vec3 p=cross(direction,c),delta=origin-a;
            const double det=dot(b,p);
            if(std::abs(det)<1e-14) continue;
            const double u=dot(delta,p)/det;
            if(u<0 || u>1) continue;
            const Vec3 q=cross(delta,b);
            const double v=dot(direction,q)/det;
            if(v<0 || u+v>1) continue;
            const double d=dot(c,q)/det;
            if(d<=1e-7 || d>=hit.distance) continue;
            hit={d,int(t.group)+1,0,origin+direction*d,int(i),u,v};
        }
    }
    return hit;
}

bool TriangleMesh::clear(Vec3 point_,double margin) const {
    uint32_t stack[GpuMeshData::max_tree_depth+1]={0};
    int count=1;
    while(count) {
        const auto index=stack[--count];
        const auto& node=nodes_[index];
        bool outside=false;
        for(int k=0;k<3;++k)
            outside|=point_[k]<node.bounds.lo[k]-margin || point_[k]>node.bounds.hi[k]+margin;
        if(outside) continue;
        if(node.right) {
            stack[count++]=index+1;
            stack[count++]=node.right;
        } else {
            for(uint32_t i=node.begin;i<node.end;++i) {
                const auto& t=triangles_[i];
                if(near_triangle(point_,point(t.vertex[0]),point(t.vertex[1]),point(t.vertex[2]),margin*margin))
                    return false;
            }
        }
    }
    return true;
}

TriangleMesh::Colors TriangleMesh::load_colors(const std::filesystem::path& directory,bool mipmaps) const {
    const auto palette=directory/"materials.rgb";
    std::ifstream input(palette,std::ios::binary);
    Colors colors;
    colors.materials.resize(materials_.size());
    if(!input.read(reinterpret_cast<char*>(colors.materials.data()),3*colors.materials.size()) ||
       input.peek()!=std::char_traits<char>::eof())
        throw std::runtime_error("Missing or invalid VioSim RGB materials: "+palette.string());
    for(int i=0;i<texture_count_;++i)
        colors.textures.push_back(read_rgb_png(directory/("rgb_"+std::to_string(i)+".png")));
    if(mipmaps) for(const auto& image:colors.textures)
        detail::append_mipmaps(image,colors.mipmaps.emplace_back());
    return colors;
}

std::array<double,2> TriangleMesh::uv(const Triangle& t,const Hit& hit) const {
    const auto& a=vertices_[t.vertex[0]].uv;
    const auto& b=vertices_[t.vertex[1]].uv;
    const auto& c=vertices_[t.vertex[2]].uv;
    return {a[0]+hit.u*(b[0]-a[0])+hit.v*(c[0]-a[0]),
            a[1]+hit.u*(b[1]-a[1])+hit.v*(c[1]-a[1])};
}

double TriangleMesh::light_gain(const Triangle& t,const Hit& hit) const {
    if(vertex_light_.empty()) {
        const Vec3 a=point(t.vertex[0]);
        const Vec3 normal=normalized(cross(point(t.vertex[1])-a,point(t.vertex[2])-a));
        return .80+.15*std::max(0.,normal.z)+.09*std::abs(normal.y);
    }
    const double a=vertex_light_[t.vertex[0]];
    return a+hit.u*(vertex_light_[t.vertex[1]]-a)+hit.v*(vertex_light_[t.vertex[2]]-a);
}

double TriangleMesh::texture_lod(const Hit& hit,int width,int height,Vec3 ray,Vec3 dx,Vec3 dy) const {
    const auto& t=triangles_[size_t(hit.triangle)];
    const Vec3 a=point(t.vertex[0]),b=point(t.vertex[1])-a,c=point(t.vertex[2])-a;
    const auto gu=cross(c,ray),gv=cross(ray,b);
    const auto footprint=[&](Vec3 delta) {
        const double du=dot(gu,delta),dv=dot(gv,delta);
        const auto gradient=[&](int axis) {
            const double s=vertices_[t.vertex[0]].uv[axis];
            return (vertices_[t.vertex[1]].uv[axis]-s)*du+(vertices_[t.vertex[2]].uv[axis]-s)*dv;
        };
        return std::hypot(gradient(0)*width,gradient(1)*height);
    };
    const double det=std::abs(dot(b,gu));
    return det>0?std::log2(std::max(1.,std::max(footprint(dx),footprint(dy))*hit.distance/det)):0;
}

double TriangleMesh::intensity(const Hit& hit,const TextureBank& bank,int filter,Vec3 ray,Vec3 dx,Vec3 dy) const {
    const auto& t=triangles_[size_t(hit.triangle)];
    const auto& material=materials_[groups_[t.group]];
    if(material.emissive>0.75) return 250;
    double gray=material.gray;
    if(material.texture>=0) {
        const auto [u,v]=uv(t,hit);
        const auto& texture=bank.textures[size_t(material.texture)];
        const auto& base=texture.levels.front();
        const double lod=filter==2?texture_lod(hit,base.width,base.height,ray,dx,dy):0;
        gray*=texture.sample(u,v,lod,filter,false)/255;
    }
    return gray*light_gain(t,hit)+std::min(70.,70.*material.emissive);
}

std::array<uint8_t,3> TriangleMesh::color(const Hit& hit,const Colors& colors,int filter,bool distance_shading,Vec3 ray,Vec3 dx,Vec3 dy) const {
    const auto& t=triangles_[size_t(hit.triangle)];
    const auto index=groups_[t.group];
    const auto& material=materials_[index];
    std::array<double,3> texture{255.,255.,255.};
    if(material.texture>=0) {
        const auto [u,v]=uv(t,hit);
        const size_t layer=size_t(material.texture);
        const auto& base=colors.textures[layer];
        if(filter==2 && !colors.mipmaps.empty()) {
            const auto& levels=colors.mipmaps[layer];
            const double lod=std::min(double(levels.size()),texture_lod(hit,base.width,base.height,ray,dx,dy));
            const size_t i=size_t(lod);
            texture=(i?levels[i-1]:base).sample(u,v,1);
            if(lod>i) {
                const auto next=levels[i].sample(u,v,1);
                for(int c=0;c<3;++c) texture[c]+=(lod-i)*(next[c]-texture[c]);
            }
        } else texture=base.sample(u,v,filter);
    }
    const double gain=light_gain(t,hit);
    const double emission=std::min(70.,70.*material.emissive);
    const double attenuation=distance_shading?std::clamp(1-.02*hit.distance,.75,1.0):1.;
    std::array<uint8_t,3> rgb{};
    for(size_t c=0;c<rgb.size();++c) {
        const double value=material.emissive>.75?250.:texture[c]*colors.materials[index][c]/255.*gain+emission;
        rgb[c]=uint8_t(std::clamp(std::lround(attenuation*value),0L,255L));
    }
    return rgb;
}
} // namespace vio
