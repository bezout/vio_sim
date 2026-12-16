#pragma once
#include "scene.hpp"

namespace vio {
struct GpuMeshData {
    static constexpr int max_tree_depth=24;
    std::vector<std::array<float,4>> nodes, geometry;
    int triangle_offset, material_offset, uv_offset;
};

class TriangleMesh {
public:
    struct Colors {
        std::vector<RgbImage> textures;
        std::vector<std::vector<RgbImage>> mipmaps;
        std::vector<std::array<uint8_t,3>> materials;
    };
    explicit TriangleMesh(const std::filesystem::path& file);
    Colors load_colors(const std::filesystem::path& directory,bool mipmaps=true) const;
    GpuMeshData gpu_data() const;
    Hit trace(Vec3 origin,Vec3 direction) const;
    bool clear(Vec3 point,double margin) const;
    double intensity(const Hit&,const TextureBank&,int filter,Vec3 ray={},Vec3 dx={},Vec3 dy={}) const;
    std::array<uint8_t,3> color(const Hit&,const Colors&,int filter,bool distance_shading,Vec3 ray={},Vec3 dx={},Vec3 dy={}) const;
    int texture_count() const { return texture_count_; }
    size_t surface_count() const { return groups_.size(); }

private:
    struct Vertex { float position[3], uv[2]; };
    struct Triangle { uint32_t vertex[3], group; };
    struct Appearance { int32_t texture; float gray, emissive; };
    struct Node { AABB bounds; uint32_t begin,end,right=0; int axis=0; };
    std::vector<Vertex> vertices_;
    std::vector<float> vertex_light_;
    std::vector<Triangle> triangles_;
    std::vector<uint32_t> groups_;
    std::vector<Appearance> materials_;
    std::vector<Node> nodes_;
    int texture_count_;
    uint32_t build(uint32_t begin,uint32_t end,int depth);
    Vec3 point(uint32_t i) const;
    std::array<double,2> uv(const Triangle&,const Hit&) const;
    double texture_lod(const Hit&,int width,int height,Vec3 ray,Vec3 dx,Vec3 dy) const;
    double light_gain(const Triangle&,const Hit&) const;
};

} // namespace vio
