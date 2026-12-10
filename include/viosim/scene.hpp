#pragma once
#include "math.hpp"
#include "image.hpp"
#include <array>
#include <limits>
#include <memory>
#include <string>
#include <vector>
namespace vio {
struct AABB { Vec3 lo,hi; };
struct Material { int texture=-1; double value=160,us=1,vs=1,uo=0,vo=0; bool repeat=true; };
struct Decal { double u0,u1,v0,v1; Material material; };
struct Surface { Material base; std::vector<Decal> decals; };
enum class BoxShape { Cuboid=0, Ellipsoid=1, EllipticCylinder=2, Capsule=3 };
struct Box {
    AABB bounds; int texture;
    std::array<int,6> face_textures{{-1,-1,-1,-1,-1,-1}};
    // Scene annotation for truth and top-face tiling; never sent to SLAM.
    int support_kind=0; // 0 obstacle, 1 floor/landing, 2 stair tread
    BoxShape shape=BoxShape::Cuboid;
    Vec3 capsule_start{},capsule_end{};
    double capsule_radius=0;
};
Box make_capsule(Vec3 start,Vec3 end,double radius,int texture);
struct TraceGroup { AABB bounds; size_t end; }; // exclusive object index in boxes
std::vector<TraceGroup> group_scene_boxes(const std::vector<Box>& boxes);
struct Hit { double distance=std::numeric_limits<double>::infinity(); int object=-1,face=-1; Vec3 point; int triangle=-1; double u=0,v=0; };
class TriangleMesh;
struct Scene {
    std::string name; AABB room; Vec3 anchor;
    std::array<Surface,6> walls;
    std::vector<Box> boxes;
    // Keep facade photographs upright when seen from outside a box.
    bool upright_box_photos=false;
    std::shared_ptr<const TriangleMesh> mesh;
    bool safe(Vec3 point,double margin) const;
    Hit trace(Vec3 origin,Vec3 ray) const;
    // Groups are a snapshot of boxes for the current batch of rays.
    Hit trace(Vec3 origin,Vec3 ray,const std::vector<TraceGroup>& groups) const;
    Material material(const Hit&) const;
    double support_height(Vec3 point,int& kind) const;
    static std::array<int,2> uv_axes(int face);
};
Scene make_scene(const std::string&,const std::filesystem::path& assets={});
Vec3 surface_normal(const Scene&,const Hit&);
bool intersect_box(const AABB&,Vec3 origin,Vec3 ray,double& near,double& far,int& near_face,int& far_face);
} // namespace vio
