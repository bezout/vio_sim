#pragma once
#include "camera.hpp"
#include "mesh_scene.hpp"
namespace vio {
struct RgbdImage { RgbImage rgb; std::vector<float> depth; };
struct GeometryImage { std::vector<float> range; SurfaceIdImage surface_id; };
int surface_id_png_depth(const Scene&);
Image8 render(const Camera&,const Scene&,const TextureBank&,const Pose&,const Config&,uint64_t seed);

class GeometryRenderer {
public:
    explicit GeometryRenderer(const Camera&);
    GeometryImage render_geometry(const Scene&,const Pose&) const;
    std::vector<float> render_depth(const Scene&,const Pose&) const;
    RgbdImage render_rgbd(const Scene&,const Pose&,const Config&,const TriangleMesh::Colors&,bool with_depth) const;

private:
    template<typename Store>
    void trace(const Scene&,const Pose&,Store) const;

    int width_,height_;
    std::vector<Vec3> rays_;
};

GeometryImage render_geometry(const Camera&,const Scene&,const Pose&);
// Optical-axis depth in metres, with zero for missing or rear-facing samples.
std::vector<float> render_depth(const Camera&,const Scene&,const Pose&);
} // namespace vio
