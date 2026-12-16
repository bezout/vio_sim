#pragma once

#include "renderer.hpp"

#include <memory>
#include <string>
#include <vector>

namespace vio {

class GpuRenderer {
public:
    GpuRenderer(const Camera&,const Scene&,const TextureBank&,const Config&);
    GpuRenderer(const std::vector<Camera>&,const Scene&,const TextureBank&,const Config&);
    ~GpuRenderer();
    GpuRenderer(const GpuRenderer&)=delete;
    GpuRenderer& operator=(const GpuRenderer&)=delete;

    std::vector<Image8> render(const std::vector<Pose>&,const std::vector<uint64_t>&,
                             const std::vector<size_t>& cameras={},std::vector<GeometryImage>* geometry=nullptr,
                             const std::vector<CameraMotion>& motion={}) const;
    const std::string& device_name() const;
    std::string profile() const;
    void prepare_rgbd(const Camera&,size_t calibration_index,const Scene&,const std::filesystem::path& color_directory);
    RgbdImage render_rgbd(const Pose&,bool rgb,bool depth) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace vio
