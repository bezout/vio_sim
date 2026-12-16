#include "viosim/renderer.hpp"
#include "viosim/lab_room.hpp"
#include "viosim/xvisio_office.hpp"
namespace vio {
Image8 finish_image(std::vector<float> values,const Config& c,uint64_t seed,size_t camera) {
    gaussian_blur(values,c.width,c.height,std::hypot(c.sensor_blur,c.extra_blur));
    Noise noise(seed);
    Image8 image{c.width,c.height,std::vector<uint8_t>(values.size())};
    const double gain=c.camera_gain.at(camera);
    for(size_t i=0;i<values.size();++i) {
        double v=std::clamp((values[i]-127.5)*c.contrast+127.5,0.,255.)*c.brightness*gain;
        if(c.vignette>0) {
            const double x=2*(i%c.width+.5)/c.width-1,y=2*(i/c.width+.5)/c.height-1;
            v*=1-.5*c.vignette*(x*x+y*y);
        }
        if(c.image_noise>0 || c.shot_noise>0)
            v+=std::sqrt(c.image_noise*c.image_noise+c.shot_noise*c.shot_noise*v)*noise.normal();
        if(c.response_gamma!=1) v=255*std::pow(std::max(0.,v)/255,1/c.response_gamma);
        image.data[i]=uint8_t(std::clamp(std::round(v),0.,255.));
    }
    return image;
}

Image8 render(const Camera& cam,const Scene& scene,const TextureBank& bank,const Pose& center,const Config& cfg,uint64_t seed,size_t camera,CameraMotion motion) {
    const int w=cam.width,h=cam.height,ss=cam.samples,sw=w*ss;
    const bool office=scene.name=="xvisio_office";
    const bool lab=scene.name=="lab_room";
    const int filter=cfg.filter_mode();
    std::vector<float> values(size_t(w)*h);
    const auto groups=group_scene_boxes(scene.boxes);
    // Each render invocation owns one image. There are no locks or allocations in this pixel loop.
    const int nt=cfg.temporal_samples();
    for(int y=0;y<h;++y) for(int t=0;t<nt;++t) {
        const double dt=.001*(cfg.readout_ms*((y+.5)/h-.5)+cfg.exposure_ms*((t+.5)/nt-.5));
        const Pose pose=dt==0?center:motion.at(center,dt);
        for(int x=0;x<w;++x) {
            double sum=0;
            for(int sy=0;sy<ss;++sy) for(int sx=0;sx<ss;++sx) {
                const auto& ray=cam.rays[size_t(y*ss+sy)*sw+x*ss+sx];
                if(cam.kbcm && !std::isfinite(ray.d.z)) continue;
                const Vec3 d=pose.R*Vec3(ray.d); const Hit hit=scene.trace(pose.p,d,groups);
                if(hit.object<0) continue;
                if(scene.mesh) {
                    double intensity=scene.mesh->intensity(hit,bank,filter,d,pose.R*Vec3(ray.dx),pose.R*Vec3(ray.dy));
                    if(cfg.distance_shading) intensity*=std::clamp(1-.02*hit.distance,.75,1.0);
                    sum+=intensity;
                    continue;
                }
                const Material m=scene.material(hit); double intensity=m.value;
                if(m.texture>=0) {
                    const auto axes=Scene::uv_axes(hit.face);
                    const double u=hit.point[axes[0]]*m.us+m.uo,v=hit.point[axes[1]]*m.vs+m.vo;
                    const auto& texture=bank.textures[size_t(m.texture)]; double lod=0;
                    if(filter==2) {
                        const int normal_axis=hit.face/2;
                        if(std::abs(d[normal_axis])>1e-10) {
                            const Vec3 ddx=pose.R*Vec3(ray.dx),ddy=pose.R*Vec3(ray.dy);
                            // Ray-plane differentials give the UV footprint, including grazing angles.
                            const Vec3 px=(ddx-d*(ddx[normal_axis]/d[normal_axis]))*hit.distance;
                            const Vec3 py=(ddy-d*(ddy[normal_axis]/d[normal_axis]))*hit.distance;
                            const double tw=texture.levels.front().width*m.us,th=texture.levels.front().height*m.vs;
                            const double rho=std::max(std::hypot(px[axes[0]]*tw,px[axes[1]]*th),std::hypot(py[axes[0]]*tw,py[axes[1]]*th));
                            lod=std::log2(std::max(rho,1.0));
                        } else lod=double(texture.levels.size()-1);
                    }
                    intensity=texture.sample(u,v,lod,filter,m.repeat);
                }
                if(office) intensity=xvisio_office_radiance(scene,bank,hit,m,intensity);
                if(lab) intensity=lab_room_radiance(hit,pose.p,intensity,cfg.lab_reflections);
                if(cfg.distance_shading) intensity*=std::clamp(1-.02*hit.distance,.75,1.0);
                sum+=intensity;
            }
            const double vignette=lab?lab_room_vignette(cam,x,y,cfg.lab_vignette):1.0;
            values[size_t(y)*w+x]+=float(sum/(ss*ss*nt)*vignette);
        }
    }
    auto image=finish_image(std::move(values),cfg,seed,camera);
    if(cam.kbcm) for(size_t i=0;i<image.data.size();++i) if(!cam.valid[i]) image.data[i]=0;
    return image;
}
GeometryRenderer::GeometryRenderer(const Camera& camera)
    : width_(camera.width),height_(camera.height) {
    rays_.reserve(size_t(width_)*height_);
    for(int y=0;y<height_;++y) for(int x=0;x<width_;++x)
        rays_.push_back(camera.unproject(x,y));
}
template<typename Store>
void GeometryRenderer::trace(const Scene& scene,const Pose& pose,Store store) const {
    const auto groups=group_scene_boxes(scene.boxes);
    for(size_t i=0;i<rays_.size();++i) {
        const auto& ray=rays_[i];
        if(!std::isfinite(ray.z)) continue;
        const auto h=scene.trace(pose.p,pose.R*ray,groups);
        if(h.object>=0) store(i,ray,h);
    }
}
int surface_id_png_depth(const Scene& scene) {
    return surface_id_png_depth(scene.mesh?scene.mesh->surface_count():scene.boxes.size());
}
int surface_id_png_depth(size_t objects) {
    // The room and each object reserve six consecutive IDs. Zero denotes a miss.
    if(objects < std::numeric_limits<uint8_t>::max()/6) return 8;
    if(objects < std::numeric_limits<uint16_t>::max()/6) return 16;
    throw std::invalid_argument("Surface IDs exceed the 16-bit PNG capacity (10921 objects plus the room)");
}
GeometryImage GeometryRenderer::render_geometry(const Scene& scene,const Pose& pose) const {
    const int bits=surface_id_png_depth(scene);
    GeometryImage g{std::vector<float>(rays_.size()),{width_,height_,bits,std::vector<uint16_t>(rays_.size())}};
    trace(scene,pose,[&](size_t i,const Vec3&,const Hit& hit) {
        g.range[i]=float(hit.distance);
        g.surface_id.data[i]=uint16_t(1+6*hit.object+hit.face);
    });
    return g;
}
std::vector<float> GeometryRenderer::render_depth(const Scene& scene,const Pose& pose) const {
    std::vector<float> depth(rays_.size());
    trace(scene,pose,[&](size_t i,const Vec3& ray,const Hit& hit) {
        if(ray.z>0) depth[i]=float(hit.distance*ray.z);
    });
    return depth;
}
RgbdImage GeometryRenderer::render_rgbd(const Scene& scene,const Pose& pose,const Config& config,
                                       const TriangleMesh::Colors& colors,bool with_depth) const {
    const size_t count=rays_.size();
    RgbdImage frame{{width_,height_,std::vector<std::array<uint8_t,3>>(count)},{}};
    if(with_depth) frame.depth.resize(count);
    const int filter=config.filter_mode();
    trace(scene,pose,[&](size_t i,const Vec3& ray,const Hit& hit) {
        Vec3 dx{},dy{};
        if(filter==2) {
            const bool right=i%width_+1<size_t(width_),below=i+width_<count;
            dx=pose.R*((rays_[right?i+1:i-1]-ray)*(right?1:-1));
            dy=pose.R*((rays_[below?i+width_:i-width_]-ray)*(below?1:-1));
            if(!std::isfinite(dx.z)) dx={};
            if(!std::isfinite(dy.z)) dy={};
        }
        frame.rgb.data[i]=scene.mesh->color(hit,colors,filter,config.distance_shading,pose.R*ray,dx,dy);
        if(with_depth && ray.z>0) frame.depth[i]=float(hit.distance*ray.z);
    });
    return frame;
}
GeometryImage render_geometry(const Camera& cam,const Scene& scene,const Pose& pose) {
    return GeometryRenderer(cam).render_geometry(scene,pose);
}
std::vector<float> render_depth(const Camera& cam,const Scene& scene,const Pose& pose) {
    return GeometryRenderer(cam).render_depth(scene,pose);
}
} // namespace vio
