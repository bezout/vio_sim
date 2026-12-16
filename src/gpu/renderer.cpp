#include "viosim/gpu_renderer.hpp"
#include "viosim/xvisio_office.hpp"
#include "postprocess_shader.hpp"
#include "mesh_shader.hpp"
#include "camera_shader.hpp"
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

#include "resources.hpp"

namespace vio {

#ifdef VIOSIM_HAVE_EGL_OPENGL
namespace {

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

} // namespace

struct GpuRenderer::Impl : private gpu::Resources {
    GLuint program=0,texture_array=0,output_texture=0;
    GLuint rgbd_program=0,rgbd_center_rays=0,rgbd_colors=0,rgbd_rgb=0,rgbd_depth=0;
    std::vector<GLuint> gray_maps,rgb_maps;
    std::vector<std::vector<uint8_t>> kb_masks;
    GLuint range_texture=0,id_texture=0;
    GLint geometry_location=-1;
    size_t surface_count=0;
    GLuint rgbd_ray_buffer=0;
    size_t rgbd_calibration=0;
    std::filesystem::path rgbd_directory;
    bool rgbd_ready=false;
    GLint rgbd_with_rgb=-1,rgbd_with_depth=-1;
    std::array<GLint,4> rgbd_pose{};
    std::array<int,3> mesh_offsets{};
    // The box shader stores geometry and materials. The mesh shader stores
    // BVH nodes and triangle data in the same two binding slots.
    std::array<GLuint,2> scene_buffers{};
    GLuint post_program=0,blur_texture=0,byte_texture=0,kernel_buffer=0;
    GLint post_pass=-1,post_seeds=-1,post_gains=-1;
    GLint velocity_location=-1,omega_location=-1;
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
        const gpu::CurrentContext active_context(context);
        load_functions();
        const char* renderer=reinterpret_cast<const char*>(GetString(GL_RENDERER));
        name=renderer?renderer:"unknown OpenGL renderer";
        if(software_renderer(name) && std::getenv("VIOSIM_ALLOW_SOFTWARE_GPU")==nullptr)
            throw std::runtime_error("OpenGL renderer is software ("+name+")");
        std::string source=compute_preamble;
        if(camera.kbcm) source.insert(source.find('\n')+1,"#define KBCM\n");
        if(config.moving_shutter()) source.insert(source.find('\n')+1,"#define MOVING_SHUTTER\n");
        if(mesh_scene) {
            source.insert(source.find('\n')+1,"#define TRIANGLE_MESH\n#define MESH_MAX_TREE_DEPTH "+
                std::to_string(GpuMeshData::max_tree_depth)+"\n");
            source.insert(source.find('\n')+1,"#define MESH_SAMPLES "+std::to_string(camera.samples)+"\n");
            if(config.gpu_anisotropy>1 && config.uses_mipmaps()) {
                GLint64 n=0,limit=0;
                GetInteger64v(GL_NUM_EXTENSIONS,&n);
                for(GLint64 i=0;i<n;++i) {
                    const std::string ext=reinterpret_cast<const char*>(GetStringi(GL_EXTENSIONS,GLuint(i)));
                    if(ext=="GL_EXT_texture_filter_anisotropic" || ext=="GL_ARB_texture_filter_anisotropic") {
                        GetInteger64v(0x84ff,&limit); // GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT
                        break;
                    }
                }
                if(limit<config.gpu_anisotropy) throw std::runtime_error("Requested GPU anisotropy unavailable");
            }
            source+=sampler_source(textures.textures.size())+mesh_shader;
            surface_count=scene.mesh->surface_count();
        }
        source+=compute_body;
        program=build_program(source.c_str());
        UseProgram(program);
        cache_dynamic_uniforms();
        upload_textures(textures); upload_scene(scene); create_output(camera);
        set_static_uniforms(cameras,scene);
        initialize_rays(camera);
        if(config.gpu_postprocess) initialize_postprocess();
        if(const auto error=GetError();error!=GL_NO_ERROR)
            throw std::runtime_error("GPU initialization failed: "+std::to_string(error));
    }

    // Texture indices vary within a workgroup. GLSL 4.30 needs constant
    // sampler indices in that case, so specialize the dispatch for this mesh.
    std::string sampler_source(size_t count) {
        GLint64 limit=0; GetInteger64v(GL_MAX_COMPUTE_TEXTURE_IMAGE_UNITS,&limit);
        if(!count || count>size_t(limit)) throw std::runtime_error("Mesh exceeds GPU texture unit limit");
        std::ostringstream s;
        s<<"layout(binding=0) uniform sampler2D maps["<<count<<"];\n"
          <<"vec3 mesh_sample(int layer,vec2 uv,mat2 grad) { switch(layer) {\n";
        for(size_t i=0;i<count;++i) {
            s<<"case "<<i<<": return ";
            if(config.filter_mode()==0)
                s<<"texelFetch(maps["<<i<<"],ivec2(clamp(uv,0.0,1.0)*vec2(textureSize(maps["<<i<<"],0)-1)),0)";
            else s<<"textureGrad(maps["<<i<<"],uv,grad[0],grad[1])";
            s<<".rgb;\n";
        }
        return s.str()+"} return vec3(0); }\n";
    }

    void upload_map(GLuint name,int w,int h,bool rgb,const void* pixels) {
        const bool mip=config.uses_mipmaps();
        const int levels=mip?1+int(std::log2(std::max(w,h))):1;
        BindTexture(GL_TEXTURE_2D,name);
        TexStorage2D(GL_TEXTURE_2D,levels,rgb?GL_RGB8:GL_R16F,w,h);
        TexSubImage2D(GL_TEXTURE_2D,0,0,0,w,h,rgb?GL_RGB:GL_RED,rgb?GL_UNSIGNED_BYTE:GL_FLOAT,pixels);
        TexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        TexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,mip?GL_LINEAR_MIPMAP_LINEAR:GL_LINEAR);
        TexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);
        TexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
        if(mip && config.gpu_anisotropy>1)
            TexParameteri(GL_TEXTURE_2D,0x84fe,config.gpu_anisotropy); // GL_TEXTURE_MAX_ANISOTROPY_EXT
        if(mip) GenerateMipmap(GL_TEXTURE_2D);
    }

    void bind_maps(const std::vector<GLuint>& maps) {
        for(size_t i=0;i<maps.size();++i) {
            ActiveTexture(GL_TEXTURE0+GLenum(i));BindTexture(GL_TEXTURE_2D,maps[i]);
        }
        ActiveTexture(GL_TEXTURE0);
    }

    void upload_textures(const TextureBank& bank) {
        if(mesh_scene) {
            gray_maps.resize(bank.textures.size());
            create_textures(GLsizei(gray_maps.size()),gray_maps.data());
            for(size_t i=0;i<gray_maps.size();++i) {
                const auto& image=bank.textures[i].levels.front();
                upload_map(gray_maps[i],image.width,image.height,false,image.data.data());
            }
            return;
        }
        if(bank.textures.empty()) throw std::runtime_error("VioSim texture bank is empty");
        int width=0,height=0;
        for(const auto& texture:bank.textures) {
            width=std::max(width,texture.levels.front().width);
            height=std::max(height,texture.levels.front().height);
        }
        int levels=1;
        for(int size=std::max(width,height);size>1;size/=2) ++levels;
        create_textures(1,&texture_array);BindTexture(GL_TEXTURE_2D_ARRAY,texture_array);
        // All photo layers contain grayscale intensities in [0,255]. R16F retains
        // every input byte exactly and halves the storage for this larger bank.
        const GLenum format=(config.scene=="xvisio_office")?GL_R16F:GL_R32F;
        TexStorage3D(GL_TEXTURE_2D_ARRAY,levels,format,width,height,GLsizei(bank.textures.size()));
        PixelStorei(GL_UNPACK_ALIGNMENT,1);
        for(size_t layer=0;layer<bank.textures.size();++layer) {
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
        const int nearest=config.filter_mode()==0;
        TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MAG_FILTER,nearest?GL_NEAREST:GL_LINEAR);
        TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MIN_FILTER,nearest?GL_NEAREST:(config.uses_mipmaps()?GL_LINEAR_MIPMAP_LINEAR:GL_LINEAR));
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
        create_buffers(GLsizei(scene_buffers.size()),scene_buffers.data());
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
            *4*sizeof(float)*(!mesh_scene && config.uses_mipmaps()?3:1);
        GLint64 limit=0;GetInteger64v(GL_MAX_SHADER_STORAGE_BLOCK_SIZE,&limit);
        // Keep the reference path on devices where the requested table exceeds
        // the per-buffer limit. The profile reports a zero-sized cache.
        const bool cache=config.gpu_precompute_rays && bytes<=size_t(limit);
        create_buffers(GLsizei(calibration_count),ray_buffers.data());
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
        Uniform1f(loc("shot_noise"),float(config.shot_noise));
        Uniform1f(loc("vignette"),float(config.vignette));
        Uniform1f(loc("response_gamma"),float(config.response_gamma));
        post_gains=loc("gain[0]");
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
        create_buffers(1,&kernel_buffer);BindBuffer(GL_SHADER_STORAGE_BUFFER,kernel_buffer);
        BufferData(GL_SHADER_STORAGE_BUFFER,GLsizeiptr(kernel.size()*sizeof(float)),kernel.data(),GL_STATIC_DRAW);
        BindBufferBase(GL_SHADER_STORAGE_BUFFER,0,kernel_buffer);
        create_textures(1,&blur_texture);BindTexture(GL_TEXTURE_2D_ARRAY,blur_texture);
        TexStorage3D(GL_TEXTURE_2D_ARRAY,1,GL_R32F,config.width,config.height,output_layers);
        create_textures(1,&byte_texture);BindTexture(GL_TEXTURE_2D_ARRAY,byte_texture);
        TexStorage3D(GL_TEXTURE_2D_ARRAY,1,GL_R8UI,config.width,config.height,output_layers);
    }

    void postprocess(const std::vector<uint64_t>& seeds,const std::vector<size_t>& cameras) {
        UseProgram(post_program);
        std::array<GLfloat,6> gains{};
        for(size_t i=0;i<seeds.size();++i)
            gains[i]=float(config.camera_gain.at(cameras.empty()?i:cameras[i]));
        Uniform1fv(post_gains,GLsizei(seeds.size()),gains.data());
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
        create_textures(1,&output_texture);BindTexture(GL_TEXTURE_2D_ARRAY,output_texture);
        TexStorage3D(GL_TEXTURE_2D_ARRAY,1,GL_R32F,camera.width,camera.height,output_layers);
        TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MIN_FILTER,GL_NEAREST);TexParameteri(GL_TEXTURE_2D_ARRAY,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
    }

    GLint location(const char* uniform,GLuint shader=0) { GLint result=GetUniformLocation(shader?shader:program,uniform);if(result<0) throw std::runtime_error(std::string("Missing VioSim GPU uniform ")+uniform);return result; }
    void cache_dynamic_uniforms() {
        if(config.moving_shutter()) {
            velocity_location=location("velocity[0]");
            omega_location=location("omega[0]");
        }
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
            if(c.kbcm) {
                kb_masks.push_back(c.valid);
                const GLfloat coeff[]={float(c.distortion[0]),float(c.distortion[1]),float(c.distortion[2]),float(c.distortion[3])};
                Uniform4fv(loc("kb_coeff"),1,coeff);
                Uniform1f(loc("kb_radius"),float(c.kb_radius_max));
                Uniform1f(loc("kb_theta"),float(c.kb_theta_max));
            } else {
                Uniform1f(loc("camera_alpha"),float(c.alpha));Uniform1f(loc("camera_beta"),float(c.beta));
                Uniform1f(loc("camera_xi"),float(c.xi));
            }
            Uniform1f(loc("camera_fx"),float(c.fx));Uniform1f(loc("camera_fy"),float(c.fy));
            Uniform1f(loc("camera_cx"),float(c.cx));Uniform1f(loc("camera_cy"),float(c.cy));
            Uniform1f(loc("camera_eu"),float(c.eu));Uniform1f(loc("camera_ev"),float(c.ev));
        }
        if(config.moving_shutter()) {
            Uniform1f(location("readout_s"),float(config.readout_ms*.001));
            Uniform1f(location("exposure_s"),float(config.exposure_ms*.001));
            Uniform1i(location("temporal_count"),config.temporal_samples());
        }
        Uniform1i(location("image_width"),camera.width);Uniform1i(location("image_height"),camera.height);
        if(!mesh_scene) Uniform1i(location("sample_count"),camera.samples);
        Uniform1i(GetUniformLocation(program,"texture_filter"),config.filter_mode());
        Uniform1i(location("distance_shading"),config.distance_shading?1:0);
        if(mesh_scene) { geometry_location=location("with_geometry"); return; }
        Uniform1i(location("textures_image"),0);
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

    void bind_geometry(bool enabled) {
        Uniform1i(geometry_location,enabled);
        if(!enabled) return;
        const auto bind=[&](GLuint& texture,GLuint unit,GLenum format) {
            if(!texture) {
                create_textures(1,&texture); BindTexture(GL_TEXTURE_2D_ARRAY,texture);
                TexStorage3D(GL_TEXTURE_2D_ARRAY,1,format,config.width,config.height,output_layers);
            }
            BindImageTexture(unit,texture,0,GL_TRUE,0,GL_WRITE_ONLY,format);
        };
        bind(range_texture,1,GL_R32F);
        bind(id_texture,2,GL_R16UI);
    }

    // GL 4.5 reads directly into each final vector, including a partial rig.
    template<class T,class Layer>
    void read_layers(GLuint texture,GLenum format,GLenum type,size_t count,Layer layer) {
        const size_t pixels=size_t(config.width)*config.height;
        std::vector<T> buffer;
        if(!GetTextureSubImage) {
            buffer.resize(pixels*output_layers);
            read_texture(texture,format,type,buffer.data());
        }
        for(size_t i=0;i<count;++i) {
            auto& data=layer(i);
            if(GetTextureSubImage)
                GetTextureSubImage(texture,0,0,0,GLint(i),config.width,config.height,1,format,type,GLsizei(pixels*sizeof(T)),data.data());
            else std::copy_n(buffer.data()+i*pixels,pixels,data.data());
        }
    }

    std::vector<Image8> render(const std::vector<Pose>& poses,const std::vector<uint64_t>& seeds,
                               const std::vector<size_t>& cameras,std::vector<GeometryImage>* geometry,const std::vector<CameraMotion>& motion) {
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
        std::vector<Image8> images;
        images.reserve(poses.size());
        if(config.gpu_postprocess) for(size_t i=0;i<poses.size();++i)
            images.push_back({config.width,config.height,std::vector<uint8_t>(pixels)});
        if(geometry) {
            if(!mesh_scene) throw std::invalid_argument("Invalid GPU geometry scene");
            const int bits=surface_id_png_depth(surface_count);
            geometry->resize(poses.size());
            for(auto& g:*geometry) {
                g.range.resize(pixels);
                g.surface_id={config.width,config.height,bits,std::vector<uint16_t>(pixels)};
            }
        }
        {
            const auto wait_start=profiling?Clock::now():Clock::time_point{};
            std::lock_guard<std::mutex> lock(mutex);
            const auto acquired=profiling?Clock::now():Clock::time_point{};
            if(profiling) timings[0]=ms(wait_start,acquired);
            const gpu::CurrentContext active_context(context);
            UseProgram(program);Uniform1i(camera_count_location,GLint(poses.size()));
            for(size_t i=0;i<poses.size();++i) Uniform1i(camera_indices_location[i],GLint(indices[i]));
            set_pose_uniforms(poses);
            if(config.moving_shutter()) {
                std::array<GLfloat,18> velocity{},omega{};
                for(size_t i=0;i<poses.size() && !motion.empty();++i) for(int j=0;j<3;++j) {
                    velocity[3*i+j]=float(motion.at(i).velocity[j]);
                    omega[3*i+j]=float(motion.at(i).omega[j]);
                }
                Uniform3fv(velocity_location,GLsizei(poses.size()),velocity.data());
                Uniform3fv(omega_location,GLsizei(poses.size()),omega.data());
            }
            if(mesh_scene) { bind_maps(gray_maps); bind_geometry(geometry!=nullptr); }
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
                postprocess(seeds,cameras);
                if(profiling) {
                    timings[1]+=ms(post_start,Clock::now());
                    timings[2]+=profile_gpu_wait(FisheyePostprocess);
                }
            }
            const auto read_start=profiling?Clock::now():Clock::time_point{};
            PixelStorei(GL_PACK_ALIGNMENT,1);
            if(config.gpu_postprocess) {
                read_layers<uint8_t>(byte_texture,GL_RED_INTEGER,GL_UNSIGNED_BYTE,poses.size(),
                    [&](size_t i)->auto& { return images[i].data; });
            } else {
                read_texture(output_texture,GL_RED,GL_FLOAT,all_values.data());
            }
            if(geometry) {
                read_layers<float>(range_texture,GL_RED,GL_FLOAT,poses.size(),
                    [&](size_t i)->auto& { return geometry->at(i).range; });
                read_layers<uint16_t>(id_texture,GL_RED_INTEGER,GL_UNSIGNED_SHORT,poses.size(),
                    [&](size_t i)->auto& { return geometry->at(i).surface_id.data; });
            }
            if(const auto error=GetError();error!=GL_NO_ERROR)
                throw std::runtime_error("GPU render/readback failed: "+std::to_string(error));
            if(profiling) {
                timings[3]=ms(read_start,Clock::now());
            }
        }
        const auto post_start=profiling?Clock::now():Clock::time_point{};
        if(!config.gpu_postprocess) for(size_t camera=0;camera<poses.size();++camera) {
            images.push_back(finish_image(std::vector<float>(all_values.begin()+camera*pixels,all_values.begin()+(camera+1)*pixels),config,seeds[camera],cameras.empty()?camera:cameras[camera]));
        }
        // Mask after blur and read noise, using the exact double-precision domain.
        if(!kb_masks.empty()) for(size_t i=0;i<images.size();++i) {
            const auto& mask=kb_masks.at(indices[i]);
            for(size_t j=0;j<pixels;++j) if(!mask[j]) images[i].data[j]=0;
        }
        if(profiling) {
            const auto end=Clock::now();timings[4]=ms(post_start,end);timings[5]=ms(start,end);
            std::lock_guard<std::mutex> lock(profile_mutex);++profile_count;
            for(size_t i=0;i<timings.size();++i) { profile_sum[i]+=timings[i];profile_max[i]=std::max(profile_max[i],timings[i]); }
        }
        return images;
    }

    void upload_rgb_atlas(const TriangleMesh::Colors& colors) {
        std::vector<std::array<float,4>> metadata;
        for(const auto& m:colors.materials)
            metadata.push_back({m[0]/255.f,m[1]/255.f,m[2]/255.f,0});
        release_textures(rgb_maps);
        rgb_maps.resize(colors.textures.size());
        create_textures(GLsizei(rgb_maps.size()),rgb_maps.data());
        PixelStorei(GL_UNPACK_ALIGNMENT,1);
        for(size_t i=0;i<rgb_maps.size();++i) {
            const auto& image=colors.textures[i];
            upload_map(rgb_maps[i],image.width,image.height,true,image.data.data());
        }
        if(!rgbd_colors) create_buffers(1,&rgbd_colors);
        BindBuffer(GL_SHADER_STORAGE_BUFFER,rgbd_colors);
        BufferData(GL_SHADER_STORAGE_BUFFER,GLsizeiptr(metadata.size()*sizeof(metadata.front())),metadata.data(),GL_STATIC_DRAW);
    }

    void prepare_rgbd(const Camera& camera,size_t calibration,const Scene& scene,const std::filesystem::path& colors) {
        std::lock_guard<std::mutex> lock(mutex);
        if(rgbd_ready && rgbd_calibration==calibration && rgbd_directory==colors) return;
        if(!rgbd_ready) rgbd_directory.clear();
        rgbd_ready=false;
        const gpu::CurrentContext active_context(context);
        const std::string source="#version 430\n#define RGBD\n#define MESH_MAX_TREE_DEPTH "+
            std::to_string(GpuMeshData::max_tree_depth)+"\nuniform int texture_filter;\n"+sampler_source(gray_maps.size())+mesh_shader+rgbd_shader;
        if(!rgbd_program) rgbd_program=build_program(source.c_str());
        UseProgram(rgbd_program);
        const auto loc=[&](const char* name){return location(name,rgbd_program);};
        set_mesh_uniforms(rgbd_program);
        Uniform1i(loc("width"),camera.width);
        Uniform1i(loc("height"),camera.height);
        Uniform1i(GetUniformLocation(rgbd_program,"texture_filter"),config.filter_mode());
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
            if(!rgbd_center_rays) create_buffers(1,&rgbd_center_rays);
            BindBuffer(GL_SHADER_STORAGE_BUFFER,rgbd_center_rays);
            BufferData(GL_SHADER_STORAGE_BUFFER,GLsizeiptr(rays.size()*sizeof(rays.front())),rays.data(),GL_STATIC_DRAW);
            rgbd_ray_buffer=rgbd_center_rays;
        }
        const auto allocate=[&](GLuint& texture,GLenum format) {
            if(texture) return;
            create_textures(1,&texture);
            BindTexture(GL_TEXTURE_2D_ARRAY,texture);
            TexStorage3D(GL_TEXTURE_2D_ARRAY,1,format,camera.width,camera.height,1);
        };
        if(!colors.empty()) {
            if(colors!=rgbd_directory || rgb_maps.empty()) upload_rgb_atlas(scene.mesh->load_colors(colors,false));
            allocate(rgbd_rgb,GL_RGBA8);
        }
        allocate(rgbd_depth,GL_R32F);
        if(const auto error=GetError();error!=GL_NO_ERROR)
            throw std::runtime_error("Cannot initialize VioSim RGB-D GPU storage, GL error "+std::to_string(error));
        rgbd_calibration=calibration;
        rgbd_directory=colors;
        rgbd_ready=true;
    }

    RgbdImage render_rgbd(const Pose& pose,bool rgb,bool depth) {
        const size_t count=size_t(config.width)*config.height;
        RgbdImage result;
        if(rgb) result.rgb={config.width,config.height,std::vector<std::array<uint8_t,3>>(count)};
        if(depth) result.depth.resize(count);
        {
            std::lock_guard<std::mutex> lock(mutex);
            if(!rgbd_ready || (rgb && rgbd_directory.empty()))
                throw std::logic_error("RGB-D output requested without preparing its GPU resources");
            const gpu::CurrentContext active_context(context);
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
            bind_maps(rgb_maps);
            BindBufferBase(GL_SHADER_STORAGE_BUFFER,0,rgbd_ray_buffer);
            BindBufferBase(GL_SHADER_STORAGE_BUFFER,1,rgbd_colors);
            bind_scene_buffers();
            BindImageTexture(0,rgbd_rgb,0,GL_TRUE,0,GL_WRITE_ONLY,GL_RGBA8);
            BindImageTexture(1,rgbd_depth,0,GL_TRUE,0,GL_WRITE_ONLY,GL_R32F);
            DispatchCompute(GLuint((config.width+7)/8),GLuint((config.height+7)/8),1);
            // RGB readback converts RGBA8 to RGB. Drivers can use a texture
            // fetch for that conversion, which must see this dispatch's stores.
            MemoryBarrier(GL_TEXTURE_UPDATE_BARRIER_BIT|GL_TEXTURE_FETCH_BARRIER_BIT);
            if(config.profile_render) profile_gpu_wait(rgb?(depth?RgbTofRender:RgbRender):TofRender);
            PixelStorei(GL_PACK_ALIGNMENT,1);
            if(rgb) read_texture(rgbd_rgb,GL_RGB,GL_UNSIGNED_BYTE,result.rgb.data.data());
            if(depth) read_texture(rgbd_depth,GL_RED,GL_FLOAT,result.depth.data());
        }
        return result;
    }

};

GpuRenderer::GpuRenderer(const Camera& camera,const Scene& scene,const TextureBank& textures,const Config& config)
    :GpuRenderer(std::vector<Camera>{camera},scene,textures,config) {}
GpuRenderer::GpuRenderer(const std::vector<Camera>& cameras,const Scene& scene,const TextureBank& textures,const Config& config)
    :impl_(std::make_unique<Impl>(cameras,scene,textures,config)) {}
GpuRenderer::~GpuRenderer()=default;
std::vector<Image8> GpuRenderer::render(const std::vector<Pose>& poses,const std::vector<uint64_t>& seeds,const std::vector<size_t>& cameras,std::vector<GeometryImage>* geometry,const std::vector<CameraMotion>& motion) const { return impl_->render(poses,seeds,cameras,geometry,motion); }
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
std::vector<Image8> GpuRenderer::render(const std::vector<Pose>&,const std::vector<uint64_t>&,const std::vector<size_t>&,std::vector<GeometryImage>*,const std::vector<CameraMotion>&) const { throw std::runtime_error("VioSim GPU renderer is not available in this build"); }
const std::string& GpuRenderer::device_name() const { static const std::string empty;return empty; }

#endif

} // namespace vio
