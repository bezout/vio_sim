#include "viosim/renderer.hpp"
#include <png.h>
#include <chrono>
#include <fstream>
#include <iostream>

namespace {
using namespace vio;
namespace fs=std::filesystem;

struct TestDirectory {
    fs::path path;
    explicit TestDirectory(const fs::path& parent) {
        path=parent/("viosim-surface-ids-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::create_directory(path);
    }
    ~TestDirectory() { std::error_code error;fs::remove_all(path,error); }
};

std::vector<char> bytes(const fs::path& path) {
    std::ifstream input(path,std::ios::binary);
    return {std::istreambuf_iterator<char>(input),std::istreambuf_iterator<char>()};
}

void check_export(const GeometryRenderer& renderer,Scene scene,const fs::path& root,int boxes,int bits) {
    // Only the last box is in the center of the image. Its top face is face 5.
    scene.boxes.resize(boxes,Box{{{3,3,0},{4,4,1}},FLOOR});
    scene.boxes.back().bounds={{-.4,-.4,0},{.4,.4,1}};
    const Pose camera_pose{{0,0,3},rx(pi)};
    const auto ids=renderer.render_geometry(scene,camera_pose).surface_id;
    const auto center=size_t(ids.height/2)*ids.width+ids.width/2;
    if(ids.png_bit_depth!=bits || ids.data[center]!=6*(boxes+1))
        throw std::runtime_error("Wrong surface-ID format or top face ID");
    const auto path=root/"ids.png";
    write_png(path,ids);

    png_image png{};
    png.version=PNG_IMAGE_VERSION;
    if(!png_image_begin_read_from_file(&png,path.string().c_str())) throw std::runtime_error(png.message);
    if(((png.format&PNG_FORMAT_FLAG_LINEAR)!=0)!=(bits==16))
        throw std::runtime_error("Incorrect PNG bit depth");
    if(bits==8) {
        png_image_free(&png);
        const Image8 expected{ids.width,ids.height,{ids.data.begin(),ids.data.end()}};
        write_png(root/"old.png",expected);
        if(bytes(path)!=bytes(root/"old.png") || read_png(path).data!=expected.data)
            throw std::runtime_error("The 8-bit surface-ID PNG differs from the original encoding");
    } else {
        png.format=PNG_FORMAT_LINEAR_Y;
        std::vector<uint16_t> decoded(ids.data.size());
        if(!png_image_finish_read(&png,nullptr,decoded.data(),0,nullptr)) throw std::runtime_error(png.message);
        png_image_free(&png);
        if(decoded!=ids.data) throw std::runtime_error("16-bit PNG did not preserve the exact integer IDs");
    }
}
}

int main(int argc,char** argv) {
    using namespace vio;
    try {
        if(argc!=2) throw std::runtime_error("Expected a writable test directory");
        TestDirectory scratch(argv[1]);
        Config config;config.width=32;config.height=24;config.samples=1;
        const Camera camera(config,false);
        const GeometryRenderer renderer(camera);
        Scene scene;scene.room={{-6,-6,-2},{6,6,6}};
        check_export(renderer,scene,scratch.path,41,8);
        check_export(renderer,scene,scratch.path,42,16);
        scene.boxes.resize(10921);
        if(surface_id_png_depth(scene)!=16) throw std::runtime_error("16-bit capacity boundary");
        scene.boxes.emplace_back();
        try {
            renderer.render_geometry(scene,Pose{});
        } catch(const std::invalid_argument&) {
            std::cout<<"8-bit and 16-bit PNG surface IDs passed\n";
            return 0;
        }
        throw std::runtime_error("More than 16 bits of surface IDs were accepted");
    } catch(const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
}
