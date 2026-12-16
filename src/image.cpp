#include "viosim/image.hpp"
#include "viosim/mesh_scene.hpp"
#include "viosim/xvisio_office.hpp"
#include <png.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace vio {
template<typename Image>
static Image read_png_as(const std::filesystem::path& file,png_uint_32 format) {
    png_image image{}; image.version=PNG_IMAGE_VERSION;
    const auto name=file.string();
    if(!png_image_begin_read_from_file(&image,name.c_str())) throw std::runtime_error("Cannot open PNG: "+name+": "+image.message);
    image.format=format;
    if(image.width>16384 || image.height>16384 || uint64_t(image.width)*image.height>100000000) {
        png_image_free(&image); throw std::runtime_error("Texture dimensions are too large");
    }
    using Pixels=decltype(Image::data);
    Image result{int(image.width),int(image.height),Pixels(size_t(image.width)*image.height)};
    if(!png_image_finish_read(&image,nullptr,result.data.data(),0,nullptr)) {
        const std::string error=image.message; png_image_free(&image); throw std::runtime_error("Cannot decode PNG: "+error);
    }
    png_image_free(&image); return result;
}
Image8 read_png(const std::filesystem::path& file) {
    return read_png_as<Image8>(file,PNG_FORMAT_GRAY);
}
RgbImage read_rgb_png(const std::filesystem::path& file) {
    return read_png_as<RgbImage>(file,PNG_FORMAT_RGB);
}
std::array<double,3> RgbImage::sample(double u,double v,int filter) const {
    u=std::clamp(u,0.,1.); v=std::clamp(v,0.,1.);
    std::array<double,3> value{};
    if(filter==0) {
        const auto& pixel=data[size_t(v*(height-1))*width+size_t(u*(width-1))];
        std::copy(pixel.begin(),pixel.end(),value.begin());
        return value;
    }
    const double x=std::clamp(u*width-.5,0.,double(width-1));
    const double y=std::clamp(v*height-.5,0.,double(height-1));
    const int x0=int(x),x1=std::min(x0+1,width-1),y0=int(y),y1=std::min(y0+1,height-1);
    const auto& a=data[size_t(y0)*width+x0];
    const auto& b=data[size_t(y0)*width+x1];
    const auto& c=data[size_t(y1)*width+x0];
    const auto& d=data[size_t(y1)*width+x1];
    for(size_t channel=0;channel<3;++channel) {
        const double top=a[channel]+(x-x0)*(b[channel]-a[channel]);
        const double bottom=c[channel]+(x-x0)*(d[channel]-c[channel]);
        value[channel]=top+(y-y0)*(bottom-top);
    }
    return value;
}
static void write_gray_png(const std::filesystem::path& file,int width,int height,int bits,
                           const uint8_t* pixels,int compression) {
    const auto name=file.string();
    // Allocate C++ containers before setjmp; libpng cannot jump over their construction.
    std::vector<png_bytep> rows(static_cast<size_t>(height));
    const size_t stride=size_t(width)*(bits/8);
    for(int y=0;y<height;++y) rows[size_t(y)]=const_cast<png_bytep>(pixels+size_t(y)*stride);
    FILE* f=std::fopen(name.c_str(),"wb"); if(!f) throw std::runtime_error("Cannot create PNG: "+name);
    png_structp png=png_create_write_struct(PNG_LIBPNG_VER_STRING,nullptr,nullptr,nullptr);
    if(!png) { std::fclose(f); throw std::runtime_error("png_create_write_struct failed"); }
    png_infop info=png_create_info_struct(png);
    if(!info) { png_destroy_write_struct(&png,nullptr); std::fclose(f); throw std::runtime_error("png_create_info_struct failed"); }
    if(setjmp(png_jmpbuf(png))) { png_destroy_write_struct(&png,&info); std::fclose(f); throw std::runtime_error("PNG write failed: "+name); }
    png_init_io(png,f);
    png_set_IHDR(png,info,png_uint_32(width),png_uint_32(height),bits,PNG_COLOR_TYPE_GRAY,PNG_INTERLACE_NONE,PNG_COMPRESSION_TYPE_BASE,PNG_FILTER_TYPE_BASE);
    png_set_compression_level(png,compression);
    png_set_filter(png,PNG_FILTER_TYPE_BASE,PNG_FILTER_SUB);
    png_write_info(png,info); png_write_image(png,rows.data()); png_write_end(png,nullptr);
    png_destroy_write_struct(&png,&info);
    if(std::fclose(f)!=0) throw std::runtime_error("Failed to close PNG: "+name);
}
void write_png(const std::filesystem::path& file,const Image8& image,int compression) {
    if(image.data.size()!=size_t(image.width)*image.height) throw std::runtime_error("Invalid image size for PNG writer");
    write_gray_png(file,image.width,image.height,8,image.data.data(),compression);
}
void write_png(const std::filesystem::path& file,const SurfaceIdImage& image,int compression) {
    if(image.data.size()!=size_t(image.width)*image.height) throw std::runtime_error("Invalid surface-ID image size");
    std::vector<uint8_t> pixels;
    if(image.png_bit_depth==8) {
        pixels.reserve(image.data.size());
        for(uint16_t id:image.data) {
            if(id>255) throw std::invalid_argument("Surface ID exceeds the selected 8-bit PNG depth");
            pixels.push_back(static_cast<uint8_t>(id));
        }
    } else if(image.png_bit_depth==16) {
        // PNG stores integer samples in network byte order.
        pixels.reserve(2*image.data.size());
        for(uint16_t id:image.data) {
            pixels.push_back(static_cast<uint8_t>(id>>8));
            pixels.push_back(static_cast<uint8_t>(id));
        }
    } else throw std::invalid_argument("Surface IDs require an 8- or 16-bit PNG");
    write_gray_png(file,image.width,image.height,image.png_bit_depth,pixels.data(),compression);
}
void write_pgm(const std::filesystem::path& file,const Image8& image) {
    std::ofstream f(file,std::ios::binary); f.exceptions(std::ios::badbit|std::ios::failbit);
    f<<"P5\n"<<image.width<<' '<<image.height<<"\n255\n";
    f.write(reinterpret_cast<const char*>(image.data.data()),std::streamsize(image.data.size()));
}
void write_pfm(const std::filesystem::path& file,int width,int height,const std::vector<float>& data) {
    std::ofstream f(file,std::ios::binary); f.exceptions(std::ios::badbit|std::ios::failbit);
    f<<"Pf\n"<<width<<' '<<height<<"\n-1.0\n";
    // PFM is bottom-to-top. Negative scale specifies little-endian 32-bit floats.
    for(int y=height-1;y>=0;--y) for(int x=0;x<width;++x) {
        uint32_t bits=0; const float value=data[size_t(y)*width+x]; std::memcpy(&bits,&value,4);
        const char bytes[]={char(bits&255),char((bits>>8)&255),char((bits>>16)&255),char((bits>>24)&255)};
        f.write(bytes,4);
    }
}
static int reflect101(int x,int n) {
    if(n<=1) return 0;
    while(x<0 || x>=n) { if(x<0) x=-x; if(x>=n) x=2*n-2-x; }
    return x;
}
void gaussian_blur(std::vector<float>& a,int w,int h,double sigma) {
    if(sigma<=1e-5) return;
    const int radius=std::max(1,int(std::ceil(3*sigma)));
    std::vector<float> k(size_t(2*radius+1)); double total=0;
    for(int i=-radius;i<=radius;++i) { const double v=std::exp(-.5*i*i/(sigma*sigma)); k[size_t(i+radius)]=float(v); total+=v; }
    for(auto& v:k) v=float(v/total);
    std::vector<float> b(a.size());
    for(int y=0;y<h;++y) for(int x=0;x<w;++x) {
        double s=0; for(int i=-radius;i<=radius;++i) s+=k[size_t(i+radius)]*a[size_t(y)*w+reflect101(x+i,w)];
        b[size_t(y)*w+x]=float(s);
    }
    for(int y=0;y<h;++y) for(int x=0;x<w;++x) {
        double s=0; for(int i=-radius;i<=radius;++i) s+=k[size_t(i+radius)]*b[size_t(reflect101(y+i,h))*w+x];
        a[size_t(y)*w+x]=float(s);
    }
}
Texture::Texture(const Image8& image) {
    TextureLevel first{image.width,image.height,{}}; first.data.assign(image.data.begin(),image.data.end()); levels.push_back(std::move(first));
    while(levels.back().width>1 || levels.back().height>1) {
        const auto& src=levels.back(); TextureLevel dst{std::max(1,src.width/2),std::max(1,src.height/2),{}};
        dst.data.resize(size_t(dst.width)*dst.height);
        for(int y=0;y<dst.height;++y) for(int x=0;x<dst.width;++x) {
            double s=0; for(int j=0;j<2;++j) for(int i=0;i<2;++i) s+=src.data[size_t(std::min(2*y+j,src.height-1))*src.width+std::min(2*x+i,src.width-1)];
            dst.data[size_t(y)*dst.width+x]=float(.25*s);
        }
        levels.push_back(std::move(dst));
    }
}
static double bilinear(const TextureLevel& t,double u,double v,bool repeat) {
    if(repeat) { u-=std::floor(u); v-=std::floor(v); }
    else { u=std::clamp(u,0.0,1.0); v=std::clamp(v,0.0,1.0); }
    const double x=u*t.width-.5,y=v*t.height-.5;
    const int ix=int(std::floor(x)),iy=int(std::floor(y));
    const double ax=x-ix,ay=y-iy;
    auto index=[repeat](int i,int n) { if(repeat) { i%=n; return i<0?i+n:i; } return std::clamp(i,0,n-1); };
    const int x0=index(ix,t.width),x1=index(ix+1,t.width),y0=index(iy,t.height),y1=index(iy+1,t.height);
    return (1-ay)*((1-ax)*t.data[size_t(y0)*t.width+x0]+ax*t.data[size_t(y0)*t.width+x1])+ay*((1-ax)*t.data[size_t(y1)*t.width+x0]+ax*t.data[size_t(y1)*t.width+x1]);
}
double Texture::sample(double u,double v,double lod,int filter,bool repeat) const {
    if(filter==0) {
        const auto& t=levels.front();
        if(repeat) { u-=std::floor(u); v-=std::floor(v); }
        const int x=std::clamp(int(std::clamp(u,0.0,1.0)*(t.width-1)),0,t.width-1),y=std::clamp(int(std::clamp(v,0.0,1.0)*(t.height-1)),0,t.height-1);
        return t.data[size_t(y)*t.width+x];
    }
    if(filter==1) return bilinear(levels.front(),u,v,repeat);
    lod=std::clamp(lod,0.0,double(levels.size()-1));
    const size_t a=size_t(lod),b=std::min(a+1,levels.size()-1); const double t=lod-double(a);
    return (1-t)*bilinear(levels[a],u,v,repeat)+t*bilinear(levels[b],u,v,repeat);
}
TextureBank::TextureBank(const std::filesystem::path& root,bool with_lab_room) {
    const std::vector<std::string> names={"wall_panel","floor_tiles","ceiling_tiles","poster_light","poster_dark","door","crate_a","crate_b","crate_c","corridor_wall","warehouse_wall"};
    for(const auto& name:names) textures.emplace_back(read_png(root/(name+".png")));
    // Canonical tag36h11 ID 0, including its one-cell white margin. Pattern
    // from the vendored AprilTag tag36h11.c / apriltag_to_image convention.
    // Eight cells span the physical tag size; ten span the complete texture.
    static const char* tag[]={
        "1111111111", "1000000001", "1011010101", "1001110101", "1001100001",
        "1010100001", "1001011001", "1000010001", "1000000001", "1111111111"};
    constexpr int cell=32, side=10*cell;
    Image8 marker{side,side,std::vector<uint8_t>(side*side)};
    for(int y=0;y<side;++y) for(int x=0;x<side;++x)
        marker.data[size_t(y)*side+x]=tag[y/cell][x/cell]=='1'?255:0;
    textures.emplace_back(marker);
    // Canonical tag36h11 IDs 1, 2, 3, 4 from the vendored family, with the
    // same white margin and black-border physical size as ID 0 above.
    static const char* extra_tags[4][10]={
        {"1111111111", "1000000001", "1011011001", "1001011101", "1011110001", "1001100001", "1010110101", "1000100101", "1000000001", "1111111111"},
        {"1111111111", "1000000001", "1011011101", "1001001001", "1010000001", "1000100101", "1000010001", "1000111001", "1000000001", "1111111111"},
        {"1111111111", "1000000001", "1011100101", "1000011101", "1010011101", "1010100101", "1011001001", "1001100001", "1000000001", "1111111111"},
        {"1111111111", "1000000001", "1011101001", "1011110001", "1010111101", "1000101001", "1010000001", "1010001001", "1000000001", "1111111111"}
    };
    for(const auto& pattern:extra_tags) {
        Image8 tag_image{side,side,std::vector<uint8_t>(side*side)};
        for(int y=0;y<side;++y) for(int x=0;x<side;++x)
            tag_image.data[size_t(y)*side+x]=pattern[y/cell][x/cell]=='1'?255:0;
        textures.emplace_back(tag_image);
    }
    if(with_lab_room) {
        const std::vector<std::string> lab_names={"lab_floor","lab_plaster","lab_metal","lab_cabinet","lab_lockers_a","lab_lockers_b","lab_shelves","lab_cardboard","lab_instrument","lab_drawers","lab_whiteboard","lab_opening"};
        for(const auto& name:lab_names) textures.emplace_back(read_png(root/(name+".png")));
    }
}
TextureBank TextureBank::for_scene(const std::filesystem::path& root,const Scene& scene) {
    if(scene.mesh) {
        TextureBank bank;
        bank.textures.reserve(size_t(scene.mesh->texture_count()));
        for(int i=0;i<scene.mesh->texture_count();++i)
            bank.textures.emplace_back(read_png(root/"xvisio_office_mesh"/("image_"+std::to_string(i)+".png")));
        return bank;
    }
    TextureBank bank(root,scene.name=="lab_room");
    if(scene.name=="xvisio_office") {
        static constexpr const char* names[]={
            "wall","floor","ceiling","windows_meeting","windows_workshop","rack","mountain","workbench",
            "target","monitor","whiteboard","fridge","wood","white","dark","metal","chair","cardboard","plant","screen_back",
            "trolley","terminal","editor","meeting_top","desk_top","drawer","microwave","softbox",
            "rack_top","crate","beam","chair_back","outlets","tape","leaf","parcel_top"
        };
        static_assert(std::size(names)==DO_ROOM_LIGHT-DO_WALL);
        for(const auto* name:names)
            bank.textures.emplace_back(read_png(root/"xvisio_office"/(std::string(name)+".png")));
        bank.textures.emplace_back(xvisio_office_room_light(scene));
    }
    return bank;
}
} // namespace vio
