#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>
#include <vector>

namespace vio::detail {

inline float average(float a,float b,float c,float d) {
    return float((double(a)+b+c+d)*.25);
}

using RgbPixel=std::array<uint8_t,3>;
inline RgbPixel average(const RgbPixel& a,const RgbPixel& b,const RgbPixel& c,const RgbPixel& d) {
    RgbPixel out{};
    for(int i=0;i<3;++i) out[i]=uint8_t((a[i]+b[i]+c[i]+d[i]+2)/4);
    return out;
}

// The base level may be stored separately (RGB) or already in levels (gray).
template<class Image>
void append_mipmaps(const Image& base,std::vector<Image>& levels) {
    const Image* src=&base;
    while(src->width>1 || src->height>1) {
        Image next{std::max(1,src->width/2),std::max(1,src->height/2),{}};
        next.data.resize(size_t(next.width)*next.height);
        for(int y=0;y<next.height;++y) for(int x=0;x<next.width;++x) {
            const size_t i=size_t(2*y)*src->width+2*x;
            const size_t j=i+(src->height>1?src->width:0);
            const size_t dx=src->width>1?1:0;
            const auto& p=src->data;
            next.data[size_t(y)*next.width+x]=average(p[i],p[i+dx],p[j],p[j+dx]);
        }
        src=&levels.emplace_back(std::move(next));
    }
}

} // namespace vio::detail
