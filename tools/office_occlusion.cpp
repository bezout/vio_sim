// Offline cosine-weighted ambient occlusion for the planar photo receivers.
// Input rows specify width, height, corner and the two edges in metres.
// Output is a sequence of tightly packed 8-bit visibility maps.
#include "viosim/mesh_scene.hpp"
#include <iostream>

using namespace vio;

int main(int argc,char** argv) {
    if(argc!=2) return 1;
    TriangleMesh mesh(argv[1]);
    Vec3 p,u,v;
    int w,h;
    while(std::cin>>w>>h>>p.x>>p.y>>p.z>>u.x>>u.y>>u.z>>v.x>>v.y>>v.z) {
        const auto n=normalized(cross(v,u)),x=normalized(u),y=normalized(v);
        std::vector<uint8_t> pixels(size_t(w)*h);
        constexpr int samples=64;
        #pragma omp parallel for schedule(dynamic)
        for(int j=0;j<h;++j) for(int i=0;i<w;++i) {
            const auto origin=p+u*((i+.5)/w)+v*((j+.5)/h)+n*.002;
            // Rotate the Fibonacci disk at each texel to decorrelate penumbrae.
            const double phase=2*pi*std::fmod(.754877666*i+.569840296*j,1.);
            double blocked=0;
            for(int k=0;k<samples;++k) {
                const double r2=(k+.5)/samples,angle=phase+2.39996323*k;
                const auto ray=n*std::sqrt(1-r2)+(x*std::cos(angle)+y*std::sin(angle))*std::sqrt(r2);
                const double d=mesh.trace(origin,ray).distance;
                blocked+=std::max(0.,1.-d/1.35)/(1.+2.*d);
            }
            pixels[j*w+i]=uint8_t(std::lround(255*(1.-.72*blocked/samples)));
        }
        std::cout.write(reinterpret_cast<const char*>(pixels.data()),pixels.size());
    }
    return std::cout?0:1;
}
