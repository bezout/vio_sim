#include "viosim/scene.hpp"

#include <iostream>
#include <stdexcept>

namespace {
using namespace vio;

void check_hit(const Scene& scene,Vec3 origin,Vec3 ray,double distance,int face,Vec3 normal) {
    const Hit hit=scene.trace(origin,ray);
    if(hit.object!=1 || hit.face!=face || std::abs(hit.distance-distance)>1e-9 ||
       norm(surface_normal(scene,hit)-normalized(normal))>1e-9)
        throw std::runtime_error("Wrong curved intersection, face or normal");
}

void check_miss(const Scene& scene,Vec3 origin,Vec3 ray) {
    const Hit hit=scene.trace(origin,ray);
    if(hit.object!=0 || dot(surface_normal(scene,hit),ray)>=0)
        throw std::runtime_error("Ray through a rounded corner should reach the room wall");
}

void check_grouped_trace() {
    Scene scene;
    scene.room={{-10,-10,-10},{10,10,10}};
    for(int i=0;i<53;++i) {
        const Vec3 position{-4.+i/8,2.+(i%8)*.7,.1*(i%3)};
        scene.boxes.push_back(make_capsule(position,position+Vec3{.25,-.2,1.},
                                           .25,FLOOR));
    }
    // Two coincident objects on opposite sides of a group boundary.
    scene.boxes[7]=scene.boxes[8]={{{-.5,1.5,-.5},{.5,2,.5}},FLOOR};
    const auto groups=group_scene_boxes(scene.boxes);
    if(groups.size()<2 || groups.back().end!=scene.boxes.size() ||
       scene.trace({0,0,0},{0,1,0},groups).object!=8)
        throw std::runtime_error("Grouped trace changed the first hit at a tie");
    for(int x=-50;x<=50;++x) for(int z=-30;z<=30;++z) {
        const Vec3 origin{.5,0,.4},ray{.018*x,1,.021*z};
        const auto expected=scene.trace(origin,ray),actual=scene.trace(origin,ray,groups);
        if(actual.object!=expected.object || actual.face!=expected.face || actual.distance!=expected.distance)
            throw std::runtime_error("Grouped trace differs from exhaustive intersections");
    }
}
}

int main() {
    using namespace vio;
    try {
        Scene scene;
        scene.room={{-10,-10,-10},{10,10,10}};
        Box box{{{-2,-1,-.5},{2,1,.5}},FLOOR};
        box.shape=BoxShape::Ellipsoid;
        scene.boxes.push_back(box);

        check_hit(scene,{3,.6,0},{-1,0,0},1.4,3,{.4,.6,0});
        check_hit(scene,{0,0,.2},{0,0,1},.3,5,{0,0,1});
        check_hit(scene,{3,1,0},{-1,0,0},3,3,{0,1,0});
        check_miss(scene,{3,.85,.39},{-1,0,0});

        scene.boxes.front().shape=BoxShape::EllipticCylinder;
        check_hit(scene,{3,.6,.4},{-1,0,0},1.4,3,{.4,.6,0});
        check_hit(scene,{0,0,0},{1,0,0},2,1,{1,0,0});
        check_hit(scene,{.7,.7,.7},{0,0,-1},.2,5,{0,0,1});
        check_hit(scene,{0,0,0},{0,0,-1},.5,4,{0,0,-1});
        check_hit(scene,{3,.8,1.5},{-1,0,-.25},4,5,{0,0,1});
        check_hit(scene,{3,1,.4},{-1,0,0},3,3,{0,1,0});
        check_miss(scene,{1.9,.9,1},{0,0,-1});

        const Vec3 start{-.8,-1.2,-1.6},end{.8,1.2,1.6};
        const Vec3 axis=normalized(end-start),side=normalized(Vec3{0,.8,-.6});
        scene.boxes.front()=make_capsule(start,end,.25,FLOOR);
        check_hit(scene,side*2,-side,1.75,3,side);                  // barrel
        check_hit(scene,{0,0,0},side,.25,3,side);                   // inside
        check_hit(scene,start-axis,axis,.75,4,-axis);               // first cap
        check_hit(scene,end+axis,-axis,.75,5,axis);                 // second cap
        check_hit(scene,end,axis*2,.125,5,axis);                    // unnormalised ray
        check_hit(scene,end+side*2,-side,1.75,3,side);              // cap/barrel seam
        check_miss(scene,{-.7,1.1,3},{0,0,-1});

        scene.boxes.front()=make_capsule(start,start,.25,FLOOR);
        check_hit(scene,start,{0,0,1},.25,5,{0,0,1});               // sphere limit
        check_grouped_trace();
        std::cout<<"Curved surfaces, normals and caps passed\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
