#include "viosim/xvisio_office.hpp"

#include <algorithm>
#include <cmath>

namespace vio {
namespace {
constexpr double width=6.0, length=13.2, height=2.70;
Material tile(int id,double u,double v) { return {id,0,1/u,1/v,0,0,true}; }
Material solid(double intensity) { return {-1,intensity}; }

void patch(Surface& surface,double left,double right,double bottom,double top,Material m) {
    surface.decals.push_back({left,right,bottom,top,m});
}

// A photograph is seen from inside the room; V points down in the source.
void wall_photo(Scene& scene,int face,double left,double right,double bottom,double top,int texture) {
    const bool mirror=face==1 || face==2;
    const double us=(mirror?-1.:1.)/(right-left),vs=-1./(top-bottom);
    patch(scene.walls[face],left,right,bottom,top,
          {texture,0,us,vs,-us*(mirror?right:left),-vs*top,false});
}

Box& part(Scene& scene,Vec3 lo,Vec3 hi,int material,BoxShape shape=BoxShape::Cuboid) {
    scene.boxes.push_back({{lo,hi},material});
    scene.boxes.back().shape=shape;
    return scene.boxes.back();
}

void rod(Scene& scene,Vec3 a,Vec3 b,double radius,int material) {
    scene.boxes.push_back(make_capsule(a,b,radius,material));
}

// The local +X axis points towards the backrest. Most of the silhouette of
// an office chair comes from the space between the seat, its arms and the base.
void office_chair(Scene& scene,double x,double y,double sign,bool across=false) {
    auto point=[&](double u,double v,double z) -> Vec3 {
        return across?Vec3{x+v,y+sign*u,z}:Vec3{x+sign*u,y+v,z};
    };
    auto cushion=[&](Vec3 a,Vec3 b,int material,BoxShape shape) -> Box& {
        Vec3 p=point(a.x,a.y,a.z),q=point(b.x,b.y,b.z);
        return part(scene,{std::min(p.x,q.x),std::min(p.y,q.y),p.z},
                          {std::max(p.x,q.x),std::max(p.y,q.y),q.z},material,shape);
    };
    for(int i=0;i<5;++i) {
        const double a=.25+2*pi*i/5,u=.265*std::cos(a),v=.265*std::sin(a);
        rod(scene,point(0,0,.108),point(u,v,.066),.018,DO_DARK);
        cushion({u-.031,v-.024,.008},{u+.031,v+.024,.065},DO_DARK,BoxShape::Ellipsoid);
    }
    rod(scene,point(0,0,.08),point(0,0,.413),.036,DO_DARK);
    cushion({-.245,-.238,.413},{.235,.238,.48},DO_CHAIR,BoxShape::EllipticCylinder);
    cushion({-.245,-.238,.438},{.235,.238,.507},DO_CHAIR,BoxShape::Ellipsoid);
    auto& back=cushion({.157,-.213,.509},{.243,.213,.996},DO_CHAIR,BoxShape::EllipticCylinder);
    back.face_textures[across?2:0]=DO_CHAIR_BACK;
    back.face_textures[across?3:1]=DO_CHAIR_BACK;
    cushion({.157,-.212,.974},{.243,.212,1.016},DO_CHAIR,BoxShape::Ellipsoid);
    rod(scene,point(.14,0,.445),point(.202,0,.58),.031,DO_DARK);
    for(double side:{-.255,.255}) {
        rod(scene,point(.04,side*.73,.43),point(.028,side,.63),.016,DO_DARK);
        rod(scene,point(-.125,side,.641),point(.14,side,.648),.024,DO_CHAIR);
    }
}

void monitor(Scene& scene,double x,double y,int face,int image) {
    const bool across=face>=2;
    const double hx=across?.291:.022,hy=across?.022:.291;
    part(scene,{x-.115,y-.082,.755},{x+.115,y+.082,.770},DO_DARK,BoxShape::EllipticCylinder);
    part(scene,{x-.028,y-.025,.77},{x+.028,y+.025,.86},DO_DARK);
    auto& display=part(scene,{x-hx,y-hy,.842},{x+hx,y+hy,1.185},DO_DARK);
    display.face_textures[face]=image;
    display.face_textures[face^1]=DO_SCREEN_BACK;
}

void workdesk(Scene& scene,double x,double y,double span,bool meeting) {
    const double hi=x+span,back_y=y+(meeting?.56:.13);
    auto& top=part(scene,{x,y,.716},{hi,y+.70,.755},DO_WHITE);
    top.face_textures[5]=DO_DESK_TOP;
    auto& drawers=part(scene,{x+.06,y+.06,.035},{x+.46,y+.64,.69},DO_WHITE);
    drawers.face_textures[meeting?2:3]=DO_DRAWER;
    for(double dx:{.042,span-.042}) for(double dy:{.046,.65})
        rod(scene,{x+dx,y+dy,.023},{x+dx,y+dy,.716},.021,DO_WHITE);
    const double center=(x+hi)*.5;
    if(meeting) {
        monitor(scene,center-.61,back_y,2,DO_MONITOR);
        monitor(scene,center,back_y+.024,2,DO_TERMINAL);
        monitor(scene,center+.61,back_y,2,DO_EDITOR);
        for(double dx:{-.42,.48}) {
            const Vec3 start{center+dx,back_y+.03,.87};
            const Vec3 bend{start.x+.10,back_y+.12,.70};
            const Vec3 low{start.x+.08,back_y+.14,.12};
            rod(scene,start,bend,.006,DO_DARK);
            rod(scene,bend,low,.006,DO_DARK);
            rod(scene,low,{low.x+.24,low.y,.07},.006,DO_DARK);
        }
    } else {
        monitor(scene,center-.31,back_y,3,DO_TERMINAL);
        monitor(scene,center+.31,back_y,3,DO_EDITOR);
    }
}

void softbox(Scene& scene,double x,double y,double z,bool towards_window) {
    for(int i=0;i<3;++i) {
        double a=1.05+2*pi*i/3;
        rod(scene,{x,y,.37},{x+.34*std::cos(a),y+.34*std::sin(a),.017},.012,DO_DARK);
    }
    rod(scene,{x,y,.19},{x,y,z},.014,DO_DARK);
    const double d=towards_window?1.:-1.;
    const double front_y=y+d*.22;
    const double edge_y=front_y+d*.024;
    auto& front=part(scene,{x-.247,std::min(front_y,edge_y),z-.235},
                           {x+.247,std::max(front_y,edge_y),z+.235},DO_DARK);
    front.face_textures[2]=DO_SOFTBOX;
    front.face_textures[3]=DO_SOFTBOX;
    // The rear cap and fabric ribs give the reflector depth seen from the aisle.
    part(scene,{x-.067,y-.071,z-.072},{x+.067,y+.071,z+.072},DO_DARK);
    for(double dx:{-.235,.235}) for(double dz:{-.219,.219})
        rod(scene,{x,y,z},{x+dx,front_y,z+dz},.011,DO_DARK);
}

void kitchen(Scene& scene) {
    auto& fridge=part(scene,{2.44,3.70,.015},{2.99,4.25,.84},DO_METAL);
    fridge.face_textures[0]=DO_FRIDGE;
    auto& microwave=part(scene,{2.50,3.735,.85},{2.93,4.22,1.145},DO_METAL);
    microwave.face_textures[0]=DO_MICROWAVE;
    // Two open carts and the black drinks table beside them.
    auto& cart=part(scene,{2.54,.99,.025},{2.97,2.035,.77},DO_DARK);
    cart.face_textures[0]=DO_TROLLEY;
    part(scene,{2.44,2.08,.72},{2.96,3.56,.758},DO_DARK);
    for(double y:{2.11,3.47}) part(scene,{2.48,y,0},{2.94,y+.05,.72},DO_DARK);
    part(scene,{2.59,2.67,.762},{2.74,2.83,.945},DO_METAL,BoxShape::EllipticCylinder);
    part(scene,{2.585,2.67,.934},{2.742,2.83,.951},DO_DARK,BoxShape::Ellipsoid);
    rod(scene,{2.66,2.82,.91},{2.67,2.86,.89},.012,DO_DARK);
    rod(scene,{2.67,2.86,.89},{2.67,2.84,.80},.012,DO_DARK);
    for(double y:{2.37,3.10,3.19})
        part(scene,{2.57,y,.758},{2.64,y+.072,.843},DO_WHITE,BoxShape::EllipticCylinder);
}

void divider_plants(Scene& scene) {
    // The spider plant spills over the near end, with smaller trailing pothos
    // further along the ledge. Leave the low partition open to sight lines.
    constexpr double x=.81,y=6.51,z=1.13;
    part(scene,{x-.074,y-.071,z},{x+.074,y+.071,z+.105},DO_WHITE,BoxShape::EllipticCylinder);
    for(int i=0;i<13;++i) {
        const double phi=i*2.4,dx=std::cos(phi),dy=std::sin(phi);
        const double reach=.18+.035*(i%4);
        const Vec3 root{x,y,z+.09};
        const Vec3 arch{x+.46*reach*dx,y+.46*reach*dy,z+.26+.05*(i%3)};
        const Vec3 tip{x+reach*dx,y+reach*dy,z+.02-.045*(i%4)};
        rod(scene,root,arch,.008,DO_LEAF);
        rod(scene,arch,tip,.005,DO_LEAF);
    }
    for(double cx:{1.23,1.76,2.38}) {
        part(scene,{cx-.061,y-.060,z},{cx+.061,y+.060,z+.09},DO_WOOD,BoxShape::EllipticCylinder);
        for(int i=0;i<7;++i) {
            const double a=i*2.4,c=std::cos(a),s=std::sin(a);
            const Vec3 tip{cx+.10*c,y+.085*s,z+.12+.02*(i%3)};
            rod(scene,{cx,y,z+.08},tip,.004,DO_LEAF);
            part(scene,{tip.x-.041,tip.y-.029,tip.z-.022},
                       {tip.x+.041,tip.y+.029,tip.z+.024},DO_LEAF,BoxShape::Ellipsoid);
        }
    }
}

void carton(Scene& scene,Vec3 lo,Vec3 hi,int front) {
    auto& box=part(scene,lo,hi,DO_CARDBOARD);
    box.face_textures[front]=DO_CRATE;
    box.face_textures[5]=DO_PARCEL_TOP;
}
} // namespace

Scene make_xvisio_office() {
    Scene scene;
    scene.name="xvisio_office";
    scene.upright_box_photos=true;
    scene.room={{-width/2,0,0},{width/2,length,height}};
    scene.anchor={-.10,4.35,1.52};

    for(int face=0;face<4;++face) {
        auto& wall=scene.walls[face];
        const double left=face<2?0:-width/2,right=face<2?length:width/2;
        wall.base=tile(DO_WALL,3.8,2.7);
        patch(wall,left,right,0,.074,solid(175));
        patch(wall,left,right,.074,.082,solid(149));
    }
    scene.walls[4].base=tile(DO_FLOOR,2,2);
    scene.walls[5].base=tile(DO_CEILING,.60,.60);
    wall_photo(scene,2,-2.92,2.92,.025,2.65,DO_WINDOWS_MEETING);
    wall_photo(scene,3,-2.92,2.92,.025,2.65,DO_WINDOWS_WORKSHOP);
    wall_photo(scene,0,2.30,3.35,.76,1.52,DO_TARGET);
    wall_photo(scene,1,4.62,6.20,1.01,2.01,DO_WHITEBOARD);
    for(double y:{1.25,4.42,8.48}) wall_photo(scene,0,y,y+.38,.20,.30,DO_OUTLETS);
    wall_photo(scene,1,7.48,7.88,.18,.28,DO_OUTLETS);
    // The light panels replace individual 60 cm suspended ceiling tiles.
    for(int row:{1,4,7,10,13,16,19}) for(int col:{1,4,7}) {
        const double x=-3+.60*col,y=.60*row;
        patch(scene.walls[5],x+.012,x+.588,y+.012,y+.588,solid(250));
    }
    for(double y:{5.16,7.90}) {
        auto& beam=part(scene,{-3,y,2.47},{3,y+.21,height},DO_DARK);
        beam.face_textures[2]=beam.face_textures[3]=DO_BEAM;
        beam.face_textures[4]=DO_WHITE;
    }

    // From the meeting-room window, the computer desk is left of the passage;
    // on the right, one can see over the plant-covered partition into the shop.
    part(scene,{-3,6.40,0},{-.68,6.62,height},DO_WALL);
    auto& divider=part(scene,{.61,6.40,0},{3,6.64,1.13},DO_WHITE);
    divider.face_textures[2]=DO_PLANT;
    divider_plants(scene);
    // The vines hang down on the meeting-room side.
    part(scene,{-1.10,6.382,.80},{-1.071,6.400,1.72},DO_TAPE);
    part(scene,{-1.44,6.380,1.20},{-.73,6.400,1.23},DO_TAPE);

    auto& table=part(scene,{.05,1.16,.721},{1.19,3.10,.756},DO_WHITE,BoxShape::EllipticCylinder);
    table.face_textures[5]=DO_MEETING_TOP;
    for(double x:{.29,.95}) for(double y:{1.58,2.68})
        part(scene,{x-.025,y-.025,0},{x+.025,y+.025,.721},DO_METAL,BoxShape::EllipticCylinder);
    office_chair(scene,-.29,1.83,-1);
    office_chair(scene,1.53,2.40,1);
    office_chair(scene,.63,3.40,1,true);
    part(scene,{.64,2.18,.756},{.76,2.36,.812},DO_CHAIR,BoxShape::EllipticCylinder);

    // Meeting-room workstations sit against the partition and the long wall.
    workdesk(scene,-2.93,5.63,2.14,true);
    office_chair(scene,-1.92,5.26,-1,true);
    auto& side_desk=part(scene,{-2.95,.77,.71},{-2.27,3.44,.75},DO_WHITE);
    side_desk.face_textures[5]=DO_WHITE;
    auto& pedestal=part(scene,{-2.92,.84,.025},{-2.34,1.23,.71},DO_WHITE);
    pedestal.face_textures[1]=DO_DRAWER;
    part(scene,{-2.88,3.32,0},{-2.32,3.37,.71},DO_METAL);
    monitor(scene,-2.80,1.66,1,DO_SCREEN_BACK);
    kitchen(scene);

    // Right wall of the workshop: instrument rack, loose metal reflector,
    // low mountain print and the dual-purpose desk at the partition.
    auto& rack=part(scene,{2.42,10.87,.02},{2.98,12.58,1.80},DO_DARK);
    rack.face_textures[0]=DO_RACK;
    part(scene,{2.46,10.96,1.80},{2.97,12.51,2.25},DO_CARDBOARD).face_textures[0]=DO_RACK_TOP;
    part(scene,{2.91,9.82,.02},{2.97,10.68,1.84},DO_METAL);
    wall_photo(scene,1,7.68,9.72,.025,1.12,DO_MOUNTAIN);
    workdesk(scene,.84,6.79,1.94,false);
    office_chair(scene,2.08,7.83,1,true);
    carton(scene,{1.27,8.11,.005},{1.82,8.57,.37},3);
    carton(scene,{2.53,10.21,.005},{2.82,10.62,.31},0);
    carton(scene,{2.67,12.57,.005},{2.94,12.96,.28},0);

    // Equipment table at the foot of the workshop windows.
    auto& packing=part(scene,{-2.29,12.22,.71},{-.79,12.90,.75},DO_WHITE);
    packing.face_textures[5]=DO_WHITE;
    for(double x:{-2.23,-.85}) for(double y:{12.28,12.84})
        rod(scene,{x,y,.022},{x,y,.71},.021,DO_WHITE);
    carton(scene,{-2.12,12.43,.75},{-1.74,12.79,.96},2);

    // Photography station and stands, along the wall opposite the rack.
    workdesk(scene,-2.89,6.86,1.93,false);
    softbox(scene,-1.76,8.38,1.39,true);
    softbox(scene,-2.33,9.23,1.54,false);

    // Pegboard, actual open space under the worktop, and its lower shelf.
    auto& board=part(scene,{-2.98,10.08,.91},{-2.94,11.49,1.64},DO_WOOD);
    board.face_textures[1]=DO_WORKBENCH;
    part(scene,{-2.98,10.03,.86},{-2.33,11.55,.91},DO_WOOD);
    part(scene,{-2.97,10.06,.105},{-2.36,11.52,.145},DO_DARK);
    for(double y:{10.07,11.46})
        part(scene,{-2.39,y,0},{-2.34,y+.045,.86},DO_DARK);

    for(double y:{10.07,11.46})
        part(scene,{-2.97,y,0},{-2.93,y+.045,.86},DO_DARK);
    carton(scene,{-2.91,10.17,.145},{-2.47,10.65,.37},1);

    // Blue floor tape in front of the rack also appears in the source views.
    patch(scene.walls[4],1.50,2.47,11.15,11.18,tile(DO_TAPE,1,1));
    patch(scene.walls[4],1.48,1.52,11.11,11.22,tile(DO_TAPE,1,1));
    return scene;
}

namespace {
// An atlas with two faces per row. The longest physical axis of each face runs
// across the tile. Duplicate border texels keep neighboring faces out of filtering.
constexpr int tile_width=256,tile_height=128;
constexpr double border=.01,light_scale=220;

std::array<int,2> light_axes(int face) {
    return face<4 ? Scene::uv_axes(face) : std::array<int,2>{1,0};
}
double daylight(double distance) { return 1/(1+.10*distance*distance); }

struct Footprint {
    const Box* object;
    double u,v,hu,hv,spread,weight,down;
    bool oval;
};

std::vector<Footprint> footprints(const Scene& scene,int face,int u,int v) {
    const int axis=face/2;
    std::vector<Footprint> result;
    for(const Box& box:scene.boxes) {
        const auto& lo=box.bounds.lo; const auto& hi=box.bounds.hi;
        const double gap=std::max(0.,face%2 ? scene.room.hi[axis]-hi[axis] : lo[axis]-scene.room.lo[axis]);
        if(gap>1.55) continue;
        const Vec3 half=(hi-lo)*.5,center=(hi+lo)*.5;
        const double spread=.055+.43*gap+.15*std::min(.6,half[axis]);
        double cover=(half[u]/(half[u]+.25*spread))*(half[v]/(half[v]+.25*spread));
        if(box.shape==BoxShape::Capsule)
            cover=box.capsule_radius/(box.capsule_radius+.32*spread);
        // Overhead lights cast the wall penumbra slightly below the occluder.
        const double down=face<4 ? .23*gap+.09*std::min(.6,half[axis]) : 0.;
        result.push_back({&box,center[u],center[v]-down,half[u],half[v],spread,
                          .34*cover/(1+.8*gap),down,
                          box.shape==BoxShape::Ellipsoid || (box.shape==BoxShape::EllipticCylinder && axis==2)});
    }
    return result;
}

double contact_shadow(const Footprint& shadow,int u,int v,double x,double y) {
    const double du=std::abs(x-shadow.u),dv=std::abs(y-shadow.v);
    const double dx=std::max(du-shadow.hu,0.),dy=std::max(dv-shadow.hv,0.);
    double distance2=dx*dx+dy*dy;
    const double cutoff=9*shadow.spread*shadow.spread;
    if(distance2>cutoff) return 1;
    const Box& box=*shadow.object;
    if(box.shape==BoxShape::Capsule) {
        const Vec3 segment=box.capsule_end-box.capsule_start;
        const double ax=x-box.capsule_start[u],ay=y+shadow.down-box.capsule_start[v];
        const double len2=segment[u]*segment[u]+segment[v]*segment[v];
        const double t=len2>0 ? std::clamp((ax*segment[u]+ay*segment[v])/len2,0.,1.) : 0.;
        const double d=std::max(std::hypot(ax-t*segment[u],ay-t*segment[v])-box.capsule_radius,0.);
        distance2=d*d;
    } else if(shadow.oval) {
        const double radial=std::hypot(du/shadow.hu,dv/shadow.hv);
        if(radial>1) {
            const double factor=1-1/radial;
            distance2=(du*du+dv*dv)*factor*factor;
        }
    }
    return 1-shadow.weight*std::exp(-.65*distance2/(shadow.spread*shadow.spread));
}

double panel_light(Vec3 p,int face,const std::vector<Decal>& lights,double ceiling) {
    double sum=0;
    for(const auto& panel:lights) {
        if(panel.material.texture>=0 || panel.material.value<=245) continue;
        const double dx=(panel.u0+panel.u1)*.5-p.x,dy=(panel.v0+panel.v1)*.5-p.y;
        const double dz=ceiling-p.z,area=(panel.u1-panel.u0)*(panel.v1-panel.v0);
        const double r2=dx*dx+dy*dy+dz*dz+.14;
        if(face==5) {
            // Light scattered from the trim into immediately neighboring tiles.
            sum+=.010*area/(r2*r2);
        } else {
            const Vec3 toward{dx,dy,dz};
            const double cosine_numerator=face%2 ? -toward[face/2] : toward[face/2];
            sum+=area*dz*std::max(0.,cosine_numerator)/(r2*r2);
        }
    }
    return std::min(.16,.88*sum);
}
} // namespace

Image8 xvisio_office_room_light(const Scene& scene) {
    Image8 map{2*tile_width,3*tile_height,std::vector<uint8_t>(6*tile_width*tile_height)};
    const Vec3 lo=scene.room.lo,hi=scene.room.hi;
    for(int face=0;face<6;++face) {
        const auto [u,v]=light_axes(face);
        const auto occluders=footprints(scene,face,u,v);
        Vec3 p; p[face/2]=face%2 ? hi[face/2] : lo[face/2];
        for(int row=0;row<tile_height;++row) for(int col=0;col<tile_width;++col) {
            const double s=std::clamp(((col+.5)/tile_width-border)/(1-2*border),0.,1.);
            const double t=std::clamp(((row+.5)/tile_height-border)/(1-2*border),0.,1.);
            p[u]=lo[u]+s*(hi[u]-lo[u]); p[v]=lo[v]+t*(hi[v]-lo[v]);
            const double edge_u=std::min(s,1-s)*(hi[u]-lo[u]);
            const double edge_v=std::min(t,1-t)*(hi[v]-lo[v]);
            const double windows=daylight(p.y-lo.y)+daylight(hi.y-p.y);
            double gain=(face==5 ? .96 : .89)+.095*windows;
            gain+=panel_light(p,face,scene.walls[5].decals,hi.z);
            gain-=.075*std::exp(-edge_u/.22)+.083*std::exp(-edge_v/.22);
            for(const auto& shadow:occluders) gain*=contact_shadow(shadow,u,v,p[u],p[v]);
            const int x=(face%2)*tile_width+col,y=(face/2)*tile_height+row;
            map.data[size_t(y)*map.width+x]=uint8_t(std::lround(light_scale*std::clamp(gain,.49,1.15)));
        }
    }
    return map;
}

double xvisio_office_radiance(const Scene& scene,const TextureBank& bank,const Hit& hit,
                             const Material& material,double albedo) {
    const Vec3 p=hit.point,lo=scene.room.lo,hi=scene.room.hi;
    if(hit.object==0) {
        if(material.texture==DO_WINDOWS_MEETING || material.texture==DO_WINDOWS_WORKSHOP ||
           (hit.face==5 && material.texture<0 && albedo>245)) return albedo;
        const auto [u,v]=light_axes(hit.face);
        const double s=(p[u]-lo[u])/(hi[u]-lo[u]),t=(p[v]-lo[v])/(hi[v]-lo[v]);
        const double atlas_u=(hit.face%2+border+(1-2*border)*s)/2;
        const double atlas_v=(hit.face/2+border+(1-2*border)*t)/3;
        return albedo*bank.textures[DO_ROOM_LIGHT].sample(atlas_u,atlas_v,0,1,false)/light_scale;
    }
    const Vec3 n=surface_normal(scene,hit);
    const double front=daylight(p.y-lo.y),rear=daylight(hi.y-p.y);
    // Diffuse ceiling and floor plus directional fill from the two glazed ends.
    const double gain=.91+.145*n.z-.033*n.x+.032*(front+rear)
                     +.11*(std::max(-n.y,0.)*front+std::max(n.y,0.)*rear)
                     -.035/(1+6*(p.z-lo.z));
    return albedo*gain;
}
} // namespace vio
