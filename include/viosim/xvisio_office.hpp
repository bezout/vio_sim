#pragma once
#include "scene.hpp"

namespace vio {
// Scene-specific textures follow the common wall, floor and AprilTag textures.
enum XvisioOfficeTexture {
    DO_WALL = APRILTAG_36H11_4 + 1,
    DO_FLOOR,
    DO_CEILING,
    DO_WINDOWS_MEETING,
    DO_WINDOWS_WORKSHOP,
    DO_RACK,
    DO_MOUNTAIN,
    DO_WORKBENCH,
    DO_TARGET,
    DO_MONITOR,
    DO_WHITEBOARD,
    DO_FRIDGE,
    DO_WOOD,
    DO_WHITE,
    DO_DARK,
    DO_METAL,
    DO_CHAIR,
    DO_CARDBOARD,
    DO_PLANT,
    DO_SCREEN_BACK,
    DO_TROLLEY,
    DO_TERMINAL,
    DO_EDITOR,
    DO_MEETING_TOP,
    DO_DESK_TOP,
    DO_DRAWER,
    DO_MICROWAVE,
    DO_SOFTBOX,
    DO_RACK_TOP,
    DO_CRATE,
    DO_BEAM,
    DO_CHAIR_BACK,
    DO_OUTLETS,
    DO_TAPE,
    DO_LEAF,
    DO_PARCEL_TOP,
    DO_ROOM_LIGHT
};

Scene make_xvisio_office();
Image8 xvisio_office_room_light(const Scene&);
double xvisio_office_radiance(const Scene&,const TextureBank&,const Hit&,const Material&,double albedo);
} // namespace vio
