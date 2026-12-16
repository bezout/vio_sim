#pragma once
#include "dataset_metadata.hpp"

namespace vio::dataset {
class AprilGridExport {
    struct Corner { int tag,corner,index; Vec3 world; };
    std::vector<Corner> corners;
    Vec3 normal;
    std::string family;
    int rows=0,cols=0,first_id=-1,surface=0;
    double side=0,gap=-1;
    std::ofstream csv;
    AprilGridExport(const Config&,const Scene&);
public:
    AprilGridExport(const Simulation&,const fs::path& root);
    static void validate(const Config& c,const Scene& s) { AprilGridExport check(c,s); }
    void write(const Simulation&,const CameraGroup&,size_t camera);
    void close() { if(csv.is_open()) csv.close(); }
};
}
