#pragma once
#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>

namespace vio::flat_yaml {
inline std::string trim(std::string s) {
    auto a=s.find_first_not_of(" \t\r\n"),b=s.find_last_not_of(" \t\r\n");
    return a==std::string::npos ? "" : s.substr(a,b-a+1);
}
inline double number(const std::string& v) {
    size_t n=0; double x=std::stod(v,&n);
    if(n!=v.size() || !std::isfinite(x)) throw std::invalid_argument("Not a finite number: "+v);
    return x;
}
inline int integer(const std::string& v) {
    size_t n=0; long long x=std::stoll(v,&n);
    if(n!=v.size() || x<std::numeric_limits<int>::min() || x>std::numeric_limits<int>::max()) throw std::invalid_argument("Not an integer: "+v);
    return int(x);
}
inline bool boolean(const std::string& value,const std::string& key) {
    if(value=="true" || value=="1") return true;
    if(value=="false" || value=="0") return false;
    throw std::invalid_argument("Expected true or false for "+key);
}
template<size_t N>
inline std::array<double,N> array_value(const std::string& value,const std::string& key) {
    std::array<double,N> result{}; size_t count=0; const char* cursor=value.c_str();
    while(*cursor) {
        char* end=nullptr; const double x=std::strtod(cursor,&end);
        if(end!=cursor) {
            if(count>=N || !std::isfinite(x)) throw std::invalid_argument("Invalid "+key+" array");
            result[count++]=x; cursor=end;
        } else ++cursor;
    }
    if(count!=N) throw std::invalid_argument(key+" expects "+std::to_string(N)+" numbers");
    return result;
}

template<class Visitor>
void read(const std::filesystem::path& path,Visitor visit) {
    std::ifstream f(path);
    if(!f) throw std::runtime_error("Cannot read config: "+path.string());
    std::string line; size_t n=0;
    while(std::getline(f,line)) {
        ++n; line=trim(line); if(line.empty() || line[0]=='#') continue;
        const auto colon=line.find(':');
        if(colon==std::string::npos) throw std::runtime_error("Expected key: value at config line "+std::to_string(n));
        auto key=trim(line.substr(0,colon)),value=trim(line.substr(colon+1));
        // Intentionally a flat scalar subset, not a general YAML parser.
        if(!value.empty() && (value[0]=='\'' || value[0]=='"')) {
            char quote=value[0]; auto end=value.find(quote,1);
            if(end==std::string::npos) throw std::runtime_error("Unclosed quoted config value");
            const auto rest=trim(value.substr(end+1));
            if(!rest.empty() && rest[0]!='#') throw std::runtime_error("Unexpected text after quoted config value");
            value=value.substr(1,end-1);
        } else { const auto hash=value.find('#'); if(hash!=std::string::npos) value=trim(value.substr(0,hash)); }
        try { visit(key,value); }
        catch(const std::exception& e) { throw std::runtime_error(path.string()+":"+std::to_string(n)+": "+e.what()); }
    }
    if(f.bad()) throw std::runtime_error("Error reading config: "+path.string());
}
} // namespace vio::flat_yaml
