#include "resources.hpp"
#ifdef VIOSIM_HAVE_EGL_OPENGL
#include <algorithm>
#include <stdexcept>
#include <string>

namespace vio::gpu {
namespace {
template<class T> T gl_function(const char* name) {
    auto function=reinterpret_cast<T>(eglGetProcAddress(name));
    if(!function) throw std::runtime_error(std::string("Missing OpenGL function ")+name);
    return function;
}

} // namespace

#define LOAD(name_) name_=gl_function<decltype(name_)>("gl" #name_)
void Resources::load_functions() {
    LOAD(CreateShader);LOAD(ShaderSource);LOAD(CompileShader);LOAD(GetShaderiv);LOAD(GetShaderInfoLog);LOAD(DeleteShader);
    LOAD(CreateProgram);LOAD(AttachShader);LOAD(LinkProgram);LOAD(GetProgramiv);LOAD(GetProgramInfoLog);LOAD(DeleteProgram);
    LOAD(UseProgram);LOAD(GetUniformLocation);LOAD(Uniform1i);LOAD(Uniform1f);LOAD(Uniform1fv);LOAD(Uniform3fv);
    LOAD(GenTextures);LOAD(BindTexture);LOAD(TexStorage3D);LOAD(TexSubImage3D);LOAD(TexParameteri);LOAD(DeleteTextures);LOAD(ActiveTexture);
    LOAD(GenBuffers);LOAD(BindBuffer);LOAD(BufferData);LOAD(BindBufferBase);LOAD(DeleteBuffers);
    LOAD(BindImageTexture);LOAD(DispatchCompute);LOAD(MemoryBarrier);LOAD(GetTexImage);LOAD(GetString);LOAD(PixelStorei);
    LOAD(GetStringi);LOAD(Uniform4fv);LOAD(TexStorage2D);LOAD(TexSubImage2D);LOAD(GenerateMipmap);
    LOAD(GetInteger64v);LOAD(GetError);LOAD(Finish);LOAD(Uniform2uiv);
    GLint64 major=0,minor=0;
    GetInteger64v(GL_MAJOR_VERSION,&major);GetInteger64v(GL_MINOR_VERSION,&minor);
    if(major>4 || (major==4 && minor>=5)) LOAD(GetTextureSubImage);
}
#undef LOAD

GLuint Resources::build_program(const GLchar* source) {
    GLuint shader=CreateShader(GL_COMPUTE_SHADER);
    ShaderSource(shader,1,&source,nullptr);
    CompileShader(shader);
    GLint ok=0;
    GetShaderiv(shader,GL_COMPILE_STATUS,&ok);
    if(!ok) {
        GLint length=0;
        GetShaderiv(shader,GL_INFO_LOG_LENGTH,&length);
        std::string log(size_t(std::max(1,length)),'\0');
        GetShaderInfoLog(shader,length,nullptr,log.data());
        DeleteShader(shader);
        throw std::runtime_error("VioSim compute shader compilation failed: "+log);
    }
    GLuint result=CreateProgram();
    AttachShader(result,shader);
    LinkProgram(result);
    DeleteShader(shader);
    GetProgramiv(result,GL_LINK_STATUS,&ok);
    if(!ok) {
        GLint length=0;
        GetProgramiv(result,GL_INFO_LOG_LENGTH,&length);
        std::string log(size_t(std::max(1,length)),'\0');
        GetProgramInfoLog(result,length,nullptr,log.data());
        DeleteProgram(result);
        throw std::runtime_error("VioSim compute shader link failed: "+log);
    }
    programs_.push_back(result);
    return result;
}

void Resources::create_textures(GLsizei count,GLuint* names) {
    GenTextures(count,names);
    textures_.insert(textures_.end(),names,names+count);
}

void Resources::release_textures(std::vector<GLuint>& names) {
    if(names.empty()) return;
    DeleteTextures(GLsizei(names.size()),names.data());
    for(const auto name:names)
        textures_.erase(std::remove(textures_.begin(),textures_.end(),name),textures_.end());
    names.clear();
}

void Resources::create_buffers(GLsizei count,GLuint* names) {
    GenBuffers(count,names);
    buffers_.insert(buffers_.end(),names,names+count);
}

Resources::~Resources() {
    if(buffers_.empty() && textures_.empty() && programs_.empty()) return;
    try {
        const CurrentContext active(context);
        if(!buffers_.empty()) DeleteBuffers(GLsizei(buffers_.size()),buffers_.data());
        if(!textures_.empty()) DeleteTextures(GLsizei(textures_.size()),textures_.data());
        for(GLuint program:programs_) DeleteProgram(program);
    } catch(...) {
        // If EGL lost this context, its destruction also releases its GL objects.
    }
}

} // namespace vio::gpu
#endif
