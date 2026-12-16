#pragma once
#ifdef VIOSIM_HAVE_EGL_OPENGL
#include "context.hpp"
#include <GL/glcorearb.h>
#include <vector>

namespace vio::gpu {

// All GL names belong to this context, even when a render pass fails to initialize.
class Resources {
protected:
    Context context;
    ~Resources();
    void load_functions();
    GLuint build_program(const GLchar* source);
    void create_textures(GLsizei count,GLuint* names);
    void release_textures(std::vector<GLuint>& names);
    void create_buffers(GLsizei count,GLuint* names);
    PFNGLCREATESHADERPROC CreateShader{}; PFNGLSHADERSOURCEPROC ShaderSource{}; PFNGLCOMPILESHADERPROC CompileShader{};
    PFNGLGETSHADERIVPROC GetShaderiv{}; PFNGLGETSHADERINFOLOGPROC GetShaderInfoLog{}; PFNGLDELETESHADERPROC DeleteShader{};
    PFNGLCREATEPROGRAMPROC CreateProgram{}; PFNGLATTACHSHADERPROC AttachShader{}; PFNGLLINKPROGRAMPROC LinkProgram{};
    PFNGLGETPROGRAMIVPROC GetProgramiv{}; PFNGLGETPROGRAMINFOLOGPROC GetProgramInfoLog{}; PFNGLDELETEPROGRAMPROC DeleteProgram{};
    PFNGLUSEPROGRAMPROC UseProgram{}; PFNGLGETUNIFORMLOCATIONPROC GetUniformLocation{}; PFNGLUNIFORM1IPROC Uniform1i{};
    PFNGLUNIFORM1FPROC Uniform1f{}; PFNGLUNIFORM3FVPROC Uniform3fv{}; PFNGLGENTEXTURESPROC GenTextures{};
    PFNGLBINDTEXTUREPROC BindTexture{}; PFNGLTEXSTORAGE3DPROC TexStorage3D{}; PFNGLTEXSUBIMAGE3DPROC TexSubImage3D{};
    PFNGLTEXPARAMETERIPROC TexParameteri{}; PFNGLDELETETEXTURESPROC DeleteTextures{}; PFNGLACTIVETEXTUREPROC ActiveTexture{};
    PFNGLGENBUFFERSPROC GenBuffers{}; PFNGLBINDBUFFERPROC BindBuffer{}; PFNGLBUFFERDATAPROC BufferData{};
    PFNGLBINDBUFFERBASEPROC BindBufferBase{}; PFNGLDELETEBUFFERSPROC DeleteBuffers{}; PFNGLBINDIMAGETEXTUREPROC BindImageTexture{};
    PFNGLDISPATCHCOMPUTEPROC DispatchCompute{}; PFNGLMEMORYBARRIERPROC MemoryBarrier{}; PFNGLGETTEXIMAGEPROC GetTexImage{};
    PFNGLGETSTRINGPROC GetString{}; PFNGLPIXELSTOREIPROC PixelStorei{}; PFNGLGETERRORPROC GetError{};
    PFNGLGETSTRINGIPROC GetStringi{};
    PFNGLUNIFORM4FVPROC Uniform4fv{};
    PFNGLTEXSTORAGE2DPROC TexStorage2D{};
    PFNGLTEXSUBIMAGE2DPROC TexSubImage2D{};
    PFNGLGENERATEMIPMAPPROC GenerateMipmap{};
    PFNGLGETTEXTURESUBIMAGEPROC GetTextureSubImage{};
    PFNGLGETINTEGER64VPROC GetInteger64v{};
    PFNGLFINISHPROC Finish{};
    PFNGLUNIFORM1FVPROC Uniform1fv{};
    PFNGLUNIFORM2UIVPROC Uniform2uiv{};

private:
    std::vector<GLuint> textures_,buffers_,programs_;
};

} // namespace vio::gpu
#endif
