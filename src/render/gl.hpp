// ariFS OpenGL loader abstraction.
// Desktop (Windows/macOS/Linux): Khronos glcorearb declarations + function pointers
// loaded at runtime via SDL_GL_GetProcAddress (no link-time OpenGL dependency).
// Android: native GLES3 headers from the NDK.
#pragma once

#ifdef ARIFS_GLES
#include <GLES3/gl3.h>
// OpenGL ES 3.0 exposes glDrawBuffers() but not the singular glDrawBuffer()
// that desktop GL (and the renderer) uses; provide it as a thin wrapper.
inline void glDrawBuffer(GLenum mode) {
    const GLenum modes[1] = {mode};
    glDrawBuffers(1, modes);
}
#else
#include <khronos/glcorearb.h>
#include <SDL3/SDL.h>

struct GLApi {
    PFNGLGENVERTEXARRAYSPROC GenVertexArrays;
    PFNGLBINDVERTEXARRAYPROC BindVertexArray;
    PFNGLDELETEVERTEXARRAYSPROC DeleteVertexArrays;
    PFNGLGENBUFFERSPROC GenBuffers;
    PFNGLBINDBUFFERPROC BindBuffer;
    PFNGLBUFFERDATAPROC BufferData;
    PFNGLBUFFERSUBDATAPROC BufferSubData;
    PFNGLDELETEBUFFERSPROC DeleteBuffers;
    PFNGLENABLEVERTEXATTRIBARRAYPROC EnableVertexAttribArray;
    PFNGLVERTEXATTRIBPOINTERPROC VertexAttribPointer;
    PFNGLCREATESHADERPROC CreateShader;
    PFNGLSHADERSOURCEPROC ShaderSource;
    PFNGLCOMPILESHADERPROC CompileShader;
    PFNGLGETSHADERIVPROC GetShaderiv;
    PFNGLGETSHADERINFOLOGPROC GetShaderInfoLog;
    PFNGLCREATEPROGRAMPROC CreateProgram;
    PFNGLATTACHSHADERPROC AttachShader;
    PFNGLLINKPROGRAMPROC LinkProgram;
    PFNGLGETPROGRAMIVPROC GetProgramiv;
    PFNGLGETPROGRAMINFOLOGPROC GetProgramInfoLog;
    PFNGLUSEPROGRAMPROC UseProgram;
    PFNGLDELETEPROGRAMPROC DeleteProgram;
    PFNGLDELETESHADERPROC DeleteShader;
    PFNGLGETUNIFORMLOCATIONPROC GetUniformLocation;
    PFNGLUNIFORM1IPROC Uniform1i;
    PFNGLUNIFORM1FPROC Uniform1f;
    PFNGLUNIFORM2FPROC Uniform2f;
    PFNGLUNIFORM3FPROC Uniform3f;
    PFNGLUNIFORM4FPROC Uniform4f;
    PFNGLUNIFORMMATRIX4FVPROC UniformMatrix4fv;
    PFNGLGENTEXTURESPROC GenTextures;
    PFNGLBINDTEXTUREPROC BindTexture;
    PFNGLTEXIMAGE2DPROC TexImage2D;
    PFNGLTEXSUBIMAGE2DPROC TexSubImage2D;
    PFNGLTEXPARAMETERIPROC TexParameteri;
    PFNGLDELETETEXTURESPROC DeleteTextures;
    PFNGLACTIVETEXTUREPROC ActiveTexture;
    PFNGLGENFRAMEBUFFERSPROC GenFramebuffers;
    PFNGLBINDFRAMEBUFFERPROC BindFramebuffer;
    PFNGLFRAMEBUFFERTEXTURE2DPROC FramebufferTexture2D;
    PFNGLFRAMEBUFFERRENDERBUFFERPROC FramebufferRenderbuffer;
    PFNGLGENRENDERBUFFERSPROC GenRenderbuffers;
    PFNGLBINDRENDERBUFFERPROC BindRenderbuffer;
    PFNGLRENDERBUFFERSTORAGEPROC RenderbufferStorage;
    PFNGLRENDERBUFFERSTORAGEMULTISAMPLEPROC RenderbufferStorageMultisample;
    PFNGLCHECKFRAMEBUFFERSTATUSPROC CheckFramebufferStatus;
    PFNGLBLITFRAMEBUFFERPROC BlitFramebuffer;
    PFNGLDELETEFRAMEBUFFERSPROC DeleteFramebuffers;
    PFNGLDELETERENDERBUFFERSPROC DeleteRenderbuffers;
    PFNGLDRAWBUFFERSPROC DrawBuffers;
    PFNGLDRAWBUFFERPROC DrawBuffer;
    PFNGLDRAWELEMENTSPROC DrawElements;
    PFNGLDRAWARRAYSPROC DrawArrays;
    PFNGLDEPTHFUNCPROC DepthFunc;
    PFNGLVIEWPORTPROC Viewport;
    PFNGLCLEARPROC Clear;
    PFNGLCLEARCOLORPROC ClearColor;
    PFNGLENABLEPROC Enable;
    PFNGLDISABLEPROC Disable;
    PFNGLDEPTHMASKPROC DepthMask;
    PFNGLBLENDFUNCPROC BlendFunc;
    PFNGLFRONTFACEPROC FrontFace;
    PFNGLCULLFACEPROC CullFace;
    PFNGLPIXELSTOREIPROC PixelStorei;
    PFNGLGETSTRINGPROC GetString;
    PFNGLGENBUFFERSPROC DummyGen;  // padding safety
};

extern GLApi g_gl;
bool glLoadAll();

#define glGenVertexArrays g_gl.GenVertexArrays
#define glBindVertexArray g_gl.BindVertexArray
#define glDeleteVertexArrays g_gl.DeleteVertexArrays
#define glGenBuffers g_gl.GenBuffers
#define glBindBuffer g_gl.BindBuffer
#define glBufferData g_gl.BufferData
#define glBufferSubData g_gl.BufferSubData
#define glDeleteBuffers g_gl.DeleteBuffers
#define glEnableVertexAttribArray g_gl.EnableVertexAttribArray
#define glVertexAttribPointer g_gl.VertexAttribPointer
#define glCreateShader g_gl.CreateShader
#define glShaderSource g_gl.ShaderSource
#define glCompileShader g_gl.CompileShader
#define glGetShaderiv g_gl.GetShaderiv
#define glGetShaderInfoLog g_gl.GetShaderInfoLog
#define glCreateProgram g_gl.CreateProgram
#define glAttachShader g_gl.AttachShader
#define glLinkProgram g_gl.LinkProgram
#define glGetProgramiv g_gl.GetProgramiv
#define glGetProgramInfoLog g_gl.GetProgramInfoLog
#define glUseProgram g_gl.UseProgram
#define glDeleteProgram g_gl.DeleteProgram
#define glDeleteShader g_gl.DeleteShader
#define glGetUniformLocation g_gl.GetUniformLocation
#define glUniform1i g_gl.Uniform1i
#define glUniform1f g_gl.Uniform1f
#define glUniform2f g_gl.Uniform2f
#define glUniform3f g_gl.Uniform3f
#define glUniform4f g_gl.Uniform4f
#define glUniformMatrix4fv g_gl.UniformMatrix4fv
#define glGenTextures g_gl.GenTextures
#define glBindTexture g_gl.BindTexture
#define glTexImage2D g_gl.TexImage2D
#define glTexSubImage2D g_gl.TexSubImage2D
#define glTexParameteri g_gl.TexParameteri
#define glDeleteTextures g_gl.DeleteTextures
#define glActiveTexture g_gl.ActiveTexture
#define glGenFramebuffers g_gl.GenFramebuffers
#define glBindFramebuffer g_gl.BindFramebuffer
#define glFramebufferTexture2D g_gl.FramebufferTexture2D
#define glFramebufferRenderbuffer g_gl.FramebufferRenderbuffer
#define glGenRenderbuffers g_gl.GenRenderbuffers
#define glBindRenderbuffer g_gl.BindRenderbuffer
#define glRenderbufferStorage g_gl.RenderbufferStorage
#define glRenderbufferStorageMultisample g_gl.RenderbufferStorageMultisample
#define glCheckFramebufferStatus g_gl.CheckFramebufferStatus
#define glBlitFramebuffer g_gl.BlitFramebuffer
#define glDeleteFramebuffers g_gl.DeleteFramebuffers
#define glDeleteRenderbuffers g_gl.DeleteRenderbuffers
#define glDrawBuffers g_gl.DrawBuffers
#define glDrawBuffer g_gl.DrawBuffer
#define glDrawElements g_gl.DrawElements
#define glDrawArrays g_gl.DrawArrays
#define glDepthFunc g_gl.DepthFunc
#define glViewport g_gl.Viewport
#define glClear g_gl.Clear
#define glClearColor g_gl.ClearColor
#define glEnable g_gl.Enable
#define glDisable g_gl.Disable
#define glDepthMask g_gl.DepthMask
#define glBlendFunc g_gl.BlendFunc
#define glFrontFace g_gl.FrontFace
#define glCullFace g_gl.CullFace
#define glPixelStorei g_gl.PixelStorei
#define glGetString g_gl.GetString
#endif
