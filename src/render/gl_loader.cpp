#ifndef ARIFS_GLES
#include "gl.hpp"
#include <cstdio>

GLApi g_gl{};

#define LOAD(name) g_gl.name = (decltype(g_gl.name))SDL_GL_GetProcAddress("gl" #name)

bool glLoadAll() {
    LOAD(GenVertexArrays);
    LOAD(BindVertexArray);
    LOAD(DeleteVertexArrays);
    LOAD(GenBuffers);
    LOAD(BindBuffer);
    LOAD(BufferData);
    LOAD(BufferSubData);
    LOAD(DeleteBuffers);
    LOAD(EnableVertexAttribArray);
    LOAD(VertexAttribPointer);
    LOAD(CreateShader);
    LOAD(ShaderSource);
    LOAD(CompileShader);
    LOAD(GetShaderiv);
    LOAD(GetShaderInfoLog);
    LOAD(CreateProgram);
    LOAD(AttachShader);
    LOAD(LinkProgram);
    LOAD(GetProgramiv);
    LOAD(GetProgramInfoLog);
    LOAD(UseProgram);
    LOAD(DeleteProgram);
    LOAD(DeleteShader);
    LOAD(GetUniformLocation);
    LOAD(Uniform1i);
    LOAD(Uniform1f);
    LOAD(Uniform2f);
    LOAD(Uniform3f);
    LOAD(Uniform4f);
    LOAD(UniformMatrix4fv);
    LOAD(GenTextures);
    LOAD(BindTexture);
    LOAD(TexImage2D);
    LOAD(TexSubImage2D);
    LOAD(TexParameteri);
    LOAD(DeleteTextures);
    LOAD(ActiveTexture);
    LOAD(GenFramebuffers);
    LOAD(BindFramebuffer);
    LOAD(FramebufferTexture2D);
    LOAD(FramebufferRenderbuffer);
    LOAD(GenRenderbuffers);
    LOAD(BindRenderbuffer);
    LOAD(RenderbufferStorage);
    LOAD(RenderbufferStorageMultisample);
    LOAD(CheckFramebufferStatus);
    LOAD(BlitFramebuffer);
    LOAD(DeleteFramebuffers);
    LOAD(DeleteRenderbuffers);
    LOAD(DrawBuffers);
    LOAD(DrawBuffer);
    LOAD(DrawElements);
    LOAD(DrawArrays);
    LOAD(DepthFunc);
    LOAD(Viewport);
    LOAD(Clear);
    LOAD(ClearColor);
    LOAD(Enable);
    LOAD(Disable);
    LOAD(DepthMask);
    LOAD(BlendFunc);
    LOAD(FrontFace);
    LOAD(CullFace);
    LOAD(PixelStorei);
    LOAD(GetString);

    bool ok = g_gl.GenVertexArrays && g_gl.CreateProgram && g_gl.GenFramebuffers &&
              g_gl.BlitFramebuffer && g_gl.TexImage2D;
    if (!ok) std::fprintf(stderr, "[ariFS] OpenGL function loading failed\n");
    return ok;
}
#endif
