// Shared shader-program helper for ariFS renderer and UI.
#pragma once
#include "gl.hpp"
#include <cstdio>
#include <cstring>
#include <string>
#include <unordered_map>

namespace arifs {

inline const char* glslPrefix() {
#ifdef ARIFS_GLES
    return "#version 300 es\nprecision highp float;\nprecision highp int;\n";
#else
    return "#version 330 core\n";
#endif
}

inline GLuint loadShader(GLenum type, const std::string& src, const char* name) {
    GLuint sh = glCreateShader(type);
    std::string full = std::string(glslPrefix()) + src;
    const char* srcs[1] = {full.c_str()};
    glShaderSource(sh, 1, srcs, nullptr);
    glCompileShader(sh);
    GLint ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetShaderInfoLog(sh, sizeof(log), nullptr, log);
        std::fprintf(stderr, "[ariFS] shader %s compile failed:\n%s\n", name, log);
    }
    return sh;
}

struct Program {
    GLuint id = 0;
    std::unordered_map<std::string, int> locs;
    bool link(const std::string& vs, const std::string& fs, const char* name) {
        GLuint v = loadShader(GL_VERTEX_SHADER, vs, name);
        GLuint f = loadShader(GL_FRAGMENT_SHADER, fs, name);
        id = glCreateProgram();
        glAttachShader(id, v);
        glAttachShader(id, f);
        glLinkProgram(id);
        GLint ok = 0;
        glGetProgramiv(id, GL_LINK_STATUS, &ok);
        if (!ok) {
            char log[2048];
            glGetProgramInfoLog(id, sizeof(log), nullptr, log);
            std::fprintf(stderr, "[ariFS] program %s link failed:\n%s\n", name, log);
            return false;
        }
        glDeleteShader(v);
        glDeleteShader(f);
        return true;
    }
    int u(const char* name) {
        auto it = locs.find(name);
        if (it != locs.end()) return it->second;
        int l = glGetUniformLocation(id, name);
        locs[name] = l;
        return l;
    }
    void use() const { glUseProgram(id); }
};

}  // namespace arifs
