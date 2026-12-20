// ariFS renderer core: GL programs, procedural terrain/airports, sky, clouds,
// rain, shadow mapping and the render-target pipeline.
#include "renderer.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <chrono>

namespace arifs {

// ---------------------------------------------------------------- geometry
void geomNormals(Geom& g, bool smooth) {
    size_t n = g.vcount();
    std::vector<Vec3> acc(n, {0, 0, 0});
    auto P = [&](uint32_t i) { return Vec3(g.verts[i * 12], g.verts[i * 12 + 1], g.verts[i * 12 + 2]); };
    for (size_t t = 0; t + 2 < g.idx.size(); t += 3) {
        Vec3 a = P(g.idx[t]), b = P(g.idx[t + 1]), c = P(g.idx[t + 2]);
        Vec3 fn = (b - a).cross(c - a);
        if (smooth) {
            acc[g.idx[t]] += fn; acc[g.idx[t + 1]] += fn; acc[g.idx[t + 2]] += fn;
        } else {
            Vec3 nn = fn.normalized();
            for (int k = 0; k < 3; k++) {
                uint32_t i = g.idx[t + k];
                g.verts[i * 12 + 3] = (float)nn.x; g.verts[i * 12 + 4] = (float)nn.y; g.verts[i * 12 + 5] = (float)nn.z;
            }
        }
    }
    if (smooth) {
        for (size_t i = 0; i < n; i++) {
            Vec3 nn = acc[i].normalized();
            if (nn.lengthSq() < 0.5) nn = {0, 1, 0};
            g.verts[i * 12 + 3] = (float)nn.x; g.verts[i * 12 + 4] = (float)nn.y; g.verts[i * 12 + 5] = (float)nn.z;
        }
    }
}

Geom boxGeom(float w, float h, float d) {
    Geom g;
    float x = w / 2, y = h / 2, z = d / 2;
    // 6 faces, each 4 verts (flat normals computed later)
    auto face = [&](Vec3 p1, Vec3 p2, Vec3 p3, Vec3 p4) {
        uint32_t b = (uint32_t)g.vcount();
        g.vert(p1.x,p1.y,p1.z, 0,1,0, 0,0); g.vert(p2.x,p2.y,p2.z, 0,1,0, 1,0);
        g.vert(p3.x,p3.y,p3.z, 0,1,0, 1,1); g.vert(p4.x,p4.y,p4.z, 0,1,0, 0,1);
        g.quad(b, b+1, b+2, b+3);
    };
    face({-x,-y,-z},{-x,-y,z},{-x,y,z},{-x,y,-z});   // -x
    face({x,-y,z},{x,-y,-z},{x,y,-z},{x,y,z});       // +x
    face({-x,-y,z},{x,-y,z},{x,-y,-z},{-x,-y,-z});   // -y
    face({-x,y,-z},{x,y,-z},{x,y,z},{-x,y,z});       // +y
    face({-x,-y,-z},{x,-y,-z},{x,y,-z},{-x,y,-z});   // -z
    face({x,-y,z},{-x,-y,z},{-x,y,z},{x,y,z});       // +z
    geomNormals(g, false);
    return g;
}

Geom quadGeom(float w, float h) {
    Geom g;
    g.vert(-w/2,-h/2,0, 0,0,1, 0,0); g.vert(w/2,-h/2,0, 0,0,1, 1,0);
    g.vert(w/2,h/2,0, 0,0,1, 1,1);  g.vert(-w/2,h/2,0, 0,0,1, 0,1);
    g.quad(0,1,2,3);
    return g;
}

Geom cylinderXGeom(float r0, float r1, float len, int segs) {
    Geom g;
    for (int side = 0; side < 2; side++) {
        float xx = side == 0 ? -len/2 : len/2;
        float r = side == 0 ? r0 : r1;
        for (int i = 0; i <= segs; i++) {
            double a = i * 2 * kPi / segs;
            g.vert(xx, std::cos(a)*r, std::sin(a)*r, 0, std::cos(a), std::sin(a), (float)i/segs, (float)side);
        }
    }
    for (int i = 0; i < segs; i++) {
        uint32_t a=i, b=i+1, c=segs+1+i, d=segs+1+i+1;
        g.quad(a,b,d,c);
    }
    geomNormals(g, true);
    return g;
}

Geom cylinderYGeom(float r0, float r1, float len, int segs) {
    Geom g;
    for (int side = 0; side < 2; side++) {
        float yy = side == 0 ? -len/2 : len/2;
        float r = side == 0 ? r0 : r1;
        for (int i = 0; i <= segs; i++) {
            double a = i * 2 * kPi / segs;
            g.vert(std::cos(a)*r, yy, std::sin(a)*r, std::cos(a), 0, std::sin(a), (float)i/segs, (float)side);
        }
    }
    for (int i = 0; i < segs; i++) {
        uint32_t a=i, b=i+1, c=segs+1+i, d=segs+1+i+1;
        g.quad(a,b,d,c);
    }
    geomNormals(g, true);
    return g;
}

Geom sphereGeom(float r, int lonSegs, int latSegs) {
    Geom g;
    for (int j = 0; j <= latSegs; j++) {
        double phi = j * kPi / latSegs;  // 0 top
        for (int i = 0; i <= lonSegs; i++) {
            double th = i * 2 * kPi / lonSegs;
            Vec3 p{std::sin(phi)*std::cos(th)*r, std::cos(phi)*r, std::sin(phi)*std::sin(th)*r};
            Vec3 n = p.normalized();
            g.vert((float)p.x,(float)p.y,(float)p.z,(float)n.x,(float)n.y,(float)n.z,(float)i/lonSegs,(float)j/latSegs);
        }
    }
    for (int j = 0; j < latSegs; j++)
        for (int i = 0; i < lonSegs; i++) {
            uint32_t a = j*(lonSegs+1)+i, b=a+1, c=a+lonSegs+1, d=c+1;
            g.quad(a,b,d,c);
        }
    return g;
}

Geom discGeom(float r, int segs) {
    Geom g;
    g.vert(0,0,0, 0,0,1, 0.5f,0.5f);
    for (int i = 0; i <= segs; i++) {
        double a = i * 2 * kPi / segs;
        float u = 0.5f + 0.5f * std::cos(a), v = 0.5f + 0.5f * std::sin(a);
        g.vert(std::cos(a)*r, std::sin(a)*r, 0, 0,0,1, u, v);
    }
    for (int i = 0; i < segs; i++) g.tri(0, 1+i, 2+i);
    return g;
}

Geom loftGeom(const std::vector<std::vector<Vec3>>& rings, bool capStart, bool capEnd) {
    Geom g;
    size_t R = rings.size();
    if (R < 2) return g;
    size_t S = rings[0].size();
    for (size_t i = 0; i < R; i++) {
        for (size_t j = 0; j <= S; j++) {
            Vec3 p = rings[i][j % S];
            g.vert((float)p.x,(float)p.y,(float)p.z, 0,1,0, (float)(j % S)/ (float)S, (float)i/(float)(R-1));
        }
    }
    for (size_t i = 0; i + 1 < R; i++) {
        for (size_t j = 0; j < S; j++) {
            uint32_t a = (uint32_t)(i*(S+1)+j), b=a+1, c=a+S+1, d=c+1;
            g.quad(a,b,d,c);
        }
    }
    auto cap = [&](const std::vector<Vec3>& ring, bool flip) {
        Vec3 c{0,0,0};
        for (auto& p : ring) c += p;
        c = c / (double)ring.size();
        uint32_t ci = (uint32_t)g.vcount();
        g.vert((float)c.x,(float)c.y,(float)c.z, 0,1,0, 0.5f,0.5f);
        uint32_t b = (uint32_t)g.vcount();
        for (size_t j = 0; j <= S; j++) {
            Vec3 p = ring[j % S];
            g.vert((float)p.x,(float)p.y,(float)p.z, 0,1,0, 0.5f+0.5f*(float)j/S, 0.5f);
        }
        for (size_t j = 0; j < S; j++) {
            if (flip) g.tri(ci, b+j+1, b+j); else g.tri(ci, b+j, b+j+1);
        }
    };
    if (capStart) cap(rings.front(), true);
    if (capEnd) cap(rings.back(), false);
    geomNormals(g, true);
    return g;
}

Geom mirrorYGeom(const Geom& src) {
    Geom g = src;
    for (size_t i = 0; i < g.vcount(); i++) {
        g.verts[i*12+1] = -g.verts[i*12+1];
        g.verts[i*12+4] = -g.verts[i*12+4];
    }
    for (size_t t = 0; t + 2 < g.idx.size(); t += 3) std::swap(g.idx[t+1], g.idx[t+2]);
    return g;
}

Mesh uploadGeom(const Geom& g, const Material& m, const std::string& name) {
    Mesh mesh;
    mesh.mat = m;
    mesh.castShadow = m.castShadow;
    mesh.receiveShadow = m.receiveShadow;
    mesh.name = name;
    mesh.indexCount = (uint32_t)g.idx.size();
    if (!g.verts.empty()) {
        Vec3 mn{1e30, 1e30, 1e30}, mx{-1e30, -1e30, -1e30};
        for (size_t i = 0; i + 2 < g.verts.size(); i += 12) {
            mn.x = std::min(mn.x, (double)g.verts[i]);
            mn.y = std::min(mn.y, (double)g.verts[i + 1]);
            mn.z = std::min(mn.z, (double)g.verts[i + 2]);
            mx.x = std::max(mx.x, (double)g.verts[i]);
            mx.y = std::max(mx.y, (double)g.verts[i + 1]);
            mx.z = std::max(mx.z, (double)g.verts[i + 2]);
        }
        mesh.boundsCenter = (mn + mx) * 0.5;
        mesh.boundsRadius = (float)((mx - mn).length() * 0.5);
        mesh.hasBounds = true;
    }
    glGenVertexArrays(1, &mesh.vao);
    glBindVertexArray(mesh.vao);
    glGenBuffers(1, &mesh.vbo);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
    glBufferData(GL_ARRAY_BUFFER, g.verts.size()*sizeof(float), g.verts.data(), GL_STATIC_DRAW);
    glGenBuffers(1, &mesh.ebo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, g.idx.size()*sizeof(uint32_t), g.idx.data(), GL_STATIC_DRAW);
    struct Attr { int loc; int n; int off; };
    for (auto a : {Attr{0,3,0}, Attr{1,3,12}, Attr{2,2,24}, Attr{3,4,32}}) {
        glEnableVertexAttribArray(a.loc);
        glVertexAttribPointer(a.loc, a.n, GL_FLOAT, GL_FALSE, 48, (void*)(uintptr_t)a.off);
    }
    glBindVertexArray(0);
    return mesh;
}

// ---------------------------------------------------------------- sun/sky
SunInfo Renderer::computeSun(double tod, const WeatherState& wx) {
    SunInfo s;
    double frac = (tod - 6.0) / 12.0;
    s.elevDeg = std::sin(frac * kPi) * 62.0;
    s.azimDeg = std::fmod(90.0 + (tod - 6.0) * 15.0 + 360.0, 360.0);
    double el = s.elevDeg * kDeg2Rad, az = s.azimDeg * kDeg2Rad;
    s.dirToSun = {std::sin(az)*std::cos(el), std::sin(el), -std::cos(az)*std::cos(el)};
    s.nightFactor = (float)smoothstep(6.0, -7.0, s.elevDeg);
    float dayF = clampd(std::sin(el), 0.0f, 1.0f);
    s.sunIntensity = (0.15f + 1.15f * dayF) * (s.elevDeg > -2 ? 1.0f : 0.25f);
    // sun color: warm at low elevation
    float lowSun = 1.0f - clampd(s.elevDeg / 22.0f, 0.0f, 1.0f);
    Vec3 warm{1.0, 0.52, 0.22}, noon{1.0, 0.94, 0.82};
    s.sunColor = warm * lowSun + noon * (1 - lowSun);
    // sky colors
    Vec3 zenDay{0.16, 0.36, 0.78}, horDay{0.62, 0.76, 0.90};
    Vec3 zenDusk{0.10, 0.16, 0.38}, horDusk{0.98, 0.55, 0.28};
    Vec3 zenNight{0.008, 0.015, 0.05}, horNight{0.04, 0.06, 0.11};
    float duskF = clampd(1.0f - std::abs(s.elevDeg) / 14.0f, 0.0f, 1.0f) * (s.elevDeg > -7 ? 1.0f : 0.0f);
    Vec3 zen = zenDay * (1 - duskF) + zenDusk * duskF;
    Vec3 hor = horDay * (1 - duskF) + horDusk * duskF;
    // overcast greying
    float grey = clampd(wx.cloudCover * 0.7f + wx.rain * 0.3f, 0.0f, 1.0f);
    zen = zen * (1 - grey*0.6f) + Vec3{0.32,0.36,0.42} * grey*0.6f;
    hor = hor * (1 - grey*0.75f) + Vec3{0.55,0.58,0.62} * grey*0.75f;
    s.skyColor = zen * (1 - s.nightFactor) + zenNight * s.nightFactor;
    if (wx.storm) s.skyColor = s.skyColor * 0.55f + Vec3{0.10,0.11,0.14};
    s.fogColor = hor * (1 - s.nightFactor) + horNight * s.nightFactor;
    if (wx.storm) s.fogColor = s.fogColor * 0.6f + Vec3{0.16,0.17,0.20};
    s.groundColor = s.skyColor * 0.42f + Vec3{0.05,0.045,0.035};
    // moonlight at night keeps scene readable
    if (s.nightFactor > 0.5f) {
        s.sunIntensity = 0.32f * s.nightFactor + s.sunIntensity * (1 - s.nightFactor);
        s.sunColor = Vec3{0.55, 0.65, 0.85};
        double maz = (s.azimDeg + 180.0) * kDeg2Rad, mel = 38 * kDeg2Rad;
        s.dirToSun = {std::sin(maz)*std::cos(mel), std::sin(mel), -std::cos(maz)*std::cos(mel)};
    }
    return s;
}

const char* presetName(int idx) {
    idx = std::max(0, std::min(7, idx));
    return kGraphicsPresets[idx].name;
}

int Renderer::recommendedPreset(const char* glRenderer) {
#ifdef ARIFS_GLES
    // Android: map GPU strings to the dedicated mobile presets (5/6/7).
    if (!glRenderer) return 6;
    {
        std::string r = glRenderer;
        auto has = [&](const char* t) { return r.find(t) != std::string::npos; };
        if (has("llvmpipe") || has("SwiftShader") || has("Software") || has("Adreno 3") ||
            has("Adreno 4") || has("Adreno 5") || has("Mali-4") || has("Mali-T"))
            return 5;  // Android Performance
        if (has("Adreno 6") || has("Adreno 7") || has("Mali-G7") || has("Mali-G8") || has("Apple"))
            return 7;  // Android High
        return 6;      // Android Balanced
    }
#endif
    if (!glRenderer) return 2;
    std::string r = glRenderer;
    auto has = [&](const char* s) { return r.find(s) != std::string::npos; };
    if (has("llvmpipe") || has("SwiftShader") || has("Software")) return 0;
    if (has("Intel") || has("Mali") || has("Adreno 3") || has("Adreno 4") || has("Adreno 5")) return 1;
    if (has("Adreno 6") || has("Mali-G7") || has("Apple")) return 2;
    return 3;  // discrete/fine GPUs: High
}

// ---------------------------------------------------------------- shaders
static const char* kLitVS = R"(
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNormal;
layout(location=2) in vec2 aUV;
layout(location=3) in vec4 aColor;
uniform mat4 uPV;
uniform mat4 uModel;
out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vUV;
out vec4 vColor;
void main(){
  vec4 wp = uModel * vec4(aPos, 1.0);
  vWorldPos = wp.xyz;
  vNormal = mat3(uModel) * aNormal;
  vUV = aUV;
  vColor = aColor;
  gl_Position = uPV * wp;
}
)";

static const char* kLitFS = R"(
uniform vec3 uSunDir;
uniform vec3 uSunColor;
uniform float uSunIntensity;
uniform vec3 uSkyColor;
uniform vec3 uGroundColor;
uniform vec3 uCamPos;
uniform vec3 uFogColor;
uniform float uFogDensity;
uniform vec4 uBaseColor;
uniform vec2 uMetalRough;
uniform vec3 uEmissive;
uniform float uEmissiveStrength;
uniform int uEmissiveFromTex;
uniform int uUseTex;
uniform int uUseVertexColor;
uniform mat4 uLightVP;
uniform float uShadowSize;
uniform sampler2D uTex;
uniform sampler2D uShadowMap;
in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUV;
in vec4 vColor;
out vec4 fragColor;
float shadowFactor(vec3 N, float NdotL){
  vec4 lp = uLightVP * vec4(vWorldPos, 1.0);
  if(lp.w <= 0.0) return 1.0;
  vec3 pc = lp.xyz / lp.w * 0.5 + 0.5;
  if(pc.x < 0.0 || pc.x > 1.0 || pc.y < 0.0 || pc.y > 1.0 || pc.z > 1.0 || pc.z < 0.0) return 1.0;
  float bias = clamp(0.0022 * tan(acos(clamp(NdotL, 0.0, 1.0))) + 0.0006, 0.0006, 0.006);
  float texel = 1.0 / uShadowSize;
  float s = 0.0;
  for(int x = -1; x <= 1; x++)
    for(int y = -1; y <= 1; y++){
      float d = texture(uShadowMap, pc.xy + vec2(float(x), float(y)) * texel).r;
      s += (pc.z - bias > d) ? 0.0 : 1.0;
    }
  return s / 9.0;
}
void main(){
  vec3 N = normalize(vNormal);
  if(!gl_FrontFacing) N = -N;
  vec3 albedo = uBaseColor.rgb;
  vec4 texel = vec4(1.0);
  if(uUseTex == 1){ texel = texture(uTex, vUV); albedo *= texel.rgb; }
  if(uUseVertexColor == 1){ albedo *= vColor.rgb; }
  float metal = uMetalRough.x;
  float rough = clamp(uMetalRough.y, 0.06, 1.0);
  vec3 V = normalize(uCamPos - vWorldPos);
  vec3 L = uSunDir;
  float NdotLraw = dot(N, L);
  float NdotL = max(NdotLraw, 0.0);
  float shadow = shadowFactor(N, NdotL);
  vec3 H = normalize(L + V);
  float NdotH = max(dot(N, H), 0.0);
  float NdotV = max(dot(N, V), 0.0);
  float VdotH = max(dot(V, H), 0.0);
  float a = rough * rough;
  float a2 = a * a;
  float denom = NdotH * NdotH * (a2 - 1.0) + 1.0;
  float D = a2 / (3.14159 * denom * denom);
  float k = a * 0.5;
  float G = (NdotL / (NdotL * (1.0 - k) + k + 1e-5)) * (NdotV / (NdotV * (1.0 - k) + k + 1e-5));
  vec3 F0 = mix(vec3(0.04), albedo, metal);
  vec3 Fres = F0 + (1.0 - F0) * pow(1.0 - VdotH, 5.0);
  vec3 spec = (D * G * Fres) / max(4.0 * NdotV * NdotL, 0.001);
  vec3 lig = uSunColor * uSunIntensity;
  vec3 direct = (albedo * (1.0 - metal) / 3.14159 + spec) * lig * NdotL * shadow;
  float wrap = clamp((NdotLraw + 0.4) / 1.4, 0.0, 1.0);
  vec3 amb = mix(uGroundColor, uSkyColor, N.y * 0.5 + 0.5) * albedo * (0.30 + 0.70 * wrap);
  vec3 col = direct + amb * (1.0 - metal * 0.65);
  vec3 emis = uEmissive * uEmissiveStrength;
  if(uEmissiveFromTex == 1) emis = texel.rgb * uEmissive * uEmissiveStrength;
  if(uUseVertexColor == 1) emis *= vColor.rgb;
  col += emis;
  float dist = length(uCamPos - vWorldPos);
  float f2 = 1.0 - exp(-uFogDensity * uFogDensity * dist * dist);
  col = mix(col, uFogColor, clamp(f2, 0.0, 1.0));
  float alphaOut = uBaseColor.a * vColor.a;
  if(uUseTex == 1) alphaOut *= texel.a;
  fragColor = vec4(col, alphaOut);
}
)";

static const char* kSkyVS = R"(
layout(location=0) in vec3 aPos;
uniform mat4 uMVP;
out vec3 vDir;
void main(){
  vDir = aPos;
  gl_Position = uMVP * vec4(aPos, 1.0);
}
)";

static const char* kSkyFS = R"(
uniform vec3 uSunDir;
uniform vec3 uSunColor;
uniform float uSunIntensity;
uniform vec3 uZenith;
uniform vec3 uHorizon;
uniform vec3 uGroundHaze;
uniform float uNight;
uniform float uStorm;
in vec3 vDir;
out vec4 fragColor;
float hash3(vec3 p){
  p = fract(p * 0.1031);
  p += dot(p, p.zyx + 31.32);
  return fract((p.x + p.y) * p.z);
}
void main(){
  vec3 d = normalize(vDir);
  float h = clamp(d.y, -1.0, 1.0);
  vec3 col = mix(uHorizon, uZenith, pow(clamp(h, 0.0, 1.0), 0.55));
  col = mix(col, uGroundHaze, smoothstep(0.0, -0.25, h));
  float sd = dot(d, uSunDir);
  float disc = smoothstep(0.9993, 0.99975, sd);
  float glow = pow(max(sd, 0.0), 220.0) * 0.55 + pow(max(sd, 0.0), 8.0) * 0.16;
  col += (uSunColor * (disc * 2.6 + glow) * uSunIntensity) * (1.0 - uNight * 0.92) * (1.0 - uStorm * 0.85);
  // stars
  if(uNight > 0.02 && h > 0.02){
    vec3 cell = floor(d * 260.0);
    float sh = hash3(cell);
    float star = step(0.9975, sh);
    float tw = 0.6 + 0.4 * hash3(cell + 7.0);
    col += vec3(0.9, 0.95, 1.0) * star * tw * uNight * smoothstep(0.02, 0.3, h) * (1.0 - uStorm);
  }
  fragColor = vec4(col, 1.0);
}
)";

static const char* kUnlitVS = R"(
layout(location=0) in vec3 aPos;
layout(location=2) in vec2 aUV;
layout(location=3) in vec4 aColor;
uniform mat4 uMVP;
out vec2 vUV;
out vec4 vColor;
void main(){
  vUV = aUV;
  vColor = aColor;
  gl_Position = uMVP * vec4(aPos, 1.0);
}
)";

static const char* kUnlitFS = R"(
uniform sampler2D uTex;
uniform vec4 uTint;
in vec2 vUV;
in vec4 vColor;
out vec4 fragColor;
void main(){
  vec4 t = texture(uTex, vUV);
  fragColor = t * uTint * vColor;
}
)";

static const char* kDepthVS = R"(
layout(location=0) in vec3 aPos;
uniform mat4 uLightMVP;
uniform mat4 uModel;
void main(){
  gl_Position = uLightMVP * uModel * vec4(aPos, 1.0);
}
)";

static const char* kDepthFS = R"(
out vec4 fragColor;
void main(){ fragColor = vec4(1.0); }
)";

static const char* kPointsVS = R"(
layout(location=0) in vec3 aPos;
uniform mat4 uMVP;
uniform float uSize;
void main(){
  vec4 mv = uMVP * vec4(aPos, 1.0);
  gl_Position = mv;
  gl_PointSize = clamp(uSize * 140.0 / max(-mv.z, 1.0), 1.0, 6.0);
}
)";

static const char* kPointsFS = R"(
uniform vec4 uColor;
out vec4 fragColor;
void main(){
  vec2 c = gl_PointCoord - 0.5;
  float d = length(c);
  float a = smoothstep(0.5, 0.12, d) * uColor.a;
  fragColor = vec4(uColor.rgb, a);
}
)";

void Renderer::buildPrograms() {
    progLit_.link(kLitVS, kLitFS, "lit");
    progSky_.link(kSkyVS, kSkyFS, "sky");
    progUnlit_.link(kUnlitVS, kUnlitFS, "unlit");
    progDepth_.link(kDepthVS, kDepthFS, "depth");
    progPoints_.link(kPointsVS, kPointsFS, "points");
}

void Renderer::buildSkyMesh() {
    Geom g;
    // cube with corners +-1, inward faces (winding irrelevant: depth write off, cull off)
    float c[24] = {-1,-1,-1, 1,-1,-1, 1,1,-1, -1,1,-1, -1,-1,1, 1,-1,1, 1,1,1, -1,1,1};
    int faces[6][4] = {{0,1,2,3},{5,4,7,6},{4,0,3,7},{1,5,6,2},{3,2,6,7},{4,5,1,0}};
    for (int f = 0; f < 6; f++) {
        uint32_t b = (uint32_t)g.vcount();
        for (int k = 0; k < 4; k++) {
            int i = faces[f][k];
            g.vert(c[i*3], c[i*3+1], c[i*3+2], 0,1,0, 0,0);
        }
        g.quad(b, b+1, b+2, b+3);
    }
    Material m; m.castShadow = false;
    skyMesh_ = uploadGeom(g, m, "sky");
    skyMesh_.castShadow = false;
    skyMesh_.receiveShadow = false;
}

// ---------------------------------------------------------------- init/fbo
bool Renderer::init(const World& world) {
    world_ = &world;
    buildPrograms();
    buildSkyMesh();
    buildCloudTexture();
    buildAirports();
    buildAircraft();
    // White 1x1 texture for untextured materials.
    {
        unsigned char white[4] = {255, 255, 255, 255};
        glGenTextures(1, &whiteTex_);
        glBindTexture(GL_TEXTURE_2D, whiteTex_);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
    }
    // clouds init
    const auto& preset = kGraphicsPresets[presetIdx_];
    std::mt19937 rng(20240607);
    std::uniform_real_distribution<float> radD(400.0f, 11000.0f), angD(0.0f, 6.2831f), scD(380.0f, 1400.0f), alD(0.35f, 0.8f), sdD(0.0f, 1.0f);
    clouds_.clear();
    for (int i = 0; i < preset.cloudCount; i++) {
        float a = angD(rng), r = radD(rng);
        clouds_.push_back({Vec3{std::cos(a)*r, 900.0f, std::sin(a)*r}, scD(rng) * 0.28f, alD(rng), sdD(rng)});
    }
    // cloud dynamic mesh (max sprites)
    {
        int maxS = 300;
        Geom g;
        g.verts.resize((size_t)maxS * 4 * 12, 0);
        for (int i = 0; i < maxS; i++) {
            uint32_t b = i * 4;
            float uvs[4][2] = {{0,0},{1,0},{1,1},{0,1}};
            for (int k = 0; k < 4; k++) {
                size_t o = (b + k) * 12;
                g.verts[o+6] = uvs[k][0]; g.verts[o+7] = uvs[k][1];
                g.verts[o+11] = 1.0f;
            }
            g.quad(b, b+1, b+2, b+3);
        }
        Material m; m.transparent = true; m.depthWrite = false; m.doubleSided = true; m.castShadow = false;
        m.tex = cloudTex_.tex; m.useTex = true;
        cloudMesh_ = makeDynamicMesh(g, m, "clouds");
        cloudMesh_.castShadow = false;
    }
    // rain buffers
    {
        rainPositions_.assign(700 * 3, 0);
        std::mt19937 rr(777);
        std::uniform_real_distribution<float> d(-60, 60), h(0, 50);
        for (int i = 0; i < 700; i++) {
            rainPositions_[i*3] = d(rr); rainPositions_[i*3+1] = h(rr); rainPositions_[i*3+2] = d(rr);
        }
        glGenVertexArrays(1, &rainVao_);
        glBindVertexArray(rainVao_);
        glGenBuffers(1, &rainVbo_);
        glBindBuffer(GL_ARRAY_BUFFER, rainVbo_);
        glBufferData(GL_ARRAY_BUFFER, rainPositions_.size()*sizeof(float), rainPositions_.data(), GL_DYNAMIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 12, nullptr);
        glBindVertexArray(0);
    }
    ready_ = true;
    return true;
}

void Renderer::shutdown() {
    // Best effort cleanup (process exits anyway).
    ready_ = false;
}

void Renderer::ensureFbo() {
    const GraphicsPreset& p = kGraphicsPresets[presetIdx_];
    double effScale = dynScaleAbs_ > 0 ? dynScaleAbs_ : p.renderScale;
    int w = std::max(64, (int)std::lround(winW_ * effScale));
    int h = std::max(64, (int)std::lround(winH_ * effScale));
    bool want = (std::abs(effScale - 1.0) > 0.01) || p.msaa;
    if (!want) { useFbo_ = false; fboW_ = winW_; fboH_ = winH_; return; }
    if (useFbo_ && fboW_ == w && fboH_ == h) return;
    useFbo_ = true;
    fboW_ = w; fboH_ = h;
    auto delTex = [&](unsigned int& t) { if (t) { glDeleteTextures(1, &t); t = 0; } };
    auto delFbo = [&](unsigned int& t) { if (t) { glDeleteFramebuffers(1, &t); t = 0; } };
    auto delRb = [&](unsigned int& t) { if (t) { glDeleteRenderbuffers(1, &t); t = 0; } };
    delTex(fboTex_); delFbo(fbo_); delRb(fboDepth_);
    delFbo(msaaFbo_); delRb(msaaColor_); delRb(msaaDepth_);
    glGenTextures(1, &fboTex_);
    glBindTexture(GL_TEXTURE_2D, fboTex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glGenFramebuffers(1, &fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, fboTex_, 0);
    glGenRenderbuffers(1, &fboDepth_);
    glBindRenderbuffer(GL_RENDERBUFFER, fboDepth_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, fboDepth_);
    if (p.msaa) {
        glGenFramebuffers(1, &msaaFbo_);
        glGenRenderbuffers(1, &msaaColor_);
        glGenRenderbuffers(1, &msaaDepth_);
        glBindFramebuffer(GL_FRAMEBUFFER, msaaFbo_);
        glBindRenderbuffer(GL_RENDERBUFFER, msaaColor_);
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, 4, GL_RGBA8, w, h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, msaaColor_);
        glBindRenderbuffer(GL_RENDERBUFFER, msaaDepth_);
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, 4, w, h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, msaaDepth_);
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void Renderer::ensureShadow() {
    int sz = kGraphicsPresets[presetIdx_].shadowSize;
    if (sz == shadowSize_ && (sz == 0 || shadowFbo_ != 0)) return;
    shadowSize_ = sz;
    shadowValid_ = false;
    if (shadowTex_) { glDeleteTextures(1, &shadowTex_); shadowTex_ = 0; }
    if (shadowFbo_) { glDeleteFramebuffers(1, &shadowFbo_); shadowFbo_ = 0; }
    if (sz <= 0) return;
    glGenTextures(1, &shadowTex_);
    glBindTexture(GL_TEXTURE_2D, shadowTex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, sz, sz, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glGenFramebuffers(1, &shadowFbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTex_, 0);
    glDrawBuffer(GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void Renderer::resize(int w, int h) {
    winW_ = std::max(1, w); winH_ = std::max(1, h);
    useFbo_ = false; fboW_ = 0;  // force recreate check
    ensureFbo();
}

void Renderer::setPreset(int idx) {
    presetIdx_ = std::max(0, std::min(7, idx));
    dynScaleAbs_ = 0;  // governor re-derives from the new preset cap
    fboW_ = 0;
    ensureFbo();
    ensureShadow();
}

// Dynamic mesh helper (clouds): same layout but DYNAMIC_DRAW.
Mesh makeDynamicMesh(const Geom& g, const Material& m, const std::string& name) {
    Mesh mesh;
    mesh.mat = m; mesh.name = name;
    mesh.castShadow = m.castShadow;
    mesh.receiveShadow = m.receiveShadow;
    mesh.indexCount = (uint32_t)g.idx.size();
    glGenVertexArrays(1, &mesh.vao);
    glBindVertexArray(mesh.vao);
    glGenBuffers(1, &mesh.vbo);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
    glBufferData(GL_ARRAY_BUFFER, g.verts.size()*sizeof(float), g.verts.data(), GL_DYNAMIC_DRAW);
    glGenBuffers(1, &mesh.ebo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, mesh.ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, g.idx.size()*sizeof(uint32_t), g.idx.data(), GL_STATIC_DRAW);
    struct Attr { int loc; int n; int off; };
    for (auto a : {Attr{0,3,0}, Attr{1,3,12}, Attr{2,2,24}, Attr{3,4,32}}) {
        glEnableVertexAttribArray(a.loc);
        glVertexAttribPointer(a.loc, a.n, GL_FLOAT, GL_FALSE, 48, (void*)(uintptr_t)a.off);
    }
    glBindVertexArray(0);
    return mesh;
}

void destroyMesh(Mesh& m) {
    if (m.vao) { glDeleteVertexArrays(1, &m.vao); m.vao = 0; }
    if (m.vbo) { glDeleteBuffers(1, &m.vbo); m.vbo = 0; }
    if (m.ebo) { glDeleteBuffers(1, &m.ebo); m.ebo = 0; }
    m.indexCount = 0;
}

// ---------------------------------------------------------------- pipeline
Mat4 Renderer::pivotMatrix(const Vec3& pivot, const Vec3& axis, double angleRad) {
    return Mat4::translation(pivot.x, pivot.y, pivot.z) *
           Mat4::axisAngle(axis, angleRad) *
           Mat4::translation(-pivot.x, -pivot.y, -pivot.z);
}

void Renderer::addItem(std::vector<DrawItem>& list, Mesh* m, const Mat4& model) {
    if (!m || !m->valid()) return;
    list.push_back({m, model});
}

void Renderer::drawMeshLit(Mesh& m, const Mat4& model, const SunInfo& sun, const Mat4& lightVP,
                           const Vec3& camPos, float fogDensity, const Vec3& fogColor) {
    const Material& mat = m.mat;
    progLit_.use();
    glUniformMatrix4fv(progLit_.u("uPV"), 1, GL_FALSE, curPV_.m);
    glUniformMatrix4fv(progLit_.u("uModel"), 1, GL_FALSE, model.m);
    glUniform3f(progLit_.u("uSunDir"), (float)sun.dirToSun.x, (float)sun.dirToSun.y, (float)sun.dirToSun.z);
    glUniform3f(progLit_.u("uSunColor"), (float)sun.sunColor.x, (float)sun.sunColor.y, (float)sun.sunColor.z);
    glUniform1f(progLit_.u("uSunIntensity"), sun.sunIntensity);
    glUniform3f(progLit_.u("uSkyColor"), (float)sun.skyColor.x, (float)sun.skyColor.y, (float)sun.skyColor.z);
    glUniform3f(progLit_.u("uGroundColor"), (float)sun.groundColor.x, (float)sun.groundColor.y, (float)sun.groundColor.z);
    glUniform3f(progLit_.u("uCamPos"), (float)camPos.x, (float)camPos.y, (float)camPos.z);
    glUniform3f(progLit_.u("uFogColor"), (float)fogColor.x, (float)fogColor.y, (float)fogColor.z);
    glUniform1f(progLit_.u("uFogDensity"), fogDensity);
    glUniform4f(progLit_.u("uBaseColor"), (float)mat.baseColor.x, (float)mat.baseColor.y, (float)mat.baseColor.z, mat.alpha);
    glUniform2f(progLit_.u("uMetalRough"), mat.metallic, mat.roughness);
    glUniform3f(progLit_.u("uEmissive"), (float)mat.emissive.x, (float)mat.emissive.y, (float)mat.emissive.z);
    glUniform1f(progLit_.u("uEmissiveStrength"), mat.emissiveStrength);
    glUniform1i(progLit_.u("uEmissiveFromTex"), mat.emissiveFromTex ? 1 : 0);
    glUniform1i(progLit_.u("uUseTex"), mat.useTex ? 1 : 0);
    glUniform1i(progLit_.u("uUseVertexColor"), mat.useVertexColor ? 1 : 0);
    glUniformMatrix4fv(progLit_.u("uLightVP"), 1, GL_FALSE, lightVP.m);
    glUniform1f(progLit_.u("uShadowSize"), shadowSize_ > 0 ? (float)shadowSize_ : 1.0f);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, (mat.useTex && mat.tex) ? mat.tex : whiteTex_);
    glUniform1i(progLit_.u("uTex"), 0);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, shadowTex_ ? shadowTex_ : whiteTex_);
    glUniform1i(progLit_.u("uShadowMap"), 1);
    glActiveTexture(GL_TEXTURE0);
    if (mat.transparent) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    } else {
        glDisable(GL_BLEND);
    }
    glDepthMask(mat.depthWrite ? GL_TRUE : GL_FALSE);
    if (mat.doubleSided) glDisable(GL_CULL_FACE);
    else { glEnable(GL_CULL_FACE); glCullFace(GL_BACK); }
    glBindVertexArray(m.vao);
    glDrawElements(GL_TRIANGLES, (GLsizei)m.indexCount, GL_UNSIGNED_INT, nullptr);
    glDepthMask(GL_TRUE);
}

void Renderer::collectAirportItems(const SceneView& v) {
    Mat4 I = Mat4::identity();
    // Distance culling: skip airport geometry far beyond the view radius
    // (e.g. the other airport 14 km away) to save draw calls on mobile.
    double cullDist = kGraphicsPresets[presetIdx_].terrainRadius * 1.25;
    for (auto& m : airportMeshes_) {
        if (m.hasBounds && (m.boundsCenter - v.camera.pos).length() > cullDist + m.boundsRadius)
            continue;
        addItem(drawList_, &m, I);
    }
    if (!v.weather || !world_ || world_->airports().empty()) return;
    const WeatherState& wx = *v.weather;
    SunInfo sun = computeSun(wx.timeOfDay, wx);
    // animated windsocks
    {
        double wsp = std::hypot(wx.windMps.x, wx.windMps.z);
        double droop = (1.0 - std::min(1.0, wsp / 16.0)) * 1.05;
        double th = (wsp > 0.05) ? std::atan2(-wx.windMps.z, wx.windMps.x) : 0.0;
        Mat4 rot = Mat4::axisAngle({0, 1, 0}, th) * Mat4::axisAngle({0, 0, 1}, -droop);
        size_t n = std::min<size_t>(world_->airports().size(), 2);
        for (size_t i = 0; i < n; i++) {
            Mat4 model = Mat4::translation(windsockPos_[i].x, windsockPos_[i].y, windsockPos_[i].z) * rot;
            addItem(drawList_, &windsockMesh_, model);
        }
    }
    // per-frame material updates: edge lights + PAPIs
    float edgeStrength = 0.22f + sun.nightFactor * 2.1f;
    for (int a = 0; a < 2; a++) edgeLightMeshes_[a].mat.emissiveStrength = edgeStrength;
    Vec3 P = v.aircraft ? v.aircraft->model().state.pos : v.camera.pos;
    int aptIdx = 0;
    for (const AirportDef& def : world_->airports()) {
        Vec3 along = def.alongDir(), cross = def.crossDir();
        for (int end = 0; end < 2; end++) {
            Vec3 thr = end == 0 ? def.threshold1() : def.threshold2();
            Vec3 hdgVec = end == 0 ? along : along * -1.0;
            Vec3 d = P - thr;
            double longitudinal = d.dot(hdgVec) * -1.0;  // positive before threshold
            double lateral = std::abs(d.dot(cross));
            double hgt = P.y - thr.y;
            double angleDeg = 0.0;
            if (longitudinal > 1.0) {
                double dist = std::sqrt(longitudinal * longitudinal + lateral * lateral);
                angleDeg = std::atan2(hgt, dist) * kRad2Deg;
            } else {
                angleDeg = 1.2;  // past threshold: below glide
            }
            int whites = angleDeg > 3.4 ? 4 : angleDeg > 2.9 ? 3 : angleDeg > 2.35 ? 2 : angleDeg > 1.8 ? 1 : 0;
            for (int k = 0; k < 4; k++) {
                Mesh& pm = papiMeshes_[(aptIdx * 2 + end) * 4 + k];
                if (!pm.valid()) continue;
                if (k < whites) pm.mat.emissive = {1.0, 0.98, 0.92};
                else pm.mat.emissive = {1.0, 0.10, 0.08};
                pm.mat.emissiveStrength = 0.7f + sun.nightFactor * 3.0f;
            }
        }
        aptIdx++;
    }
}

void Renderer::render(const SceneView& v) {
    if (!ready_ || !v.world || !v.weather) return;
    using namespace std::chrono;
    double now = duration_cast<duration<double>>(steady_clock::now().time_since_epoch()).count();
    frameCounter_++;
    if (lastRenderTime_ > 0) frameDt_ = std::max(0.001, std::min(0.1, now - lastRenderTime_));
    lastRenderTime_ = now;
    ensureFbo();
    const WeatherState& wx = *v.weather;
    SunInfo sun = computeSun(wx.timeOfDay, wx);
    Vec3 camPos = v.camera.pos + v.shake;
    double aspect = winW_ / (double)std::max(1, winH_);
    Mat4 proj = Mat4::perspective(v.camera.fovRad, aspect, v.cockpitView ? 0.08 : 0.3, 45000.0);
    Mat4 view = lookAt(camPos, v.camera.target, v.camera.up);
    Mat4 PV = proj * view;
    curPV_ = PV;
    rebuildTerrain(camPos);

    drawList_.clear();
    transparentList_.clear();
    shadowList_.clear();
    Mat4 I = Mat4::identity();
    if (terrainMesh_.valid()) addItem(shadowList_, &terrainMesh_, I);
    for (auto& m : airportShadowMeshes_) addItem(shadowList_, &m, I);
    collectAirportItems(v);
    if (v.aircraft) {
        const FlightModel& fm = v.aircraft->model();
        Vec3 acPosNow = v.useRenderPos ? v.renderPos : fm.state.pos;
        Quat acQuatNow = v.useRenderPos ? v.renderQuat : fm.state.quat;
        Mat4 acMat = Mat4::translation(acPosNow.x, acPosNow.y, acPosNow.z) * Mat4::fromQuat(acQuatNow);
        collectAircraftItems(v, acMat);
    }
    if (waterMesh_.valid()) addItem(transparentList_, &waterMesh_, I);

    // shadow camera
    Vec3 shadowCenter = v.useRenderPos ? v.renderPos
                                       : (v.aircraft ? v.aircraft->model().state.pos : v.camera.target);
    Vec3 lightPos = shadowCenter + sun.dirToSun * 450.0;
    Vec3 lightUp = std::abs(sun.dirToSun.y) > 0.92 ? Vec3{0, 0, 1} : Vec3{0, 1, 0};
    Mat4 lightVP = Mat4::ortho(-185, 185, -185, 185, 40, 1000) * lookAt(lightPos, shadowCenter, lightUp);
    int shadowEvery = std::max(1, kGraphicsPresets[presetIdx_].shadowEvery);
    bool doShadow = !shadowValid_ || (frameCounter_ % (uint64_t)shadowEvery == 0);
    if (shadowFbo_ && shadowSize_ > 0 && doShadow) {
        glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
        glViewport(0, 0, shadowSize_, shadowSize_);
        glClear(GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        glEnable(GL_CULL_FACE);
        progDepth_.use();
        glUniformMatrix4fv(progDepth_.u("uLightMVP"), 1, GL_FALSE, lightVP.m);
        for (auto& it : shadowList_) {
            if (!it.mesh->castShadow) continue;
            glUniformMatrix4fv(progDepth_.u("uModel"), 1, GL_FALSE, it.model.m);
            glBindVertexArray(it.mesh->vao);
            glDrawElements(GL_TRIANGLES, (GLsizei)it.mesh->indexCount, GL_UNSIGNED_INT, nullptr);
        }
        shadowValid_ = true;
    }

    unsigned int target = useFbo_ ? (msaaFbo_ ? msaaFbo_ : fbo_) : 0;
    glBindFramebuffer(GL_FRAMEBUFFER, target);
    glViewport(0, 0, fboW_, fboH_);
    glClearColor(sun.fogColor.x, sun.fogColor.y, sun.fogColor.z, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);

    float fogDensity = (float)std::max(0.000012, std::min(0.09, 3.912 / std::max(50.0, wx.visibilityM)));

    // sky dome (no depth write, always passes)
    {
        progSky_.use();
        Mat4 mvp = PV * Mat4::translation(camPos.x, camPos.y, camPos.z);
        glUniformMatrix4fv(progSky_.u("uMVP"), 1, GL_FALSE, mvp.m);
        glUniform3f(progSky_.u("uSunDir"), (float)sun.dirToSun.x, (float)sun.dirToSun.y, (float)sun.dirToSun.z);
        glUniform3f(progSky_.u("uSunColor"), (float)sun.sunColor.x, (float)sun.sunColor.y, (float)sun.sunColor.z);
        glUniform1f(progSky_.u("uSunIntensity"), sun.sunIntensity);
        glUniform3f(progSky_.u("uZenith"), (float)sun.skyColor.x, (float)sun.skyColor.y, (float)sun.skyColor.z);
        glUniform3f(progSky_.u("uHorizon"), (float)sun.fogColor.x, (float)sun.fogColor.y, (float)sun.fogColor.z);
        glUniform3f(progSky_.u("uGroundHaze"), (float)(sun.fogColor.x * 0.8f), (float)(sun.fogColor.y * 0.8f), (float)(sun.fogColor.z * 0.85f));
        glUniform1f(progSky_.u("uNight"), sun.nightFactor);
        glUniform1f(progSky_.u("uStorm"), wx.storm ? 1.0f : 0.0f);
        glDepthMask(GL_FALSE);
        glDepthFunc(GL_ALWAYS);
        glDisable(GL_CULL_FACE);
        glDisable(GL_BLEND);
        if (skyMesh_.valid()) {
            glBindVertexArray(skyMesh_.vao);
            glDrawElements(GL_TRIANGLES, (GLsizei)skyMesh_.indexCount, GL_UNSIGNED_INT, nullptr);
        }
        glDepthFunc(GL_LEQUAL);
        glDepthMask(GL_TRUE);
        glEnable(GL_CULL_FACE);
    }

    for (auto& it : drawList_) drawMeshLit(*it.mesh, it.model, sun, lightVP, camPos, fogDensity, sun.fogColor);

    // transparent sorted back-to-front
    std::sort(transparentList_.begin(), transparentList_.end(), [&](const DrawItem& a, const DrawItem& b) {
        auto distOf = [&](const Mat4& m) {
            Vec3 t{m.m[12], m.m[13], m.m[14]};
            return (t - camPos).lengthSq();
        };
        return distOf(a.model) > distOf(b.model);
    });
    for (auto& it : transparentList_) drawMeshLit(*it.mesh, it.model, sun, lightVP, camPos, fogDensity, sun.fogColor);

    // clouds (billboards wrapping around camera)
    if (cloudMesh_.valid() && wx.cloudCover > 0.02) {
        Vec3 fwd = (v.camera.target - camPos).normalized();
        Vec3 right = fwd.cross(v.camera.up);
        if (right.lengthSq() < 0.1) right = {1, 0, 0};
        right = right.normalized();
        Vec3 camUp = right.cross(fwd).normalized();
        float coverF = (float)(0.22 + 0.78 * wx.cloudCover);
        Vec3 tint = sun.sunColor * (0.35f + 0.65f * (1 - sun.nightFactor)) + Vec3{0.55f, 0.56f, 0.58f} * sun.nightFactor;
        if (wx.storm) tint = tint * 0.55f + Vec3{0.08f, 0.09f, 0.10f};
        tint = tint * (0.55f + 0.45f * std::min(1.0f, sun.sunIntensity));
        // rebuild billboard verts into a thread_local scratch buffer
        static thread_local std::vector<float> scratch;
        scratch.assign(300 * 4 * 12, 0.0f);
        int drawCount = 0;
        const double BOX = 18000.0;
        for (auto& sp : clouds_) {
            if (drawCount >= 300) break;
            auto wrap = [&](double rel) {
                double r = std::fmod(rel + BOX * 0.5, BOX);
                if (r < 0) r += BOX;
                return r - BOX * 0.5;
            };
            Vec3 rel{sp.pos.x - camPos.x, 0, sp.pos.z - camPos.z};
            Vec3 cpos{camPos.x + wrap(rel.x), sp.pos.y, camPos.z + wrap(rel.z)};
            if (cpos.y < camPos.y - 2500) continue;
            float s = sp.scale;
            float a = sp.alpha * coverF;
            Vec3 corners[4] = {
                cpos - right * s - camUp * (s * 0.55f),
                cpos + right * s - camUp * (s * 0.55f),
                cpos + right * s + camUp * (s * 0.55f),
                cpos - right * s + camUp * (s * 0.55f)};
            size_t base = (size_t)drawCount * 4 * 12;
            for (int k = 0; k < 4; k++) {
                scratch[base + k*12+0] = (float)corners[k].x;
                scratch[base + k*12+1] = (float)corners[k].y;
                scratch[base + k*12+2] = (float)corners[k].z;
                scratch[base + k*12+3] = 0; scratch[base + k*12+4] = 1; scratch[base + k*12+5] = 0;
                scratch[base + k*12+8] = tint.x; scratch[base + k*12+9] = tint.y; scratch[base + k*12+10] = tint.z;
                scratch[base + k*12+11] = a;
            }
            drawCount++;
        }
        if (drawCount > 0) {
            glBindBuffer(GL_ARRAY_BUFFER, cloudMesh_.vbo);
            glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)(drawCount * 4 * 12 * sizeof(float)), scratch.data());
            progUnlit_.use();
            glUniformMatrix4fv(progUnlit_.u("uMVP"), 1, GL_FALSE, PV.m);
            glUniform4f(progUnlit_.u("uTint"), 1, 1, 1, 1);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, cloudTex_.tex);
            glUniform1i(progUnlit_.u("uTex"), 0);
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
            glDisable(GL_CULL_FACE);
            glBindVertexArray(cloudMesh_.vao);
            glDrawElements(GL_TRIANGLES, (GLsizei)(drawCount * 6), GL_UNSIGNED_INT, nullptr);
            glDepthMask(GL_TRUE);
        }
    }

    // rain
    if (wx.rain > 0.03 && rainVao_) {
        static thread_local std::vector<float> rscratch;
        rscratch.resize(rainPositions_.size());
        double t = lastRenderTime_;
        for (size_t i = 0; i + 2 < rainPositions_.size(); i += 3) {
            double relY = std::fmod(rainPositions_[i+1] - t * 24.0, 55.0);
            if (relY > 0) relY -= 55.0;
            rscratch[i] = (float)(camPos.x + rainPositions_[i]);
            rscratch[i+1] = (float)(camPos.y + relY - 4.0);
            rscratch[i+2] = (float)(camPos.z + rainPositions_[i+2]);
        }
        glBindBuffer(GL_ARRAY_BUFFER, rainVbo_);
        glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)(rscratch.size() * sizeof(float)), rscratch.data());
        progPoints_.use();
        glUniformMatrix4fv(progPoints_.u("uMVP"), 1, GL_FALSE, PV.m);
        glUniform1f(progPoints_.u("uSize"), 1.6f + wx.rain * 1.4f);
        float ra = (float)(0.45 * wx.rain) * (1.0f - sun.nightFactor * 0.4f);
        glUniform4f(progPoints_.u("uColor"), 0.75f, 0.82f, 0.9f, ra);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        glDisable(GL_CULL_FACE);
        glBindVertexArray(rainVao_);
        glDrawArrays(GL_POINTS, 0, (GLsizei)(rainPositions_.size() / 3));
        glDepthMask(GL_TRUE);
        glEnable(GL_CULL_FACE);
    }

    // resolve + present to screen
    if (useFbo_) {
        if (msaaFbo_) {
            glBindFramebuffer(GL_READ_FRAMEBUFFER, msaaFbo_);
            glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fbo_);
            glBlitFramebuffer(0, 0, fboW_, fboH_, 0, 0, fboW_, fboH_, GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT, GL_NEAREST);
        }
        beginUiPass();
        drawScreenQuad(fboTex_, 0, 0, (float)winW_, (float)winH_, 0, 1, 1, 0, 1, 1, 1, 1);
        endUiPass();
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

// ---------------------------------------------------------------- UI pass
void Renderer::beginUiPass() {
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, winW_, winH_);
    progUnlit_.use();
    Mat4 ortho = Mat4::ortho(0, (double)winW_, (double)winH_, 0, -1, 1);
    glUniformMatrix4fv(progUnlit_.u("uMVP"), 1, GL_FALSE, ortho.m);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
}

void Renderer::endUiPass() {
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
}

void Renderer::drawScreenQuad(unsigned int tex, float x0, float y0, float x1, float y1,
                              float u0, float v0, float u1, float v1,
                              float r, float g, float b, float a) {
    if (!screenVao_) {
        glGenVertexArrays(1, &screenVao_);
        glBindVertexArray(screenVao_);
        glGenBuffers(1, &screenVbo_);
        glBindBuffer(GL_ARRAY_BUFFER, screenVbo_);
        struct Attr { int loc; int n; int off; };
        for (auto at : {Attr{0,3,0}, Attr{1,3,12}, Attr{2,2,24}, Attr{3,4,32}}) {
            glEnableVertexAttribArray(at.loc);
            glVertexAttribPointer(at.loc, at.n, GL_FLOAT, GL_FALSE, 48, (void*)(uintptr_t)at.off);
        }
        glBindVertexArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }
    float verts[6 * 12] = {
        x0, y0, 0,  0,0,1,  u0, v0,  r,g,b,a,
        x1, y0, 0,  0,0,1,  u1, v0,  r,g,b,a,
        x1, y1, 0,  0,0,1,  u1, v1,  r,g,b,a,
        x0, y0, 0,  0,0,1,  u0, v0,  r,g,b,a,
        x1, y1, 0,  0,0,1,  u1, v1,  r,g,b,a,
        x0, y1, 0,  0,0,1,  u0, v1,  r,g,b,a,
    };
    progUnlit_.use();
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, tex ? tex : whiteTex_);
    glUniform1i(progUnlit_.u("uTex"), 0);
    glUniform4f(progUnlit_.u("uTint"), 1, 1, 1, 1);
    glBindVertexArray(screenVao_);
    glBindBuffer(GL_ARRAY_BUFFER, screenVbo_);
    glBufferData(GL_ARRAY_BUFFER, sizeof(verts), verts, GL_DYNAMIC_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
}

}  // namespace arifs
