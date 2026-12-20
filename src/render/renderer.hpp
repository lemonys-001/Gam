// ariFS renderer: native OpenGL 3.3 / GLES3 scene renderer (PBR-style lighting,
// shadow mapping, procedural terrain/airports, A320 exterior + cockpit, clouds,
// weather effects). One renderer implementation serves Windows (OpenGL), macOS
// (OpenGL 3.3 core) and Android (OpenGL ES 3.0); the interface is backend-agnostic
// so a future Vulkan/Metal/DirectX backend can slot in behind SceneView.
#pragma once
#include "../core/math.hpp"
#include "../sim/aircraft.hpp"
#include "gl.hpp"
#include "glutil.hpp"
#include "text.hpp"
#include <memory>
#include <string>
#include <vector>

namespace arifs {

struct GraphicsPreset {
    const char* name;
    double renderScale;
    int shadowSize;      // 0 = off
    int cloudCount;
    bool msaa;
    double terrainRadius;
    int shadowEvery;     // re-render the shadow map every Nth frame (mobile perf)
};
inline const GraphicsPreset kGraphicsPresets[8] = {
    {"Performance", 0.6, 0,    24,  false, 6000,  1},
    {"Low",         0.8, 1024, 48,  false, 8000,  1},
    {"Medium",      1.0, 2048, 90,  false, 12000, 1},
    {"High",        1.0, 2048, 150, true,  16000, 1},
    {"Ultra",       1.5, 4096, 240, false, 20000, 1},
    // Dedicated Android presets (indices 5..7): tuned for mobile GPUs --
    // lower render-scale caps (the adaptive governor reduces further),
    // throttled shadow updates, fewer clouds, shorter view distance.
    {"Android Performance", 0.5,  1024, 20, false, 5000,  3},
    {"Android Balanced",    0.7,  1024, 44, false, 7500,  2},
    {"Android High",        0.85, 2048, 80, false, 11000, 1},
};
const char* presetName(int idx);

struct CameraFrame {
    Vec3 pos{0, 0, 0};
    Vec3 target{0, 0, 0};
    Vec3 up{0, 1, 0};
    double fovRad = 1.05;
};

// Interactive cockpit controls (raycast targets in aircraft-local space).
// Tap-type hotspots toggle/activate; drag-type adjust continuously
// (throttle levers, FCU knobs). Built by the aircraft model alongside the
// visible knob/lever meshes so hit areas always match the visuals.
enum class CockpitHotspotId {
    None, Bat1, Bat2, ExtPwr, Apu, Eng1, Eng2, LandLights,
    GearLever, FlapLever, SpeedbrakeLever, Throttle,
    FcuSpd, FcuHdg, FcuAlt, EcamlPage, Mcdu, Count
};
struct CockpitHotspot {
    CockpitHotspotId id = CockpitHotspotId::None;
    Vec3 center{0, 0, 0};   // aircraft-local metres
    float radius = 0.15f;
    bool drag = false;
};

struct SceneView {
    const Aircraft* aircraft = nullptr;
    const World* world = nullptr;
    const WeatherState* weather = nullptr;
    CameraFrame camera;
    bool cockpitView = false;
    Vec3 shake{0, 0, 0};
    const ControlInput* pilotInput = nullptr;
    bool forceLandingLights = false;
    // Optional interpolated aircraft transform for rendering (physics state
    // itself is untouched). Enabled by the app's fixed-step interpolator.
    bool useRenderPos = false;
    Vec3 renderPos{0, 0, 0};
    Quat renderQuat;
};

// CPU-side geometry: interleaved 12-float vertices (pos3, normal3, uv2, color4).
struct Geom {
    std::vector<float> verts;
    std::vector<uint32_t> idx;
    size_t vcount() const { return verts.size() / 12; }
    void vert(float x, float y, float z, float nx, float ny, float nz, float u, float v,
              float r = 1, float g = 1, float b = 1, float a = 1) {
        verts.insert(verts.end(), {x, y, z, nx, ny, nz, u, v, r, g, b, a});
    }
    void tri(uint32_t a, uint32_t b, uint32_t c) { idx.push_back(a); idx.push_back(b); idx.push_back(c); }
    void quad(uint32_t a, uint32_t b, uint32_t c, uint32_t d) {
        tri(a, b, c); tri(a, c, d);
    }
};
Geom transformed(const Geom& src, const Mat4& m);
Geom merged(std::vector<Geom> parts);
// Compute smooth (area-weighted) or flat normals for a Geom, in place.
void geomNormals(Geom& g, bool smooth);

Geom boxGeom(float w, float h, float d);                    // centered, axes-aligned
Geom quadGeom(float w, float h);                            // XY plane, facing +Z
Geom cylinderXGeom(float r0, float r1, float len, int segs);  // along +X, centered
Geom cylinderYGeom(float r0, float r1, float len, int segs);  // along +Y, centered
Geom sphereGeom(float r, int lonSegs, int latSegs);
Geom discGeom(float r, int segs);                           // XY plane facing +Z
// Loft through rings (same point count per ring). uv: u around ring, v along rings 0..1.
Geom loftGeom(const std::vector<std::vector<Vec3>>& rings, bool capStart, bool capEnd);
Geom mirrorYGeom(const Geom& src);  // flip Y (left<->right) fixing winding

struct Material {
    Vec3 baseColor{1, 1, 1};
    float alpha = 1.0f;
    float metallic = 0.0f;
    float roughness = 0.85f;
    Vec3 emissive{0, 0, 0};
    float emissiveStrength = 1.0f;
    bool emissiveFromTex = false;
    unsigned int tex = 0;
    bool useTex = false;
    bool useVertexColor = false;
    bool doubleSided = false;
    bool transparent = false;
    bool depthWrite = true;
    bool castShadow = true;     // copied to Mesh at upload time
    bool receiveShadow = true;
};

struct Mesh {
    unsigned int vao = 0, vbo = 0, ebo = 0;
    uint32_t indexCount = 0;
    Material mat;
    std::string name;
    bool castShadow = true;
    bool receiveShadow = true;
    Vec3 boundsCenter{0, 0, 0};   // bounding sphere in geometry space (for culling)
    float boundsRadius = 0;
    bool hasBounds = false;
    bool valid() const { return vao != 0; }
};
Mesh uploadGeom(const Geom& g, const Material& m, const std::string& name);
Mesh makeDynamicMesh(const Geom& g, const Material& m, const std::string& name);
void destroyMesh(Mesh& m);

// Procedural texture painters (environment.cpp).
void paintFuselageTexture(Canvas& c);
void paintFanTexture(Canvas& c);
void paintTailTexture(Canvas& c);
void paintCloudTexture(Canvas& c);

struct SunInfo {
    double elevDeg = 40;
    double azimDeg = 180;  // direction TO sun, compass heading
    Vec3 dirToSun{0, 1, 0};
    Vec3 sunColor{1, 0.95, 0.85};
    float sunIntensity = 1.0f;
    Vec3 skyColor{0.35, 0.55, 0.85};
    Vec3 groundColor{0.35, 0.33, 0.28};
    Vec3 fogColor{0.75, 0.82, 0.9};
    float nightFactor = 0;  // 0 day .. 1 night
};

class Renderer {
public:
    bool init(const World& world);
    void shutdown();
    void resize(int w, int h);
    void setPreset(int idx);
    // Adaptive-resolution governor override (absolute FBO scale, 0 = preset).
    void setRenderScaleAbs(double s) { dynScaleAbs_ = s; }
    double renderScaleAbs() const { return dynScaleAbs_ > 0 ? dynScaleAbs_ : kGraphicsPresets[presetIdx_].renderScale; }
    int presetIndex() const { return presetIdx_; }
    const std::vector<CockpitHotspot>& cockpitHotspots() const { return hotspots_; }
    const GraphicsPreset& presetInfo() const { return kGraphicsPresets[presetIdx_]; }
    void render(const SceneView& view);
    int windowWidth() const { return winW_; }
    int windowHeight() const { return winH_; }
    static int recommendedPreset(const char* glRenderer);
    static SunInfo computeSun(double todHours, const WeatherState& wx);
    // Used by the UI layer to draw 2D after the 3D pass (unlit textured quads).
    void drawScreenQuad(unsigned int tex, float x0, float y0, float x1, float y1,
                        float u0, float v0, float u1, float v1, float r, float g, float b, float a);
    void beginUiPass();
    void endUiPass();
    Program& uiProgram() { return progUnlit_; }

private:
    struct DrawItem {
        Mesh* mesh;
        Mat4 model;
    };
    const World* world_ = nullptr;
    int presetIdx_ = 2;
    int winW_ = 1280, winH_ = 800;
    bool ready_ = false;

    Program progLit_, progSky_, progUnlit_, progDepth_, progPoints_;
    // Framebuffer (render target at scaled resolution).
    unsigned int fboTex_ = 0, fbo_ = 0, fboDepth_ = 0;
    unsigned int msaaFbo_ = 0, msaaColor_ = 0, msaaDepth_ = 0;
    int fboW_ = 0, fboH_ = 0;
    bool useFbo_ = false;
    // Shadow map.
    unsigned int shadowTex_ = 0, shadowFbo_ = 0;
    int shadowSize_ = 0;

    // Environment meshes (world-baked vertices).
    Mesh terrainMesh_, waterMesh_, skyMesh_;
    Vec3 terrainCenter_{1e18, 0, 1e18};
    // Baked heightfield (heights + color-noise fields) sampled during terrain
    // rebuilds: avoids ~200k analytic fBm evaluations per rebuild, which was
    // the dominant frame-time hitch on mobile GPUs/CPUs.
    bool heightBaked_ = false;
    int bakeN_ = 0;
    double bakeMin_ = -40000.0, bakeMax_ = 40000.0, bakeCell_ = 250.0;
    std::vector<float> bakeH_, bakeN1_, bakeN2_;
    void bakeHeightfield();
    double sampleBaked(const std::vector<float>& g, double x, double z) const;  // NaN outside grid
    std::vector<Mesh> airportMeshes_;        // static, identity model
    std::vector<Mesh> airportShadowMeshes_;  // subset that casts shadows (indices into above w/ own models=identity)
    struct DynAirportPart {
        Mesh* mesh;
        int airportIdx;
    };
    Mesh windsockMesh_, windsockPoleMesh_;
    Mesh papiMeshes_[16];  // per airport: [apt][end][4]
    Mesh edgeLightMeshes_[2];  // two airports
    Canvas runwayTex_[2], apronTex_, terminalTex_, towerTex_, hangarTex_, grassTex_;
    Canvas cloudTex_, fanTex_, tailTex_, fuselageTex_;
    struct CloudSprite { Vec3 pos; float scale; float alpha; float seed; };
    std::vector<CloudSprite> clouds_;
    Mesh cloudMesh_;     // dynamic billboard mesh
    Mesh rainMesh_;      // dynamic points
    std::vector<float> rainPositions_;
    unsigned int rainVbo_ = 0, rainVao_ = 0;
    unsigned int whiteTex_ = 0;
    double frameDt_ = 0.016;
    Mat4 curPV_;
    unsigned int screenVao_ = 0, screenVbo_ = 0;
    double lastRenderTime_ = -1;
    uint64_t frameCounter_ = 0;
    double dynScaleAbs_ = 0;  // governor override; 0 = follow preset
    bool shadowValid_ = false;
    Vec3 windsockPos_[2] = {Vec3{0,0,0}, Vec3{0,0,0}};

    // Aircraft parts (aircraft_model.cpp).
    struct AircraftParts {
        Mesh fuselage, wingL, wingR, wingletL, wingletR, hstabL, hstabR, vfin, rudder;
        Mesh nacelleL, nacelleR, pylonL, pylonR, intakeL, intakeR, fanL, fanR, exhaustL, exhaustR;
        Mesh elevatorL, elevatorR, aileronL, aileronR, flapL, flapR, slatL, slatR;
        Mesh spoilerL[3], spoilerR[3];
        Mesh noseGear, noseWheelA, noseWheelB, mainGearL, mainGearR;
        Mesh wheelML1, wheelML2, wheelMR1, wheelMR2;
        Mesh gearDoorNL, gearDoorNR, gearDoorML, gearDoorMR;
        Mesh tailCone, antenna[3], wifiHump, beaconTop, beaconBottom, navL, navR, navTail, strobeL, strobeR;
        Mesh landLightL, landLightR, landBeamL, landBeamR;
        // Cockpit
        Mesh cockpitGroup;  // merged static interior geometry (dark)
        Mesh panelMesh;
        Mesh screenPFD[2], screenND[2], screenECAMU, screenECAML;
        Mesh overheadPanel, pedestal;
        Mesh sidestickL, sidestickR, throttleLeverL, throttleLeverR;
        // Interactive controls: overhead toggles, pedestal levers, FCU knobs, MCDU
        Mesh knobBat1, knobBat2, knobExt, knobApu, knobEng1, knobEng2, knobLand;
        Mesh leverGear, leverFlap, leverSpdBrk;
        Mesh fcuKnobS, fcuKnobH, fcuKnobA;
        Mesh mcduBody, mcduScreen;
        Mesh windshieldGlass;
        Mesh seatL, seatR;
        Canvas pfdTex, ndTex, ecamUTex, ecamLTex, overheadTex, mcduTex;
        double fanAngleL = 0, fanAngleR = 0;
        double wheelSpinN = 0, wheelSpinML = 0, wheelSpinMR = 0;
        double lastDisplayUpdate = -1;
        double lastMcduUpdate = -1;
    };
    AircraftParts acParts_;
    std::vector<CockpitHotspot> hotspots_;
    std::vector<DrawItem> drawList_, transparentList_, shadowList_;

    // Builders (renderer.cpp)
    void buildPrograms();
    void buildSkyMesh();
    void rebuildTerrain(const Vec3& center);
    void buildAirports();
    void buildCloudTexture();
    void ensureFbo();
    void ensureShadow();
    void drawMeshLit(Mesh& m, const Mat4& model, const SunInfo& sun, const Mat4& lightVP,
                     const Vec3& camPos, float fogDensity, const Vec3& fogColor);
    void collectAirportItems(const SceneView& v);
    // Aircraft (aircraft_model.cpp)
    void buildAircraft();
    void collectAircraftItems(const SceneView& v, const Mat4& acMat);
    void updateCockpitDisplays(const SceneView& v);
    // helpers
    static Mat4 pivotMatrix(const Vec3& pivot, const Vec3& axis, double angleRad);
    void addItem(std::vector<DrawItem>& list, Mesh* m, const Mat4& model);
};

}  // namespace arifs
