// ariFS A320 model: procedural exterior geometry (lofts, wings, surfaces,
// gear, engines), detailed cockpit interior, and live glass-cockpit displays
// (PFD / ND / ECAM / overhead) painted from the actual simulation state.
#include "renderer.hpp"
#include <algorithm>
#include <cmath>

namespace arifs {
namespace {

uint32_t C4(int r, int g, int b, int a = 255) {
    return (uint32_t(r) << 24) | (uint32_t(g) << 16) | (uint32_t(b) << 8) | uint32_t(a);
}

double interpT(const double* xs, const double* ys, int n, double x) {
    bool desc = xs[1] < xs[0];
    for (int i = 0; i + 1 < n; i++) {
        double a = xs[i], b = xs[i + 1];
        if ((!desc && x >= a && x <= b) || (desc && x <= a && x >= b)) {
            double t = (x - a) / (b - a);
            return ys[i] + (ys[i + 1] - ys[i]) * t;
        }
    }
    if (desc) return (x > xs[0]) ? ys[0] : ys[n - 1];
    return (x < xs[0]) ? ys[0] : ys[n - 1];
}

// Fuselage stations (x from nose +, halfWidth, halfHeight, zCenter)
const double FUS_X[13] = {19.6, 19.35, 18.7, 17.8, 16.6, 10.0, 0.0, -7.0, -11.5, -14.8, -17.2, -18.9, -19.6};
const double FUS_RY[13] = {0.10, 0.62, 1.18, 1.68, 1.93, 1.95, 1.95, 1.90, 1.70, 1.32, 0.88, 0.46, 0.16};
const double FUS_RZ[13] = {0.10, 0.72, 1.32, 1.80, 1.95, 1.95, 1.95, 1.92, 1.76, 1.46, 1.08, 0.72, 0.34};
const double FUS_ZC[13] = {0.30, 0.26, 0.16, 0.06, 0.0, 0.0, 0.0, 0.03, 0.14, 0.34, 0.56, 0.76, 0.86};
double fusRY(double x) { return interpT(FUS_X, FUS_RY, 13, x); }
double fusRZ(double x) { return interpT(FUS_X, FUS_RZ, 13, x); }
double fusZC(double x) { return interpT(FUS_X, FUS_ZC, 13, x); }

// Wing stations (y>=0)
const double W_Y[7] = {0.0, 1.95, 5.0, 9.0, 13.0, 16.1, 17.05};
const double W_CH[7] = {6.6, 6.3, 5.2, 4.0, 2.85, 1.95, 1.5};
const double W_LE[7] = {4.55, 4.35, 3.15, 1.35, -0.45, -1.95, -2.35};
const double W_Z[7] = {0.66, 0.64, 0.44, 0.10, -0.22, -0.44, -0.52};
double wingChordAt(double y) { return interpT(W_Y, W_CH, 7, std::abs(y)); }
double wingLEAt(double y) { return interpT(W_Y, W_LE, 7, std::abs(y)); }
double wingZAt(double y) { return interpT(W_Y, W_Z, 7, std::abs(y)); }

// Horizontal stab stations
const double H_Y[3] = {0.0, 3.0, 6.3};
const double H_CH[3] = {4.9, 3.9, 2.3};
const double H_LE[3] = {-13.2, -13.95, -15.25};
const double H_Z[3] = {-0.35, -0.43, -0.64};
double hChordAt(double y) { return interpT(H_Y, H_CH, 3, std::abs(y)); }
double hLEAt(double y) { return interpT(H_Y, H_LE, 3, std::abs(y)); }
double hZAt(double y) { return interpT(H_Y, H_Z, 3, std::abs(y)); }

// Fin stations (z from -0.8 base to -8.35 tip; xs array descending for interp trick)
const double F_Z[5] = {-0.8, -3.0, -5.0, -7.0, -8.35};
const double F_CH[5] = {8.8, 7.3, 6.2, 5.2, 4.4};
const double F_LE[5] = {-10.4, -12.3, -13.5, -14.4, -15.0};
double finChordAt(double z) { return interpT(F_Z, F_CH, 5, z); }
double finLEAt(double z) { return interpT(F_Z, F_LE, 5, z); }

inline double halfThick(double c, double chord, double thickFrac = 0.105) {
    double cc = std::max(0.0005, std::min(0.9995, c));
    return 0.5 * thickFrac * chord * std::pow(std::sin(kPi * cc), 0.72) * (1.0 - 0.22 * cc);
}

// Closed airfoil ring at span station y (right wing convention; caller mirrors for left).
std::vector<Vec3> airfoilRing(double y, double chord, double xLE, double zc) {
    const int M = 16;
    std::vector<Vec3> pts;
    for (int j = 0; j < M; j++) {
        double phi = j * 2 * kPi / M;
        double c = (1 - std::cos(phi)) / 2;
        double s = std::sin(phi);
        double ht = halfThick(c, chord);
        double z = zc + (s >= 0 ? -ht : ht);
        pts.push_back({xLE - c * chord, y, z});
    }
    return pts;
}

// Partial-chord surface lofted along span between y0..y1 (chord fraction c0..c1),
// using the given station interpolation through fn pointers (chordAt, leAt, zAt).
Geom spanSurface(double y0, double y1, double c0, double c1,
                 double (*chordAt)(double), double (*leAt)(double), double (*zAt)(double),
                 double zOff = 0.0, double xOff = 0.0, double thickScale = 1.0) {
    const int SEG = 4, K = 6;
    std::vector<std::vector<Vec3>> rings;
    for (int i = 0; i <= SEG; i++) {
        double y = y0 + (y1 - y0) * i / SEG;
        double chord = chordAt(y), xLE = leAt(y), zc = zAt(y) + zOff;
        std::vector<Vec3> ring;
        for (int k = 0; k <= K; k++) {
            double c = c0 + (c1 - c0) * k / K;
            ring.push_back({xLE - c * chord + xOff, y, zc - halfThick(c, chord) * thickScale});
        }
        for (int k = K - 1; k >= 1; k--) {
            double c = c0 + (c1 - c0) * k / K;
            ring.push_back({xLE - c * chord + xOff, y, zc + halfThick(c, chord) * thickScale});
        }
        rings.push_back(ring);
    }
    return loftGeom(rings, true, true);
}

// Partial-chord vertical surface lofted along z between z0..z1 (fin/rudder).
Geom vertSurface(double z0, double z1, double c0, double c1, double yC = 0.0) {
    const int SEG = 4, K = 6;
    std::vector<std::vector<Vec3>> rings;
    for (int i = 0; i <= SEG; i++) {
        double z = z0 + (z1 - z0) * i / SEG;
        double chord = finChordAt(z), xLE = finLEAt(z);
        std::vector<Vec3> ring;
        for (int k = 0; k <= K; k++) {
            double c = c0 + (c1 - c0) * k / K;
            double ht = std::max(0.07, halfThick(c, chord, 0.09));
            ring.push_back({xLE - c * chord, yC + ht, z});
        }
        for (int k = K - 1; k >= 1; k--) {
            double c = c0 + (c1 - c0) * k / K;
            double ht = std::max(0.07, halfThick(c, chord, 0.09));
            ring.push_back({xLE - c * chord, yC - ht, z});
        }
        rings.push_back(ring);
    }
    return loftGeom(rings, true, true);
}

// Transform a point by a Mat4 (column-major, translation in m[12..14]).
static Vec3 xformPoint(const Mat4& m, const Vec3& p) {
    return {m.m[0] * p.x + m.m[4] * p.y + m.m[8] * p.z + m.m[12],
            m.m[1] * p.x + m.m[5] * p.y + m.m[9] * p.z + m.m[13],
            m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z + m.m[14]};
}
// Overhead-panel local point for a painted-canvas coordinate (the overhead
// canvas is 1024x512 mapped onto the 1.5 x 1.4 m panel face, +z face out).
static Vec3 overheadLocalPoint(double cx, double cy, double z) {
    double lx = (cx / 1024.0 - 0.5) * 1.5;
    double ly = (0.5 - cy / 512.0) * 1.4;
    return {(float)lx, (float)ly, (float)z};
}

Mat4 basisMat(const Vec3& ex, const Vec3& ey, const Vec3& ez, const Vec3& pos) {
    Mat4 m;
    m.m[0] = (float)ex.x; m.m[1] = (float)ex.y; m.m[2] = (float)ex.z; m.m[3] = 0;
    m.m[4] = (float)ey.x; m.m[5] = (float)ey.y; m.m[6] = (float)ey.z; m.m[7] = 0;
    m.m[8] = (float)ez.x; m.m[9] = (float)ez.y; m.m[10] = (float)ez.z; m.m[11] = 0;
    m.m[12] = (float)pos.x; m.m[13] = (float)pos.y; m.m[14] = (float)pos.z; m.m[15] = 1;
    return m;
}

Geom cylZGeom(float r, float len, int segs = 12) {
    Geom g = cylinderYGeom(r, r, len, segs);
    return transformed(g, Mat4::axisAngle({1, 0, 0}, kPi / 2));
}

void tintAll(Geom& g, float r, float gg, float b) {
    for (size_t i = 0; i < g.vcount(); i++) {
        g.verts[i*12+8] = r; g.verts[i*12+9] = gg; g.verts[i*12+10] = b;
    }
}

}  // namespace

void Renderer::buildAircraft() {
    AircraftParts& P = acParts_;
    Material fuseMat;
    fuseMat.tex = 0;  // set after canvas upload below
    fuseMat.roughness = 0.36f; fuseMat.metallic = 0.08f; fuseMat.doubleSided = true;
    Material wingMat;
    wingMat.baseColor = {0.80, 0.82, 0.84}; wingMat.roughness = 0.42f; wingMat.metallic = 0.28f; wingMat.doubleSided = true;
    Material darkMetal;
    darkMetal.baseColor = {0.16, 0.17, 0.19}; darkMetal.roughness = 0.55f; darkMetal.metallic = 0.5f; darkMetal.doubleSided = true;
    Material nacelleMat;
    nacelleMat.baseColor = {0.88, 0.89, 0.90}; nacelleMat.roughness = 0.30f; nacelleMat.metallic = 0.10f; nacelleMat.doubleSided = true;
    Material strutMat;
    strutMat.baseColor = {0.62, 0.64, 0.66}; strutMat.metallic = 0.82f; strutMat.roughness = 0.34f;

    // --- fuselage texture
    fuselageTex_.init(1024, 256);
    paintFuselageTexture(fuselageTex_);
    fuselageTex_.uploadTex();
    glBindTexture(GL_TEXTURE_2D, fuselageTex_.tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    fuseMat.tex = fuselageTex_.tex; fuseMat.useTex = true;
    // --- fan + tail textures
    fanTex_.init(256, 256); paintFanTexture(fanTex_); fanTex_.uploadTex();
    tailTex_.init(256, 256); paintTailTexture(tailTex_); tailTex_.uploadTex();
    // --- screens / overhead canvases (contents painted per-frame)
    P.pfdTex.init(512, 512);
    P.ndTex.init(512, 512);
    P.ecamUTex.init(512, 384);
    P.ecamLTex.init(512, 384);
    P.overheadTex.init(1024, 512);
    P.mcduTex.init(512, 384);

    // --- fuselage loft
    {
        const int S = 30;
        std::vector<std::vector<Vec3>> rings;
        for (int i = 0; i < 13; i++) {
            std::vector<Vec3> ring;
            double x = FUS_X[i];
            for (int j = 0; j < S; j++) {
                double phi = (270.0 + j * 360.0 / S) * kDeg2Rad;
                double y = std::cos(phi) * FUS_RY[i];
                double z = FUS_ZC[i] - std::sin(phi) * FUS_RZ[i];
                ring.push_back({x, y, z});
            }
            rings.push_back(ring);
        }
        Geom g = loftGeom(rings, true, true);
        P.fuselage = uploadGeom(g, fuseMat, "fuselage");
    }
    // --- wings (right built, left mirrored)
    auto buildWing = [&](double side) {
        std::vector<std::vector<Vec3>> rings;
        for (int i = 0; i < 7; i++)
            rings.push_back(airfoilRing(side * W_Y[i], W_CH[i], W_LE[i], W_Z[i]));
        return loftGeom(rings, true, true);
    };
    {
        Geom wr = buildWing(1.0);
        P.wingR = uploadGeom(wr, wingMat, "wingR");
        P.wingL = uploadGeom(mirrorYGeom(wr), wingMat, "wingL");
        // winglets
        auto buildWinglet = [&]() {
            const int SEG = 3, M = 12;
            std::vector<std::vector<Vec3>> rings;
            double zs[4] = {-0.5, -1.3, -2.1, -2.7};
            double chs[4] = {1.55, 1.15, 0.8, 0.5};
            double les[4] = {-2.3, -2.7, -3.1, -3.45};
            double ys[4] = {16.95, 17.05, 17.2, 17.3};
            for (int i = 0; i <= SEG; i++) {
                std::vector<Vec3> ring;
                for (int j = 0; j < M; j++) {
                    double phi = j * 2 * kPi / M;
                    double c = (1 - std::cos(phi)) / 2;
                    double ht = std::max(0.045, halfThick(c, chs[i], 0.09));
                    double yo = (std::sin(phi) >= 0) ? ht : -ht;
                    ring.push_back({les[i] - c * chs[i], ys[i] + yo, zs[i]});
                }
                rings.push_back(ring);
            }
            return loftGeom(rings, true, true);
        };
        Geom wl = buildWinglet();
        P.wingletR = uploadGeom(wl, wingMat, "wingletR");
        P.wingletL = uploadGeom(mirrorYGeom(wl), wingMat, "wingletL");
        // horizontal stab + elevators
        auto buildHstab = [&](double side) {
            std::vector<std::vector<Vec3>> rings;
            for (int i = 0; i < 3; i++)
                rings.push_back(airfoilRing(side * H_Y[i], H_CH[i], H_LE[i], H_Z[i]));
            return loftGeom(rings, true, true);
        };
        Geom hsr = buildHstab(1.0);
        P.hstabR = uploadGeom(hsr, wingMat, "hstabR");
        P.hstabL = uploadGeom(mirrorYGeom(hsr), wingMat, "hstabL");
        Geom er = spanSurface(0.8, 6.05, 0.70, 1.0, hChordAt, hLEAt, hZAt);
        P.elevatorR = uploadGeom(er, wingMat, "elevatorR");
        P.elevatorL = uploadGeom(mirrorYGeom(er), wingMat, "elevatorL");
        // flaps / ailerons / slats
        Geom fr = spanSurface(1.95, 8.7, 0.70, 1.0, wingChordAt, wingLEAt, wingZAt);
        P.flapR = uploadGeom(fr, wingMat, "flapR");
        P.flapL = uploadGeom(mirrorYGeom(fr), wingMat, "flapL");
        Geom ar = spanSurface(8.9, 16.35, 0.74, 1.0, wingChordAt, wingLEAt, wingZAt);
        P.aileronR = uploadGeom(ar, wingMat, "aileronR");
        P.aileronL = uploadGeom(mirrorYGeom(ar), wingMat, "aileronL");
        Geom sr = spanSurface(2.2, 16.3, 0.0, 0.17, wingChordAt, wingLEAt, wingZAt, -0.045, 0.03, 0.85);
        P.slatR = uploadGeom(sr, wingMat, "slatR");
        P.slatL = uploadGeom(mirrorYGeom(sr), wingMat, "slatL");
        // spoilers (3 panels per wing)
        double spY[3] = {3.4, 5.2, 7.0};
        for (int i = 0; i < 3; i++) {
            double yc = spY[i];
            double chord = wingChordAt(yc), xLE = wingLEAt(yc), zc = wingZAt(yc);
            double sweep = std::atan2(wingLEAt(yc - 0.75) - wingLEAt(yc + 0.75), 1.5);
            double dih = std::atan2(wingZAt(yc + 0.75) - wingZAt(yc - 0.75), 1.5);
            Vec3 pos{xLE - 0.62 * chord, yc, zc - halfThick(0.62, chord) - 0.015};
            Mat4 m = Mat4::translation(pos.x, pos.y, pos.z) *
                     Mat4::axisAngle({0, 0, 1}, sweep) * Mat4::axisAngle({1, 0, 0}, dih);
            Geom panel = transformed(boxGeom(1.15f, 1.5f, 0.07f), m);
            P.spoilerR[i] = uploadGeom(panel, wingMat, "spoilerR");
            P.spoilerL[i] = uploadGeom(mirrorYGeom(panel), wingMat, "spoilerL");
        }
    }
    // --- fin + rudder
    {
        Material finMat;
        finMat.tex = tailTex_.tex; finMat.useTex = true;
        finMat.roughness = 0.4f; finMat.metallic = 0.15f; finMat.doubleSided = true;
        const int M = 14;
        std::vector<std::vector<Vec3>> rings;
        for (int i = 0; i < 5; i++) {
            std::vector<Vec3> ring;
            for (int j = 0; j < M; j++) {
                double phi = j * 2 * kPi / M;
                double c = (1 - std::cos(phi)) / 2;
                double ht = std::max(0.09, halfThick(c, F_CH[i], 0.09));
                double yo = (std::sin(phi) >= 0) ? ht : -ht;
                ring.push_back({F_LE[i] - c * F_CH[i], yo, F_Z[i]});
            }
            rings.push_back(ring);
        }
        Geom fin = loftGeom(rings, true, true);
        P.vfin = uploadGeom(fin, finMat, "fin");
        Geom rud = vertSurface(-2.0, -7.55, 0.68, 1.0);
        P.rudder = uploadGeom(rud, finMat, "rudder");
    }
    // --- engines
    auto buildNacelle = [&](double yc) {
        struct St { double x, r; };
        St sts[8] = {{7.85, 0.80}, {7.95, 0.98}, {7.70, 1.06}, {6.6, 1.10}, {5.0, 1.07}, {3.6, 0.98}, {2.9, 0.82}, {2.75, 0.66}};
        const int S = 24;
        std::vector<std::vector<Vec3>> rings;
        for (auto& st : sts) {
            std::vector<Vec3> ring;
            for (int j = 0; j < S; j++) {
                double phi = (270.0 + j * 360.0 / S) * kDeg2Rad;
                ring.push_back({st.x, yc + std::cos(phi) * st.r, 1.95 - std::sin(phi) * st.r});
            }
            rings.push_back(ring);
        }
        return loftGeom(rings, true, true);
    };
    for (int side = 0; side < 2; side++) {
        double yc = side == 0 ? -5.75 : 5.75;
        Geom nac = buildNacelle(yc);
        Mesh& nacMesh = side == 0 ? P.nacelleL : P.nacelleR;
        nacMesh = uploadGeom(nac, nacelleMat, "nacelle");
        // pylon
        Geom py = boxGeom(3.5f, 0.42f, 1.2f);
        Geom pyW = transformed(py, Mat4::translation(4.7f, (float)yc, 1.02f) * Mat4::axisAngle({0, 1, 0}, -0.10));
        Mesh& pyMesh = side == 0 ? P.pylonL : P.pylonR;
        pyMesh = uploadGeom(pyW, nacelleMat, "pylon");
        // intake barrel (dark interior)
        Geom ib = cylinderXGeom(0.90f, 0.98f, 0.7f, 20);
        Geom ibW = transformed(ib, Mat4::translation(7.62f, (float)yc, 1.95f));
        Mesh& ibMesh = side == 0 ? P.intakeL : P.intakeR;
        ibMesh = uploadGeom(ibW, darkMetal, "intake");
        // fan disc (rotates; geometry centered at origin, baked to YZ plane facing +X)
        Geom fan = discGeom(0.88f, 28);
        Geom fanB = transformed(fan, Mat4::axisAngle({0, 1, 0}, kPi / 2));
        Material fanMat;
        fanMat.tex = fanTex_.tex; fanMat.useTex = true;
        fanMat.transparent = true; fanMat.depthWrite = false; fanMat.doubleSided = true;
        fanMat.roughness = 0.6f; fanMat.castShadow = false;
        Mesh& fanMesh = side == 0 ? P.fanL : P.fanR;
        fanMesh = uploadGeom(fanB, fanMat, "fan");
        // exhaust
        Geom ex = cylinderXGeom(0.40f, 0.58f, 0.9f, 18);
        Geom exW = transformed(ex, Mat4::translation(3.0f, (float)yc, 1.95f));
        Mesh& exMesh = side == 0 ? P.exhaustL : P.exhaustR;
        exMesh = uploadGeom(exW, darkMetal, "exhaust");
    }
    // --- gear (geoms relative to retract pivots; wheels separate spinning meshes)
    auto buildWheel = [&](float r, float w) {
        Geom tire = cylinderYGeom(r, r, w * 0.72f, 20);
        tintAll(tire, 0.07f, 0.07f, 0.08f);
        Geom hub = cylinderYGeom(r * 0.52f, r * 0.52f, w, 14);
        tintAll(hub, 0.55f, 0.56, 0.58f);
        Geom g = merged({tire, hub});
        Material m; m.useVertexColor = true; m.roughness = 0.92f; m.castShadow = false;
        return uploadGeom(g, m, "wheel");
    };
    {
        // nose gear: pivot (13.5, 0, 1.5), extends +Z to axle z=1.65 local
        Geom strut = cylZGeom(0.085f, 1.65f);
        Geom strutW = transformed(strut, Mat4::translation(0, 0, 0.82f));
        Geom brace = boxGeom(0.07f, 0.07f, 0.85f);
        Geom braceW = transformed(brace, Mat4::translation(-0.22f, 0, 0.42f) * Mat4::axisAngle({0, 1, 0}, 0.5));
        Geom axle = cylinderYGeom(0.06f, 0.06f, 0.55f, 10);
        Geom axleW = transformed(axle, Mat4::translation(0, 0, 1.65f));
        Geom drag = boxGeom(0.06f, 0.06f, 1.2f);
        Geom dragW = transformed(drag, Mat4::translation(-0.3f, 0, 0.8f) * Mat4::axisAngle({0, 1, 0}, 0.28));
        Geom g = merged({strutW, braceW, axleW, dragW});
        // gear doors attached to gear (fold with it) - thin boxes either side of strut
        Geom d1 = boxGeom(1.5f, 0.05f, 0.85f);
        Geom d1w = transformed(d1, Mat4::translation(0.1f, 0.30f, 0.55f));
        Geom d2 = boxGeom(1.5f, 0.05f, 0.85f);
        Geom d2w = transformed(d2, Mat4::translation(0.1f, -0.30f, 0.55f));
        g = merged({g, d1w, d2w});
        P.noseGear = uploadGeom(g, strutMat, "noseGear");
        P.noseGear.castShadow = false;
        P.noseWheelA = buildWheel(0.40f, 0.42f);
        P.noseWheelB = buildWheel(0.40f, 0.42f);
        // main gears: pivot (±3.6 y, -0.8 x, 1.5 z), axle local z=1.15
        for (int side = 0; side < 2; side++) {
            double sy = side == 0 ? -1.0 : 1.0;
            Geom ms = cylZGeom(0.12f, 1.2f);
            Geom msW = transformed(ms, Mat4::translation(0, 0, 0.58f));
            Geom beam = boxGeom(1.75f, 0.20f, 0.24f);
            Geom beamW = transformed(beam, Mat4::translation(0, 0, 1.15f));
            Geom sideStay = boxGeom(0.08f, 0.08f, 1.0f);
            Geom ssW = transformed(sideStay, Mat4::translation(0, -sy * 0.32f, 0.55f) * Mat4::axisAngle({1, 0, 0}, sy * 0.38));
            Geom oleo = cylZGeom(0.075f, 0.5f);
            Geom olW = transformed(oleo, Mat4::translation(0, 0, 1.32f));
            Geom mg = merged({msW, beamW, ssW, olW});
            Mesh& mgMesh = side == 0 ? P.mainGearL : P.mainGearR;
            mgMesh = uploadGeom(mg, strutMat, "mainGear");
            mgMesh.castShadow = false;
            Mesh w1 = buildWheel(0.50f, 0.55f);
            Mesh w2 = buildWheel(0.50f, 0.55f);
            if (side == 0) { P.wheelML1 = w1; P.wheelML2 = w2; }
            else { P.wheelMR1 = w1; P.wheelMR2 = w2; }
        }
        // gear doors (separate, fold partially) - thin panels at bays
        auto doorGeom = [&](float len, float wid) { return boxGeom(len, 0.05f, wid); };
        (void)doorGeom;
        Geom dl = boxGeom(1.6f, 0.56f, 0.05f);
        Geom dlW = transformed(dl, Mat4::translation(0, 0.28f, 0.16f));
        P.gearDoorNL = uploadGeom(dlW, wingMat, "doorNL"); P.gearDoorNL.castShadow = false;
        Geom dr2 = boxGeom(1.6f, 0.56f, 0.05f);
        Geom drW = transformed(dr2, Mat4::translation(0, -0.28f, 0.16f));
        P.gearDoorNR = uploadGeom(drW, wingMat, "doorNR"); P.gearDoorNR.castShadow = false;
        Geom ml = boxGeom(2.3f, 0.5f, 0.05f);
        Geom mlW = transformed(ml, Mat4::translation(0, 0.25f, 0.16f));
        P.gearDoorML = uploadGeom(mlW, wingMat, "doorML"); P.gearDoorML.castShadow = false;
        Geom mr = boxGeom(2.3f, 0.5f, 0.05f);
        Geom mrW = transformed(mr, Mat4::translation(0, -0.25f, 0.16f));
        P.gearDoorMR = uploadGeom(mrW, wingMat, "doorMR"); P.gearDoorMR.castShadow = false;
    }
    // --- external details: antennas, lights, tailcone
    {
        auto smallBox = [&](float a, float b, float c, const Vec3& pos, double rotY, const Material& m, const char* name) {
            Geom g = boxGeom(a, b, c);
            Geom gw = transformed(g, Mat4::translation(pos.x, pos.y, pos.z) * Mat4::axisAngle({0, 1, 0}, rotY));
            Mesh mesh = uploadGeom(gw, m, name);
            mesh.castShadow = false;
            return mesh;
        };
        P.antenna[0] = smallBox(0.55f, 0.06f, 0.30f, {7.5, 0, -2.06}, 0.25, wingMat, "ant1");
        P.antenna[1] = smallBox(0.45f, 0.06f, 0.24f, {-2.0, 0, -2.06}, 0.25, wingMat, "ant2");
        P.antenna[2] = smallBox(0.4f, 0.06f, 0.2f, {-11.0, 0, -1.95}, 0.25, wingMat, "ant3");
        // wifi hump
        Geom hump = sphereGeom(1.0f, 14, 8);
        Geom humpW = transformed(hump, Mat4::translation(-1.0f, 0, -2.02f) * Mat4::scaling(1.7, 0.55, 0.38));
        P.wifiHump = uploadGeom(humpW, wingMat, "wifi");
        P.wifiHump.castShadow = false;
        // beacons
        auto beaconMesh = [&](const Vec3& pos, float er, float eg, float eb, const char* nm) {
            Geom g = sphereGeom(0.09f, 8, 6);
            Geom gw = transformed(g, Mat4::translation(pos.x, pos.y, pos.z));
            Material m; m.baseColor = {0.1, 0.02, 0.02}; m.emissive = {er, eg, eb}; m.emissiveStrength = 2.0f; m.castShadow = false;
            return uploadGeom(gw, m, nm);
        };
        P.beaconTop = beaconMesh({1.5, 0, -2.02}, 1, 0.05, 0.05, "beaconTop");
        P.beaconBottom = beaconMesh({1.5, 0, 2.02}, 1, 0.05, 0.05, "beaconBottom");
        P.navL = beaconMesh({-2.45, -17.12, -0.52}, 1, 0.05, 0.05, "navL");
        P.navR = beaconMesh({-2.45, 17.12, -0.52}, 0.05, 1, 0.15, "navR");
        P.navTail = beaconMesh({-19.55, 0, 0.86}, 1, 1, 0.95, "navTail");
        P.strobeL = beaconMesh({-2.55, -17.12, -0.52}, 1, 1, 0.98, "strobeL");
        P.strobeR = beaconMesh({-2.55, 17.12, -0.52}, 1, 1, 0.98, "strobeR");
        // landing lights: emissive discs + beam cones
        for (int side = 0; side < 2; side++) {
            double sy = side == 0 ? -1.0 : 1.0;
            Geom disc = cylinderXGeom(0.17f, 0.17f, 0.08f, 12);
            Geom discW = transformed(disc, Mat4::translation(4.32f, (float)(sy * 1.6), 0.72f));
            Material lm; lm.baseColor = {0.25, 0.25, 0.22}; lm.emissive = {1, 0.96, 0.82}; lm.emissiveStrength = 0.05f; lm.castShadow = false;
            Mesh& lmMesh = side == 0 ? P.landLightL : P.landLightR;
            lmMesh = uploadGeom(discW, lm, "landLight");
            Geom beam = cylinderXGeom(0.28f, 4.2f, 68.0f, 12);
            Geom beamLocal = transformed(beam, Mat4::translation(34.0f, 0, 0));
            Material bm2; bm2.baseColor = {0, 0, 0}; bm2.alpha = 0.055f; bm2.emissive = {1, 0.95, 0.8}; bm2.emissiveStrength = 2.4f;
            bm2.transparent = true; bm2.depthWrite = false; bm2.doubleSided = true; bm2.castShadow = false;
            Mesh& bmMesh = side == 0 ? P.landBeamL : P.landBeamR;
            bmMesh = uploadGeom(beamLocal, bm2, "landBeam");
        }
    }

    // --- cockpit interior
    {
        Material cockpitMat;
        cockpitMat.baseColor = {0.115, 0.12, 0.13}; cockpitMat.roughness = 0.95f;
        Material seatMat;
        seatMat.baseColor = {0.10, 0.13, 0.28}; seatMat.roughness = 1.0f;
        Material panelMat;
        panelMat.baseColor = {0.085, 0.085, 0.095}; panelMat.roughness = 0.55f; panelMat.metallic = 0.30f;
        auto bx = [&](float a, float b, float c, const Vec3& pos, const Mat4& rot = Mat4::identity()) {
            return transformed(boxGeom(a, b, c), Mat4::translation(pos.x, pos.y, pos.z) * rot);
        };
        // static group: floor, walls, bulkhead, ceiling, pedestal, posts
        std::vector<Geom> parts;
        parts.push_back(bx(2.8f, 2.1f, 0.08f, {15.2, 0, 0.66}));                    // floor
        parts.push_back(bx(2.8f, 0.08f, 2.2f, {15.2, -1.06, -0.5}));                 // left wall
        parts.push_back(bx(2.8f, 0.08f, 2.2f, {15.2, 1.06, -0.5}));                  // right wall
        parts.push_back(bx(0.08f, 2.2f, 2.4f, {13.85, 0, -0.5}));                    // rear bulkhead
        parts.push_back(bx(2.4f, 2.15f, 0.08f, {15.4, 0, -1.88}));                   // ceiling
        parts.push_back(bx(1.75f, 0.62f, 0.6f, {14.95, 0, 0.10}, Mat4::axisAngle({0, 1, 0}, -0.16)));  // pedestal body
        parts.push_back(bx(0.6f, 0.52f, 0.09f, {15.35, 0, -0.24}, Mat4::axisAngle({0, 1, 0}, -0.55)));  // throttle plate
        parts.push_back(bx(1.9f, 0.06f, 0.10f, {16.9, 0, -1.62}, Mat4::axisAngle({0, 1, 0}, 0.42)));    // windshield center post
        parts.push_back(bx(0.07f, 0.07f, 1.15f, {15.3, -0.82, 0.35}));               // stick console L
        parts.push_back(bx(0.07f, 0.07f, 1.15f, {15.3, 0.82, 0.35}));                // stick console R
        parts.push_back(bx(0.5f, 0.06f, 0.4f, {15.9, -0.95, -0.55}));                // side ledges
        parts.push_back(bx(0.5f, 0.06f, 0.4f, {15.9, 0.95, -0.55}));
        Geom grp = merged(parts);
        P.cockpitGroup = uploadGeom(grp, cockpitMat, "cockpitGroup");
        P.cockpitGroup.castShadow = false;
        // seats
        auto buildSeat = [&](double sy) {
            std::vector<Geom> sp;
            sp.push_back(bx(0.58f, 0.56f, 0.16f, {14.85, sy * 0.56, 0.28}));
            sp.push_back(bx(0.16f, 0.56f, 1.02f, {14.55, sy * 0.56, -0.30}, Mat4::axisAngle({0, 1, 0}, -0.16)));
            sp.push_back(bx(0.12f, 0.34f, 0.22f, {14.48, sy * 0.56, -0.92}, Mat4::axisAngle({0, 1, 0}, -0.16)));
            sp.push_back(bx(0.09f, 0.09f, 0.35f, {14.8, sy * 0.56, 0.52}));
            return merged(sp);
        };
        P.seatL = uploadGeom(buildSeat(-1.0), seatMat, "seatL"); P.seatL.castShadow = false;
        P.seatR = uploadGeom(buildSeat(1.0), seatMat, "seatR"); P.seatR.castShadow = false;
        // instrument panel: tilted slab + glare shield + bezels (local panel coords)
        Mat4 panelMat4 = Mat4::translation(16.35f, 0, -0.92f) * Mat4::axisAngle({0, 1, 0}, -0.32);
        {
            std::vector<Geom> pp;
            pp.push_back(transformed(boxGeom(0.16f, 2.15f, 1.28f), Mat4::identity()));
            pp.push_back(transformed(boxGeom(0.55f, 2.05f, 0.12f), Mat4::translation(-0.30f, 0, -0.70f)));  // glareshield
            pp.push_back(transformed(boxGeom(0.34f, 2.0f, 0.08f), Mat4::translation(-0.10f, 0, -0.60f)));
            const double bez[6][2] = {{-0.60, -0.28}, {-0.29, -0.28}, {0.0, -0.28}, {0.29, -0.28}, {0.60, -0.28}, {0.0, 0.30}};
            for (auto& b : bez)
                pp.push_back(transformed(boxGeom(0.06f, 0.25f, 0.205f), Mat4::translation(-0.085f, (float)b[0], (float)b[1])));
            // small lower side panels (FCU-ish strip above center)
            pp.push_back(transformed(boxGeom(0.05f, 0.9f, 0.14f), Mat4::translation(-0.09f, 0, -0.52f)));
            Geom pg = transformed(merged(pp), panelMat4);
            P.panelMesh = uploadGeom(pg, panelMat, "panel");
            P.panelMesh.castShadow = false;
        }
        // screens (quads facing pilots)
        auto screenMesh = [&](const Canvas& cnv, float w, float h, const char* nm) {
            Geom q = quadGeom(w, h);
            Material m;
            m.tex = cnv.tex; m.useTex = true;
            m.baseColor = {0, 0, 0};
            m.emissive = {1, 1, 1}; m.emissiveStrength = 1.3f; m.emissiveFromTex = true;
            m.roughness = 0.35f; m.castShadow = false;
            return uploadGeom(q, m, nm);
        };
        Mat4 faceRot = basisMat({0, 1, 0}, {0, 0, -1}, {-1, 0, 0}, {0, 0, 0});
        auto screenModel = [&](double py, double pz) {
            return panelMat4 * Mat4::translation(-0.12f, (float)py, (float)pz) * faceRot;
        };
        // store models in lambda-captured map via static thread_local? Instead bake into geometry:
        auto bakeScreen = [&](const Canvas& cnv, float w, float h, double py, double pz, const char* nm) {
            Geom q = quadGeom(w, h);
            Geom gw = transformed(q, screenModel(py, pz));
            Material m;
            m.tex = cnv.tex; m.useTex = true;
            m.baseColor = {0, 0, 0};
            m.emissive = {1, 1, 1}; m.emissiveStrength = 1.3f; m.emissiveFromTex = true;
            m.roughness = 0.35f; m.castShadow = false;
            return uploadGeom(gw, m, nm);
        };
        (void)screenMesh;
        P.screenPFD[0] = bakeScreen(P.pfdTex, 0.215f, 0.19f, -0.60, -0.28, "pfdL");
        P.screenND[0] = bakeScreen(P.ndTex, 0.215f, 0.19f, -0.29, -0.28, "ndL");
        P.screenECAMU = bakeScreen(P.ecamUTex, 0.20f, 0.16f, 0.0, -0.28, "ecamU");
        P.screenND[1] = bakeScreen(P.ndTex, 0.215f, 0.19f, 0.29, -0.28, "ndR");
        P.screenPFD[1] = bakeScreen(P.pfdTex, 0.215f, 0.19f, 0.60, -0.28, "pfdR");
        P.screenECAML = bakeScreen(P.ecamLTex, 0.20f, 0.16f, 0.0, 0.30, "ecamL");
        // overhead panel
        {
            Geom oh = boxGeom(1.5f, 1.4f, 0.09f);
            Geom ohW = transformed(oh, Mat4::translation(15.78f, 0, -1.66f) * Mat4::axisAngle({0, 1, 0}, 0.85));
            Material m; m.tex = 0; m.baseColor = {0.16, 0.17, 0.18}; m.roughness = 0.6f; m.metallic = 0.3f; m.castShadow = false;
            P.overheadPanel = uploadGeom(ohW, m, "overhead");
        }
        // pedestal-top radio panel strip (separate mesh, plain)
        {
            Geom ps = boxGeom(0.7f, 0.5f, 0.1f);
            Geom psW = transformed(ps, Mat4::translation(15.05f, 0, -0.16f) * Mat4::axisAngle({0, 1, 0}, -0.5));
            Material m; m.baseColor = {0.12, 0.12, 0.13}; m.roughness = 0.6f; m.castShadow = false;
            P.pedestal = uploadGeom(psW, m, "pedestalTop");
        }
        // sidesticks (origin at base pivot, extends up = -Z)
        auto buildStick = [&]() {
            Geom grip = cylZGeom(0.045f, 0.30f, 10);
            Geom g1 = transformed(grip, Mat4::translation(0, 0, -0.15f));
            Geom top = sphereGeom(0.055f, 10, 8);
            Geom t1 = transformed(top, Mat4::translation(0.015f, 0, -0.31f) * Mat4::scaling(1.15f, 0.8f, 1.6f));
            Geom btn = boxGeom(0.05f, 0.05f, 0.05f);
            Geom b1 = transformed(btn, Mat4::translation(0.045f, 0, -0.28f));
            return merged({g1, t1, b1});
        };
        Material stickMat;
        stickMat.baseColor = {0.07, 0.07, 0.08}; stickMat.roughness = 0.65f; stickMat.castShadow = false;
        P.sidestickL = uploadGeom(buildStick(), stickMat, "stickL");
        P.sidestickR = uploadGeom(buildStick(), stickMat, "stickR");
        // throttle levers (origin at quadrant pivot, extends up = -Z)
        auto buildLever = [&]() {
            Geom stem = boxGeom(0.045f, 0.045f, 0.30f);
            Geom s1 = transformed(stem, Mat4::translation(0, 0, -0.15f));
            Geom knob = sphereGeom(0.06f, 10, 8);
            Geom k1 = transformed(knob, Mat4::translation(0, 0, -0.32f) * Mat4::scaling(1.25f, 1.0f, 0.9f));
            Geom det = boxGeom(0.09f, 0.09f, 0.06f);
            Geom d1 = transformed(det, Mat4::translation(0, 0, -0.31f));
            return merged({s1, k1, d1});
        };
        Material leverMat;
        leverMat.baseColor = {0.18, 0.18, 0.20}; leverMat.metallic = 0.6f; leverMat.roughness = 0.4f; leverMat.castShadow = false;
        P.throttleLeverL = uploadGeom(buildLever(), leverMat, "thrL");
        P.throttleLeverR = uploadGeom(buildLever(), leverMat, "thrR");
        // ---- interactive cockpit controls (3D knobs/levers tied to hotspots)
        Material toggleMat;
        toggleMat.baseColor = {0.24, 0.25, 0.27}; toggleMat.roughness = 0.45f;
        toggleMat.metallic = 0.45f; toggleMat.castShadow = false;
        auto buildToggleKnob = [&]() {
            Geom s1 = transformed(cylZGeom(0.028f, 0.05f, 10), Mat4::translation(0, 0, 0.025f));
            Geom h1 = transformed(cylZGeom(0.05f, 0.045f, 12), Mat4::translation(0, 0, 0.06f));
            Geom p1 = transformed(boxGeom(0.018f, 0.055f, 0.02f), Mat4::translation(0, 0.032f, 0.085f));
            return merged({s1, h1, p1});
        };
        Geom knobGeomShared = buildToggleKnob();
        P.knobBat1 = uploadGeom(knobGeomShared, toggleMat, "knobBat1");
        P.knobBat2 = uploadGeom(knobGeomShared, toggleMat, "knobBat2");
        P.knobExt = uploadGeom(knobGeomShared, toggleMat, "knobExt");
        P.knobApu = uploadGeom(knobGeomShared, toggleMat, "knobApu");
        P.knobEng1 = uploadGeom(knobGeomShared, toggleMat, "knobEng1");
        P.knobEng2 = uploadGeom(knobGeomShared, toggleMat, "knobEng2");
        P.knobLand = uploadGeom(knobGeomShared, toggleMat, "knobLand");
        // pedestal levers (same pivot geometry as throttle levers)
        P.leverGear = uploadGeom(buildLever(), leverMat, "leverGear");
        P.leverFlap = uploadGeom(buildLever(), leverMat, "leverFlap");
        P.leverSpdBrk = uploadGeom(buildLever(), leverMat, "leverSpdBrk");
        // FCU knobs on the glareshield strip (panel-local x=-0.16 face)
        auto buildFcuKnob = [&]() {
            Geom body = cylinderXGeom(0.038f, 0.045f, 0.05f, 12);
            Geom notch = transformed(boxGeom(0.055f, 0.02f, 0.02f), Mat4::translation(0, 0.037f, 0));
            return merged({body, notch});
        };
        Geom fcuGeomShared = buildFcuKnob();
        P.fcuKnobS = uploadGeom(fcuGeomShared, toggleMat, "fcuS");
        P.fcuKnobH = uploadGeom(fcuGeomShared, toggleMat, "fcuH");
        P.fcuKnobA = uploadGeom(fcuGeomShared, toggleMat, "fcuA");
        // MCDU on the right pedestal (screen facing up/aft toward pilots)
        Mat4 mcduMat4 = Mat4::translation(14.62f, 0.30f, -0.27f) * Mat4::axisAngle({0, 1, 0}, -0.5) *
                        basisMat({0, 1, 0}, {1, 0, 0}, {0, 0, -1}, {0, 0, 0});
        {
            Geom mb = transformed(boxGeom(0.27f, 0.31f, 0.055f), mcduMat4);
            Material mm;
            mm.baseColor = {0.10, 0.11, 0.10}; mm.roughness = 0.6f; mm.castShadow = false;
            P.mcduBody = uploadGeom(mb, mm, "mcduBody");
            Geom q = quadGeom(0.23f, 0.19f);
            Geom qw = transformed(q, mcduMat4 * Mat4::translation(0, 0, 0.029f));
            Material sm;
            sm.tex = 0; sm.useTex = true; sm.baseColor = {0, 0, 0};
            sm.emissive = {1, 1, 1}; sm.emissiveStrength = 1.25f; sm.emissiveFromTex = true;
            sm.roughness = 0.35f; sm.castShadow = false;
            P.mcduScreen = uploadGeom(qw, sm, "mcduScreen");
        }
        // Hotspot table (aircraft-local): positions derived from the same
        // transforms as the meshes above, so raycast targets match visuals.
        {
            Mat4 ohMat = Mat4::translation(15.78f, 0, -1.66f) * Mat4::axisAngle({0, 1, 0}, 0.85);
            auto ohAt = [&](double cx, double cy, double z) {
                return xformPoint(ohMat, overheadLocalPoint(cx, cy, z));
            };
            auto addHs = [&](CockpitHotspotId id, const Vec3& c, float r, bool drag) {
                hotspots_.push_back({id, c, r, drag});
            };
            addHs(CockpitHotspotId::Bat1, ohAt(110, 130, 0.13), 0.16f, false);
            addHs(CockpitHotspotId::Bat2, ohAt(210, 130, 0.13), 0.16f, false);
            addHs(CockpitHotspotId::ExtPwr, ohAt(330, 130, 0.13), 0.16f, false);
            addHs(CockpitHotspotId::Apu, ohAt(460, 130, 0.13), 0.16f, false);
            addHs(CockpitHotspotId::LandLights, ohAt(590, 270, 0.13), 0.16f, false);
            addHs(CockpitHotspotId::Eng1, ohAt(780, 130, 0.13), 0.17f, false);
            addHs(CockpitHotspotId::Eng2, ohAt(910, 130, 0.13), 0.17f, false);
            addHs(CockpitHotspotId::Throttle, {15.35f, 0, -0.32f}, 0.32f, true);
            addHs(CockpitHotspotId::GearLever, {15.15f, -0.20f, -0.30f}, 0.18f, false);
            addHs(CockpitHotspotId::FlapLever, {15.05f, 0.22f, -0.30f}, 0.18f, false);
            addHs(CockpitHotspotId::SpeedbrakeLever, {15.55f, -0.20f, -0.30f}, 0.18f, false);
            addHs(CockpitHotspotId::FcuSpd, xformPoint(panelMat4, {-0.18f, -0.28f, -0.52f}), 0.14f, true);
            addHs(CockpitHotspotId::FcuHdg, xformPoint(panelMat4, {-0.18f, -0.02f, -0.52f}), 0.14f, true);
            addHs(CockpitHotspotId::FcuAlt, xformPoint(panelMat4, {-0.18f, 0.26f, -0.52f}), 0.14f, true);
            addHs(CockpitHotspotId::EcamlPage, xformPoint(panelMat4, {-0.16f, 0.0f, 0.30f}), 0.18f, false);
            addHs(CockpitHotspotId::Mcdu, xformPoint(mcduMat4, {0, 0, 0.10f}), 0.21f, false);
        }
        // windshield glass (partial loft over upper-front fuselage)
        {
            Geom g;
            const double xs[5] = {18.62, 18.15, 17.6, 17.05, 16.55};
            const int COLS = 10;
            for (int i = 0; i < 5; i++) {
                double x = xs[i];
                double ry = fusRY(x) + 0.025;
                double rz = fusRZ(x) + 0.025;
                double zc = fusZC(x);
                for (int j = 0; j <= COLS; j++) {
                    double phi = (38.0 + j * (104.0 / COLS)) * kDeg2Rad;
                    double y = std::cos(phi) * ry;
                    double z = zc - std::sin(phi) * rz;
                    g.vert((float)x, (float)y, (float)z, 0, -1, 0, (float)j / COLS, (float)i / 4);
                }
            }
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < COLS; j++) {
                    uint32_t a = i * (COLS + 1) + j, b = a + 1, c = a + COLS + 1, d = c + 1;
                    g.quad(a, b, d, c);
                }
            geomNormals(g, true);
            Material m;
            m.baseColor = {0.06, 0.09, 0.13};
            m.alpha = 0.52f;
            m.metallic = 0.9f; m.roughness = 0.07f;
            m.transparent = true; m.depthWrite = false; m.doubleSided = true; m.castShadow = false;
            P.windshieldGlass = uploadGeom(g, m, "glass");
        }
    }
}

// ---------------------------------------------------------------- collect
void Renderer::collectAircraftItems(const SceneView& v, const Mat4& acMat) {
    AircraftParts& P = acParts_;
    const FlightModel& fm = v.aircraft->model();
    const Telemetry& tm = fm.tm;
    const A320Systems& sys = v.aircraft->systems();
    const SurfaceCmd& sf = sys.surfaces;
    auto addPart = [&](Mesh* m, const Mat4& model) {
        if (!m || !m->valid()) return;
        drawList_.push_back({m, model});
        if (m->castShadow) shadowList_.push_back({m, model});
    };
    auto addTrans = [&](Mesh* m, const Mat4& model) {
        if (m && m->valid()) transparentList_.push_back({m, model});
    };
    Vec3 Y{0, 1, 0};
    // static airframe
    addPart(&P.fuselage, acMat);
    addPart(&P.wingR, acMat); addPart(&P.wingL, acMat);
    addPart(&P.wingletR, acMat); addPart(&P.wingletL, acMat);
    addPart(&P.hstabR, acMat); addPart(&P.hstabL, acMat);
    addPart(&P.vfin, acMat);
    addPart(&P.nacelleL, acMat); addPart(&P.nacelleR, acMat);
    addPart(&P.pylonL, acMat); addPart(&P.pylonR, acMat);
    addPart(&P.intakeL, acMat); addPart(&P.intakeR, acMat);
    addPart(&P.exhaustL, acMat); addPart(&P.exhaustR, acMat);
    addPart(&P.antenna[0], acMat); addPart(&P.antenna[1], acMat); addPart(&P.antenna[2], acMat);
    addPart(&P.wifiHump, acMat);
    // control surfaces
    {
        double elevAng = -sf.elevator * 0.48;
        addPart(&P.elevatorR, acMat * pivotMatrix({-16.63, 0.95, -0.37}, Y, elevAng));
        addPart(&P.elevatorL, acMat * pivotMatrix({-16.63, -0.95, -0.37}, Y, elevAng));
        double ailR = -sf.aileron * 0.42, ailL = sf.aileron * 0.42;
        {
            double y = 12.4, hx = wingLEAt(y) - 0.74 * wingChordAt(y);
            addPart(&P.aileronR, acMat * pivotMatrix({hx, y, wingZAt(y)}, Y, ailR));
            addPart(&P.aileronL, acMat * pivotMatrix({hx, -y, wingZAt(y)}, Y, ailL));
        }
        {
            double flapRad = sf.flapDeg * kDeg2Rad;
            double y = 5.0, hx = wingLEAt(y) - 0.70 * wingChordAt(y);
            addPart(&P.flapR, acMat * pivotMatrix({hx, y, wingZAt(y)}, Y, flapRad));
            addPart(&P.flapL, acMat * pivotMatrix({hx, -y, wingZAt(y)}, Y, flapRad));
        }
        double slatExt = std::max(0.0, std::min(1.0, sf.slatDeg / 27.0));
        Mat4 slatM = acMat * Mat4::translation(0.15 * slatExt, 0, 0.11 * slatExt);
        addPart(&P.slatR, slatM); addPart(&P.slatL, slatM);
        double sp = std::max({sf.spoilers, sf.groundSpoiler, 0.0});
        if (sp > 0.001) {
            double spY[3] = {3.4, 5.2, 7.0};
            for (int i = 0; i < 3; i++) {
                double yc = spY[i];
                double chord = wingChordAt(yc), xLE = wingLEAt(yc), zc = wingZAt(yc);
                double sweep = std::atan2(wingLEAt(yc - 0.75) - wingLEAt(yc + 0.75), 1.5);
                double dih = std::atan2(wingZAt(yc + 0.75) - wingZAt(yc - 0.75), 1.5);
                Vec3 pos{xLE - 0.62 * chord, yc, zc - halfThick(0.62, chord) - 0.015};
                Mat4 rot = Mat4::axisAngle({0, 0, 1}, sweep) * Mat4::axisAngle({1, 0, 0}, dih);
                Vec3 fwdLocal{1, 0, 0};
                const float* e = rot.m;
                Vec3 fwd{e[0] * fwdLocal.x + e[4] * fwdLocal.y + e[8] * fwdLocal.z,
                         e[1] * fwdLocal.x + e[5] * fwdLocal.y + e[9] * fwdLocal.z,
                         e[2] * fwdLocal.x + e[6] * fwdLocal.y + e[10] * fwdLocal.z};
                Vec3 spanLocal{0, 1, 0};
                Vec3 span{e[0] * spanLocal.x + e[4] * spanLocal.y + e[8] * spanLocal.z,
                          e[1] * spanLocal.x + e[5] * spanLocal.y + e[9] * spanLocal.z,
                          e[2] * spanLocal.x + e[6] * spanLocal.y + e[10] * spanLocal.z};
                Vec3 pivotF = pos + fwd * 0.575;
                double ang = -sp * 0.85;
                addPart(&P.spoilerR[i], acMat * pivotMatrix(pivotF, span, ang));
                Vec3 pivotL{pivotF.x, -pivotF.y, pivotF.z};
                Vec3 spanL{span.x, -span.y, span.z};
                addPart(&P.spoilerL[i], acMat * pivotMatrix(pivotL, spanL, -ang));
            }
        } else {
            for (int i = 0; i < 3; i++) { addPart(&P.spoilerR[i], acMat); addPart(&P.spoilerL[i], acMat); }
        }
        addPart(&P.rudder, acMat * pivotMatrix({-17.55, 0, -4.6}, {0, 0, 1}, -sf.rudder * 0.46));
    }
    // engines: fans spin with N1
    {
        P.fanAngleL += sys.engines[0].n1 * frameDt_ * 0.85;
        P.fanAngleR += sys.engines[1].n1 * frameDt_ * 0.85;
        addTrans(&P.fanL, acMat * Mat4::translation(7.30f, -5.75f, 1.95f) * Mat4::axisAngle({1, 0, 0}, P.fanAngleL));
        addTrans(&P.fanR, acMat * Mat4::translation(7.30f, 5.75f, 1.95f) * Mat4::axisAngle({1, 0, 0}, P.fanAngleR));
    }
    // gear + wheels
    {
        double ext = std::max(0.0, std::min(1.0, sf.gearTransit));
        double spinK = ext * frameDt_;
        P.wheelSpinN -= tm.groundSpeedMs / 0.40 * spinK;
        P.wheelSpinML -= tm.groundSpeedMs / 0.50 * spinK;
        P.wheelSpinMR -= tm.groundSpeedMs / 0.50 * spinK;
        Mat4 noseM = acMat * pivotMatrix({13.5, 0, 1.5}, Y, (1 - ext) * 1.72);
        addPart(&P.noseGear, noseM);
        addPart(&P.noseWheelA, noseM * Mat4::translation(0, 0.20f, 1.65f) * Mat4::axisAngle(Y, P.wheelSpinN));
        addPart(&P.noseWheelB, noseM * Mat4::translation(0, -0.20f, 1.65f) * Mat4::axisAngle(Y, P.wheelSpinN));
        Mat4 mainLM = acMat * pivotMatrix({-0.8, -3.6, 1.5}, {1, 0, 0}, -(1 - ext) * 1.62);
        Mat4 mainRM = acMat * pivotMatrix({-0.8, 3.6, 1.5}, {1, 0, 0}, (1 - ext) * 1.62);
        addPart(&P.mainGearL, mainLM);
        addPart(&P.mainGearR, mainRM);
        addPart(&P.wheelML1, mainLM * Mat4::translation(0.62f, 0, 1.15f) * Mat4::axisAngle(Y, P.wheelSpinML));
        addPart(&P.wheelML2, mainLM * Mat4::translation(-0.62f, 0, 1.15f) * Mat4::axisAngle(Y, P.wheelSpinML));
        addPart(&P.wheelMR1, mainRM * Mat4::translation(0.62f, 0, 1.15f) * Mat4::axisAngle(Y, P.wheelSpinMR));
        addPart(&P.wheelMR2, mainRM * Mat4::translation(-0.62f, 0, 1.15f) * Mat4::axisAngle(Y, P.wheelSpinMR));
        // doors
        addPart(&P.gearDoorNL, acMat * pivotMatrix({13.5, -0.30, 1.42}, {1, 0, 0}, -(1 - ext) * 1.35));
        addPart(&P.gearDoorNR, acMat * pivotMatrix({13.5, 0.30, 1.42}, {1, 0, 0}, (1 - ext) * 1.35));
        addPart(&P.gearDoorML, acMat * pivotMatrix({-0.8, -2.1, 1.80}, {1, 0, 0}, -(1 - ext) * 1.2));
        addPart(&P.gearDoorMR, acMat * pivotMatrix({-0.8, 2.1, 1.80}, {1, 0, 0}, (1 - ext) * 1.2));
    }
    // lights (beacon pulse, strobe double-flash, landing beams heuristic)
    {
        double t = lastRenderTime_;
        double pulse = std::pow(std::max(0.0, std::sin(t * 4.4)), 3.0);
        P.beaconTop.mat.emissiveStrength = (float)(0.15 + 3.2 * pulse);
        P.beaconBottom.mat.emissiveStrength = (float)(0.15 + 3.2 * pulse);
        double ph = std::fmod(t, 1.4);
        float strobeS = (ph < 0.045 || (ph > 0.11 && ph < 0.155)) ? 7.0f : 0.06f;
        P.strobeL.mat.emissiveStrength = strobeS;
        P.strobeR.mat.emissiveStrength = strobeS;
        addPart(&P.beaconTop, acMat); addPart(&P.beaconBottom, acMat);
        addPart(&P.navL, acMat); addPart(&P.navR, acMat); addPart(&P.navTail, acMat);
        addPart(&P.strobeL, acMat); addPart(&P.strobeR, acMat);
        bool nightApprox = v.weather && computeSun(v.weather->timeOfDay, *v.weather).nightFactor > 0.25;
        bool ldgOn = sf.gearTransit > 0.9 && (v.forceLandingLights || nightApprox || tm.aglM < 500.0);
        P.landLightL.mat.emissiveStrength = ldgOn ? 3.4f : 0.05f;
        P.landLightR.mat.emissiveStrength = ldgOn ? 3.4f : 0.05f;
        addPart(&P.landLightL, acMat); addPart(&P.landLightR, acMat);
        if (ldgOn) {
            addTrans(&P.landBeamL, acMat * Mat4::translation(4.32f, -1.6f, 0.72f) * Mat4::axisAngle(Y, -0.035) * Mat4::axisAngle({0, 0, 1}, 0.03));
            addTrans(&P.landBeamR, acMat * Mat4::translation(4.32f, 1.6f, 0.72f) * Mat4::axisAngle(Y, -0.035) * Mat4::axisAngle({0, 0, 1}, -0.03));
        }
    }
    // cockpit (always drawn; visible through glass from outside)
    addPart(&P.cockpitGroup, acMat);
    addPart(&P.panelMesh, acMat);
    addPart(&P.screenPFD[0], acMat); addPart(&P.screenPFD[1], acMat);
    addPart(&P.screenND[0], acMat); addPart(&P.screenND[1], acMat);
    addPart(&P.screenECAMU, acMat); addPart(&P.screenECAML, acMat);
    addPart(&P.overheadPanel, acMat);
    addPart(&P.pedestal, acMat);
    if (P.overheadPanel.mat.tex == 0) {
        P.overheadPanel.mat.tex = P.overheadTex.tex;
        P.overheadPanel.mat.useTex = true;
        P.overheadPanel.mat.emissiveFromTex = true;
        P.overheadPanel.mat.emissive = {0.55f, 0.55f, 0.55f};
        P.overheadPanel.mat.emissiveStrength = 0.55f;
    }
    addPart(&P.seatL, acMat); addPart(&P.seatR, acMat);
    addTrans(&P.windshieldGlass, acMat);
    // sidesticks follow pilot input (or surface commands under AP)
    {
        double pitchIn = v.pilotInput ? v.pilotInput->pitch : sf.elevator;
        double rollIn = v.pilotInput ? v.pilotInput->roll : sf.aileron;
        Mat4 stickL = acMat * Mat4::translation(15.55f, -0.82f, 0.30f) * Mat4::axisAngle(Y, pitchIn * 0.38) * Mat4::axisAngle({1, 0, 0}, -rollIn * 0.30);
        Mat4 stickR = acMat * Mat4::translation(15.55f, 0.82f, 0.30f) * Mat4::axisAngle(Y, pitchIn * 0.38) * Mat4::axisAngle({1, 0, 0}, -rollIn * 0.30);
        addPart(&P.sidestickL, stickL);
        addPart(&P.sidestickR, stickR);
        double thr = v.pilotInput ? v.pilotInput->throttle
                                  : (sys.engines[0].thrustN + sys.engines[1].thrustN) / 236000.0;
        double ang = (0.5 - thr) * 1.05;
        addPart(&P.throttleLeverL, acMat * Mat4::translation(15.35f, -0.14f, -0.18f) * Mat4::axisAngle(Y, ang));
        addPart(&P.throttleLeverR, acMat * Mat4::translation(15.35f, 0.14f, -0.18f) * Mat4::axisAngle(Y, ang));
    }
    // MCDU body/screen (geometry baked in aircraft space)
    if (P.mcduScreen.mat.tex == 0 && P.mcduTex.tex != 0) {
        P.mcduScreen.mat.tex = P.mcduTex.tex;
        P.mcduScreen.mat.useTex = true;
        P.mcduScreen.mat.emissiveFromTex = true;
    }
    addPart(&P.mcduBody, acMat);
    addPart(&P.mcduScreen, acMat);
    // Interactive controls (only visible from inside the cockpit)
    if (v.cockpitView) {
        Mat4 ohMatC = Mat4::translation(15.78f, 0, -1.66f) * Mat4::axisAngle({0, 1, 0}, 0.85);
        auto knobMat = [&](double cx, double cy, double ang) {
            Vec3 lp = overheadLocalPoint(cx, cy, 0.045);
            return acMat * ohMatC * Mat4::translation(lp.x, lp.y, lp.z) * Mat4::axisAngle({0, 0, 1}, ang);
        };
        auto togAng = [](bool on) { return on ? -0.5 : 0.5; };
        addPart(&P.knobBat1, knobMat(110, 130, togAng(sys.bat1)));
        addPart(&P.knobBat2, knobMat(210, 130, togAng(sys.bat2)));
        addPart(&P.knobExt, knobMat(330, 130, togAng(sys.extPower)));
        addPart(&P.knobApu, knobMat(460, 130, togAng(sys.apuN > 3.0 || sys.apuRunning)));
        addPart(&P.knobLand, knobMat(590, 270, togAng(v.forceLandingLights)));
        auto engAng = [](const EngineState& e) {
            return e.mode == EngineState::Mode::Running ? -0.5
                 : (e.mode == EngineState::Mode::Starting ? 0.0 : 0.5);
        };
        addPart(&P.knobEng1, knobMat(780, 130, engAng(sys.engines[0])));
        addPart(&P.knobEng2, knobMat(910, 130, engAng(sys.engines[1])));
        // Pedestal levers follow command state
        addPart(&P.leverGear, acMat * Mat4::translation(15.15f, -0.20f, -0.22f) *
                                  Mat4::axisAngle(Y, sys.gearLeverDown ? 0.45 : -0.45));
        addPart(&P.leverFlap, acMat * Mat4::translation(15.05f, 0.22f, -0.22f) *
                                  Mat4::axisAngle(Y, -0.5 + (sys.flapAngleDeg / 32.0) * 1.0));
        addPart(&P.leverSpdBrk, acMat * Mat4::translation(15.55f, -0.20f, -0.22f) *
                                     Mat4::axisAngle(Y, (0.5 - sys.speedbrakeActual) * 0.9));
        // FCU knobs reflect the selected values
        Mat4 panelMat4c = Mat4::translation(16.35f, 0, -0.92f) * Mat4::axisAngle({0, 1, 0}, -0.32);
        auto fcuMat = [&](float py, double ang) {
            return acMat * panelMat4c * Mat4::translation(-0.16f, py, -0.52f) *
                   Mat4::axisAngle({1, 0, 0}, ang);
        };
        addPart(&P.fcuKnobS, fcuMat(-0.28f, (sys.ap.spdSelKt - 250.0) / 150.0 * 2.0));
        addPart(&P.fcuKnobH, fcuMat(-0.02f, sys.ap.hdgSelDeg / 360.0 * 6.28318));
        addPart(&P.fcuKnobA, fcuMat(0.26f, (sys.ap.altSelFt - 5000.0) / 20000.0 * 4.0));
    }
    updateCockpitDisplays(v);
}

// ---------------------------------------------------------------- displays
namespace {

void gaugeNeedle(Canvas& c, int cx, int cy, int r, double frac, uint32_t color, int thick = 3) {
    double phi = (-135.0 + std::max(0.0, std::min(1.0, frac)) * 270.0) * kDeg2Rad;
    int x1 = cx + (int)std::lround(std::sin(phi) * r);
    int y1 = cy - (int)std::lround(std::cos(phi) * r);
    c.drawLine(cx, cy, x1, y1, color, thick);
}
void gaugeTicks(Canvas& c, int cx, int cy, int r, int count, uint32_t color) {
    for (int i = 0; i <= count; i++) {
        double phi = (-135.0 + 270.0 * i / count) * kDeg2Rad;
        int x0 = cx + (int)std::lround(std::sin(phi) * (r - 7));
        int y0 = cy - (int)std::lround(std::cos(phi) * (r - 7));
        int x1 = cx + (int)std::lround(std::sin(phi) * r);
        int y1 = cy - (int)std::lround(std::cos(phi) * r);
        c.drawLine(x0, y0, x1, y1, color, 2);
    }
}

void paintPFD(Canvas& c, const Telemetry& tm, const A320Systems& sys, double altFt) {
    c.clear(C4(8, 11, 15));
    const int cx = 256, cy = 252;
    double rollRad = tm.rollDeg * kDeg2Rad;
    double sr = std::sin(rollRad), cr = std::cos(rollRad);
    const double pxDeg = 4.2;
    // attitude ball
    for (int y = 48; y < 456; y++) {
        for (int x = 100; x < 412; x++) {
            double dx = x - cx, dy = y - cy;
            double s = dx * sr - dy * cr;
            double pitchHere = s / pxDeg + tm.pitchDeg;
            uint32_t col;
            if (pitchHere > 0) {
                double t = std::min(1.0, pitchHere / 30.0);
                int r = (int)(92 - 38 * t), g = (int)(150 - 44 * t), b = (int)(212 - 30 * t);
                col = C4(r, g, b);
            } else {
                double t = std::min(1.0, -pitchHere / 30.0);
                int r = (int)(134 - 30 * t), g = (int)(104 - 24 * t), b = (int)(60 - 16 * t);
                col = C4(r, g, b);
            }
            c.setPixel(x, y, col);
        }
    }
    auto ladderPt = [&](double sAlong, double uAlong, int& px, int& py) {
        px = cx + (int)std::lround(sr * sAlong + cr * uAlong);
        py = cy + (int)std::lround(-cr * sAlong + sr * uAlong);
    };
    // pitch ladder
    const double lines[5] = {-20, -10, 0, 10, 20};
    for (double lp : lines) {
        double sLine = (lp - tm.pitchDeg) * pxDeg;
        if (std::abs(sLine) > 210) continue;
        uint32_t col = (lp == 0) ? C4(245, 245, 245) : C4(235, 240, 245);
        int lw = (lp == 0) ? 3 : 2;
        int x0, y0, x1, y1;
        if (lp == 0) {
            ladderPt(sLine, -150, x0, y0); ladderPt(sLine, 150, x1, y1);
            c.drawLine(x0, y0, x1, y1, col, lw);
        } else {
            ladderPt(sLine, -130, x0, y0); ladderPt(sLine, -45, x1, y1);
            c.drawLine(x0, y0, x1, y1, col, lw);
            ladderPt(sLine, 45, x0, y0); ladderPt(sLine, 130, x1, y1);
            c.drawLine(x0, y0, x1, y1, col, lw);
        }
    }
    // fixed aircraft symbol
    c.drawLine(196, cy, 238, cy, C4(250, 215, 30), 4);
    c.drawLine(274, cy, 316, cy, C4(250, 215, 30), 4);
    c.rectOutline(246, cy - 5, 266, cy + 5, C4(250, 215, 30), 3);
    c.fillRect(252, cy - 2, 260, cy + 2, C4(250, 215, 30));
    // flight director bars (magenta)
    c.drawLine(216, cy - 34, 296, cy - 34, C4(230, 60, 200), 3);
    c.drawLine(256, cy - 58, 256, cy - 34, C4(230, 60, 200), 3);
    // roll scale ticks along arc r=196
    for (int tv = -60; tv <= 60; tv += 15) {
        double a = (tv - tm.rollDeg) * kDeg2Rad;
        int x0 = cx + (int)std::lround(std::sin(a) * 188);
        int y0 = cy - (int)std::lround(std::cos(a) * 188);
        int x1 = cx + (int)std::lround(std::sin(a) * 200);
        int y1 = cy - (int)std::lround(std::cos(a) * 200);
        c.drawLine(x0, y0, x1, y1, C4(240, 242, 245), tv == 0 ? 3 : 2);
    }
    // roll pointer (fixed at top, rotates with aircraft roll relative to ball)
    {
        double a = tm.rollDeg * kDeg2Rad;
        int px = cx + (int)std::lround(std::sin(a) * 196);
        int py = cy - (int)std::lround(std::cos(a) * 196);
        c.fillRect(px - 6, py - 2, px + 7, py + 10, C4(250, 215, 30));
    }
    // speed tape (left)
    c.fillRect(14, 148, 92, 364, C4(10, 13, 17));
    c.rectOutline(14, 148, 92, 364, C4(120, 130, 140), 1);
    double iasKt = tm.iasMs * 1.943844;
    for (int dv = -40; dv <= 40; dv += 10) {
        int yy = 256 - (int)std::lround(dv * 2.4);
        if (yy < 152 || yy > 360) continue;
        c.drawLine(80, yy, 92, yy, C4(230, 233, 236), 2);
        if (dv % 20 == 0)
            c.drawText(76, yy + 5, std::to_string((int)std::lround(iasKt) + dv), 14, C4(230, 233, 236), false, 2);
    }
    c.fillRect(8, 240, 94, 272, C4(238, 240, 242));
    c.drawText(51, 264, std::to_string((int)std::lround(iasKt)), 24, C4(8, 10, 12), true, 1);
    // altitude tape (right)
    c.fillRect(420, 148, 498, 364, C4(10, 13, 17));
    c.rectOutline(420, 148, 498, 364, C4(120, 130, 140), 1);
    double altRound100 = std::round(altFt / 100.0) * 100.0;
    for (int da = -400; da <= 400; da += 100) {
        int yy = 256 - (int)std::lround(da * 0.22);
        if (yy < 152 || yy > 360) continue;
        c.drawLine(420, yy, 432, yy, C4(230, 233, 236), 2);
        if (da % 200 == 0) {
            int v = (int)(altRound100 + da);
            std::string s = v >= 1000 ? std::to_string(v / 100) : std::to_string(v);
            c.drawText(436, yy + 5, s, 14, C4(230, 233, 236), false, 0);
        }
    }
    if (sys.ap.master) {
        int yy = 256 - (int)std::lround((sys.ap.altSelFt - altFt) * 0.22);
        if (yy >= 150 && yy <= 362) c.fillRect(414, yy - 4, 422, yy + 5, C4(230, 60, 200));
    }
    c.fillRect(418, 240, 504, 272, C4(238, 240, 242));
    int altInt = (int)std::lround(altFt);
    std::string altS = altInt < 0 ? "-" + std::to_string(-altInt) : std::to_string(altInt);
    c.drawText(461, 264, altS, 24, C4(8, 10, 12), true, 1);
    // vertical speed
    {
        int vs = (int)std::lround(tm.vspeedMs * 196.85 / 10.0) * 10;
        std::string s = "VS " + std::string(vs >= 0 ? "+" : "") + std::to_string(vs);
        c.drawText(500, 452, s, 17, C4(150, 240, 190), true, 2);
    }
    // mode annunciations (top)
    int mx = 104;
    auto modeBox = [&](const char* t, bool on) {
        if (!on) return;
        int wdt = (int)c.textWidth(t, 16, true) + 14;
        c.fillRect(mx, 12, mx + wdt, 38, C4(20, 24, 28));
        c.rectOutline(mx, 12, mx + wdt, 38, C4(230, 60, 200), 2);
        c.drawText(mx + wdt / 2, 32, t, 16, C4(230, 60, 200), true, 1);
        mx += wdt + 8;
    };
    modeBox("AP1", sys.ap.master);
    modeBox("ATH1", sys.athActive);
    modeBox("APP", sys.ap.appMode);
    modeBox("GS", sys.ap.gsCaptured);
    modeBox("LOC", sys.ap.locCaptured);
    if (sys.stallWarning) c.drawText(256, 92, "STALL", 34, C4(255, 70, 60), true, 1);
    if (tm.crashed) c.drawText(256, 300, "AIRCRAFT CRASHED", 26, C4(255, 90, 70), true, 1);
}

void paintND(Canvas& c, const Telemetry& tm, const A320Systems& sys, const World& world,
             const Vec3& pos, const WeatherState& wx) {
    c.clear(C4(7, 10, 13));
    const int cx = 256, cy = 256;
    const double rangeM = 74080.0;  // 40 nm
    const double pxPerM = 205.0 / rangeM;
    // range rings
    for (int r : {68, 137, 205}) c.drawCircle(cx, cy, r, C4(44, 58, 68), false, 1);
    // heading ticks + labels
    for (int b = 0; b < 360; b += 10) {
        double a = (b - tm.headingDeg) * kDeg2Rad;
        int r0 = (b % 90 == 0) ? 178 : 190;
        int x0 = cx + (int)std::lround(std::sin(a) * r0), y0 = cy - (int)std::lround(std::cos(a) * r0);
        int x1 = cx + (int)std::lround(std::sin(a) * 205), y1 = cy - (int)std::lround(std::cos(a) * 205);
        c.drawLine(x0, y0, x1, y1, C4(210, 216, 222), 2);
    }
    const char* card[4] = {"N", "E", "S", "W"};
    for (int i = 0; i < 4; i++) {
        double a = (i * 90 - tm.headingDeg) * kDeg2Rad;
        int x = cx + (int)std::lround(std::sin(a) * 162), y = cy - (int)std::lround(std::cos(a) * 162);
        c.drawText(x, y + 6, card[i], 18, C4(235, 240, 245), true, 1);
    }
    // FMS route (magenta) when programmed, else nearest-airport bearing line
    auto projWpt = [&](const Vec3& wp, int& px, int& py) {
        Vec3 rel = wp - pos;
        double distM = std::hypot(rel.x, rel.z);
        double brg = std::atan2(rel.x, -rel.z) * kRad2Deg;
        double th = (brg - tm.headingDeg) * kDeg2Rad;
        double len = std::min(distM * pxPerM, 205.0);
        px = cx + (int)std::lround(std::sin(th) * len);
        py = cy - (int)std::lround(std::cos(th) * len);
    };
    if (!sys.fms.route.empty()) {
        int prevx = cx, prevy = cy;
        for (size_t i = 0; i < sys.fms.route.size(); i++) {
            const World::WaypointDef* w = world.findWaypoint(sys.fms.route[i]);
            if (!w) continue;
            int x, y;
            projWpt(w->pos, x, y);
            bool active = (int)i == sys.fms.activeWpt;
            uint32_t col = active ? C4(250, 90, 220) : C4(150, 60, 150);
            c.drawLine(prevx, prevy, x, y, col, 2);
            c.drawLine(x, y - 7, x + 7, y, col, 2);
            c.drawLine(x + 7, y, x, y + 7, col, 2);
            c.drawLine(x, y + 7, x - 7, y, col, 2);
            c.drawLine(x - 7, y, x, y - 7, col, 2);
            if (active) {
                double dnm = std::hypot(w->pos.x - pos.x, w->pos.z - pos.z) / 1852.0;
                char buf[48];
                std::snprintf(buf, sizeof(buf), "%s %d", sys.fms.route[i].c_str(), (int)std::lround(dnm));
                c.drawText(x, y - 14, buf, 15, col, true, 1);
            }
            prevx = x;
            prevy = y;
        }
    } else {
    // nearest airport route line
    const AirportDef* dest = nullptr;
    double bestD = 1e18;
    for (const auto& ap : world.airports()) {
        double d = (ap.center - pos).lengthSq();
        if (d < bestD) { bestD = d; dest = &ap; }
    }
    if (dest) {
        Vec3 rel = dest->center - pos;
        double distM = std::hypot(rel.x, rel.z);
        double brg = std::atan2(rel.x, -rel.z) * kRad2Deg;
        double th = (brg - tm.headingDeg) * kDeg2Rad;
        double len = std::min(distM * pxPerM, 205.0);
        int ex = cx + (int)std::lround(std::sin(th) * len), ey = cy - (int)std::lround(std::cos(th) * len);
        c.drawLine(cx, cy, ex, ey, C4(230, 60, 200), 2);
        // diamond at destination
        c.drawLine(ex, ey - 8, ex + 8, ey, C4(230, 60, 200), 2);
        c.drawLine(ex + 8, ey, ex, ey + 8, C4(230, 60, 200), 2);
        c.drawLine(ex, ey + 8, ex - 8, ey, C4(230, 60, 200), 2);
        c.drawLine(ex - 8, ey, ex, ey - 8, C4(230, 60, 200), 2);
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%s %dNM", dest->icao.c_str(), (int)std::lround(distM / 1852.0));
        c.drawText(ex, ey - 16, buf, 16, C4(230, 60, 200), true, 1);
        if (sys.ap.appMode) {
            double along = 0, cross = 0;
            dest->toRunwayFrame(pos, along, cross);
            double locDev = std::max(-1.0, std::min(1.0, cross / 320.0));
            double distToThr = -along;  // approach to threshold1
            double idealH = std::tan(3.0 * kDeg2Rad) * std::max(0.0, distToThr);
            double hAbove = pos.y - dest->elevationM;
            double gsDev = std::max(-1.0, std::min(1.0, (hAbove - idealH) / 180.0));
            int sx = 452, sy = 256;
            c.drawCircle(sx, sy, 44, C4(90, 100, 110), false, 1);
            int dxp = sx + (int)std::lround(locDev * 36);
            int dyp = sy - (int)std::lround(gsDev * 36);
            c.drawLine(dxp - 7, dyp, dxp + 7, dyp, C4(120, 230, 255), 3);
            c.drawLine(dxp, dyp - 7, dxp, dyp + 7, C4(120, 230, 255), 3);
        }
    }
    }
    // aircraft symbol
    c.fillRect(cx - 3, cy - 12, cx + 4, cy + 2, C4(250, 215, 30));
    c.drawLine(cx - 16, cy + 6, cx - 3, cy + 2, C4(250, 215, 30), 2);
    c.drawLine(cx + 16, cy + 6, cx + 3, cy + 2, C4(250, 215, 30), 2);
    // wind + groundspeed
    {
        double wbrg = std::atan2(wx.windMps.x, -wx.windMps.z) * kRad2Deg;
        if (wbrg < 0) wbrg += 360;
        int wspd = (int)std::lround(std::hypot(wx.windMps.x, wx.windMps.z) * 1.943844);
        char buf[64];
        std::snprintf(buf, sizeof(buf), "WIND %03d/%d", (int)std::lround(wbrg), wspd);
        c.drawText(16, 496, buf, 16, C4(150, 200, 240), false, 0);
        std::snprintf(buf, sizeof(buf), "GS %d", (int)std::lround(tm.groundSpeedMs * 1.943844));
        c.drawText(496, 496, buf, 16, C4(235, 240, 245), true, 2);
    }
}

uint32_t ecamLineColor(const std::string& s) {
    if (s.find("FAIL") != std::string::npos) return C4(255, 90, 80);
    if (s.find("WARN") != std::string::npos || s.find("STALL") != std::string::npos) return C4(255, 176, 0);
    return C4(120, 220, 255);
}

void paintECAMU(Canvas& c, const A320Systems& sys) {
    c.clear(C4(9, 13, 24));
    c.drawText(18, 30, "ENG", 22, C4(120, 220, 255), true, 0);
    if (sys.masterWarning) {
        c.fillRect(150, 8, 362, 40, C4(190, 30, 22));
        c.drawText(256, 32, "MASTER WARNING", 18, C4(255, 255, 255), true, 1);
    }
    for (int i = 0; i < 2; i++) {
        const EngineState& e = sys.engines[i];
        int gx = 92 + i * 188, gy = 128;
        gaugeTicks(c, gx, gy, 64, 11, C4(200, 208, 216));
        gaugeNeedle(c, gx, gy, 54, e.n1 / 110.0, C4(235, 240, 245));
        c.drawCircle(gx, gy, 5, C4(235, 240, 245), true);
        char buf[64];
        std::snprintf(buf, sizeof(buf), "N1 %.1f", e.n1);
        c.drawText(gx, gy + 92, buf, 21, C4(235, 240, 245), true, 1);
        std::snprintf(buf, sizeof(buf), "EGT %.0f", e.egt);
        c.drawText(gx, gy + 118, buf, 16, e.egt > 850 ? C4(255, 90, 80) : C4(150, 240, 190), false, 1);
        gaugeTicks(c, gx, gy + 138, 34, 10, C4(150, 158, 168));
        gaugeNeedle(c, gx, gy + 138, 26, e.egt / 1000.0, C4(150, 240, 190), 2);
        std::snprintf(buf, sizeof(buf), "FF %.0f", e.fuelFlow * 3600.0);
        c.drawText(gx, gy + 196, buf, 15, C4(120, 220, 255), false, 1);
        const char* lbl = (i == 0 ? "ENG 1" : "ENG 2");
        c.drawText(gx, 52, lbl, 17, C4(150, 200, 240), true, 1);
        if (e.mode == EngineState::Mode::Failed) c.drawText(gx, gy + 222, "FAILED", 18, C4(255, 90, 80), true, 1);
        else if (e.mode == EngineState::Mode::Starting) c.drawText(gx, gy + 222, "STARTING", 15, C4(255, 176, 0), true, 1);
        else if (e.mode == EngineState::Mode::Off) c.drawText(gx, gy + 222, "OFF", 15, C4(140, 150, 160), true, 1);
    }
    // memo / warning lines
    int yy = 322;
    for (size_t i = 0; i < sys.ecam.size() && yy < 374; i++, yy += 17)
        c.drawText(18, yy, sys.ecam[i], 15, ecamLineColor(sys.ecam[i]), false, 0);
    char buf[64];
    std::snprintf(buf, sizeof(buf), "FOB %.0f KG", sys.fuelKg);
    c.drawText(494, 374, buf, 16, C4(120, 220, 255), true, 2);
    if (sys.apuRunning || sys.apuN > 1.0) {
        std::snprintf(buf, sizeof(buf), "APU N %.1f", sys.apuN);
        c.drawText(494, 62, buf, 15, C4(150, 240, 190), false, 2);
    }
}

void paintECAML(Canvas& c, const A320Systems& sys) {
    c.clear(C4(9, 13, 24));
    int page = sys.ecamLowerPage;                       // 0 FUEL 1 ELEC 2 HYD 3 GEAR
    if (sys.gearPos > 0.02 && sys.gearPos < 0.98) page = 3;  // auto GEAR page in transit
    char buf[96];
    auto title = [&](const char* t) { c.drawText(18, 30, t, 22, C4(120, 220, 255), true, 0); };
    auto row = [&](int y, const char* label, const char* val, uint32_t col) {
        c.drawText(18, y, label, 17, C4(200, 208, 216), true, 0);
        c.drawText(494, y, val, 17, col, true, 2);
    };
    const uint32_t GREEN = C4(90, 230, 130), AMBER = C4(255, 176, 0), GREY = C4(140, 150, 160);
    if (page == 1) {
        // ---- ELEC page: live bus telemetry from the systems model
        title("ELEC");
        double batV = (sys.bat1 || sys.bat2) ? (sys.acVolts > 0 ? 28.0 : 24.0) : 0.0;
        std::snprintf(buf, sizeof(buf), "%s %s", sys.bat1 ? "ON" : "OFF", sys.bat1 ? "24V" : "--");
        row(76, "BAT 1", buf, sys.bat1 ? GREEN : GREY);
        std::snprintf(buf, sizeof(buf), "%s %s", sys.bat2 ? "ON" : "OFF", sys.bat2 ? "24V" : "--");
        row(102, "BAT 2", buf, sys.bat2 ? GREEN : GREY);
        row(128, "EXT PWR", sys.extPower ? "ON 115V" : "OFF", sys.extPower ? GREEN : GREY);
        row(154, "APU GEN", sys.apuGenOn ? "ON 115V" : "OFF", sys.apuGenOn ? GREEN : GREY);
        row(180, "GEN 1", sys.gen1On ? "ON" : "OFF", sys.gen1On ? GREEN : GREY);
        row(206, "GEN 2", sys.gen2On ? "ON" : "OFF", sys.gen2On ? GREEN : GREY);
        std::snprintf(buf, sizeof(buf), "%.0f V DC", sys.dcVolts);
        row(252, "DC BUS", buf, sys.dcVolts > 1 ? GREEN : C4(255, 90, 80));
        std::snprintf(buf, sizeof(buf), "%.0f V AC", sys.acVolts);
        row(278, "AC BUS", buf, sys.acVolts > 1 ? GREEN : C4(255, 90, 80));
        if (batV > 0 && sys.acVolts == 0) row(304, "BAT DISCHG", "BAT ONLY", AMBER);
        c.drawText(18, 356, "TAP ECAM TO CHANGE PAGE", 13, GREY, false, 0);
        return;
    }
    if (page == 2) {
        // ---- HYD page: pressures + pump status
        title("HYD");
        struct HydRow { const char* nm; double v; bool pump; const char* pumpLabel; };
        HydRow rows[3] = {
            {"GREEN", sys.hydGreen, sys.pumpGreenEng, "ENG1 PUMP"},
            {"BLUE", sys.hydBlue, sys.pumpBlueElec, "ELEC PUMP"},
            {"YELLOW", sys.hydYellow, sys.pumpYellowElec, "ELEC PUMP"}};
        int hy = 66;
        for (auto& h : rows) {
            c.drawText(18, hy + 6, h.nm, 17, C4(200, 208, 216), true, 0);
            c.rectOutline(110, hy - 14, 370, hy + 4, C4(120, 140, 160), 1);
            uint32_t col = h.v > 0.6 ? GREEN : (h.v > 0.25 ? AMBER : C4(255, 90, 80));
            if (h.v > 0.01) c.fillRect(111, hy - 13, 111 + (int)std::lround(h.v * 258.0), hy + 3, col);
            std::snprintf(buf, sizeof(buf), "%.0f PSI", h.v * 3000.0);
            c.drawText(494, hy + 6, buf, 16, col, true, 2);
            std::snprintf(buf, sizeof(buf), "%s %s", h.pumpLabel, h.pump ? "ON" : "OFF");
            c.drawText(110, hy + 24, buf, 13, h.pump ? GREEN : GREY, false, 0);
            hy += 58;
        }
        if (sys.hydBlueFailed) c.drawText(18, hy + 8, "BLUE SYSTEM FAILED", 16, C4(255, 90, 80), true, 0);
        c.drawText(18, 356, "TAP ECAM TO CHANGE PAGE", 13, GREY, false, 0);
        return;
    }
    if (page == 3) {
        // ---- GEAR/FLAP page
        title("GEAR");
        struct GearRow { const char* nm; };
        const char* gnm[3] = {"NOSE", "MAIN L", "MAIN R"};
        int hy = 70;
        for (int i = 0; i < 3; i++) {
            c.drawText(18, hy + 5, gnm[i], 16, C4(200, 208, 216), true, 0);
            c.rectOutline(110, hy - 12, 350, hy + 6, C4(120, 140, 160), 1);
            const char* st = sys.gearPos > 0.98 ? "DN" : (sys.gearPos < 0.02 ? "UP" : "TRANSIT");
            uint32_t col = sys.gearPos > 0.98 ? GREEN : (sys.gearPos < 0.02 ? C4(150, 200, 240) : AMBER);
            if (sys.gearPos > 0.01)
                c.fillRect(111, hy - 11, 111 + (int)std::lround(sys.gearPos * 238.0), hy + 5, col);
            c.drawText(494, hy + 5, st, 15, col, true, 2);
            hy += 34;
        }
        std::snprintf(buf, sizeof(buf), "CONF %d  %.0f DEG", sys.flapConfigActual(), sys.flapAngleDeg);
        row(196, "FLAPS", buf, C4(150, 240, 190));
        std::snprintf(buf, sizeof(buf), "%.0f %%", sys.speedbrakeActual * 100);
        row(226, "SPD BRK", buf, sys.speedbrakeActual > 0.02 ? AMBER : C4(150, 240, 190));
        row(256, "AUTOBRK", sys.autobrakeArmed ? "ARMED" : "OFF", sys.autobrakeArmed ? GREEN : GREY);
        row(286, "PARK BRK", sys.parkingBrake ? "ON" : "OFF", sys.parkingBrake ? AMBER : GREEN);
        std::snprintf(buf, sizeof(buf), "GW %.0f KG", sys.fms.zfwKg + sys.fuelKg);
        row(316, "WEIGHT", buf, C4(235, 240, 245));
        c.drawText(18, 356, "TAP ECAM TO CHANGE PAGE", 13, GREY, false, 0);
        return;
    }
    // ---- FUEL page (default): real tank split from the systems model
    title("FUEL");
    double tL, tC, tR;
    sys.fuelTanks(tL, tC, tR);
    struct Tank { int x; double kg; double cap; const char* nm; };
    Tank tanks[3] = {{36, tL, A320Systems::kWingTankCapKg, "L"},
                     {191, tC, A320Systems::kCtrTankCapKg, "CTR"},
                     {346, tR, A320Systems::kWingTankCapKg, "R"}};
    for (auto& t : tanks) {
        double f = t.cap > 0 ? t.kg / t.cap : 0.0;
        c.rectOutline(t.x, 84, t.x + 130, 146, C4(150, 200, 240), 2);
        int fh = (int)std::lround(std::max(0.0, std::min(1.0, f)) * 56.0);
        if (fh > 0) c.fillRect(t.x + 3, 146 - fh, t.x + 127, 143, C4(50, 140, 200));
        std::snprintf(buf, sizeof(buf), "%s %.0f", t.nm, t.kg);
        c.drawText(t.x + 65, 168, buf, 15, C4(150, 200, 240), false, 1);
    }
    c.drawLine(101, 146, 120, 196, C4(120, 160, 200), 2);
    c.drawLine(411, 146, 392, 196, C4(120, 160, 200), 2);
    c.drawLine(256, 146, 256, 180, C4(120, 160, 200), 2);
    c.rectOutline(70, 196, 170, 230, C4(150, 200, 240), 2);
    c.rectOutline(342, 196, 442, 230, C4(150, 200, 240), 2);
    c.drawText(120, 218, "ENG 1", 16, C4(150, 200, 240), true, 1);
    c.drawText(392, 218, "ENG 2", 16, C4(150, 200, 240), true, 1);
    std::snprintf(buf, sizeof(buf), "FOB %.0f KG", sys.fuelKg);
    c.drawText(494, 322, buf, 15, C4(120, 220, 255), false, 2);
    int yy = 58;
    for (size_t i = 0; i < sys.ecam.size() && yy < 84; i++, yy += 16)
        c.drawText(494, yy, sys.ecam[i], 13, ecamLineColor(sys.ecam[i]), false, 2);
}

void paintMcdu(Canvas& c, const Telemetry& tm, const A320Systems& sys) {
    c.clear(C4(5, 15, 9));
    c.fillRect(6, 6, c.w - 12, c.h - 12, C4(9, 26, 15));
    c.rectOutline(6, 6, c.w - 7, c.h - 7, C4(70, 110, 80), 2);
    const char* titles[5] = {"IDENT", "INIT", "F-PLN", "PERF", "NAV"};
    int pg = std::max(0, std::min(4, (int)sys.fms.page));
    c.drawText(18, 36, titles[pg], 24, C4(120, 255, 170), true, 0);
    c.drawText(c.w - 18, 36, "MCDU", 15, C4(120, 200, 150), true, 2);
    c.drawLine(12, 46, c.w - 12, 46, C4(70, 110, 80), 1);
    auto rows = sys.mcduLines(tm);
    int y = 78;
    for (auto& r : rows) {
        if (y > c.h - 92) break;
        c.drawText(18, y, r.first, 18, C4(235, 240, 245), true, 0);
        if (!r.second.empty()) c.drawText(c.w - 18, y, r.second, 18, C4(120, 255, 170), true, 2);
        y += 30;
    }
    int sy = c.h - 60;
    c.rectOutline(12, sy - 28, c.w - 12, sy + 10, C4(70, 110, 80), 2);
    std::string scr = sys.fms.scratch.empty() ? std::string(" ") : sys.fms.scratch;
    uint32_t scol = sys.fms.scratchError ? C4(255, 90, 80) : C4(255, 230, 150);
    c.drawText(20, sy - 6, scr, 22, scol, true, 0);
    c.drawText(20, sy + 32, "INIT  F-PLN  PERF  NAV   IDENT   EXEC DEL", 13, C4(140, 180, 150), false, 0);
}

void paintOverhead(Canvas& c, const A320Systems& sys, const SurfaceCmd& sf) {
    c.clear(C4(22, 24, 28));
    c.fillRect(20, 20, 1004, 492, C4(50, 53, 58));
    c.rectOutline(20, 20, 1004, 492, C4(96, 101, 108), 2);
    c.drawText(36, 48, "OVERHEAD PANEL", 16, C4(170, 176, 184), true, 0);
    auto sw = [&](int x, int y, const char* label, bool on, uint32_t onCol = 0) {
        if (onCol == 0) onCol = C4(90, 230, 120);
        c.drawCircle(x, y, 19, C4(160, 166, 173), false, 2);
        c.drawCircle(x, y, 19, C4(60, 64, 70), false, 1);
        c.fillRect(x - 3, y - 11, x + 4, y + 12, C4(30, 32, 36));
        if (on) c.fillRect(x - 3, y - 11, x + 4, y - 2, onCol);
        c.drawText(x, y - 26, label, 13, C4(200, 205, 211), true, 1);
    };
    auto engKnob = [&](int x, int y, const char* label, const EngineState& e) {
        uint32_t col = C4(120, 124, 130);
        if (e.mode == EngineState::Mode::Running) col = C4(90, 230, 120);
        else if (e.mode == EngineState::Mode::Starting) col = C4(255, 176, 0);
        else if (e.mode == EngineState::Mode::Failed) col = C4(255, 90, 80);
        c.drawCircle(x, y, 24, C4(160, 166, 173), false, 2);
        c.fillRect(x - 4, y - 16, x + 5, y + 4, col);
        c.drawText(x, y - 32, label, 13, C4(200, 205, 211), true, 1);
    };
    sw(110, 130, "BAT 1", sys.bat1);
    sw(210, 130, "BAT 2", sys.bat2);
    sw(330, 130, "EXT PWR", sys.extPower);
    sw(460, 130, "APU GEN", sys.apuRunning);
    sw(590, 130, "APU BLEED", sys.apuRunning && sys.apuN > 60.0);
    engKnob(780, 130, "ENG 1 START", sys.engines[0]);
    engKnob(910, 130, "ENG 2 START", sys.engines[1]);
    sw(110, 270, "NAV", true, C4(240, 240, 245));
    sw(210, 270, "LOGO", true, C4(240, 240, 245));
    sw(330, 270, "BEACON", true, C4(255, 90, 80));
    sw(460, 270, "STROBE", true, C4(240, 240, 245));
    bool ldg = sf.gearDown && sf.gearTransit > 0.9;
    sw(590, 270, "LAND", ldg, C4(255, 230, 150));
    sw(780, 270, "WING", false);
    sw(910, 270, "TAXI", false);
    // fuel pumps row
    auto pump = [&](int x, const char* label, bool on) {
        c.drawCircle(x, 400, 16, C4(160, 166, 173), false, 2);
        if (on) c.fillRect(x - 3, 386, x + 4, 408, C4(90, 230, 120));
        c.drawText(x, 376, label, 12, C4(200, 205, 211), true, 1);
    };
    pump(150, "L PUMP", sys.engines[0].running());
    pump(300, "CTR L", sys.fuelKg > 2000);
    pump(450, "CTR R", sys.fuelKg > 2000);
    pump(600, "R PUMP", sys.engines[1].running());
    pump(760, "APU PUMP", sys.apuRunning);
    c.drawText(36, 480, "ENGINES / FUEL / LIGHTS", 12, C4(150, 156, 164), false, 0);
}

}  // namespace

void Renderer::updateCockpitDisplays(const SceneView& v) {
    if (!v.aircraft) return;
    // Cockpit displays are invisible from exterior cameras: skip the CPU
    // canvas repaints + texture uploads entirely (major mobile saving).
    if (!v.cockpitView) return;
    AircraftParts& P = acParts_;
    double now = lastRenderTime_;
    if (P.lastDisplayUpdate > 0 && now - P.lastDisplayUpdate < 0.09) return;
    P.lastDisplayUpdate = now;
    const FlightModel& fm = v.aircraft->model();
    const Telemetry& tm = fm.tm;
    const A320Systems& sys = v.aircraft->systems();
    double altFt = fm.state.pos.y * 3.28084;
    paintPFD(P.pfdTex, tm, sys, altFt);
    P.pfdTex.uploadTex();
    if (v.world && v.weather) paintND(P.ndTex, tm, sys, *v.world, fm.state.pos, *v.weather);
    P.ndTex.uploadTex();
    // ECAM pages change slowly: repaint only when a quantized signature of
    // the underlying state changes (plus a periodic refresh for blinkers).
    auto mixSig = [](uint64_t& h, uint64_t v) { h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2); };
    uint64_t sig = 1469598103934665603ULL;
    auto qi = [&](double v) { return (uint64_t)std::llround(v); };
    mixSig(sig, qi(sys.engines[0].n1 * 2));
    mixSig(sig, qi(sys.engines[1].n1 * 2));
    mixSig(sig, qi(sys.engines[0].egt / 10));
    mixSig(sig, qi(sys.engines[1].egt / 10));
    mixSig(sig, qi(sys.apuN * 2));
    mixSig(sig, qi(sys.fuelKg / 25));
    mixSig(sig, qi(sys.hydGreen * 20));
    mixSig(sig, qi(sys.hydYellow * 20));
    mixSig(sig, qi(sys.hydBlue * 20));
    mixSig(sig, qi(sys.gearPos * 20));
    mixSig(sig, qi(sys.flapAngleDeg * 2));
    mixSig(sig, qi(sys.speedbrakeActual * 20));
    mixSig(sig, (uint64_t)((sys.bat1 ? 1 : 0) | (sys.bat2 ? 2 : 0) | (sys.extPower ? 4 : 0) |
                            (sys.apuRunning ? 8 : 0) | (sys.parkingBrake ? 16 : 0) |
                            (sys.gearLeverDown ? 32 : 0)));
    mixSig(sig, (uint64_t)sys.ecam.size());
    mixSig(sig, qi((sys.thrustN[0] + sys.thrustN[1]) / 5000));
    mixSig(sig, qi(sys.ecamLowerPage));
    if (sys.masterWarning) mixSig(sig, (uint64_t)((int)(now * 2) & 1));
    static thread_local uint64_t lastSig = 0;
    static thread_local double lastEcamPaint = -1.0;
    bool ecamDirty = (sig != lastSig) || lastEcamPaint < 0 || (now - lastEcamPaint > 1.0);
    if (ecamDirty) {
        lastSig = sig;
        lastEcamPaint = now;
        paintECAMU(P.ecamUTex, sys);
        P.ecamUTex.uploadTex();
        paintECAML(P.ecamLTex, sys);
        P.ecamLTex.uploadTex();
    }
    if (P.lastMcduUpdate < 0 || now - P.lastMcduUpdate > 0.25) {
        P.lastMcduUpdate = now;
        paintMcdu(P.mcduTex, tm, sys);
        P.mcduTex.uploadTex();
    }
    static thread_local double lastOh = -1.0;
    if (lastOh < 0 || now - lastOh > 0.5) {
        lastOh = now;
        paintOverhead(P.overheadTex, sys, sys.surfaces);
        P.overheadTex.uploadTex();
    }
}

}  // namespace arifs
