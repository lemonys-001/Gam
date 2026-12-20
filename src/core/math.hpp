// ariFS core math library (header-only, double precision for simulation).
// Frame conventions used throughout ariFS:
//   World: +X East, +Y Up, +Z South      (right-handed)
//   Body : +X forward (nose), +Y right (starboard), +Z down   (right-handed)
// Heading 0 deg = North (-Z world), 90 deg = East (+X world), clockwise from above.
#pragma once
#include <cmath>
#include <algorithm>

namespace arifs {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;
constexpr double kG = 9.80665;
constexpr double kRhoSL = 1.225;
constexpr double kFtToM = 0.3048;
constexpr double kKtToMs = 0.514444;
constexpr double kMsToKt = 1.0 / kKtToMs;

inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline double lerp(double a, double b, double t) { return a + (b - a) * t; }
inline double smoothstep(double a, double b, double x) {
    double t = clampd((x - a) / (b - a), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}
inline double wrapDeg360(double d) {
    d = std::fmod(d, 360.0);
    if (d < 0) d += 360.0;
    return d;
}
inline double wrapDeg180(double d) {
    d = std::fmod(d + 180.0, 360.0);
    if (d < 0) d += 360.0;
    return d - 180.0;
}
inline double densityAtAlt(double altM) {
    // ISA troposphere density, alt in meters.
    double t = std::max(0.0, 1.0 - 2.25577e-5 * altM);
    return kRhoSL * std::pow(t, 4.25588);
}
inline double speedOfSound(double altM) {
    double t = std::max(216.65, 288.15 - 0.0065 * altM);
    return 20.047 * std::sqrt(t);
}

struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    double length() const { return std::sqrt(dot(*this)); }
    double lengthSq() const { return dot(*this); }
    Vec3 normalized() const {
        double l = length();
        return l > 1e-12 ? (*this) / l : Vec3{0, 0, 0};
    }
    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};
inline Vec3 operator*(double s, const Vec3& v) { return v * s; }

struct Quat {
    double w = 1, x = 0, y = 0, z = 0;
    Quat() = default;
    Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}
    static Quat fromAxisAngle(const Vec3& axis, double ang) {
        double h = ang * 0.5, s = std::sin(h);
        Vec3 a = axis.normalized();
        return {std::cos(h), a.x * s, a.y * s, a.z * s};
    }
    Quat operator*(const Quat& o) const {
        return {w * o.w - x * o.x - y * o.y - z * o.z,
                w * o.x + x * o.w + y * o.z - z * o.y,
                w * o.y - x * o.z + y * o.w + z * o.x,
                w * o.z + x * o.y - y * o.x + z * o.w};
    }
    Quat conjugate() const { return {w, -x, -y, -z}; }
    double length() const { return std::sqrt(w * w + x * x + y * y + z * z); }
    Quat normalized() const {
        double l = length();
        if (l < 1e-12) return {1, 0, 0, 0};
        return {w / l, x / l, y / l, z / l};
    }
    // Spherical interpolation (for render interpolation between physics steps).
    static Quat slerp(const Quat& a, const Quat& b, double t) {
        Quat bb = b;
        double d = a.w * bb.w + a.x * bb.x + a.y * bb.y + a.z * bb.z;
        if (d < 0.0) { bb = {-bb.w, -bb.x, -bb.y, -bb.z}; d = -d; }
        if (d > 0.9995) {
            Quat r{a.w + t * (bb.w - a.w), a.x + t * (bb.x - a.x),
                   a.y + t * (bb.y - a.y), a.z + t * (bb.z - a.z)};
            return r.normalized();
        }
        double th = std::acos(std::min(1.0, d));
        double s = std::sin(th);
        double wa = std::sin((1.0 - t) * th) / s;
        double wb = std::sin(t * th) / s;
        return {wa * a.w + wb * bb.w, wa * a.x + wb * bb.x,
                wa * a.y + wb * bb.y, wa * a.z + wb * bb.z};
    }
    // Rotate vector from body to world.
    Vec3 rotate(const Vec3& v) const {
        Vec3 u{x, y, z};
        Vec3 t = u.cross(v) * 2.0;
        return v + t * w + u.cross(t);
    }
    // Rotate vector from world to body.
    Vec3 rotateInv(const Vec3& v) const { return conjugate().rotate(v); }

    // heading deg (clockwise from North), pitch deg (+nose up), roll deg (+right wing down)
    static Quat fromHeadingPitchRoll(double hdgDeg, double pitchDeg, double rollDeg) {
        // Base attitude: body(x fwd, y right, z down) aligned with world at heading 90 (east).
        Quat qBase = fromAxisAngle({1, 0, 0}, kPi * 0.5);
        Quat qy = fromAxisAngle({0, 1, 0}, (90.0 - hdgDeg) * kDeg2Rad);  // about world up
        Quat qp = fromAxisAngle({0, 1, 0}, pitchDeg * kDeg2Rad);         // about body right
        Quat qr = fromAxisAngle({1, 0, 0}, rollDeg * kDeg2Rad);          // about body fwd
        return (qy * qp * qr * qBase).normalized();
    }
    Vec3 forward() const { return rotate({1, 0, 0}); }
    Vec3 right() const { return rotate({0, 1, 0}); }
    Vec3 down() const { return rotate({0, 0, 1}); }
    double pitchDeg() const {
        Vec3 f = forward();
        return std::asin(clampd(f.y, -1.0, 1.0)) * kRad2Deg;
    }
    double headingDeg() const {
        Vec3 f = forward();
        return wrapDeg360(std::atan2(f.x, -f.z) * kRad2Deg);
    }
    double rollDeg() const {
        Vec3 r = right();
        Vec3 u = rotate({0, 0, -1});  // body up (-z body) in world
        return std::atan2(-r.y, u.y) * kRad2Deg;
    }
    // Integrate dq/dt = 0.5 * q (x) omega_body
    Quat integrated(const Vec3& omegaBody, double dt) const {
        Quat wq{0, omegaBody.x, omegaBody.y, omegaBody.z};
        Quat dq = (*this) * wq;
        Quat out{w + 0.5 * dq.w * dt, x + 0.5 * dq.x * dt, y + 0.5 * dq.y * dt, z + 0.5 * dq.z * dt};
        return out.normalized();
    }
};

// Column-major 4x4 float matrix for rendering.
struct Mat4 {
    float m[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    static Mat4 identity() { return Mat4{}; }
    static Mat4 perspective(double fovRad, double aspect, double zn, double zf) {
        Mat4 r{};
        double f = 1.0 / std::tan(fovRad * 0.5);
        r.m[0] = (float)(f / aspect); r.m[5] = (float)f;
        r.m[10] = (float)((zf + zn) / (zn - zf)); r.m[11] = -1.0f;
        r.m[14] = (float)(2.0 * zf * zn / (zn - zf));
        r.m[15] = 0.0f;
        return r;
    }
    static Mat4 ortho(double l, double rr, double b, double t, double zn, double zf) {
        Mat4 r{};
        r.m[0] = (float)(2.0 / (rr - l)); r.m[5] = (float)(2.0 / (t - b));
        r.m[10] = (float)(-2.0 / (zf - zn));
        r.m[12] = (float)(-(rr + l) / (rr - l)); r.m[13] = (float)(-(t + b) / (t - b));
        r.m[14] = (float)(-(zf + zn) / (zf - zn));
        return r;
    }
    // Rotation matrix body->world from quaternion.
    static Mat4 fromQuat(const Quat& q) {
        double w = q.w, x = q.x, y = q.y, z = q.z;
        Mat4 r{};
        r.m[0] = (float)(1 - 2 * (y * y + z * z)); r.m[1] = (float)(2 * (x * y + w * z));
        r.m[2] = (float)(2 * (x * z - w * y));     r.m[3] = 0;
        r.m[4] = (float)(2 * (x * y - w * z));     r.m[5] = (float)(1 - 2 * (x * x + z * z));
        r.m[6] = (float)(2 * (y * z + w * x));     r.m[7] = 0;
        r.m[8] = (float)(2 * (x * z + w * y));     r.m[9] = (float)(2 * (y * z - w * x));
        r.m[10] = (float)(1 - 2 * (x * x + y * y)); r.m[11] = 0;
        r.m[12] = 0; r.m[13] = 0; r.m[14] = 0; r.m[15] = 1;
        return r;
    }
    static Mat4 translation(double x, double y, double z) {
        Mat4 r{}; r.m[12] = (float)x; r.m[13] = (float)y; r.m[14] = (float)z; return r;
    }
    static Mat4 scaling(double x, double y, double z) {
        Mat4 r{}; r.m[0] = (float)x; r.m[5] = (float)y; r.m[10] = (float)z; return r;
    }
    static Mat4 axisAngle(const Vec3& axis, double ang) {
        return fromQuat(Quat::fromAxisAngle(axis, ang));
    }
    Mat4 operator*(const Mat4& o) const {
        Mat4 r{};
        for (int c = 0; c < 4; c++)
            for (int row = 0; row < 4; row++) {
                double s = 0;
                for (int k = 0; k < 4; k++) s += m[k * 4 + row] * o.m[c * 4 + k];
                r.m[c * 4 + row] = (float)s;
            }
        return r;
    }
};

inline Mat4 lookAt(const Vec3& eye, const Vec3& target, const Vec3& upHint) {
    Vec3 fwd = (target - eye).normalized();
    Vec3 right = fwd.cross(upHint).normalized();
    if (right.lengthSq() < 1e-8) right = Vec3{1, 0, 0};
    Vec3 up = right.cross(fwd);
    Mat4 r{};
    // view matrix: rows are right, up, -fwd (column-major storage)
    r.m[0] = (float)right.x;  r.m[4] = (float)right.y;  r.m[8]  = (float)right.z;
    r.m[1] = (float)up.x;     r.m[5] = (float)up.y;     r.m[9]  = (float)up.z;
    r.m[2] = (float)-fwd.x;   r.m[6] = (float)-fwd.y;   r.m[10] = (float)-fwd.z;
    r.m[12] = (float)(-right.dot(eye)); r.m[13] = (float)(-up.dot(eye)); r.m[14] = (float)(fwd.dot(eye));
    return r;
}

}  // namespace arifs
