// RenderLab - 基础数学库
// 约定：Mat4 为行主序 (m[row*4 + col])，列向量乘法，与 OpenGL 手册一致。
#pragma once

#include <cmath>
#include <cstdint>
#include <algorithm>

namespace rl {

constexpr float kPi = 3.14159265358979323846f;

inline float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline float saturatef(float v) { return clampf(v, 0.0f, 1.0f); }
inline float smoothstepf(float e0, float e1, float x) {
    float t = clampf((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// ---------------------------------------------------------------- Vec2
struct Vec2 {
    float x = 0.0f, y = 0.0f;
    Vec2() = default;
    Vec2(float x_, float y_) : x(x_), y(y_) {}
    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(float s) const { return {x * s, y * s}; }
    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
};

// ---------------------------------------------------------------- Vec3
struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    Vec3() = default;
    Vec3(float v) : x(v), y(v), z(v) {}
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(const Vec3& o) const { return {x * o.x, y * o.y, z * o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    float& operator[](int i) { return (&x)[i]; }
    float operator[](int i) const { return (&x)[i]; }
};

inline Vec3 operator*(float s, const Vec3& v) { return v * s; }

inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(const Vec3& v) { return std::sqrt(dot(v, v)); }
inline Vec3 normalize(const Vec3& v) {
    float l = length(v);
    return l > 1e-8f ? v / l : Vec3(0.0f, 1.0f, 0.0f);
}
inline Vec3 lerp(const Vec3& a, const Vec3& b, float t) { return a + (b - a) * t; }
inline Vec3 reflect(const Vec3& i, const Vec3& n) { return i - n * (2.0f * dot(i, n)); }
inline float maxComp(const Vec3& v) { return std::max(v.x, std::max(v.y, v.z)); }

// 折射：eta = n1/n2，全反射时返回零向量
inline Vec3 refract(const Vec3& i, const Vec3& n, float eta) {
    float cosi = -dot(n, i);
    float k = 1.0f - eta * eta * (1.0f - cosi * cosi);
    if (k < 0.0f) return Vec3(0.0f);
    return i * eta + n * (eta * cosi - std::sqrt(k));
}

// ---------------------------------------------------------------- Vec4
struct Vec4 {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 0.0f;
    Vec4() = default;
    Vec4(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
    Vec4(const Vec3& v, float w_) : x(v.x), y(v.y), z(v.z), w(w_) {}
    Vec3 xyz() const { return {x, y, z}; }
};

// ---------------------------------------------------------------- Mat4
struct Mat4 {
    float m[16];

    Mat4() { for (int i = 0; i < 16; ++i) m[i] = 0.0f; }

    static Mat4 identity() {
        Mat4 r;
        r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
        return r;
    }
    float& at(int r, int c) { return m[r * 4 + c]; }
    float at(int r, int c) const { return m[r * 4 + c]; }
};

inline Mat4 operator*(const Mat4& a, const Mat4& b) {
    Mat4 r;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            float s = 0.0f;
            for (int k = 0; k < 4; ++k) s += a.at(i, k) * b.at(k, j);
            r.at(i, j) = s;
        }
    return r;
}

inline Vec4 operator*(const Mat4& a, const Vec4& v) {
    return {a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z + a.m[3] * v.w,
            a.m[4] * v.x + a.m[5] * v.y + a.m[6] * v.z + a.m[7] * v.w,
            a.m[8] * v.x + a.m[9] * v.y + a.m[10] * v.z + a.m[11] * v.w,
            a.m[12] * v.x + a.m[13] * v.y + a.m[14] * v.z + a.m[15] * v.w};
}

inline Vec3 transformPoint(const Mat4& a, const Vec3& p) {
    Vec4 r = a * Vec4(p, 1.0f);
    float inv = (std::fabs(r.w) > 1e-8f) ? 1.0f / r.w : 1.0f;
    return {r.x * inv, r.y * inv, r.z * inv};
}

inline Mat4 mat4Perspective(float fovyRad, float aspect, float znear, float zfar) {
    Mat4 r;
    float f = 1.0f / std::tan(fovyRad * 0.5f);
    r.at(0, 0) = f / aspect;
    r.at(1, 1) = f;
    r.at(2, 2) = (zfar + znear) / (znear - zfar);
    r.at(2, 3) = 2.0f * zfar * znear / (znear - zfar);
    r.at(3, 2) = -1.0f;
    return r;
}

inline Mat4 mat4LookAt(const Vec3& eye, const Vec3& center, const Vec3& up) {
    Vec3 f = normalize(center - eye);
    Vec3 s = normalize(cross(f, up));
    Vec3 u = cross(s, f);
    Mat4 r = Mat4::identity();
    r.at(0, 0) = s.x; r.at(0, 1) = s.y; r.at(0, 2) = s.z; r.at(0, 3) = -dot(s, eye);
    r.at(1, 0) = u.x; r.at(1, 1) = u.y; r.at(1, 2) = u.z; r.at(1, 3) = -dot(u, eye);
    r.at(2, 0) = -f.x; r.at(2, 1) = -f.y; r.at(2, 2) = -f.z; r.at(2, 3) = dot(f, eye);
    return r;
}

inline Mat4 mat4Ortho(float l, float r_, float b, float t, float n, float f) {
    Mat4 r = Mat4::identity();
    r.at(0, 0) = 2.0f / (r_ - l);
    r.at(1, 1) = 2.0f / (t - b);
    r.at(2, 2) = -2.0f / (f - n);
    r.at(0, 3) = -(r_ + l) / (r_ - l);
    r.at(1, 3) = -(t + b) / (t - b);
    r.at(2, 3) = -(f + n) / (f - n);
    return r;
}

inline Mat4 mat4Translate(const Vec3& t) {
    Mat4 r = Mat4::identity();
    r.at(0, 3) = t.x; r.at(1, 3) = t.y; r.at(2, 3) = t.z;
    return r;
}

inline Mat4 mat4RotateY(float a) {
    Mat4 r = Mat4::identity();
    float c = std::cos(a), s = std::sin(a);
    r.at(0, 0) = c; r.at(0, 2) = s;
    r.at(2, 0) = -s; r.at(2, 2) = c;
    return r;
}

// ---------------------------------------------------------------- 噪声
inline float hash11(float p) {
    p = std::fmod(p * 0.1031f, 1.0f);
    p *= p + 33.33f;
    p *= p + p;
    return p - std::floor(p);
}

inline float hash21(float x, float y) {
    float p = x * 127.1f + y * 311.7f;
    float s = std::sin(p) * 43758.5453123f;
    return s - std::floor(s);
}

// 2D 值噪声，返回 [0,1]
inline float valueNoise2(float x, float y) {
    float ix = std::floor(x), iy = std::floor(y);
    float fx = x - ix, fy = y - iy;
    float ux = fx * fx * (3.0f - 2.0f * fx);
    float uy = fy * fy * (3.0f - 2.0f * fy);
    float a = hash21(ix, iy);
    float b = hash21(ix + 1.0f, iy);
    float c = hash21(ix, iy + 1.0f);
    float d = hash21(ix + 1.0f, iy + 1.0f);
    return lerpf(lerpf(a, b, ux), lerpf(c, d, ux), uy);
}

// 快速整数哈希噪声（逐像素调用，避免 sin 的开销）
inline float hashFast(int x, int y) {
    uint32_t h = static_cast<uint32_t>(x) * 0x27d4eb2du ^ static_cast<uint32_t>(y) * 0x165667b1u;
    h ^= h >> 15;
    h *= 0x85ebca6bu;
    h ^= h >> 13;
    h *= 0xc2b2ae35u;
    h ^= h >> 16;
    return static_cast<float>(h) * (1.0f / 4294967295.0f);
}

inline float noiseFast(float x, float y) {
    float ix = std::floor(x), iy = std::floor(y);
    float fx = x - ix, fy = y - iy;
    float ux = fx * fx * (3.0f - 2.0f * fx);
    float uy = fy * fy * (3.0f - 2.0f * fy);
    int xi = static_cast<int>(ix), yi = static_cast<int>(iy);
    float a = hashFast(xi, yi);
    float b = hashFast(xi + 1, yi);
    float c = hashFast(xi, yi + 1);
    float d = hashFast(xi + 1, yi + 1);
    return lerpf(lerpf(a, b, ux), lerpf(c, d, ux), uy);
}

inline float fbmFast(float x, float y, int oct = 4) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    for (int i = 0; i < oct; ++i) {
        sum += noiseFast(x, y) * amp;
        norm += amp;
        x = x * 2.03f + 17.3f;
        y = y * 2.01f + 9.1f;
        amp *= 0.5f;
    }
    return sum / std::max(norm, 1e-6f);
}

inline float fbm2(float x, float y, int oct = 4) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    for (int i = 0; i < oct; ++i) {
        sum += valueNoise2(x, y) * amp;
        norm += amp;
        x *= 2.03f; y *= 2.01f;
        amp *= 0.5f;
    }
    return sum / std::max(norm, 1e-6f);
}

// ---------------------------------------------------------------- 射线 / AABB 小工具
struct Ray {
    Vec3 o, d;
};

inline bool rayPlane(const Ray& r, const Vec3& p, const Vec3& n, float& t) {
    float denom = dot(r.d, n);
    if (std::fabs(denom) < 1e-6f) return false;
    t = dot(p - r.o, n) / denom;
    return t > 0.0f;
}

} // namespace rl
