// RenderLab - 轨道相机
#pragma once

#include "core/math.h"

namespace rl {

struct OrbitCamera {
    Vec3 target{0.0f, 0.0f, 0.0f};
    float yaw = 0.6f;    // 弧度
    float pitch = 0.32f; // 弧度
    float dist = 4.5f;
    float fovDeg = 42.0f;
    float znear = 0.05f;
    float zfar = 120.0f;

    Vec3 eye() const {
        float cp = std::cos(pitch), sp = std::sin(pitch);
        return target + Vec3(dist * cp * std::sin(yaw), dist * sp, dist * cp * std::cos(yaw));
    }

    Mat4 view() const { return mat4LookAt(eye(), target, Vec3(0.0f, 1.0f, 0.0f)); }
    Mat4 proj(float aspect) const {
        return mat4Perspective(fovDeg * kPi / 180.0f, aspect, znear, zfar);
    }

    void orbit(float dyaw, float dpitch) {
        yaw += dyaw;
        pitch = clampf(pitch + dpitch, -1.45f, 1.45f);
    }
    void zoom(float factor) { dist = clampf(dist * factor, 0.6f, 30.0f); }
    void pan(float dx, float dy) {
        Vec3 f = normalize(target - eye());
        Vec3 r = normalize(cross(f, Vec3(0.0f, 1.0f, 0.0f)));
        Vec3 u = cross(r, f);
        target += r * (-dx * dist) + u * (dy * dist);
    }

    // ndcX/ndcY ∈ [-1,1]，y 向上
    Ray rayThrough(float ndcX, float ndcY, float aspect) const {
        Vec3 e = eye();
        Vec3 f = normalize(target - e);
        Vec3 r = normalize(cross(f, Vec3(0.0f, 1.0f, 0.0f)));
        Vec3 u = cross(r, f);
        float tanHalf = std::tan(fovDeg * kPi / 180.0f * 0.5f);
        Vec3 d = normalize(f + r * (ndcX * tanHalf * aspect) + u * (ndcY * tanHalf));
        return {e, d};
    }
};

} // namespace rl
