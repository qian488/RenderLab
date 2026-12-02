#include "render/raster.h"

#include <cstring>
#include <thread>

namespace rl {

float gTestRipple = 0.52f;

// ---------------------------------------------------------------- 环境
Vec3 skyColor(const Vec3& dir, const Env& env, float sunGlow) {
    Vec3 d = dir; // 约定：调用方传入单位向量
    float y = clampf(d.y, -1.0f, 1.0f);
    Vec3 base;
    if (y >= 0.0f) {
        float t = std::sqrt(y); // 近似 pow(y, 0.45)
        base = lerp(env.skyHorizon, env.skyZenith, t);
    } else {
        base = lerp(env.skyHorizon, env.groundColor, saturatef(-y * 2.2f));
    }
    Vec3 L = normalize(env.sunDir);
    float sd = dot(d, L);
    if (sd > 0.0f) {
        float s2 = sd * sd, s4 = s2 * s2, s8 = s4 * s4;
        float s16 = s8 * s8, s32 = s16 * s16, s64 = s32 * s32;
        float disc = smoothstepf(0.9985f, 0.99985f, sd);
        base += env.sunColor * ((s8 * 0.10f + s32 * 0.35f + s64 * 0.8f + disc * 5.0f) * 0.30f) *
                sunGlow;
    }
    return base;
}

namespace {

struct CV { // 裁剪空间顶点
    Vec4 clip;
    Vec3 world;
    Vec3 nrm;
    Vec2 uv;
    Vec3 col;
    Vec2 dat;
};

struct SV { // 屏幕空间顶点（属性已乘 1/w，便于透视校正）
    float x, y, z, iw;
    Vec3 world, nrm, col;
    Vec2 uv, dat;
};

inline CV lerpCV(const CV& a, const CV& b, float t) {
    CV r;
    r.clip = {lerpf(a.clip.x, b.clip.x, t), lerpf(a.clip.y, b.clip.y, t),
              lerpf(a.clip.z, b.clip.z, t), lerpf(a.clip.w, b.clip.w, t)};
    r.world = lerp(a.world, b.world, t);
    r.nrm = lerp(a.nrm, b.nrm, t);
    r.uv = {lerpf(a.uv.x, b.uv.x, t), lerpf(a.uv.y, b.uv.y, t)};
    r.col = lerp(a.col, b.col, t);
    r.dat = {lerpf(a.dat.x, b.dat.x, t), lerpf(a.dat.y, b.dat.y, t)};
    return r;
}

// 近平面裁剪：z + w >= 0
inline int clipNear(const CV in[3], CV out[4]) {
    int n = 0;
    for (int i = 0; i < 3; ++i) {
        const CV& a = in[i];
        const CV& b = in[(i + 1) % 3];
        float da = a.clip.z + a.clip.w;
        float db = b.clip.z + b.clip.w;
        if (da >= 0.0f) out[n++] = a;
        if ((da >= 0.0f) != (db >= 0.0f)) {
            float t = da / (da - db);
            out[n++] = lerpCV(a, b, t);
        }
    }
    return n;
}

inline SV project(const CV& c, int W, int H) {
    float iw = 1.0f / c.clip.w;
    SV s;
    s.x = (c.clip.x * iw * 0.5f + 0.5f) * static_cast<float>(W);
    s.y = (0.5f - c.clip.y * iw * 0.5f) * static_cast<float>(H);
    s.z = c.clip.z * iw * 0.5f + 0.5f;
    s.iw = iw;
    s.world = c.world * iw;
    s.nrm = c.nrm * iw;
    s.uv = {c.uv.x * iw, c.uv.y * iw};
    s.col = c.col * iw;
    s.dat = {c.dat.x * iw, c.dat.y * iw};
    return s;
}

inline float edgeFn(float ax, float ay, float bx, float by, float px, float py) {
    return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
}

} // namespace

// ---------------------------------------------------------------- 生命周期
void Renderer::resize(int w, int h) {
    fb_.resize(w, h);
}

void Renderer::setShadowResolution(int res) {
    if (res <= 0) return;
    shadowRes_ = res;
    shadow_.assign(static_cast<size_t>(res) * res, 1.0f);
}

// ---------------------------------------------------------------- 阴影贴图
void Renderer::renderShadowPass(const std::vector<Mesh>& meshes, const Env& env,
                                const Vec3& lightCenter, float lightExtent) {
    if (shadow_.empty()) setShadowResolution(shadowRes_);
    std::fill(shadow_.begin(), shadow_.end(), 1.0f);
    shadowValid_ = true;

    Vec3 L = normalize(env.sunDir);
    Vec3 up = std::fabs(L.y) > 0.98f ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
    Mat4 lightView = mat4LookAt(lightCenter + L * (lightExtent * 2.0f), lightCenter, up);
    Mat4 lightProj = mat4Ortho(-lightExtent, lightExtent, -lightExtent, lightExtent, 0.05f,
                               lightExtent * 5.0f);
    lightVP_ = lightProj * lightView;

    for (const Mesh& m : meshes) {
        if (!m.castShadow) continue;
        rasterizeShadow(m);
    }
}

void Renderer::rasterizeShadow(const Mesh& mesh) {
    const int R = shadowRes_;
    const auto& V = mesh.verts;
    for (size_t t = 0; t + 2 < mesh.tris.size(); t += 3) {
        CV in[3];
        for (int i = 0; i < 3; ++i) {
            const Vertex& vt = V[mesh.tris[t + i]];
            in[i].clip = lightVP_ * Vec4(vt.pos, 1.0f);
            in[i].world = vt.pos;
            in[i].nrm = vt.normal;
            in[i].uv = vt.uv;
            in[i].col = Vec3(0);
            in[i].dat = Vec2(0, 0);
        }
        CV poly[4];
        int np = clipNear(in, poly);
        for (int k = 2; k < np; ++k) {
            CV tri[3] = {poly[0], poly[k - 1], poly[k]};
            float sx[3], sy[3], sz[3];
            for (int i = 0; i < 3; ++i) {
                float iw = 1.0f / tri[i].clip.w;
                sx[i] = (tri[i].clip.x * iw * 0.5f + 0.5f) * R;
                sy[i] = (0.5f - tri[i].clip.y * iw * 0.5f) * R;
                sz[i] = tri[i].clip.z * iw * 0.5f + 0.5f;
            }
            float area = edgeFn(sx[0], sy[0], sx[1], sy[1], sx[2], sy[2]);
            if (std::fabs(area) < 1e-9f) continue;
            if (area < 0.0f) {
                std::swap(sx[1], sx[2]);
                std::swap(sy[1], sy[2]);
                std::swap(sz[1], sz[2]);
                area = -area;
            }
            int minX = std::max(0, (int)std::floor(std::min(sx[0], std::min(sx[1], sx[2]))));
            int maxX = std::min(R - 1, (int)std::ceil(std::max(sx[0], std::max(sx[1], sx[2]))));
            int minY = std::max(0, (int)std::floor(std::min(sy[0], std::min(sy[1], sy[2]))));
            int maxY = std::min(R - 1, (int)std::ceil(std::max(sy[0], std::max(sy[1], sy[2]))));
            float invArea = 1.0f / area;
            for (int y = minY; y <= maxY; ++y) {
                float py = static_cast<float>(y) + 0.5f;
                for (int x = minX; x <= maxX; ++x) {
                    float px = static_cast<float>(x) + 0.5f;
                    float b0 = edgeFn(sx[1], sy[1], sx[2], sy[2], px, py) * invArea;
                    float b1 = edgeFn(sx[2], sy[2], sx[0], sy[0], px, py) * invArea;
                    float b2 = edgeFn(sx[0], sy[0], sx[1], sy[1], px, py) * invArea;
                    if (b0 < 0.0f || b1 < 0.0f || b2 < 0.0f) continue;
                    float z = b0 * sz[0] + b1 * sz[1] + b2 * sz[2];
                    float& d = shadow_[static_cast<size_t>(y) * R + x];
                    if (z < d) d = z;
                }
            }
        }
    }
}

float Renderer::shadowFactor(const Vec3& P, const Vec3& N) const {
    if (!shadowsEnabled || !shadowValid_ || shadow_.empty()) return 1.0f;
    const Vec3& L = sunDir_;
    // 沿法线偏移，避免自阴影条纹
    Vec3 lp = transformPoint(lightVP_, P + N * 0.02f + L * 0.01f);
    float u = lp.x * 0.5f + 0.5f;
    float v = 0.5f - lp.y * 0.5f;
    if (u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f) return 1.0f;
    float d = lp.z * 0.5f + 0.5f;

    const int R = shadowRes_;
    int cx = (int)(u * R);
    int cy = (int)(v * R);
    float bias = 0.0022f;
    float sum = 0.0f;
    for (int dy = -1; dy <= 1; ++dy) {
        int y = std::min(R - 1, std::max(0, cy + dy));
        for (int dx = -1; dx <= 1; ++dx) {
            int x = std::min(R - 1, std::max(0, cx + dx));
            float stored = shadow_[static_cast<size_t>(y) * R + x];
            sum += (d - bias > stored) ? 0.0f : 1.0f;
        }
    }
    return sum * (1.0f / 9.0f);
}

// ---------------------------------------------------------------- 材质着色
Vec4 Renderer::shade(const Material& m, const Vec3& P, const Vec3& N0, const Vec2& uv,
                     const Vec3& vcol, const Vec2& vdata, const Vec3& eye) const {
    const Env& env = *env_;
    const Vec3& L = sunDir_;
    const float kInvPi = 0.31830989f; // 辐照度 -> 出射辐亮度
    Vec3 V = normalize(eye - P);
    Vec3 N = normalize(N0);
    if (m.twoSided && dot(N, V) < 0.0f) N = -N;

    // 半球环境光
    float upness = N.y * 0.5f + 0.5f;
    Vec3 skyAmb = env.skyZenith * 0.95f + env.skyHorizon * 0.65f;
    Vec3 amb = lerp(env.groundColor, skyAmb, upness) * env.ambient +
               Vec3(0.035f, 0.030f, 0.024f); // 地面反弹的暖色

    switch (m.type) {
    case MatType::Cloth: {
        Vec3 alb = m.albedo;
        bool printed = false;
        if (m.tex && !m.tex->empty()) {
            // 贴图坐标：以 uv 中心为基准缩放（contain 布局，越界由 clamp 延伸）
            Vec2 tuv((uv.x - 0.5f) * m.texScale.x + 0.5f + m.texOffset.x,
                     (uv.y - 0.5f) * m.texScale.y + 0.5f + m.texOffset.y);
            float ta = 1.0f;
            Vec3 tc = m.tex->sample(tuv, &ta);
            // 印花：贴图颜色乘基色（基色作染色/整体明度控制），边缘用 alpha 淡出
            alb = lerp(alb, alb * tc, m.texStrength * ta);
            printed = true;
        } else if (m.pattern == Pattern::Stripes) {
            float t = uv.x * m.patternScale;
            float f = t - std::floor(t);
            float w = smoothstepf(0.47f, 0.55f, f); // 前半深色、后半浅色，边缘软化
            alb = lerp(m.albedo, m.albedo2, w);
        } else if (m.pattern == Pattern::Checker) {
            float cx = std::floor(uv.x * m.patternScale);
            float cy = std::floor(uv.y * m.patternScale);
            if (std::fmod(cx + cy, 2.0f) > 0.5f) alb = m.albedo2;
        }
        // 织纹：经纬线细微明暗（印花时减弱，避免糊掉图案）
        float weaveA = noiseFast(uv.x * 260.0f, uv.y * 9.0f);
        float weaveB = noiseFast(uv.x * 9.0f, uv.y * 260.0f);
        float weave = (0.90f + 0.14f * weaveA * weaveB + 0.06f * weaveA);
        alb = alb * (printed ? lerpf(1.0f, weave, 0.45f) : weave);
        alb = alb * vcol;

        float ndl = dot(N, L);
        float sh = m.receiveShadow ? shadowFactor(P, N) : 1.0f;
        sh = lerpf(1.0f, sh, 0.92f); // 轻微柔化阴影边缘
        Vec3 col = alb * (amb + env.sunColor * (saturatef(ndl) * sh * kInvPi));

        // 薄布逆光透射（印花布料偏厚，透射收敛）
        float back = saturatef(-dot(N, L));
        float trans = printed ? 0.32f : 0.60f;
        col += alb * env.sunColor * (back * back * trans * kInvPi * (0.35f + 0.65f * sh));

        // 掠射角丝绢光泽
        float rim = std::pow(1.0f - saturatef(dot(N, V)), 3.0f);
        col += (amb + env.sunColor * (0.25f * kInvPi)) * (0.55f * rim) * (Vec3(0.5f) + alb * 0.5f);

        Vec3 H = normalize(L + V);
        float spec = std::pow(saturatef(dot(N, H)), m.specPower) * m.specStrength;
        return Vec4(col + env.sunColor * spec * sh, m.alpha);
    }
    case MatType::Water: {
        float depth = std::max(0.0f, vcol.x);
        float speed = vcol.y;
        float t = env.time;

        // 几何法线（已平滑）：用于菲涅尔，避免波纹把反射率打成斑块
        Vec3 Ngeo = normalize(N0);
        if (dot(Ngeo, V) < 0.0f) Ngeo = -Ngeo;
        float ndv = saturatef(dot(Ngeo, V));
        float fres = 0.020f + 0.980f * std::pow(1.0f - ndv, 5.0f);

        // 细节法线：仅在镜面高光上生效
        float dist = length(eye - P);
        float lod = 1.0f / (1.0f + dist * dist * 0.10f);
        float n1 = noiseFast(P.x * 13.0f + t * 0.90f, P.z * 13.0f - t * 0.65f) - 0.5f;
        float n2 = noiseFast(P.x * 29.0f - t * 1.30f, P.z * 29.0f + t * 1.20f) - 0.5f;
        float n3 = noiseFast(P.x * 55.0f + t * 2.10f, P.z * 55.0f - t * 1.70f) - 0.5f;
        Vec3 ripple = Vec3(n1 * 0.50f + n2 * 0.32f + n3 * 0.18f, 0.0f,
                           n2 * 0.48f + n1 * 0.26f + n3 * 0.26f);
        Vec3 Nd = normalize(Ngeo + ripple * (gTestRipple * lod));

        // 反射：方向整体上抬，避开地平线以下的暗色
        Vec3 R = reflect(-V, Ngeo);
        R.y = std::max(R.y, 0.0f) * 1.35f + 0.12f;
        Vec3 refl = skyColor(normalize(R), env, 0.25f);
        Vec3 Rb = normalize(Vec3(R.x * 0.55f, std::max(R.y, 0.30f), R.z * 0.55f));
        refl = lerp(refl, skyColor(Rb, env, 0.1f), 0.18f) * 0.92f;

        // 水体本身：深水更暗
        float dk = saturatef(depth * 2.6f);
        Vec3 body = lerp(Vec3(0.022f, 0.088f, 0.092f), Vec3(0.003f, 0.022f, 0.045f), dk);
        Vec3 col = lerp(body, refl, fres * 0.88f);

        Vec3 H = normalize(L + V);
        float spec = std::pow(saturatef(dot(Nd, H)), m.specPower) * m.specStrength;
        col += env.sunColor * spec * 0.55f;

        // 流速泡沫：只出现在高速区，噪声沿流向拉长成丝状
        float turb = noiseFast(P.x * 4.5f + t * 1.9f, P.z * 26.0f - t * 1.4f);
        float foam = smoothstepf(1.15f, 2.30f, speed) * smoothstepf(0.52f, 0.74f, turb);
        col += Vec3(0.88f, 0.93f, 0.96f) * foam * 0.9f;

        float alpha = clampf(0.22f + depth * 4.2f + fres * 0.50f + foam * 0.5f, 0.02f, 0.96f);
        alpha *= smoothstepf(0.0f, 0.030f, depth); // 岸线处渐隐，避免硬边
        return Vec4(col, alpha * m.alpha);
    }
    case MatType::Bed: {
        float depth = std::max(0.0f, vdata.x);
        float wet = saturatef(vdata.y);
        float t = env.time;

        float dist = length(eye - P);
        float lod = 1.0f / (1.0f + dist * dist * 0.60f);
        float g = fbmFast(uv.x * m.patternScale, uv.y * m.patternScale, 3);
        float g2 = noiseFast(uv.x * m.patternScale * 14.0f + 3.1f, uv.y * m.patternScale * 14.0f);
        Vec3 alb = lerp(m.albedo2, m.albedo, g * 0.8f + g2 * 0.2f);
        alb = alb * (1.0f + (0.34f * g2 - 0.17f) * lod);
        // 低频苔藓/泥土色块，打破均匀感
        float moss = smoothstepf(0.52f, 0.74f, fbmFast(uv.x * 0.85f, uv.y * 0.85f, 2));
        alb = lerp(alb, Vec3(0.150f, 0.175f, 0.115f), moss * 0.55f);
        alb = alb * (1.0f - 0.55f * wet); // 湿处更深

        // 水下焦散
        if (depth > 0.004f) {
            // 焦散：贴近水面的高频亮丝，而不是大片亮斑
            float c1 = fbmFast(uv.x * 11.0f + t * 0.55f, uv.y * 11.0f - t * 0.35f, 2);
            float c2 = fbmFast(uv.x * 14.3f - t * 0.42f, uv.y * 14.3f + t * 0.48f, 2);
            float caus = std::pow(saturatef((c1 + c2) * 0.5f * 2.4f - 0.85f), 2.0f);
            alb = alb + Vec3(0.16f, 0.19f, 0.16f) * caus * smoothstepf(0.0f, 0.20f, depth);
        }

        float ndl = saturatef(dot(N, L));
        float sh = m.receiveShadow ? shadowFactor(P, N) : 1.0f;
        Vec3 col = alb * (amb * 0.9f + env.sunColor * ndl * sh * kInvPi);
        Vec3 H = normalize(L + V);
        col += env.sunColor * std::pow(saturatef(dot(N, H)), m.specPower) * m.specStrength * sh *
               (0.35f + 0.65f * wet) * kInvPi;
        return Vec4(col, m.alpha);
    }
    case MatType::Diffuse:
    default: {
        Vec3 alb = m.albedo;
        if (m.pattern == Pattern::Checker) {
            float cx = std::floor(uv.x * m.patternScale);
            float cy = std::floor(uv.y * m.patternScale);
            if (std::fmod(cx + cy, 2.0f) > 0.5f) alb = m.albedo2;
        } else if (m.pattern == Pattern::Rock) {
            float dist = length(eye - P);
            float lod = 1.0f / (1.0f + dist * dist * 0.60f);
            float g = fbmFast(uv.x * m.patternScale, uv.y * m.patternScale, 3);
            float speck = noiseFast(uv.x * m.patternScale * 26.0f, uv.y * m.patternScale * 26.0f);
            float gc = smoothstepf(0.30f, 0.68f, g * 0.82f + speck * 0.18f);
            alb = lerp(m.albedo2, m.albedo, gc);
            alb = alb * (1.0f + (0.24f * speck - 0.12f) * lod);
        }
        alb = alb * vcol;
        float ndl = saturatef(dot(N, L));
        float sh = m.receiveShadow ? shadowFactor(P, N) : 1.0f;
        Vec3 col = alb * (amb + env.sunColor * ndl * sh * kInvPi);
        Vec3 H = normalize(L + V);
        col += env.sunColor * std::pow(saturatef(dot(N, H)), m.specPower) * m.specStrength * sh *
               kInvPi;
        return Vec4(col, m.alpha);
    }
    }
}

// ---------------------------------------------------------------- 光栅化主循环
void Renderer::rasterizeMesh(const Mesh& mesh, const Mat4& viewProj, const Vec3& eye, int bandY0,
                             int bandY1) {
    const int W = fb_.w, H = fb_.h;
    const Material& mat = mesh.mat;
    const auto& V = mesh.verts;
    const bool blend = mat.alpha < 0.999f || mat.type == MatType::Water;
    Vec3* color = fb_.color.data();
    float* depth = fb_.depth.data();

    for (size_t t = 0; t + 2 < mesh.tris.size(); t += 3) {
        CV in[3];
        for (int i = 0; i < 3; ++i) {
            const Vertex& vt = V[mesh.tris[t + i]];
            in[i].clip = viewProj * Vec4(vt.pos, 1.0f);
            in[i].world = vt.pos;
            in[i].nrm = vt.normal;
            in[i].uv = vt.uv;
            in[i].col = vt.color;
            in[i].dat = vt.data;
        }
        if (mat.cullBackFace) {
            Vec3 gn = cross(V[mesh.tris[t + 1]].pos - V[mesh.tris[t]].pos,
                            V[mesh.tris[t + 2]].pos - V[mesh.tris[t]].pos);
            if (dot(gn, eye - V[mesh.tris[t]].pos) < 0.0f) continue;
        }

        CV poly[4];
        int np = clipNear(in, poly);
        for (int k = 2; k < np; ++k) {
            SV p[3] = {project(poly[0], W, H), project(poly[k - 1], W, H), project(poly[k], W, H)};

            float area = edgeFn(p[0].x, p[0].y, p[1].x, p[1].y, p[2].x, p[2].y);
            if (std::fabs(area) < 1e-8f) continue;
            if (area < 0.0f) {
                std::swap(p[1], p[2]);
                area = -area;
            }
            float invArea = 1.0f / area;

            int minX = std::max(0, (int)std::floor(std::min(p[0].x, std::min(p[1].x, p[2].x))));
            int maxX = std::min(W - 1, (int)std::ceil(std::max(p[0].x, std::max(p[1].x, p[2].x))));
            int minY = std::max(bandY0, (int)std::floor(std::min(p[0].y, std::min(p[1].y, p[2].y))));
            int maxY = std::min(bandY1 - 1, (int)std::ceil(std::max(p[0].y, std::max(p[1].y, p[2].y))));
            if (minX > maxX || minY > maxY) continue;

            for (int y = minY; y <= maxY; ++y) {
                float py = static_cast<float>(y) + 0.5f;
                size_t rowOff = static_cast<size_t>(y) * W;
                for (int x = minX; x <= maxX; ++x) {
                    float px = static_cast<float>(x) + 0.5f;
                    float b0 = edgeFn(p[1].x, p[1].y, p[2].x, p[2].y, px, py) * invArea;
                    if (b0 < 0.0f) continue;
                    float b1 = edgeFn(p[2].x, p[2].y, p[0].x, p[0].y, px, py) * invArea;
                    if (b1 < 0.0f) continue;
                    float b2 = 1.0f - b0 - b1;
                    if (b2 < 0.0f) continue;

                    float z = b0 * p[0].z + b1 * p[1].z + b2 * p[2].z;
                    size_t idx = rowOff + x;
                    if (z >= depth[idx]) continue;

                    // 透视校正
                    float iwSum = b0 * p[0].iw + b1 * p[1].iw + b2 * p[2].iw;
                    if (iwSum <= 1e-12f) continue;
                    float rw = 1.0f / iwSum;
                    Vec3 Pw = (p[0].world * b0 + p[1].world * b1 + p[2].world * b2) * rw;
                    Vec3 Nw = (p[0].nrm * b0 + p[1].nrm * b1 + p[2].nrm * b2) * rw;
                    Vec2 UV = (p[0].uv * b0 + p[1].uv * b1 + p[2].uv * b2) * rw;
                    Vec3 VC = (p[0].col * b0 + p[1].col * b1 + p[2].col * b2) * rw;
                    Vec2 DT = (p[0].dat * b0 + p[1].dat * b1 + p[2].dat * b2) * rw;

                    Vec4 c = shade(mat, Pw, Nw, UV, VC, DT, eye);
                    if (blend || c.w < 0.999f) {
                        float a = saturatef(c.w);
                        Vec3& dst = color[idx];
                        dst = dst * (1.0f - a) + c.xyz() * a;
                    } else {
                        color[idx] = c.xyz();
                    }
                    depth[idx] = z;
                }
            }
        }
    }
}

void Renderer::render(const OrbitCamera& cam, const std::vector<Mesh>& meshes, const Env& env) {
    env_ = &env;
    sunDir_ = normalize(env.sunDir);
    const int W = fb_.w, H = fb_.h;
    const float aspect = static_cast<float>(W) / static_cast<float>(H);

    Vec3 eye = cam.eye();
    Vec3 fwd = normalize(cam.target - eye);
    Vec3 right = normalize(cross(fwd, Vec3(0.0f, 1.0f, 0.0f)));
    Vec3 up = cross(right, fwd);
    const float tanHalf = std::tan(cam.fovDeg * kPi / 180.0f * 0.5f);
    Mat4 viewProj = cam.proj(aspect) * cam.view();

    // 按行分带并行：天空填充 + 三角形光栅化
    auto renderBand = [&](int y0, int y1) {
        for (int y = y0; y < y1; ++y) {
            float ndcY = 1.0f - (static_cast<float>(y) + 0.5f) / H * 2.0f;
            float sy = ndcY * tanHalf;
            for (int x = 0; x < W; ++x) {
                float ndcX = (static_cast<float>(x) + 0.5f) / W * 2.0f - 1.0f;
                Vec3 d = fwd + right * (ndcX * tanHalf * aspect) + up * sy;
                float invLen = 1.0f / std::sqrt(dot(d, d));
                size_t i = static_cast<size_t>(y) * W + x;
                fb_.color[i] = skyColor(d * invLen, env);
                fb_.depth[i] = 1e9f;
            }
        }
        // 不透明先画，半透明（水面）后画
        for (const Mesh& m : meshes) {
            if (m.mat.type == MatType::Water) continue;
            rasterizeMesh(m, viewProj, eye, y0, y1);
        }
        for (const Mesh& m : meshes) {
            if (m.mat.type != MatType::Water) continue;
            rasterizeMesh(m, viewProj, eye, y0, y1);
        }
    };

    const int T = std::min(std::max(1, threads_), std::max(1, H));
    if (T == 1) {
        renderBand(0, H);
        shadowValid_ = false;
        return;
    }
    const int bandH = (H + T - 1) / T;
    std::vector<std::thread> pool;
    pool.reserve(static_cast<size_t>(T));
    for (int t = 0; t < T; ++t) {
        int y0 = t * bandH;
        int y1 = std::min(H, y0 + bandH);
        if (y0 >= y1) break;
        pool.emplace_back([&renderBand, y0, y1]() { renderBand(y0, y1); });
    }
    for (auto& th : pool) th.join();
    shadowValid_ = false; // 阴影贴图只对当帧有效
}

} // namespace rl
