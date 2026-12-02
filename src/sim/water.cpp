#include "sim/water.h"

#include <algorithm>

namespace rl {

namespace {
// 高斯凸起
inline float bump(float x, float z, float cx, float cz, float h, float w) {
    float dx = x - cx, dz = z - cz;
    return h * std::exp(-(dx * dx + dz * dz) / (w * w));
}
} // namespace

float WaterSim::bedHeight(float x, float z) const {
    const float halfZ = (ny - 1) * cellSize * 0.5f;

    // 主体斜坡：沿 +x 方向下降
    float base = 0.62f - slope * x;

    // 河道中心线缓慢蜿蜒，避免笔直的"水槽"感
    float centerZ = halfZ + 0.20f * std::sin(x * 1.55f + 0.35f) + 0.06f * std::sin(x * 3.9f);

    // 两侧河岸抬起，把水兜在中间
    float edge = smoothstepf(halfZ * 0.52f, halfZ * 0.92f, std::fabs(z - centerZ));
    base += edge * 0.30f;

    // 床面碎石起伏
    base += 0.012f * (fbmFast(x * 5.0f, z * 5.0f, 3) - 0.5f);

    // 河道中的几块石头（制造绕流和尾涡）
    base += bump(x, z, 0.95f, centerZ - 0.22f, 0.090f, 0.130f);
    base += bump(x, z, 1.42f, centerZ + 0.28f, 0.080f, 0.115f);
    base += bump(x, z, 1.95f, centerZ - 0.12f, 0.100f, 0.150f);
    base += bump(x, z, 2.45f, centerZ + 0.30f, 0.065f, 0.100f);
    base += bump(x, z, 0.55f, centerZ + 0.32f, 0.055f, 0.090f);
    base += bump(x, z, 2.72f, centerZ - 0.30f, 0.050f, 0.080f);

    return base;
}

void WaterSim::precomputeBed() {
    bed_.resize(static_cast<size_t>(nx) * ny);
    for (int y = 0; y < ny; ++y)
        for (int x = 0; x < nx; ++x)
            bed_[static_cast<size_t>(y) * nx + x] = bedHeight(x * cellSize, y * cellSize);
}

void WaterSim::reset() {
    const size_t N = static_cast<size_t>(nx) * ny;
    precomputeBed();
    h_.assign(N, 0.0f);
    head_.assign(N, 0.0f);
    fR_.assign(N, 0.0f);
    fL_.assign(N, 0.0f);
    fU_.assign(N, 0.0f);
    fD_.assign(N, 0.0f);
    u_.assign(N, 0.0f);
    v_.assign(N, 0.0f);

    // 初始给一段下游蓄水，河床低洼处有水
    for (int y = 0; y < ny; ++y) {
        for (int x = 0; x < nx; ++x) {
            float fx = x * cellSize;
            float fill = 0.115f * smoothstepf(0.30f, 1.10f, fx);
            h_[static_cast<size_t>(y) * nx + x] = fill;
        }
    }
    updateHead();

    // 预热：让水流先跑起来，避免画面从静止开始
    for (int i = 0; i < 520; ++i) step(1.0f / 120.0f, i * (1.0f / 120.0f));
}

void WaterSim::splash(float x, float z, float radius, float amount) {
    int cx = static_cast<int>(x / cellSize);
    int cy = static_cast<int>(z / cellSize);
    int r = std::max(1, static_cast<int>(radius / cellSize));
    for (int y = cy - r; y <= cy + r; ++y) {
        for (int x2 = cx - r; x2 <= cx + r; ++x2) {
            if (x2 < 0 || y < 0 || x2 >= nx || y >= ny) continue;
            size_t i = static_cast<size_t>(y) * nx + x2;
            float dx = (x2 - cx) / static_cast<float>(r);
            float dy = (y - cy) / static_cast<float>(r);
            float d2 = dx * dx + dy * dy;
            if (d2 > 1.0f) continue;
            h_[i] = std::max(0.0f, h_[i] + amount * (1.0f - d2));
        }
    }
}

float WaterSim::totalVolume() const {
    float s = 0.0f;
    for (float v : h_) s += std::max(v, 0.0f);
    return s * cellSize * cellSize;
}

float WaterSim::maxDepth() const {
    float m = 0.0f;
    for (float v : h_) m = std::max(m, v);
    return m;
}

void WaterSim::step(float dt, float time) {
    dt = clampf(dt, 1.0f / 240.0f, 1.0f / 30.0f);
    const int sub = 2;
    const float h = dt / static_cast<float>(sub);
    for (int s = 0; s < sub; ++s) substep(h, time + s * h);
}

void WaterSim::substep(float dt, float /*time*/) {
    updateHead();

    const float L = cellSize;
    const float A = L * L;
    const float relax = clampf(dt * 12.0f, 0.0f, 1.0f);
    const float vMax = 0.42f * L / dt; // CFL 限速
    const int W = nx, H = ny;

    // ---- 1. 更新四个方向的出流通量
    // 目标流速由托里切利关系 v = sqrt(2 g dh) 给出，通量向目标松弛（提供惯性），
    // 这样既不会像纯动量累积那样无界加速，也能保持回流的自然响应。
    auto updateFlux = [&](size_t i, size_t j, float& f) {
        float hi = std::max(h_[i], 0.0f);
        float hj = std::max(h_[j], 0.0f);
        float avg = 0.5f * (hi + hj);
        if (avg < 1e-5f) {
            f = 0.0f;
            return;
        }
        float dh = head_[i] - head_[j];
        float area = avg * L;
        float vt = flowGain * std::sqrt(2.0f * gravity * std::fabs(dh));
        if (dh < 0.0f) vt = -vt;
        vt = clampf(vt, -vMax, vMax);
        float v = f / area;
        v += (vt - v) * relax;
        f = v * area;
        if (f < 0.0f) f = 0.0f; // 反向由邻居的同向通量表示
    };

    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            const size_t i = static_cast<size_t>(y) * W + x;
            if (x + 1 < W) updateFlux(i, i + 1, fR_[i]); else fR_[i] = 0.0f;
            if (x > 0) updateFlux(i, i - 1, fL_[i]); else fL_[i] = 0.0f;
            if (y + 1 < H) updateFlux(i, i + W, fD_[i]); else fD_[i] = 0.0f;
            if (y > 0) updateFlux(i, i - W, fU_[i]); else fU_[i] = 0.0f;
        }
    }

    // ---- 1.5 出口边界：临界流自由出流
    for (int y = 0; y < H; ++y) {
        size_t i = static_cast<size_t>(y) * W + (W - 1);
        float hh = std::max(h_[i], 0.0f);
        fR_[i] = L * hh * std::sqrt(gravity * hh);
    }

    // ---- 2. 限制流出量（保证水深非负），并限制相邻格子的通量不超过对侧供给
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            size_t i = static_cast<size_t>(y) * W + x;
            float out = fR_[i] + fL_[i] + fU_[i] + fD_[i];
            float available = std::max(h_[i], 0.0f) * A / dt;
            if (out > available && out > 1e-12f) {
                float k = available / out;
                fR_[i] *= k;
                fL_[i] *= k;
                fU_[i] *= k;
                fD_[i] *= k;
            }
        }
    }

    // ---- 3. 更新水深（散度）
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            size_t i = static_cast<size_t>(y) * W + x;
            float inFlow = 0.0f;
            if (x > 0) inFlow += fR_[i - 1];
            if (x + 1 < W) inFlow += fL_[i + 1];
            if (y > 0) inFlow += fD_[i - W];
            if (y + 1 < H) inFlow += fU_[i + W];
            float outFlow = fR_[i] + fL_[i] + fU_[i] + fD_[i];
            h_[i] += dt * (inFlow - outFlow) / A;
            if (h_[i] < 1e-5f) h_[i] = 0.0f;
        }
    }

    // ---- 3.5 轻微扩散，抑制网格尺度的棋盘震荡（4 邻域平均，守恒总量）
    {
        const float k = 0.08f;
        for (int y = 1; y + 1 < H; ++y) {
            for (int x = 1; x + 1 < W; ++x) {
                size_t i = static_cast<size_t>(y) * W + x;
                float nb = 0.25f * (h_[i - 1] + h_[i + 1] + h_[i - W] + h_[i + W]);
                h_[i] += (nb - h_[i]) * k;
            }
        }
    }

    // ---- 4. 入口注水 / 出口排水
    {
        int y0 = H / 2 - 11, y1 = H / 2 + 11;
        int x0 = 2, x1 = 12;
        int count = std::max(1, (x1 - x0 + 1) * (y1 - y0 + 1));
        float add = inflow * dt / (A * count);
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                if (x < 0 || x >= W || y < 0 || y >= H) continue;
                size_t k = static_cast<size_t>(y) * W + x;
                h_[k] = std::min(h_[k] + add, 0.135f); // 入口处限高，模拟溢流堰
            }

        // 出口采用临界流自由出流：Q = b * h * sqrt(g h)，能力足够时不会壅水
    }

    // ---- 5. 速度场
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            size_t i = static_cast<size_t>(y) * W + x;
            float d = std::max(h_[i], 0.015f);
            u_[i] = (fR_[i] - fL_[i]) / (d * L);
            v_[i] = (fD_[i] - fU_[i]) / (d * L);
        }
    }
}

bool WaterSim::buildMeshes(Mesh& water, Mesh& bed) const {
    if (h_.empty()) return false;

    const int W = nx, H = ny;
    const float L = cellSize;

    // ---------------- 河床
    bed.verts.clear();
    bed.tris.clear();
    bed.verts.reserve(static_cast<size_t>(W) * H);
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            Vertex v;
            size_t i = static_cast<size_t>(y) * W + x;
            float fx = x * L, fz = y * L;
            v.pos = Vec3(fx, bed_[i], fz);
            // 中心差分法线
            float hl = bed_[x > 0 ? i - 1 : i], hr = bed_[x + 1 < W ? i + 1 : i];
            float hd = bed_[y > 0 ? i - W : i], hu = bed_[y + 1 < H ? i + W : i];
            v.normal = normalize(Vec3(hl - hr, 2.0f * L, hd - hu));
            v.uv = Vec2(fx * 1.0f, fz * 1.0f);
            float depth = depthAt(x, y);
            v.data = Vec2(depth, smoothstepf(0.0005f, 0.012f, depth));
            v.color = Vec3(1.0f);
            bed.verts.push_back(v);
        }
    }
    for (int y = 0; y + 1 < H; ++y) {
        for (int x = 0; x + 1 < W; ++x) {
            uint32_t i0 = static_cast<uint32_t>(y * W + x);
            uint32_t i1 = i0 + 1;
            uint32_t i2 = i0 + static_cast<uint32_t>(W);
            uint32_t i3 = i2 + 1;
            bed.tris.insert(bed.tris.end(), {i0, i2, i1, i1, i2, i3});
        }
    }

    // ---------------- 水面
    // 水面几何做两级 3x3 二项式平滑：水面不会精确贴合河床的厘米级碎石起伏，
    // 同时避免法线在网格尺度上抖动导致高光出现"瓦楞"。
    std::vector<float> y0(static_cast<size_t>(W) * H), y1(static_cast<size_t>(W) * H);
    for (size_t i = 0; i < y0.size(); ++i) y0[i] = bed_[i] + std::max(h_[i], 0.0f);
    for (int pass = 0; pass < 2; ++pass) {
        for (int y = 0; y < H; ++y) {
            for (int x = 0; x < W; ++x) {
                size_t i = static_cast<size_t>(y) * W + x;
                float c = y0[i] * 4.0f;
                float e = 0.0f;
                if (x > 0) e += y0[i - 1];
                if (x + 1 < W) e += y0[i + 1];
                if (y > 0) e += y0[i - W];
                if (y + 1 < H) e += y0[i + W];
                float d = 0.0f;
                if (x > 0 && y > 0) d += y0[i - W - 1];
                if (x + 1 < W && y > 0) d += y0[i - W + 1];
                if (x > 0 && y + 1 < H) d += y0[i + W - 1];
                if (x + 1 < W && y + 1 < H) d += y0[i + W + 1];
                y1[i] = (c + 2.0f * e + d) * (1.0f / 16.0f);
            }
        }
        y0.swap(y1);
    }

    water.verts.clear();
    water.tris.clear();
    water.verts.reserve(static_cast<size_t>(W) * H);
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            size_t i = static_cast<size_t>(y) * W + x;
            Vertex v;
            float fx = x * L, fz = y * L;
            float hh = std::max(h_[i], 0.0f);
            v.pos = Vec3(fx, y0[i], fz);
            float hxm = y0[x > 0 ? i - 1 : i], hxp = y0[x + 1 < W ? i + 1 : i];
            float hzm = y0[y > 0 ? i - W : i], hzp = y0[y + 1 < H ? i + W : i];
            v.normal = normalize(Vec3(hxm - hxp, 2.0f * L, hzm - hzp));
            v.uv = Vec2(fx * 2.0f, fz * 2.0f);
            float speed = std::sqrt(u_[i] * u_[i] + v_[i] * v_[i]);
            v.color = Vec3(hh, speed, 0.0f);
            water.verts.push_back(v);
        }
    }

    for (int y = 0; y + 1 < H; ++y) {
        for (int x = 0; x + 1 < W; ++x) {
            size_t ia = static_cast<size_t>(y) * W + x;
            size_t ib = ia + 1;
            size_t ic = ia + W;
            size_t id = ic + 1;
            // 全干的格子不画水面
            if (h_[ia] < 0.0015f && h_[ib] < 0.0015f && h_[ic] < 0.0015f && h_[id] < 0.0015f) continue;
            water.tris.push_back(static_cast<uint32_t>(ia));
            water.tris.push_back(static_cast<uint32_t>(ic));
            water.tris.push_back(static_cast<uint32_t>(ib));
            water.tris.push_back(static_cast<uint32_t>(ib));
            water.tris.push_back(static_cast<uint32_t>(ic));
            water.tris.push_back(static_cast<uint32_t>(id));
        }
    }
    return true;
}

} // namespace rl
