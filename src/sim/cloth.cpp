#include "sim/cloth.h"

#include <algorithm>

namespace rl {

Vec3 ClothSim::restPos(int x, int y) const {
    float u = static_cast<float>(x) / static_cast<float>(nx - 1);
    float v = static_cast<float>(y) / static_cast<float>(ny - 1);
    return origin + axisU * (u * width) + axisV * (v * height);
}

void ClothSim::reset() {
    const int N = nx * ny;
    pos_.resize(N);
    prev_.resize(N);
    accel_.assign(N, Vec3(0.0f));
    invMass_.assign(N, 1.0f);
    uv_.resize(N);
    tris_.clear();
    cons_.clear();
    pins_.clear();

    for (int y = 0; y < ny; ++y) {
        for (int x = 0; x < nx; ++x) {
            size_t i = static_cast<size_t>(y) * nx + x;
            pos_[i] = restPos(x, y);
            prev_[i] = pos_[i];
            uv_[i] = {static_cast<float>(x) / (nx - 1), static_cast<float>(y) / (ny - 1)};
        }
    }

    // 三角化（两个三角形组成一个四边形）
    for (int y = 0; y + 1 < ny; ++y) {
        for (int x = 0; x + 1 < nx; ++x) {
            uint32_t i0 = static_cast<uint32_t>(y * nx + x);
            uint32_t i1 = i0 + 1;
            uint32_t i2 = i0 + static_cast<uint32_t>(nx);
            uint32_t i3 = i2 + 1;
            tris_.insert(tris_.end(), {i0, i2, i1, i1, i2, i3});
        }
    }

    // 约束：结构 / 剪切 / 弯曲
    auto addCons = [&](int x0, int y0, int x1, int y1, float stiff, float scale) {
        if (x1 < 0 || y1 < 0 || x1 >= nx || y1 >= ny) return;
        int a = y0 * nx + x0, b = y1 * nx + x1;
        float rest = length(restPos(x1, y1) - restPos(x0, y0)) * scale;
        cons_.push_back({a, b, rest, stiff});
    };

    for (int y = 0; y < ny; ++y) {
        for (int x = 0; x < nx; ++x) {
            addCons(x, y, x + 1, y, 1.0f, 1.0f);
            addCons(x, y, x, y + 1, 1.0f, 1.0f);
            addCons(x, y, x + 1, y + 1, 0.45f, 1.0f); // 剪切
            addCons(x, y, x - 1, y + 1, 0.45f, 1.0f);
            addCons(x, y, x + 2, y, bendStiffness, 1.0f); // 弯曲
            addCons(x, y, x, y + 2, bendStiffness, 1.0f);
        }
    }

    // 左侧一列固定（旗杆）
    for (int y = 0; y < ny; ++y) {
        int i = y * nx;
        invMass_[i] = 0.0f;
        pins_.push_back(i);
    }
    // 顶边固定（横杆）：去掉绕杆的自由摆动，布面始终朝向观众
    if (pinTopEdge) {
        for (int x = 0; x < nx; ++x) {
            int i = x;
            if (invMass_[i] == 0.0f) continue;
            invMass_[i] = 0.0f;
            pins_.push_back(i);
        }
    }

    grabbing = false;
    grabIndex_ = -1;
}

Vec3 ClothSim::windAt(const Vec3& p, float t) const {
    // 主体风向 + 阵风 + 局部湍流
    Vec3 base(windDir.x, windDir.y + 0.06f * std::sin(t * 0.83f),
              windDir.z * (0.80f + 0.20f * std::sin(t * 0.57f + 1.3f)));
    base = normalize(base);

    float gust = 0.55f + 0.45f * std::sin(t * 1.35f) * std::sin(t * 0.61f + 0.7f);
    float turb = 1.0f + windTurbulence * (noiseFast(p.y * 3.1f + t * 1.9f, p.z * 3.1f - t * 1.4f) - 0.5f) * 2.0f;
    float ripple = 0.18f * std::sin(p.x * 7.0f - t * 5.5f + p.y * 2.0f);
    Vec3 side(0.0f, 0.0f, 1.0f);
    return (base + side * ripple) * (windStrength * gust * turb);
}

void ClothSim::computeAeroForces(float h, float t) {
    std::fill(accel_.begin(), accel_.end(), Vec3(0.0f, gravity, 0.0f));

    // 每个质点近似拥有一块格子面积，据此换算质量，保证结果与网格密度无关
    const float cellArea = (width * height) / static_cast<float>((nx - 1) * (ny - 1));
    const float massPerVert = std::max(surfaceDensity * cellArea, 1e-6f);
    const float invH = 1.0f / h;

    for (size_t k = 0; k + 2 < tris_.size(); k += 3) {
        uint32_t ia = tris_[k], ib = tris_[k + 1], ic = tris_[k + 2];
        const Vec3& a = pos_[ia];
        const Vec3& b = pos_[ib];
        const Vec3& c = pos_[ic];
        Vec3 e1 = b - a, e2 = c - a;
        Vec3 n = cross(e1, e2);
        float area2 = length(n);
        if (area2 < 1e-9f) continue;
        float area = area2 * 0.5f;
        n = n / area2;

        Vec3 centroid = (a + b + c) * (1.0f / 3.0f);
        Vec3 velA = (pos_[ia] - prev_[ia]) * invH;
        Vec3 velB = (pos_[ib] - prev_[ib]) * invH;
        Vec3 velC = (pos_[ic] - prev_[ic]) * invH;
        Vec3 vel = (velA + velB + velC) * (1.0f / 3.0f);

        Vec3 wind = windAt(centroid, t);
        float vn = dot(wind - vel, n);
        // 气动压力 F = 0.5 * rho * Cd * A * vn * |vn|，沿法线
        Vec3 F = n * (0.5f * airDensity * dragCoeff * area * vn * std::fabs(vn));
        Vec3 acc = F / (3.0f * massPerVert);
        accel_[ia] += acc;
        accel_[ib] += acc;
        accel_[ic] += acc;
    }

    // 挂环摩擦 / 自重带来的绕杆回复力矩：只抑制整幅旗子的刚性摆角，
    // 不压制局部波纹，避免旗子被风慢慢吹成完全侧对镜头。
    if (swingSpring > 0.0f) {
        double sum = 0.0;
        for (int y = 0; y < ny; ++y) sum += pos_[static_cast<size_t>(y) * nx + (nx - 1)].z;
        float meanZ = static_cast<float>(sum / ny);
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                float u = static_cast<float>(x) / static_cast<float>(nx - 1);
                accel_[static_cast<size_t>(y) * nx + x].z -= swingSpring * meanZ * u;
            }
        }
    }
}

void ClothSim::solveConstraints() {
    for (const Constraint& c : cons_) {
        float wa = invMass_[c.a];
        float wb = invMass_[c.b];
        float wsum = wa + wb;
        if (wsum <= 0.0f) continue;

        Vec3 d = pos_[c.b] - pos_[c.a];
        float len = length(d);
        if (len < 1e-9f) continue;
        float err = (len - c.rest) / len;
        Vec3 corr = d * (err * c.stiff);
        pos_[c.a] += corr * (wa / wsum);
        pos_[c.b] -= corr * (wb / wsum);
    }
}

void ClothSim::collideSphere() {
    if (!sphereEnabled) return;
    for (size_t i = 0; i < pos_.size(); ++i) {
        if (invMass_[i] == 0.0f) continue;
        Vec3 d = pos_[i] - sphereCenter;
        float l = length(d);
        if (l < sphereRadius && l > 1e-6f) {
            Vec3 n = d / l;
            pos_[i] = sphereCenter + n * sphereRadius;
            // 切向摩擦：让布料在球面上不至于无限滑动
            Vec3 delta = pos_[i] - prev_[i];
            Vec3 tang = delta - n * dot(delta, n);
            prev_[i] += tang * 0.35f;
        }
    }
}

void ClothSim::step(float dt, float time) {
    dt = clampf(dt, 1.0f / 240.0f, 1.0f / 30.0f);
    float h = dt / static_cast<float>(substeps);

    computeAeroForces(h, time);

    for (int s = 0; s < substeps; ++s) {
        // Verlet 积分
        for (size_t i = 0; i < pos_.size(); ++i) {
            if (invMass_[i] == 0.0f) continue;
            Vec3 v = (pos_[i] - prev_[i]) * damping;
            prev_[i] = pos_[i];
            pos_[i] += v + accel_[i] * (h * h);
        }

        // 约束迭代
        for (int it = 0; it < iterations; ++it) {
            solveConstraints();
            // 抓取：把被抓的质点拉向目标
            if (grabbing && grabIndex_ >= 0) {
                pos_[grabIndex_] = grabTarget;
            }
        }

        collideSphere();

        // 硬钉住
        for (int i : pins_) pos_[i] = restPos(i % nx, i / nx);
    }
}

int ClothSim::pick(const Ray& ray, float& outT) const {
    int best = -1;
    float bestT = 1e30f;
    float bestDist = 1e30f;
    for (size_t i = 0; i < pos_.size(); ++i) {
        Vec3 toP = pos_[i] - ray.o;
        float t = dot(toP, ray.d);
        if (t <= 0.0f) continue;
        Vec3 closest = ray.o + ray.d * t;
        float d = length(pos_[i] - closest);
        if (d < bestDist && d < 0.12f && t < bestT) {
            bestDist = d;
            bestT = t;
            best = static_cast<int>(i);
        }
    }
    outT = bestT;
    return best;
}

void ClothSim::buildMesh(Mesh& out) const {
    out.verts.clear();
    out.verts.resize(pos_.size());
    for (size_t i = 0; i < pos_.size(); ++i) {
        out.verts[i].pos = pos_[i];
        out.verts[i].uv = uv_[i];
        out.verts[i].normal = Vec3(0.0f, 0.0f, 1.0f);
        out.verts[i].color = Vec3(1.0f);
    }
    // 面积加权法线
    for (size_t k = 0; k + 2 < tris_.size(); k += 3) {
        uint32_t ia = tris_[k], ib = tris_[k + 1], ic = tris_[k + 2];
        Vec3 n = cross(out.verts[ib].pos - out.verts[ia].pos, out.verts[ic].pos - out.verts[ia].pos);
        out.verts[ia].normal += n;
        out.verts[ib].normal += n;
        out.verts[ic].normal += n;
    }
    for (auto& v : out.verts) v.normal = normalize(v.normal);
    out.tris = tris_;
}

} // namespace rl
