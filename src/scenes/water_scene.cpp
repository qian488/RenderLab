#include "scenes/water_scene.h"

#include <cstdio>

namespace rl {

namespace {

// 把河床几何延伸到计算域之外，避免看到"地形断头"的切边
void buildTerrainPatch(Mesh& m, const WaterSim& sim, float x0, float x1, float z0, float z1,
                       int sx, int sz, const Material& mat) {
    m.verts.clear();
    m.tris.clear();
    m.mat = mat;
    m.mat.receiveShadow = false;
    m.castShadow = false;

    const float dx = (x1 - x0) / static_cast<float>(sx);
    const float dz = (z1 - z0) / static_cast<float>(sz);
    for (int j = 0; j <= sz; ++j) {
        float z = z0 + dz * j;
        for (int i = 0; i <= sx; ++i) {
            float x = x0 + dx * i;
            Vertex v;
            v.pos = Vec3(x, sim.bedHeight(x, z), z);
            float hl = sim.bedHeight(x - dx, z), hr = sim.bedHeight(x + dx, z);
            float hd = sim.bedHeight(x, z - dz), hu = sim.bedHeight(x, z + dz);
            v.normal = normalize(Vec3(hl - hr, 2.0f * dx, hd - hu));
            v.uv = Vec2(x, z);
            v.data = Vec2(0.0f, 0.0f);
            m.verts.push_back(v);
        }
    }
    const int W = sx + 1;
    for (int j = 0; j < sz; ++j) {
        for (int i = 0; i < sx; ++i) {
            uint32_t i0 = static_cast<uint32_t>(j * W + i);
            uint32_t i1 = i0 + 1;
            uint32_t i2 = i0 + static_cast<uint32_t>(W);
            uint32_t i3 = i2 + 1;
            m.tris.insert(m.tris.end(), {i0, i2, i1, i1, i2, i3});
        }
    }
}

} // namespace

WaterScene::WaterScene() {
    env_.sunDir = normalize(Vec3(0.66f, 0.42f, -0.42f));
    env_.sunColor = Vec3(3.60f, 2.72f, 1.95f);
    env_.skyZenith = Vec3(0.055f, 0.135f, 0.335f);
    env_.skyHorizon = Vec3(0.40f, 0.455f, 0.545f);
    env_.groundColor = Vec3(0.165f, 0.150f, 0.125f);
    env_.ambient = 0.72f;
    exposure = 0.88f;

    cam_.target = Vec3(1.66f, 0.06f, 0.90f);
    cam_.yaw = -0.95f;
    cam_.pitch = 0.50f;
    cam_.dist = 2.85f;
    cam_.fovDeg = 45.0f;

    water_.nx = 132;
    water_.ny = 80;
    water_.cellSize = 0.0225f;

    bedMesh_.mat.type = MatType::Bed;
    bedMesh_.mat.albedo = Vec3(0.40f, 0.36f, 0.29f);
    bedMesh_.mat.albedo2 = Vec3(0.165f, 0.155f, 0.14f);
    bedMesh_.mat.pattern = Pattern::Rock;
    bedMesh_.mat.patternScale = 3.4f;
    bedMesh_.mat.receiveShadow = true;

    waterMesh_.mat.type = MatType::Water;
    waterMesh_.mat.specPower = 70.0f;
    waterMesh_.mat.specStrength = 0.22f;
    waterMesh_.mat.alpha = 1.0f;

    reset();
}

void WaterScene::reset() {
    water_.reset();
}

std::string WaterScene::stats() const {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "V=%.3fm3 hmax=%.3fm", water_.totalVolume(), water_.maxDepth());
    return std::string(buf);
}

void WaterScene::update(float dt, float time, const AppInput& in) {
    applyOrbitInput(cam_, in);

    if (in.leftPressed) {
        Ray r = cam_.rayThrough(in.ndcX(), in.ndcY(), in.aspect());
        // 与水面的近似平面求交（河床高程沿 x 变化，取中段近似）
        float t = 0.0f;
        if (rayPlane(r, Vec3(0.0f, 0.30f, 0.0f), Vec3(0.0f, 1.0f, 0.0f), t)) {
            Vec3 p = r.o + r.d * t;
            if (p.x > 0.02f && p.x < water_.domainX() && p.z > 0.02f && p.z < water_.domainZ()) {
                water_.splash(p.x, p.z, 0.13f, 0.055f);
            }
        }
    }

    water_.step(dt, time);
}

void WaterScene::build(std::vector<Mesh>& out) {
    out.clear();
    if (getenv("RENDERLAB_DUMPFIELD")) {
        Image img;
        img.resize(water_.nx, water_.ny);
        float mx = 1e-5f;
        for (int y = 0; y < water_.ny; ++y)
            for (int x = 0; x < water_.nx; ++x) mx = std::max(mx, water_.depthAt(x, y));
        for (int y = 0; y < water_.ny; ++y)
            for (int x = 0; x < water_.nx; ++x) {
                float d = water_.depthAt(x, y) / mx;
                bool wet = water_.depthAt(x, y) > 0.0015f;
                img.at(x, water_.ny - 1 - y) = wet ? Vec3(0.1f + d, 0.4f + 0.6f * d, 1.0f) : Vec3(0.0f);
            }
        img.saveBMP("out/field.bmp", 1.0f);
    }
    if (!water_.buildMeshes(waterMesh_, bedMesh_)) return;
    bedMesh_.castShadow = false;
    waterMesh_.castShadow = false;

    const float L = water_.cellSize;
    const float maxX = (water_.nx - 1) * L;
    const float maxZ = (water_.ny - 1) * L;
    const int nz = water_.ny - 1;
    const int nx = water_.nx - 1;

    buildTerrainPatch(apronUp_, water_, -4.0f, 0.0f, -4.0f, maxZ + 4.0f, 18, nz + 32, bedMesh_.mat);
    buildTerrainPatch(apronDown_, water_, maxX, maxX + 5.0f, -4.0f, maxZ + 4.0f, 20, nz + 32,
                      bedMesh_.mat);
    buildTerrainPatch(apronLeft_, water_, 0.0f, maxX, -4.0f, 0.0f, nx, 26, bedMesh_.mat);
    buildTerrainPatch(apronRight_, water_, 0.0f, maxX, maxZ, maxZ + 4.0f, nx, 26, bedMesh_.mat);

    out.push_back(apronUp_);
    out.push_back(apronDown_);
    out.push_back(apronLeft_);
    out.push_back(apronRight_);
    out.push_back(bedMesh_);
    if (!gDebugSkipWater) out.push_back(waterMesh_);
}

} // namespace rl
