#include "scenes/cloth_scene.h"

#include <cstdio>

namespace rl {

namespace {

void buildGround(Mesh& m) {
    m.verts.clear();
    m.tris.clear();
    m.mat.type = MatType::Diffuse;
    m.mat.albedo = Vec3(0.315f, 0.285f, 0.240f);
    m.mat.albedo2 = Vec3(0.175f, 0.162f, 0.145f);
    m.mat.pattern = Pattern::Rock;
    m.mat.patternScale = 6.0f;
    m.mat.specPower = 22.0f;
    m.mat.specStrength = 0.05f;
    m.mat.receiveShadow = true;

    const float y = -1.15f, s = 11.0f;
    // 逆时针（从上往下看），法线朝上
    Vec3 p[4] = {{-s, y, -s}, {-s, y, s}, {s, y, s}, {s, y, -s}};
    Vec2 uv[4] = {{-s * 0.5f, -s * 0.5f}, {-s * 0.5f, s * 0.5f}, {s * 0.5f, s * 0.5f}, {s * 0.5f, -s * 0.5f}};
    for (int i = 0; i < 4; ++i) {
        Vertex v;
        v.pos = p[i];
        v.normal = Vec3(0.0f, 1.0f, 0.0f);
        v.uv = uv[i];
        m.verts.push_back(v);
    }
    m.tris = {0, 2, 1, 0, 3, 2};
    m.castShadow = false;
}

void buildPole(Mesh& m, const Vec3& base, float radius, float height, int seg, float lean = 0.0f) {
    m.verts.clear();
    m.tris.clear();
    m.mat.type = MatType::Diffuse;
    m.mat.albedo = Vec3(0.33f, 0.34f, 0.36f);
    m.mat.specPower = 110.0f;
    m.mat.specStrength = 0.55f;
    m.mat.receiveShadow = true;
    m.castShadow = true;

    Vec3 top = base + Vec3(lean, height, 0.0f);
    for (int i = 0; i <= seg; ++i) {
        float a = static_cast<float>(i) / seg * 2.0f * kPi;
        Vec3 d(std::cos(a), 0.0f, std::sin(a));
        Vec3 n = normalize(d);

        Vertex v0;
        v0.pos = base + d * radius;
        v0.normal = n;
        v0.uv = Vec2(static_cast<float>(i) / seg, 0.0f);
        m.verts.push_back(v0);

        Vertex v1;
        v1.pos = top + d * radius;
        v1.normal = n;
        v1.uv = Vec2(static_cast<float>(i) / seg, 1.0f);
        m.verts.push_back(v1);
    }
    for (int i = 0; i < seg; ++i) {
        uint32_t a = static_cast<uint32_t>(i * 2);
        uint32_t b = a + 1;
        uint32_t c = a + 2;
        uint32_t d = a + 3;
        m.tris.insert(m.tris.end(), {a, c, b, b, c, d});
    }
}

// 任意两端的圆柱（旗杆、横杆共用）
void buildCylinder(Mesh& m, const Vec3& a, const Vec3& b, float radius, int seg) {
    m.verts.clear();
    m.tris.clear();
    m.mat.type = MatType::Diffuse;
    m.mat.albedo = Vec3(0.33f, 0.34f, 0.36f);
    m.mat.specPower = 110.0f;
    m.mat.specStrength = 0.55f;
    m.mat.receiveShadow = true;
    m.castShadow = true;

    Vec3 axis = normalize(b - a);
    Vec3 tmp = std::fabs(axis.y) < 0.9f ? Vec3(0.0f, 1.0f, 0.0f) : Vec3(1.0f, 0.0f, 0.0f);
    Vec3 e0 = normalize(cross(tmp, axis));
    Vec3 e1 = cross(axis, e0);

    for (int i = 0; i <= seg; ++i) {
        float ang = static_cast<float>(i) / seg * 2.0f * kPi;
        Vec3 d = e0 * std::cos(ang) + e1 * std::sin(ang);
        Vertex v0, v1;
        v0.pos = a + d * radius;
        v0.normal = d;
        v0.uv = Vec2(static_cast<float>(i) / seg, 0.0f);
        v1.pos = b + d * radius;
        v1.normal = d;
        v1.uv = Vec2(static_cast<float>(i) / seg, 1.0f);
        m.verts.push_back(v0);
        m.verts.push_back(v1);
    }
    for (int i = 0; i < seg; ++i) {
        uint32_t a0 = static_cast<uint32_t>(i * 2);
        uint32_t b0 = a0 + 1;
        uint32_t c0 = a0 + 2;
        uint32_t d0 = a0 + 3;
        m.tris.insert(m.tris.end(), {a0, c0, b0, b0, c0, d0});
    }
}

} // namespace

ClothScene::ClothScene() {
    env_.sunDir = normalize(Vec3(0.42f, 0.58f, 0.62f));
    env_.sunColor = Vec3(3.05f, 2.72f, 2.30f);
    env_.skyZenith = Vec3(0.095f, 0.215f, 0.47f);
    env_.skyHorizon = Vec3(0.60f, 0.66f, 0.75f);
    env_.groundColor = Vec3(0.12f, 0.115f, 0.105f);
    env_.ambient = 0.55f;
    exposure = 0.92f;

    cam_.target = Vec3(0.80f, 0.06f, 0.0f);
    cam_.yaw = 0.34f;
    cam_.pitch = 0.09f;
    cam_.dist = 2.34f;
    cam_.fovDeg = 40.0f;

    cloth_.nx = 49;
    cloth_.ny = 31;
    cloth_.width = 1.55f;
    cloth_.height = 1.0f;
    cloth_.origin = Vec3(0.0f, 0.56f, 0.0f);
    cloth_.axisU = Vec3(1.0f, 0.0f, 0.0f);
    cloth_.axisV = Vec3(0.0f, -1.0f, 0.0f);
    cloth_.sphereCenter = Vec3(0.66f, -0.30f, -0.16f);
    cloth_.sphereRadius = 0.27f;
    cloth_.sphereEnabled = false;
    cloth_.pinTopEdge = true; // 顶边挂在横杆上
    cloth_.windStrength = 2.6f;
    cloth_.windDir = Vec3(0.30f, 0.02f, 0.95f); // 风斜吹布面：柔和鼓起 + 行波
    cloth_.swingSpring = 0.0f;
    cloth_.windTurbulence = 0.40f;
    cloth_.bendStiffness = 0.28f; // 印花帆布：抗弯更强，图案不会被揉皱
    cloth_.damping = 0.962f;
    cloth_.iterations = 14;
    cloth_.substeps = 3;

    // 旗面印花：把贴图按 contain 方式铺在布面上（保持原始长宽比），
    // 空白边由 clamp 采样把贴图边缘像素向外延伸，不会出现硬边框。
    {
        std::string path;
        std::string want = gFlagTexturePath.empty() ? std::string("assets/flag.png") : gFlagTexturePath;
        bool found = findAsset(want, path);
        if (found) hasTexture_ = flagTex_.loadPNG(path);
        if (hasTexture_)
            std::printf("[cloth] 印花贴图 %s (%dx%d)\n", path.c_str(), flagTex_.w, flagTex_.h);
        else
            std::printf("[cloth] 贴图加载失败：%s (found=%d)（回退到条纹布料）\n", want.c_str(),
                        found ? 1 : 0);
    }

    clothMesh_.mat.type = MatType::Cloth;
    clothMesh_.mat.albedo = Vec3(0.935f, 0.912f, 0.872f); // 米白棉布 // 印花基色（贴图乘子）
    clothMesh_.mat.albedo2 = Vec3(0.80f, 0.755f, 0.67f);
    clothMesh_.mat.pattern = Pattern::Stripes;
    clothMesh_.mat.patternScale = 3.0f;
    clothMesh_.mat.specPower = 26.0f;
    clothMesh_.mat.specStrength = 0.07f;
    clothMesh_.mat.twoSided = true;
    clothMesh_.mat.receiveShadow = true;
    clothMesh_.castShadow = true;
    if (hasTexture_) {
        const float af = cloth_.width / cloth_.height;                              // 旗面长宽比
        const float ai = static_cast<float>(flagTex_.w) / static_cast<float>(flagTex_.h); // 图片长宽比
        const float margin = 0.94f; // 图片四周留一点布边
        float fw = 1.0f, fh = 1.0f;
        if (ai > af) fh = af / ai; else fw = ai / af;
        fw *= margin;
        fh *= margin;
        clothMesh_.mat.tex = &flagTex_;
        clothMesh_.mat.texScale = Vec2(1.0f / fw, 1.0f / fh);
        clothMesh_.mat.texStrength = 1.0f;
    }

    reset();
}

void ClothScene::reset() {
    cloth_.reset();
    planeNormal_ = normalize(cross(cloth_.axisU, cloth_.axisV));

    // 预热：让风先把旗子吹起来
    for (int i = 0; i < 90; ++i) cloth_.step(1.0f / 60.0f, i * (1.0f / 60.0f));
}

std::string ClothScene::stats() const {
    const auto& p = cloth_.positions();
    Vec3 lo(1e9f), hi(-1e9f);
    for (const auto& v : p) {
        for (int k = 0; k < 3; ++k) {
            lo[k] = std::min(lo[k], v[k]);
            hi[k] = std::max(hi[k], v[k]);
        }
    }
    char buf[160];
    std::snprintf(buf, sizeof(buf), "bbox=(%.2f %.2f %.2f)", hi.x - lo.x, hi.y - lo.y, hi.z - lo.z);
    return std::string(buf);
}

void ClothScene::update(float dt, float time, const AppInput& in) {
    applyOrbitInput(cam_, in);

    if (in.leftPressed) {
        Ray r = cam_.rayThrough(in.ndcX(), in.ndcY(), in.aspect());
        float t = 0.0f;
        int idx = cloth_.pick(r, t);
        if (idx >= 0) {
            planePoint_ = cloth_.positions()[idx];
            cloth_.setGrab(idx, planePoint_);
        }
    }
    if (in.leftReleased) cloth_.releaseGrab();

    if (cloth_.grabbing && in.leftDown) {
        Ray r = cam_.rayThrough(in.ndcX(), in.ndcY(), in.aspect());
        float t = 0.0f;
        if (rayPlane(r, planePoint_, planeNormal_, t)) {
            Vec3 p = r.o + r.d * t;
            // 限制在合理范围内，避免拽到相机后面
            p.x = clampf(p.x, -0.05f, 2.6f);
            p.y = clampf(p.y, -0.95f, 0.9f);
            p.z = clampf(p.z, -1.2f, 1.2f);
            cloth_.grabTarget = p;
        }
    }

    cloth_.step(dt, time);
}

void ClothScene::build(std::vector<Mesh>& out) {
    out.clear();
    buildGround(ground_);
    out.push_back(ground_);

    buildPole(pole_, Vec3(-0.02f, -1.15f, 0.0f), 0.032f, 2.0f, 18, 0.0f);
    out.push_back(pole_);
    buildCylinder(bar_, Vec3(-0.03f, 0.566f, 0.0f), Vec3(1.62f, 0.566f, 0.0f), 0.026f, 14);
    out.push_back(bar_);

    cloth_.buildMesh(clothMesh_);
    out.push_back(clothMesh_);
}

} // namespace rl
