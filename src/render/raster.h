// RenderLab - 软件光栅化渲染器
// 特性：近平面裁剪 / 透视校正插值 / 深度缓冲 / 正交阴影贴图(PCF) / 程序化材质 / Alpha 混合
#pragma once

#include <cstdint>
#include <vector>

#include "core/image.h"
#include "core/math.h"
#include "core/texture.h"
#include "render/camera.h"

namespace rl {

extern float gTestRipple; // 调试：水面微波强度

enum class MatType {
    Diffuse,  // 漫反射（地面、石头、立柱）
    Cloth,    // 布料：双向法线 + 布纹 + 逆光透射 + 光泽
    Water,    // 水面：菲涅尔反射 + 折射染色 + 高光 + 泡沫
    Bed       // 河床：湿区焦散 + 干区沙石
};

enum class Pattern {
    None = 0,
    Checker = 1, // 棋盘
    Stripes = 2, // 条纹布料
    Rock = 3,    // fbm 沙石
};

struct Material {
    MatType type = MatType::Diffuse;
    Vec3 albedo{0.75f, 0.75f, 0.75f};
    Vec3 albedo2{0.25f, 0.25f, 0.25f};
    Pattern pattern = Pattern::None;
    float patternScale = 1.0f;
    float specPower = 48.0f;
    float specStrength = 0.2f;
    float alpha = 1.0f;
    bool twoSided = false;
    bool cullBackFace = false;
    bool receiveShadow = true;
    float deepTint = 1.0f; // 水体深度染色强度

    // 贴图（当前用于布料印花）：texScale/texOffset 把 [0,1] 的 uv 映射到贴图坐标
    const Texture* tex = nullptr;
    Vec2 texScale{1.0f, 1.0f};
    Vec2 texOffset{0.0f, 0.0f};
    float texStrength = 1.0f;
};

struct Vertex {
    Vec3 pos;
    Vec3 normal{0.0f, 1.0f, 0.0f};
    Vec2 uv;
    Vec3 color{1.0f, 1.0f, 1.0f}; // 附加通道：水面 = (深度, 流速, 0)
    Vec2 data{0.0f, 0.0f};        // 附加数据：河床 = (水深, 湿润度)
};

struct Mesh {
    std::vector<Vertex> verts;
    std::vector<uint32_t> tris;
    Material mat;
    bool castShadow = false;
};

struct Env {
    Vec3 sunDir{0.42f, 0.55f, 0.72f}; // 指向光源的单位向量
    Vec3 sunColor{3.1f, 2.75f, 2.3f};
    Vec3 skyZenith{0.16f, 0.34f, 0.62f};
    Vec3 skyHorizon{0.78f, 0.82f, 0.88f};
    Vec3 groundColor{0.16f, 0.15f, 0.14f};
    float ambient = 0.55f;
    float exposure = 1.0f;
    float time = 0.0f;
};

// 天空：背景与水面反射共用，保证反射与环境一致
Vec3 skyColor(const Vec3& dir, const Env& env, float sunGlow = 1.0f);

class Renderer {
public:
    void resize(int w, int h);
    void setShadowResolution(int res);
    void renderShadowPass(const std::vector<Mesh>& meshes, const Env& env, const Vec3& lightCenter,
                          float lightExtent);
    void render(const OrbitCamera& cam, const std::vector<Mesh>& meshes, const Env& env);
    void setThreadCount(int n) { threads_ = n < 1 ? 1 : n; }
    int threadCount() const { return threads_; }

    Image& target() { return fb_; }
    const Image& target() const { return fb_; }
    int shadowResolution() const { return shadowRes_; }
    bool shadowsEnabled = true;

private:
    Image fb_;
    std::vector<float> shadow_;
    int shadowRes_ = 1024;
    Mat4 lightVP_ = Mat4::identity();
    const Env* env_ = nullptr;
    Vec3 sunDir_{0.0f, 1.0f, 0.0f};
    bool shadowValid_ = false; // 只有本帧执行过阴影 pass 才允许采样
    int threads_ = 1;

    void rasterizeShadow(const Mesh& mesh);
    void rasterizeMesh(const Mesh& mesh, const Mat4& viewProj, const Vec3& eye, int y0, int y1);
    Vec4 shade(const Material& mat, const Vec3& P, const Vec3& N, const Vec2& uv, const Vec3& vcol,
               const Vec2& vdata, const Vec3& eye) const;
    float shadowFactor(const Vec3& P, const Vec3& N) const;
};

} // namespace rl
