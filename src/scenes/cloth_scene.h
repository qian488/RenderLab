// RenderLab - 布料实验场景
#pragma once

#include "core/texture.h"
#include "scenes/scene.h"
#include "sim/cloth.h"

namespace rl {

class ClothScene : public IScene {
public:
    ClothScene();

    const char* name() const override { return "Cloth"; }
    const char* note() const override { return "左键拖拽布料 / 右键旋转 / 滚轮缩放 / R 重置"; }

    void reset() override;
    void update(float dt, float time, const AppInput& in) override;
    void build(std::vector<Mesh>& out) override;

    std::string stats() const override;

    Env env() const override { return env_; }
    OrbitCamera& camera() override { return cam_; }
    bool needsShadowPass() const override { return true; }
    Vec3 shadowCenter() const override { return Vec3(0.78f, -0.02f, 0.0f); }
    float shadowExtent() const override { return 1.85f; }

    ClothSim& cloth() { return cloth_; }

private:
    ClothSim cloth_;
    OrbitCamera cam_;
    Env env_;
    Mesh clothMesh_, ground_, pole_, bar_;
    Texture flagTex_;
    bool hasTexture_ = false;
    Vec3 planeNormal_{0.0f, 0.0f, -1.0f};
    Vec3 planePoint_{0.0f};
};

} // namespace rl
