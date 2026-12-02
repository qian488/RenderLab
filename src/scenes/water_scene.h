// RenderLab - 水流实验场景
#pragma once

#include "scenes/scene.h"
#include "sim/water.h"

namespace rl {

class WaterScene : public IScene {
public:
    WaterScene();

    const char* name() const override { return "Water"; }
    const char* note() const override { return "左键点击水面推动水流 / 右键旋转 / 滚轮缩放 / R 重置"; }

    void reset() override;
    void update(float dt, float time, const AppInput& in) override;
    void build(std::vector<Mesh>& out) override;

    std::string stats() const override;

    Env env() const override { return env_; }
    OrbitCamera& camera() override { return cam_; }
    bool needsShadowPass() const override { return false; }

    WaterSim& sim() { return water_; }

private:
    WaterSim water_;
    OrbitCamera cam_;
    Env env_;
    Mesh waterMesh_, bedMesh_;
    Mesh apronUp_, apronDown_, apronLeft_, apronRight_;
};

} // namespace rl
