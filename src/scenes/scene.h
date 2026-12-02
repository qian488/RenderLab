// RenderLab - 场景接口
// 新增一个渲染实验：实现 IScene，然后在 main.cpp 的注册表里加一行即可。
#pragma once

#include <string>
#include <vector>

#include "core/math.h"
#include "render/camera.h"
#include "render/raster.h"

namespace rl {

extern bool gDebugSkipWater;      // 调试：跳过水面网格
extern std::string gFlagTexturePath; // 旗面印花贴图路径（空 = 默认 assets/flag.png）

struct AppInput {
    float mx = 0.0f, my = 0.0f; // 当前鼠标像素坐标
    float dmx = 0.0f, dmy = 0.0f;
    bool leftDown = false, rightDown = false;
    bool leftPressed = false, leftReleased = false;
    float wheel = 0.0f;
    int width = 960, height = 600;
    bool keys[256] = {false};

    bool key(int vk) const { return vk >= 0 && vk < 256 && keys[vk]; }

    // 屏幕坐标 -> NDC
    float ndcX() const { return (mx / static_cast<float>(width)) * 2.0f - 1.0f; }
    float ndcY() const { return 1.0f - (my / static_cast<float>(height)) * 2.0f; }
    float aspect() const { return static_cast<float>(width) / static_cast<float>(height); }
};

class IScene {
public:
    virtual ~IScene() = default;

    virtual const char* name() const = 0;
    virtual const char* note() const = 0; // 控制台/标题栏提示

    virtual void reset() = 0;
    virtual void update(float dt, float time, const AppInput& in) = 0;
    virtual void build(std::vector<Mesh>& out) = 0;

    virtual Env env() const = 0;
    virtual OrbitCamera& camera() = 0;
    virtual std::string stats() const { return std::string(); }
    virtual bool needsShadowPass() const { return false; }
    virtual Vec3 shadowCenter() const { return Vec3(0.0f); }
    virtual float shadowExtent() const { return 2.0f; }

    float exposure = 1.0f;
};

// 通用轨道相机操作：右键旋转、滚轮缩放
inline void applyOrbitInput(OrbitCamera& cam, const AppInput& in) {
    if (in.rightDown) cam.orbit(-in.dmx * 0.006f, -in.dmy * 0.005f);
    if (in.wheel != 0.0f) cam.zoom(std::pow(0.90f, in.wheel));
}

} // namespace rl
