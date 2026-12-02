// RenderLab - 水流模拟
// 方法：浅水方程的高度场离散（Kass & Miller 管道模型变体）
//   - 每个格子保存 4 个方向的出流通量，由静水压差驱动，限制流出量不超过存水量 => 无条件稳定
//   - 河床高度参与"水头"计算，天然支持斜坡流动、绕流、回流
//   - 由通量导出速度场，用于泡沫与表面细节
#pragma once

#include <vector>

#include "core/math.h"
#include "render/raster.h"

namespace rl {

class WaterSim {
public:
    int nx = 120, ny = 72;
    float cellSize = 0.025f;
    float gravity = 9.81f;
    float inflow = 0.10f;    // 入口流量 m^3/s
    float flowGain = 2.0f;   // 流速增益（补偿粗网格下的坡度驱动不足）
    float friction = 1.10f;  // 河床摩擦
    float slope = 0.30f;     // 河道坡度
    float waveDamping = 0.996f;

    void reset();
    void step(float dt, float time);
    bool buildMeshes(Mesh& water, Mesh& bed) const;

    float bedHeight(float x, float z) const;
    float& depthAt(int x, int y) { return h_[static_cast<size_t>(y) * nx + x]; }
    float depthAt(int x, int y) const { return h_[static_cast<size_t>(y) * nx + x]; }
    bool valid() const { return !h_.empty(); }

    // 鼠标点击扰动：在指定位置注水，形成涟漪
    void splash(float x, float z, float radius, float amount);

    float totalVolume() const;
    float maxDepth() const;
    float domainX() const { return (nx - 1) * cellSize; }
    float domainZ() const { return (ny - 1) * cellSize; }

private:
    std::vector<float> h_;    // 水深
    std::vector<float> bed_;  // 河床高度（预计算）
    std::vector<float> head_; // 水面高程（缓存）
    std::vector<float> fR_, fL_, fU_, fD_; // 四向出流通量
    std::vector<float> u_, v_;             // 速度场（用于泡沫）

    void substep(float dt, float time);
    void precomputeBed();
    void updateHead() {
        for (size_t i = 0; i < head_.size(); ++i)
            head_[i] = bed_[i] + std::max(h_[i], 0.0f);
    }
};

} // namespace rl
