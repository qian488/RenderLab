// RenderLab - 纹理：内置 PNG 解码（zlib inflate + 反滤波）+ 双线性采样
#pragma once

#include <string>
#include <vector>

#include "core/math.h"

namespace rl {

struct Texture {
    int w = 0;
    int h = 0;
    std::vector<Vec3> rgb;    // 线性空间颜色
    std::vector<float> alpha; // 乘性不透明度

    bool empty() const { return w <= 0 || h <= 0 || rgb.empty(); }

    // 只支持 8bit / 非隔行 / 无透明调色板 的 PNG（灰度、灰度+α、RGB、RGBA）
    bool loadPNG(const std::string& path);

    // uv 采用 clamp-to-edge；越界时贴图边缘向外延伸
    Vec3 sample(const Vec2& uv, float* outAlpha = nullptr) const;
};

// 在若干候选路径里找第一个存在的文件（支持从任意工作目录启动）
bool findAsset(const std::string& relPath, std::string& outPath);

} // namespace rl
