// RenderLab - 线性颜色帧缓冲 + BMP 导出
#pragma once

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "core/math.h"

namespace rl {

// ACES 近似色调映射 + sRGB 编码，把线性 HDR 颜色压到 [0,1]
inline Vec3 tonemapACES(const Vec3& c, float exposure = 1.0f) {
    Vec3 x = c * exposure;
    const float a = 2.51f, b = 0.03f, cc = 2.43f, d = 0.59f, e = 0.14f;
    Vec3 num = x * (x * a + Vec3(b));
    Vec3 den = x * (x * cc + Vec3(d)) + Vec3(e);
    return {saturatef(num.x / den.x), saturatef(num.y / den.y), saturatef(num.z / den.z)};
}

inline uint8_t linearToSRGB8(float v) {
    float s = v <= 0.0031308f ? v * 12.92f : 1.055f * std::pow(v, 1.0f / 2.4f) - 0.055f;
    return static_cast<uint8_t>(saturatef(s) * 255.0f + 0.5f);
}

// 逐像素调用 pow 太慢，用 1024 级查找表代替
inline const uint8_t* srgbLUT() {
    static uint8_t lut[1025];
    static bool init = false;
    if (!init) {
        for (int i = 0; i <= 1024; ++i) lut[i] = linearToSRGB8(i / 1024.0f);
        init = true;
    }
    return lut;
}

inline uint8_t toSRGB8Fast(float v) {
    int i = static_cast<int>(saturatef(v) * 1024.0f + 0.5f);
    return srgbLUT()[i];
}

struct Image {
    int w = 0, h = 0;
    std::vector<Vec3> color;  // 线性 HDR
    std::vector<float> depth; // [0,1] 非线性深度（越小越近）

    void resize(int nw, int nh) {
        if (nw == w && nh == h) return;
        w = nw;
        h = nh;
        color.assign(static_cast<size_t>(w) * h, Vec3(0.0f));
        depth.assign(static_cast<size_t>(w) * h, 1.0f);
    }

    void clear(const Vec3& c, float d = 1.0f) {
        std::fill(color.begin(), color.end(), c);
        std::fill(depth.begin(), depth.end(), d);
    }

    Vec3& at(int x, int y) { return color[static_cast<size_t>(y) * w + x]; }
    const Vec3& at(int x, int y) const { return color[static_cast<size_t>(y) * w + x]; }

    // 线性颜色 -> BGRA8（供 Win32 DIB 使用），自动做色调映射
    void toBGRA(std::vector<uint32_t>& out, float exposure = 1.0f) const {
        out.resize(static_cast<size_t>(w) * h);
        for (size_t i = 0; i < out.size(); ++i) {
            Vec3 c = tonemapACES(color[i], exposure);
            uint32_t r = toSRGB8Fast(c.x);
            uint32_t g = toSRGB8Fast(c.y);
            uint32_t b = toSRGB8Fast(c.z);
            out[i] = (0xFFu << 24) | (r << 16) | (g << 8) | b;
        }
    }

    // 24 位 BMP（自底向上），无外部依赖
    bool saveBMP(const std::string& path, float exposure = 1.0f) const {
        FILE* f = std::fopen(path.c_str(), "wb");
        if (!f) return false;

        int rowBytes = w * 3;
        int pad = (4 - (rowBytes % 4)) % 4;
        int dataSize = (rowBytes + pad) * h;
        int fileSize = 54 + dataSize;

        uint8_t header[54] = {0};
        header[0] = 'B';
        header[1] = 'M';
        auto put32 = [&](int off, uint32_t v) {
            header[off + 0] = static_cast<uint8_t>(v & 0xFF);
            header[off + 1] = static_cast<uint8_t>((v >> 8) & 0xFF);
            header[off + 2] = static_cast<uint8_t>((v >> 16) & 0xFF);
            header[off + 3] = static_cast<uint8_t>((v >> 24) & 0xFF);
        };
        put32(2, static_cast<uint32_t>(fileSize));
        put32(10, 54);
        put32(14, 40);
        put32(18, static_cast<uint32_t>(w));
        put32(22, static_cast<uint32_t>(h));
        header[26] = 1;  // planes
        header[28] = 24; // bpp
        put32(34, static_cast<uint32_t>(dataSize));
        put32(38, 2835);
        put32(42, 2835);
        std::fwrite(header, 1, 54, f);

        std::vector<uint8_t> row(static_cast<size_t>(rowBytes) + pad, 0);
        for (int y = h - 1; y >= 0; --y) {
            for (int x = 0; x < w; ++x) {
                Vec3 c = tonemapACES(at(x, y), exposure);
                row[x * 3 + 0] = toSRGB8Fast(c.z);
                row[x * 3 + 1] = toSRGB8Fast(c.y);
                row[x * 3 + 2] = toSRGB8Fast(c.x);
            }
            std::fwrite(row.data(), 1, row.size(), f);
        }
        std::fclose(f);
        return true;
    }
};

} // namespace rl
