// RenderLab - 布料模拟
// 方法：Verlet 积分 + Position Based Dynamics 约束投影（结构/剪切/弯曲）
// 风载荷：按三角面法线计算气动压力（相对风速的平方），比逐点均匀加力更自然
#pragma once

#include <vector>

#include "core/math.h"
#include "render/raster.h"

namespace rl {

class ClothSim {
public:
    // 网格分辨率
    int nx = 41, ny = 27;
    float width = 1.5f;
    float height = 1.0f;

    Vec3 origin{0.0f, 0.55f, 0.0f};
    Vec3 axisU{1.0f, 0.0f, 0.0f};
    Vec3 axisV{0.0f, -1.0f, 0.0f};

    float gravity = -9.81f;
    float damping = 0.965f;      // 速度保留系数
    float windStrength = 9.0f;   // 风速 (m/s)
    Vec3 windDir{1.0f, 0.0f, 0.22f}; // 主流风向（会归一化）
    float windTurbulence = 0.62f;
    float airDensity = 1.2f;     // 空气密度
    float dragCoeff = 1.15f;     // 阻力系数
    float surfaceDensity = 0.19f; // 面料面密度 kg/m^2
    float bendStiffness = 0.10f; // 抗弯刚度（印花布/帆布更硬）
    float swingSpring = 0.0f;    // 绕杆摆角的回复强度（挂环摩擦/自重）
    bool pinTopEdge = false;     // 顶边一并固定（横杆挂旗）
    int substeps = 3;
    int iterations = 10;

    // 碰撞球（布料会披在它上面）
    Vec3 sphereCenter{0.62f, -0.18f, -0.12f};
    float sphereRadius = 0.26f;
    bool sphereEnabled = true;

    // 鼠标抓取
    bool grabbing = false;
    Vec3 grabTarget{0.0f, 0.0f, 0.0f};
    float grabRadius = 0.16f;

    void reset();
    void step(float dt, float time);
    void buildMesh(Mesh& out) const;

    int pinCount() const { return static_cast<int>(pins_.size()); }
    const std::vector<Vec3>& positions() const { return pos_; }
    Vec3 positionAt(int x, int y) const { return pos_[static_cast<size_t>(y) * nx + x]; }

    // 拾取：返回与给定射线最近的质点索引，-1 表示未命中
    int pick(const Ray& ray, float& outT) const;
    void setGrab(int idx, const Vec3& target) {
        if (idx < 0) return;
        grabbing = true;
        grabIndex_ = idx;
        grabTarget = target;
    }
    void releaseGrab() { grabbing = false; grabIndex_ = -1; }

private:
    struct Constraint {
        int a, b;
        float rest;
        float stiff;
    };

    std::vector<Vec3> pos_, prev_, accel_;
    std::vector<float> invMass_;
    std::vector<Vec2> uv_;
    std::vector<uint32_t> tris_;
    std::vector<Constraint> cons_;
    std::vector<int> pins_;
    int grabIndex_ = -1;

    Vec3 restPos(int x, int y) const;
    Vec3 windAt(const Vec3& p, float t) const;
    void computeAeroForces(float dt, float t);
    void solveConstraints();
    void collideSphere();
};

} // namespace rl
