// RenderLab - 入口：Win32 窗口实时预览 + 无界面离线渲染模式
#include <windows.h>
#include <windowsx.h>

#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "core/image.h"
#include "render/raster.h"
#include "scenes/cloth_scene.h"
#include "scenes/water_scene.h"

using namespace rl;

bool rl::gDebugSkipWater = false;
std::string rl::gFlagTexturePath;

// ---------------------------------------------------------------- 参数
struct Args {
    std::string scene = "cloth";
    int frames = 0; // > 0 表示离线渲染帧数
    std::string outDir = "out";
    int width = 960;
    int height = 600;
    int stride = 1;
    float warmup = 0.0f; // 离线模式下先模拟的秒数
    bool list = false;
    bool overrideCam = false;
    float yaw = 0.0f, pitch = 0.0f, dist = 0.0f;
    int threads = 0;
};

static Args parseArgs(int argc, char** argv) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        std::string s = argv[i];
        auto next = [&](const char* def) -> std::string {
            if (i + 1 < argc) return argv[++i];
            return def;
        };
        if (s == "--scene") a.scene = next("cloth");
        else if (s == "--frames") a.frames = std::atoi(next("0").c_str());
        else if (s == "--out") a.outDir = next("out");
        else if (s == "--size") {
            std::string v = next("960x600");
            int w = 0, h = 0;
            if (std::sscanf(v.c_str(), "%dx%d", &w, &h) == 2) {
                a.width = w;
                a.height = h;
            }
        } else if (s == "--stride") a.stride = std::max(1, std::atoi(next("1").c_str()));
        else if (s == "--warmup") a.warmup = static_cast<float>(std::atof(next("0").c_str()));
        else if (s == "--list") a.list = true;
        else if (s == "--yaw") { a.yaw = static_cast<float>(std::atof(next("0").c_str())); a.overrideCam = true; }
        else if (s == "--pitch") { a.pitch = static_cast<float>(std::atof(next("0").c_str())); a.overrideCam = true; }
        else if (s == "--no-water") rl::gDebugSkipWater = true;
        else if (s == "--flag") rl::gFlagTexturePath = next("");
        else if (s == "--ripple") rl::gTestRipple = static_cast<float>(std::atof(next("0.3").c_str()));
        else if (s == "--threads") a.threads = std::atoi(next("0").c_str());
        else if (s == "--dist") { a.dist = static_cast<float>(std::atof(next("0").c_str())); a.overrideCam = true; }
    }
    return a;
}

static std::vector<std::unique_ptr<IScene>> makeScenes() {
    std::vector<std::unique_ptr<IScene>> v;
    v.emplace_back(new ClothScene());
    v.emplace_back(new WaterScene());
    return v;
}

static int findScene(const std::vector<std::unique_ptr<IScene>>& scenes, const std::string& name) {
    for (size_t i = 0; i < scenes.size(); ++i) {
        std::string n = scenes[i]->name();
        for (auto& c : n) c = static_cast<char>(std::tolower(c));
        std::string q = name;
        for (auto& c : q) c = static_cast<char>(std::tolower(c));
        if (n == q) return static_cast<int>(i);
    }
    return -1;
}

// ---------------------------------------------------------------- 离线渲染
static int runOffline(const Args& args) {
    auto scenes = makeScenes();
    int idx = findScene(scenes, args.scene);
    if (idx < 0) {
        std::fprintf(stderr, "unknown scene: %s\n", args.scene.c_str());
        return 1;
    }
    IScene* scene = scenes[idx].get();

    Renderer renderer;
    renderer.resize(args.width, args.height);
    renderer.setShadowResolution(1024);
    int hwThreads = static_cast<int>(std::thread::hardware_concurrency());
    renderer.setThreadCount(args.threads > 0 ? args.threads
                                             : std::max(1, std::min(8, hwThreads)));

    CreateDirectoryA(args.outDir.c_str(), nullptr);

    if (args.overrideCam) {
        OrbitCamera& c = scene->camera();
        if (args.yaw != 0.0f || args.pitch != 0.0f) {
            c.yaw = args.yaw;
            c.pitch = args.pitch;
        }
        if (args.dist > 0.0f) c.dist = args.dist;
    }

    const float dt = 1.0f / 60.0f;
    float time = 0.0f;
    for (int w = 0; w < static_cast<int>(args.warmup * 60.0f); ++w) {
        AppInput in;
        in.width = args.width;
        in.height = args.height;
        scene->update(dt, time, in);
        time += dt;
    }

    std::vector<Mesh> meshes;
    auto t0 = std::chrono::high_resolution_clock::now();
    int written = 0;

    for (int f = 0; f < args.frames; ++f) {
        AppInput in;
        in.width = args.width;
        in.height = args.height;
        scene->update(dt, time, in);
        time += dt;

        scene->build(meshes);
        Env env = scene->env();
        env.time = time;
        if (scene->needsShadowPass())
            renderer.renderShadowPass(meshes, env, scene->shadowCenter(), scene->shadowExtent());
        renderer.render(scene->camera(), meshes, env);

        if (f % args.stride == 0) {
            char name[512];
            std::snprintf(name, sizeof(name), "%s/%s_%04d.bmp", args.outDir.c_str(),
                          args.scene.c_str(), f);
            renderer.target().saveBMP(name, scene->exposure);
            ++written;
        }
        if ((f + 1) % 30 == 0)
            std::printf("  frame %d/%d  %s\n", f + 1, args.frames, scene->stats().c_str());
    }

    auto t1 = std::chrono::high_resolution_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    std::printf("[%s] %d frames -> %s/  (%.2f ms/frame, %.1f fps, %d threads)\n", scene->name(),
                written, args.outDir.c_str(), ms / std::max(1, args.frames),
                1000.0 * args.frames / std::max(1e-6, ms), renderer.threadCount());
    return 0;
}

// ---------------------------------------------------------------- 窗口程序
struct AppState {
    Renderer renderer;
    std::vector<std::unique_ptr<IScene>> scenes;
    int current = 0;
    int width = 960, height = 600;

    std::vector<uint32_t> pixels;
    BITMAPINFO bmi{};
    HDC memDC = nullptr;
    HBITMAP dib = nullptr;
    HGDIOBJ oldObj = nullptr;

    bool running = true;
    bool paused = false;
    float time = 0.0f;

    bool keyDown[256] = {false};
    bool keyHit[256] = {false};

    AppInput input;
    float mouseAccX = 0.0f, mouseAccY = 0.0f;
    int shotIndex = 0;

    std::vector<Mesh> meshes;
};

static AppState* g_app = nullptr;

static void createDib(AppState* app, HWND hwnd) {
    if (app->dib) {
        if (app->memDC) {
            SelectObject(app->memDC, app->oldObj);
            DeleteDC(app->memDC);
            app->memDC = nullptr;
        }
        DeleteObject(app->dib);
        app->dib = nullptr;
    }
    HDC hdc = GetDC(hwnd);
    app->memDC = CreateCompatibleDC(hdc);

    ZeroMemory(&app->bmi, sizeof(app->bmi));
    app->bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    app->bmi.bmiHeader.biWidth = app->width;
    app->bmi.bmiHeader.biHeight = -app->height; // 自顶向下
    app->bmi.bmiHeader.biPlanes = 1;
    app->bmi.bmiHeader.biBitCount = 32;
    app->bmi.bmiHeader.biCompression = BI_RGB;

    void* bits = nullptr;
    app->dib = CreateDIBSection(hdc, &app->bmi, DIB_RGB_COLORS, &bits, nullptr, 0);
    app->oldObj = SelectObject(app->memDC, app->dib);
    app->pixels.assign(static_cast<size_t>(app->width) * app->height, 0xFF000000u);
    ReleaseDC(hwnd, hdc);

    app->renderer.resize(app->width, app->height);
}

static void handleKey(AppState* app, WPARAM vk) {
    if (vk == VK_ESCAPE) {
        app->running = false;
        return;
    }
    if (vk == VK_TAB) {
        app->current = (app->current + 1) % static_cast<int>(app->scenes.size());
        app->scenes[app->current]->reset();
        return;
    }
    if (vk == '1' || vk == '2' || vk == '3' || vk == '4') {
        int i = static_cast<int>(vk - '1');
        if (i < static_cast<int>(app->scenes.size())) {
            app->current = i;
            app->scenes[app->current]->reset();
        }
        return;
    }
    if (vk == 'R') {
        app->scenes[app->current]->reset();
        return;
    }
    if (vk == 'P') {
        app->paused = !app->paused;
        return;
    }
    if (vk == 'S') {
        char name[256];
        std::snprintf(name, sizeof(name), "out/shot_%03d.bmp", app->shotIndex++);
        CreateDirectoryA("out", nullptr);
        app->renderer.target().saveBMP(name, app->scenes[app->current]->exposure);
        std::printf("saved %s\n", name);
        return;
    }
}

static LRESULT CALLBACK wndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    AppState* app = g_app;
    switch (msg) {
    case WM_CLOSE:
        if (app) app->running = false;
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    case WM_KEYDOWN:
        if (app && !(lp & (1 << 30))) {
            if (wp < 256) {
                app->keyDown[wp] = true;
                app->keyHit[wp] = true;
            }
            handleKey(app, wp);
        }
        return 0;
    case WM_KEYUP:
        if (app && wp < 256) app->keyDown[wp] = false;
        return 0;
    case WM_LBUTTONDOWN:
        if (app) {
            app->input.leftDown = true;
            app->input.leftPressed = true;
            SetCapture(hwnd);
        }
        return 0;
    case WM_LBUTTONUP:
        if (app) {
            app->input.leftDown = false;
            app->input.leftReleased = true;
            ReleaseCapture();
        }
        return 0;
    case WM_RBUTTONDOWN:
        if (app) {
            app->input.rightDown = true;
            SetCapture(hwnd);
        }
        return 0;
    case WM_RBUTTONUP:
        if (app) app->input.rightDown = false;
        return 0;
    case WM_MOUSEMOVE:
        if (app) {
            float mx = static_cast<float>(GET_X_LPARAM(lp));
            float my = static_cast<float>(GET_Y_LPARAM(lp));
            app->mouseAccX += mx - app->input.mx;
            app->mouseAccY += my - app->input.my;
            app->input.mx = mx;
            app->input.my = my;
        }
        return 0;
    case WM_MOUSEWHEEL:
        if (app) app->input.wheel += static_cast<float>(GET_WHEEL_DELTA_WPARAM(wp)) / 120.0f;
        return 0;
    case WM_SIZE:
        if (app && wp != SIZE_MINIMIZED) {
            int nw = LOWORD(lp), nh = HIWORD(lp);
            if (nw > 0 && nh > 0 && (nw != app->width || nh != app->height)) {
                app->width = nw;
                app->height = nh;
                createDib(app, hwnd);
            }
        }
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

static int runWindow(const Args& args) {
    SetProcessDPIAware();

    AppState app;
    g_app = &app;
    app.width = 1100;
    app.height = 660;
    app.scenes = makeScenes();
    int idx = findScene(app.scenes, args.scene);
    app.current = idx >= 0 ? idx : 0;

    HINSTANCE hinst = GetModuleHandleW(nullptr);
    const wchar_t* cls = L"RenderLabWindow";

    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
    wc.lpfnWndProc = wndProc;
    wc.hInstance = hinst;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = (HBRUSH)GetStockObject(BLACK_BRUSH);
    wc.lpszClassName = cls;
    RegisterClassExW(&wc);

    RECT r{0, 0, app.width, app.height};
    AdjustWindowRect(&r, WS_OVERLAPPEDWINDOW, FALSE);
    HWND hwnd = CreateWindowExW(0, cls, L"RenderLab", WS_OVERLAPPEDWINDOW, CW_USEDEFAULT,
                                CW_USEDEFAULT, r.right - r.left, r.bottom - r.top, nullptr,
                                nullptr, hinst, nullptr);
    if (!hwnd) {
        std::fprintf(stderr, "CreateWindow failed\n");
        return 1;
    }
    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);

    app.renderer.resize(app.width, app.height);
    app.renderer.setShadowResolution(1024);
    int hwThreads = static_cast<int>(std::thread::hardware_concurrency());
    app.renderer.setThreadCount(std::max(1, std::min(8, hwThreads)));
    std::printf("  渲染线程: %d\n", app.renderer.threadCount());
    createDib(&app, hwnd);

    std::printf("RenderLab | 场景: %s\n", app.scenes[app.current]->name());
    std::printf("  1/2 切换场景  Tab 下一个  R 重置  P 暂停  S 截图  Esc 退出\n");
    std::printf("  %s\n", app.scenes[app.current]->note());

    auto last = std::chrono::high_resolution_clock::now();
    double fpsTimer = 0.0;
    int fpsFrames = 0;

    while (app.running) {
        MSG msg;
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                app.running = false;
                break;
            }
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        if (!app.running) break;

        auto now = std::chrono::high_resolution_clock::now();
        float dt = std::chrono::duration<float>(now - last).count();
        last = now;
        dt = clampf(dt, 0.0f, 0.1f);

        IScene* scene = app.scenes[app.current].get();

        app.input.width = app.width;
        app.input.height = app.height;
        app.input.dmx = app.mouseAccX;
        app.input.dmy = app.mouseAccY;
        app.mouseAccX = app.mouseAccY = 0.0f;
        for (int i = 0; i < 256; ++i) app.input.keys[i] = app.keyDown[i];

        if (!app.paused) app.time += dt;
        scene->update(app.paused ? 0.0f : dt, app.time, app.input);

        scene->build(app.meshes);
        Env env = scene->env();
        env.time = app.time;
        if (scene->needsShadowPass())
            app.renderer.renderShadowPass(app.meshes, env, scene->shadowCenter(),
                                          scene->shadowExtent());
        app.renderer.render(scene->camera(), app.meshes, env);

        app.renderer.target().toBGRA(app.pixels, scene->exposure);

        BITMAPINFO bmi = app.bmi;
        SetDIBitsToDevice(app.memDC, 0, 0, static_cast<DWORD>(app.width),
                          static_cast<DWORD>(app.height), 0, 0, 0,
                          static_cast<UINT>(app.height), app.pixels.data(), &bmi, DIB_RGB_COLORS);

        HDC hdc = GetDC(hwnd);
        BitBlt(hdc, 0, 0, app.width, app.height, app.memDC, 0, 0, SRCCOPY);
        ReleaseDC(hwnd, hdc);

        // 标题栏统计
        fpsTimer += dt;
        ++fpsFrames;
        if (fpsTimer > 0.5) {
            wchar_t title[256];
            std::swprintf(title, 256, L"RenderLab  |  %hs  |  %.1f fps  |  %dx%d", scene->name(),
                          fpsFrames / fpsTimer, app.width, app.height);
            SetWindowTextW(hwnd, title);
            fpsTimer = 0.0;
            fpsFrames = 0;
        }

        // 清理一次性事件
        app.input.leftPressed = false;
        app.input.leftReleased = false;
        app.input.wheel = 0.0f;
        app.input.dmx = app.input.dmy = 0.0f;
        for (int i = 0; i < 256; ++i) app.keyHit[i] = false;

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (app.dib) {
        SelectObject(app.memDC, app.oldObj);
        DeleteDC(app.memDC);
        DeleteObject(app.dib);
    }
    g_app = nullptr;
    return 0;
}

int main(int argc, char** argv) {
    // 源码与字符串都是 UTF-8，把控制台也切到 UTF-8，避免中文提示变乱码
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);

    Args args = parseArgs(argc, argv);

    if (args.list) {
        auto scenes = makeScenes();
        for (auto& s : scenes) std::printf("%-10s %s\n", s->name(), s->note());
        return 0;
    }
    if (args.frames > 0) return runOffline(args);
    return runWindow(args);
}
