#include "example_app.h"

#include "raymath.h"
#include "rlgl.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>

namespace Examples {
namespace {

constexpr int HUD_FONT_SIZE = 20;
constexpr int HUD_LINE_HEIGHT = 28;
constexpr int HUD_PADDING = 12;

} // namespace

App::App(int argc, char** argv, const char* title) : _args(argv + 1, argv + argc) {
    _screenshot = Option("--screenshot", "");
    _frames = Option("--frames", 300);
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    SetTraceLogLevel(LOG_WARNING);
    InitWindow(WIDTH, HEIGHT, title);
    SetTargetFPS(60);
}

App::~App() {
    CloseWindow();
}

std::string App::Option(const char* name, const char* fallback) const {
    for (size_t i = 0; i + 1 < _args.size(); i++) {
        if (_args[i] == name) {
            return _args[i + 1];
        }
    }
    return fallback;
}

int App::Option(const char* name, int fallback) const {
    std::string value = Option(name, "");
    return value.empty() ? fallback : std::atoi(value.c_str());
}

bool App::Running() const {
    return !WindowShouldClose() && (_screenshot.empty() || _frame < _frames);
}

GekkoWorldEvent** App::Step(GekkoWorld* world, int* count) {
    auto start = std::chrono::steady_clock::now();
    GekkoWorldEvent** events = gekko_world_step(world, count);
    auto end = std::chrono::steady_clock::now();
    double microseconds = std::chrono::duration<double, std::micro>(end - start).count();
    _step_microseconds =
        _step_microseconds == 0 ? microseconds : _step_microseconds * 0.95 + microseconds * 0.05;
    return events;
}

double App::StepMicroseconds() const {
    return _step_microseconds;
}

void App::BeginFrame() {
    if (IsKeyPressed(KEY_C)) {
        draw_contacts = !draw_contacts;
    }
    BeginDrawing();
    ClearBackground(RAYWHITE);
}

void App::DrawWorld(GekkoWorld* world) {
    GekkoDebugDraw shapes = debug_draw.Shapes();
    rlDrawRenderBatchActive();
    rlDisableDepthMask();
    gekko_world_debug_draw(world, &shapes, false);
    rlDrawRenderBatchActive();
    rlEnableDepthMask();
    if (draw_contacts) {
        GekkoDebugDraw contacts = debug_draw.Contacts();
        rlDrawRenderBatchActive();
        rlDisableDepthTest();
        gekko_world_debug_draw(world, &contacts, true);
        rlDrawRenderBatchActive();
        rlEnableDepthTest();
    }
}

void App::DrawHud(const std::vector<std::string>& lines) {
    std::vector<std::string> all;
    char step[64];
    std::snprintf(step, sizeof(step), "step %.1f us", _step_microseconds);
    all.push_back(step);
    all.insert(all.end(), lines.begin(), lines.end());
    all.push_back(draw_contacts ? "C: hide contacts" : "C: show contacts");

    int width = 0;
    for (const std::string& line : all) {
        width = std::max(width, MeasureText(line.c_str(), HUD_FONT_SIZE));
    }
    int height =
        int(all.size()) * HUD_LINE_HEIGHT + HUD_PADDING * 2 - HUD_LINE_HEIGHT + HUD_FONT_SIZE;
    DrawRectangle(8, 8, width + HUD_PADDING * 2, height, Fade(BLACK, 0.75f));
    for (size_t i = 0; i < all.size(); i++) {
        DrawText(all[i].c_str(),
                 8 + HUD_PADDING,
                 8 + HUD_PADDING + int(i) * HUD_LINE_HEIGHT,
                 HUD_FONT_SIZE,
                 i == 0 ? GOLD : WHITE);
    }
}

void App::EndFrame() {
    _frame++;
    if (!_screenshot.empty() && _frame == _frames) {
        rlDrawRenderBatchActive();
        Image image = LoadImageFromScreen();
        ExportImage(image, _screenshot.c_str());
        UnloadImage(image);
    }
    EndDrawing();
}

int AddBody(GekkoWorld* world, const GekkoBodyConfig& body, const GekkoShapeConfig& shape) {
    int id = gekko_body_create(world, &body);
    gekko_shape_add(world, id, &shape);
    return id;
}

int ContactCount(GekkoWorld* world) {
    int count = 0;
    gekko_world_contacts(world, &count);
    return count;
}

Camera3D OrbitCamera::Update() {
    distance *= 1.0f - GetMouseWheelMove() * 0.1f;
    if (!planar && IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
        Vector2 delta = GetMouseDelta();
        yaw -= delta.x * 0.3f;
        pitch = Clamp(pitch + delta.y * 0.3f, -89.0f, 89.0f);
    }

    Camera3D camera = {};
    camera.target = target;
    camera.up = {0, 1, 0};
    if (planar) {
        camera.position = {target.x, target.y, target.z + 100};
        camera.fovy = distance;
        camera.projection = CAMERA_ORTHOGRAPHIC;
    } else {
        float yaw_radians = yaw * DEG2RAD;
        float pitch_radians = pitch * DEG2RAD;
        camera.position = {target.x + distance * cosf(pitch_radians) * sinf(yaw_radians),
                           target.y + distance * sinf(pitch_radians),
                           target.z + distance * cosf(pitch_radians) * cosf(yaw_radians)};
        camera.fovy = 45;
        camera.projection = CAMERA_PERSPECTIVE;
    }
    return camera;
}

} // namespace Examples
