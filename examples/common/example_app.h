#pragma once

#include "gekkophysics.h"
#include "raylib.h"
#include "raylib_debug_draw.h"

#include <string>
#include <vector>

namespace Examples {

constexpr int WIDTH = 960;
constexpr int HEIGHT = 540;

// Command line: --screenshot <path> --frames <n> saves frame n to path and exits.
class App {
  public:
    App(int argc, char** argv, const char* title);
    ~App();

    std::string Option(const char* name, const char* fallback) const;
    int Option(const char* name, int fallback) const;

    bool Running() const;
    GekkoWorldEvent** Step(GekkoWorld* world, int* count);
    double StepMicroseconds() const;

    void BeginFrame();
    // Call between BeginMode3D and EndMode3D.
    void DrawWorld(GekkoWorld* world);
    void DrawHud(const std::vector<std::string>& lines);
    void EndFrame();

    RaylibDebugDraw debug_draw;
    bool draw_contacts = false;

  private:
    std::vector<std::string> _args;
    std::string _screenshot;
    int _frames = 0;
    int _frame = 0;
    double _step_microseconds = 0;
};

int AddBody(GekkoWorld* world, const GekkoBodyConfig& body, const GekkoShapeConfig& shape);
int ContactCount(GekkoWorld* world);

class OrbitCamera {
  public:
    Vector3 target = {0, 0, 0};
    float distance = 20;
    float yaw = 30;
    float pitch = 25;
    // A planar camera looks down -z with an orthographic projection and does not rotate.
    bool planar = false;

    // Right mouse drag rotates, the wheel zooms.
    Camera3D Update();
};

} // namespace Examples
