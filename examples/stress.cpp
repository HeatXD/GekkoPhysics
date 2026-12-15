#include "example_app.h"
#include "test_scenes.h"

#include <chrono>
#include <string>

using namespace GekkoPhysics;
using Clock = std::chrono::steady_clock;

namespace {

const char* SCENE_NAMES[] = {"spheres2d", "boxes2d", "mixed3d", "compound3d"};
const int SCENE_COUNT = 4;
const int COUNTS[] = {100, 250, 500, 1000, 2000, 4000};
const int COUNT_OPTIONS = 6;

struct Stats {
    double save_microseconds = 0;
    double load_microseconds = 0;
    size_t save_bytes = 0;
};

void Smooth(double& average, Clock::duration duration) {
    double microseconds = std::chrono::duration<double, std::micro>(duration).count();
    average = average == 0 ? microseconds : average * 0.95 + microseconds * 0.05;
}

TestScenes::SceneKind ParseKind(const std::string& name) {
    for (int kind = 0; kind < SCENE_COUNT; kind++) {
        if (name == SCENE_NAMES[kind]) {
            return TestScenes::SceneKind(kind);
        }
    }
    return TestScenes::SceneKind::Spheres2D;
}

int ClosestCount(int count) {
    int index = 0;
    while (index + 1 < COUNT_OPTIONS && COUNTS[index] < count) {
        index++;
    }
    return index;
}

void FitCamera(Examples::OrbitCamera& orbit, TestScenes::SceneKind kind, int count) {
    bool flat = kind == TestScenes::SceneKind::Spheres2D || kind == TestScenes::SceneKind::Boxes2D;
    int spacing = kind == TestScenes::SceneKind::Compound3D ? 3 : 2;
    float width = float(TestScenes::CeilRoot(count, flat ? 2 : 3) * spacing + 10);
    orbit.planar = flat;
    orbit.distance = flat ? width * 0.65f : width * 1.6f;
    orbit.target = {0, flat ? orbit.distance / 2 - 2 : 2, 0};
    orbit.pitch = 40;
}

} // namespace

int main(int argc, char** argv) {
    Examples::App app(argc, argv, "GekkoPhysics stress");
    TestScenes::SceneKind kind = ParseKind(app.Option("--scene", "spheres2d"));
    int count_index = ClosestCount(app.Option("--count", 1000));

    Examples::OrbitCamera orbit;
    TestScenes::Scene scene;
    Stats stats;
    auto rebuild = [&]() {
        TestScenes::Build(scene, kind, COUNTS[count_index]);
        FitCamera(orbit, kind, COUNTS[count_index]);
        stats = Stats();
    };
    rebuild();

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        for (int key = KEY_ONE; key <= KEY_FOUR; key++) {
            if (IsKeyPressed(key)) {
                kind = TestScenes::SceneKind(key - KEY_ONE);
                rebuild();
            }
        }
        if (IsKeyPressed(KEY_UP) && count_index + 1 < COUNT_OPTIONS) {
            count_index++;
            rebuild();
        }
        if (IsKeyPressed(KEY_DOWN) && count_index > 0) {
            count_index--;
            rebuild();
        }
        if (IsKeyPressed(KEY_R)) {
            rebuild();
        }

        Clock::time_point before_save = Clock::now();
        std::vector<uint8_t> state = TestScenes::Save(scene.world);
        Clock::time_point before_load = Clock::now();
        TestScenes::Load(scene.world, state);
        Clock::time_point after_load = Clock::now();
        Smooth(stats.save_microseconds, before_load - before_save);
        Smooth(stats.load_microseconds, after_load - before_load);
        stats.save_bytes = state.size();
        app.Step(scene.world);

        app.debug_draw.detail = COUNTS[count_index] > 1000 ? 6 : 10;
        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(scene.world);
        EndMode3D();
        app.DrawHud({TextFormat("save %.1f us  load %.1f us  %zu bytes",
                                stats.save_microseconds,
                                stats.load_microseconds,
                                stats.save_bytes),
                     TextFormat("%s  bodies %u  contacts %zu",
                                SCENE_NAMES[int(kind)],
                                scene.world.BodyCount(),
                                scene.world.GetContacts().size()),
                     "1 2 3: scene, up/down: body count, R: restart"});
        app.EndFrame();
    }
    return 0;
}
