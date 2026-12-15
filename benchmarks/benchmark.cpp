#include "test_scenes.h"

#include <chrono>
#include <cstdio>
#include <cstring>

using namespace TestScenes;
using Clock = std::chrono::steady_clock;

namespace {

const char* SCENE_NAMES[] = {"2d spheres", "2d boxes", "3d mixed"};
const int COUNTS[] = {100, 250, 500, 1000, 2000, 4000};
const double FRAME_USEC = 1000000.0 / 60.0;

double Microseconds(Clock::duration duration) {
    return std::chrono::duration<double, std::micro>(duration).count();
}

void Run(SceneKind kind, int count, int ticks) {
    Scene scene;
    Build(scene, kind, count);

    double tick_total = 0;
    double save_total = 0;
    double load_total = 0;
    size_t state_bytes = 0;
    for (int tick = 0; tick < ticks; tick++) {
        Clock::time_point before_save = Clock::now();
        std::vector<uint8_t> state = Save(scene.world);
        Clock::time_point before_load = Clock::now();
        Load(scene.world, state);
        Clock::time_point before_tick = Clock::now();
        scene.world.Update();
        Clock::time_point after_tick = Clock::now();

        save_total += Microseconds(before_load - before_save);
        load_total += Microseconds(before_tick - before_load);
        tick_total += Microseconds(after_tick - before_tick);
        state_bytes = state.size();
    }

    double tick = tick_total / ticks;
    double save = save_total / ticks;
    double load = load_total / ticks;
    int budget = int((FRAME_USEC - load) / (tick + save));
    std::printf("%-10s %6d %10.1f %9.1f %9.1f %10zu %8d %016llx\n",
                SCENE_NAMES[int(kind)],
                count,
                tick,
                save,
                load,
                state_bytes,
                budget,
                static_cast<unsigned long long>(HashBodies(scene)));
}

} // namespace

int main(int argc, char** argv) {
    int ticks = 600;
    int max_count = 4000;
    for (int i = 1; i < argc; i++) {
        if (std::strncmp(argv[i], "--ticks=", 8) == 0) {
            ticks = std::atoi(argv[i] + 8);
        } else if (std::strncmp(argv[i], "--max=", 6) == 0) {
            max_count = std::atoi(argv[i] + 6);
        }
    }

    std::printf("%-10s %6s %10s %9s %9s %10s %8s %s\n",
                "scene",
                "bodies",
                "tick us",
                "save us",
                "load us",
                "bytes",
                "budget",
                "bodies hash");
    for (int kind = 0; kind < 3; kind++) {
        for (int count : COUNTS) {
            if (count <= max_count) {
                Run(SceneKind(kind), count, ticks);
            }
        }
    }
    return 0;
}
